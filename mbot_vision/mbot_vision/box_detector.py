#!/usr/bin/env python3

import math
from collections import deque

import numpy as np
import rclpy
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import Pose
from mbot_interfaces.msg import Box, BoxArray
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from mbot_vision.box_geometry import CrateModel, build_crates, observe_face, outer_tag_id


def yaw_pose(position, yaw):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in position)
    pose.orientation.z = math.sin(yaw / 2.0)
    pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class BoxDetector(Node):
    def __init__(self):
        super().__init__('box_detector')

        self.output_frame = self.declare_parameter('output_frame', 'base_footprint').value
        self.camera_frame = self.declare_parameter('camera_frame', '').value
        self.box_tag_ids = list(self.declare_parameter('box_tag_ids', [1, 2, 3, 4, 5, 6, 7, 8]).value)
        self.use_inner_tags = self.declare_parameter('use_inner_tags', True).value
        self.merge_distance = self.declare_parameter('merge_distance', 0.10).value
        self.max_distance = self.declare_parameter('max_distance', 2.0).value
        self.max_reprojection_error = self.declare_parameter('max_reprojection_error', 3.0).value
        self.tf_timeout = self.declare_parameter('tf_timeout', 0.5).value
        self.model = CrateModel(
            tag_size=self.declare_parameter('tag_size', 0.054).value,
            inner_tag_size=self.declare_parameter('inner_tag_size', 0.0108).value,
            fork_length=self.declare_parameter('box_fork_length', 0.10).value,
            width=self.declare_parameter('box_width', 0.10).value,
            approach_distance=self.declare_parameter('approach_distance', 0.30).value,
        )

        self.camera_matrix = None
        self.pending = deque()
        self.last_seen = None

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.boxes_pub = self.create_publisher(BoxArray, 'boxes', 10)
        self.markers_pub = self.create_publisher(MarkerArray, 'boxes/markers', 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.camera_info_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(AprilTagDetectionArray, '/detections', self.detection_callback, 10)
        self.create_timer(0.05, self.process_pending)

        self.get_logger().info(f'Box detector started, output frame: {self.output_frame}')

    def camera_info_callback(self, msg):
        # detections come from the rectified image, so use P
        if msg.p[0] > 0.0:
            fx, fy, cx, cy = msg.p[0], msg.p[5], msg.p[2], msg.p[6]
        elif msg.k[0] > 0.0:
            fx, fy, cx, cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        else:
            self.get_logger().warn('camera_info is empty, camera not calibrated?', throttle_duration_sec=10.0)
            return
        self.camera_matrix = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])

    def detection_callback(self, msg):
        self.pending.append((msg, self.get_clock().now()))
        self.process_pending()

    def process_pending(self):
        # a message stays queued until its camera transform arrives or it times out
        while self.pending:
            msg, received = self.pending[0]
            if self.process(msg):
                self.pending.popleft()
                continue
            if (self.get_clock().now() - received).nanoseconds * 1e-9 < self.tf_timeout:
                return
            self.pending.popleft()
            frame = self.camera_frame or msg.header.frame_id
            self.get_logger().warn(f'No transform {self.output_frame} <- {frame}, is mbot_bringup running?',
                                   throttle_duration_sec=5.0)

    def process(self, msg):
        tags = []
        for det in msg.detections:
            mapped = outer_tag_id(det.id, self.box_tag_ids, self.use_inner_tags)
            if mapped is not None:
                tags.append((mapped, det))

        crates = []
        if tags:
            if self.camera_matrix is None:
                self.get_logger().warn('No camera_info yet', throttle_duration_sec=5.0)
                return True
            frame = self.camera_frame or msg.header.frame_id
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.output_frame, frame, Time.from_msg(msg.header.stamp)).transform
            except TransformException:
                return False
            R = quat_to_matrix(tf.rotation)
            t = np.array([tf.translation.x, tf.translation.y, tf.translation.z])

            faces = []
            for (tag_id, inner), det in tags:
                corners = np.array([[c.x, c.y] for c in det.corners])
                size = self.model.inner_tag_size if inner else self.model.tag_size
                face = observe_face(tag_id, inner, corners, size, self.camera_matrix, R, t)
                if face is None or face.distance > self.max_distance:
                    continue
                if face.reprojection_error > self.max_reprojection_error:
                    continue
                faces.append(face)
            crates = build_crates(faces, self.model, t, self.merge_distance)

        self.publish(msg.header.stamp, crates)
        return True

    def publish(self, stamp, crates):
        array = BoxArray()
        array.header.stamp = stamp
        array.header.frame_id = self.output_frame
        for crate in crates:
            box = Box()
            box.box_id = crate.box_id
            box.tag_id = crate.face.tag_id
            box.fork_side = crate.face.fork_side
            box.visible_tags = crate.visible_tags
            box.face_pose = yaw_pose(crate.face.position, crate.face_yaw)
            box.center_pose = yaw_pose(crate.center, crate.fork_yaw)
            box.approach_pose = yaw_pose(crate.approach_position, crate.approach_yaw)
            box.approach_certain = crate.approach_certain
            box.distance = crate.face.distance
            box.reprojection_error = crate.face.reprojection_error
            box.pose_ambiguity = crate.face.ambiguity
            array.boxes.append(box)
        self.boxes_pub.publish(array)
        self.markers_pub.publish(self.make_markers(array))

        seen = tuple((b.box_id, b.tag_id) for b in array.boxes)
        if seen != self.last_seen:
            self.last_seen = seen
            if not array.boxes:
                self.get_logger().info('No box in view')
            for b in array.boxes:
                side = 'fork side' if b.fork_side else 'non-fork side'
                self.get_logger().info(
                    f'Box {b.box_id}: tag {b.tag_id} ({side}) at ({b.face_pose.position.x:.2f}, '
                    f'{b.face_pose.position.y:.2f}), {b.distance:.2f} m away')

    def make_markers(self, array):
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for i, box in enumerate(array.boxes):
            body = Marker()
            body.header = array.header
            body.ns, body.id, body.type = 'box', i, Marker.CUBE
            body.pose = box.center_pose
            body.scale.x, body.scale.y, body.scale.z = self.model.fork_length, self.model.width, self.model.tag_size
            body.color.r, body.color.g, body.color.b, body.color.a = 0.9, 0.6, 0.1, 0.7

            arrow = Marker()
            arrow.header = array.header
            arrow.ns, arrow.id, arrow.type = 'approach', i, Marker.ARROW
            arrow.pose = box.approach_pose
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.12, 0.02, 0.02
            arrow.color.g, arrow.color.a = 0.8, 1.0 if box.approach_certain else 0.4

            label = Marker()
            label.header = array.header
            label.ns, label.id, label.type = 'label', i, Marker.TEXT_VIEW_FACING
            p = box.center_pose.position
            label.pose = yaw_pose((p.x, p.y, p.z + 0.08), 0.0)
            label.scale.z = 0.04
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = f'box {box.box_id} (tag {box.tag_id})'
            markers.markers.extend([body, arrow, label])
        return markers


def main(args=None):
    rclpy.init(args=args)
    node = BoxDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
