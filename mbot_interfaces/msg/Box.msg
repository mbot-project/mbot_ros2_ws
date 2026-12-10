int32 box_id            # tags (1,2) -> 1, (3,4) -> 2, ...
int32 tag_id            # tag the poses were measured from
bool fork_side          # odd tag = side with forklift slots
int32[] visible_tags

geometry_msgs/Pose face_pose      # tag centre, x points out of the box
geometry_msgs/Pose center_pose    # x points along the fork slots
geometry_msgs/Pose approach_pose  # where the robot should stand, facing the slots
bool approach_certain             # false if only a non-fork side was seen

float32 distance            # camera to tag (m)
float32 reprojection_error  # px
float32 pose_ambiguity      # 0 good, near 1 means yaw may be flipped
