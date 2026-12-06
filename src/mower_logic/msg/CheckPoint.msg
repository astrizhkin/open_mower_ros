# The mowing checkpoint: where in the current area the mower had got to, so a restart resumes
# instead of re-planning the area from the start. Field names are unchanged from the catkin build
# EXCEPT for case: rosidl rejects a field name that is not [a-z][a-z0-9_]*, so the five camelCase
# names of the ROS 1 message are spelled in snake_case here. The message name, the field order, the
# types and the meaning are unchanged. See PORT-NOTES.md section 3.
int32 current_mowing_path
string current_mowing_area_name
int32 current_mowing_pose_index
string current_mowing_plan_digest
float32 current_mowing_angle_increment_sum
