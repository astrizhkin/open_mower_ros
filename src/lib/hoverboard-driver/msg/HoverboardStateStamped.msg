# `std_msgs/Header`, not the ROS 1 bare `Header`: the Jazzy rosidl adapter resolves an
# unqualified name inside this package's namespace and type-description generation then dies
# looking for a hoverboard_driver/Header.json that cannot exist (measured at the first
# cold-facing build, acceptance/H5/raw/12). Built packages on this branch spell it the same
# (xesc_msgs/XescStateStamped.msg:1, odrive_can ControllerStatus.msg:1). §0.4 arbiter branch.
std_msgs/Header  header
HoverboardState state