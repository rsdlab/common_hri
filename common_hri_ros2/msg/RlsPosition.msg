# Position class (RLS 1.1, Table 7.50)

### Either symbolic or numeric
# Symbolic data container (Conditional)
# ROS 2 mapping (SymbolicPosition -> string)
string[<=1] symbolic
# Numeric data container (Conditional)
# ROS 2 mapping (GM_Position [ISO19107] -> geometry_msgs/PoseStamped)
geometry_msgs/PoseStamped[<=1] numeric