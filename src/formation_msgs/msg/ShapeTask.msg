std_msgs/Header header
uint32 task_id
uint32 agent_count
geometry_msgs/Pose center
string shape_type
float64 shape_heading
float64 shape_scale
float64 staging_radius
bool replan
string source

# Empty membership preserves legacy single-group behavior.
uint32 group_id
uint32[] robot_ids
