std_msgs/Header header
uint64 assignment_id
string dispatcher
bool fallback
string reason
string[] robot_ids
string[] job_ids
# Row-major [robot, job]; negative cost = forbidden. Learned costs use 0.001 Q units.
int32[] pickup_costs
int32[] costs
# Row-major [robot, 32] observations and [robot, 5] Q values, empty for baseline.
float32[] observations
float32[] q_values
# One entry per robot, -1 means no assignment.
int32[] job_indices
