std_msgs/Header header
uint64 plan_id
string planner
# False while planning or before a validated joint plan exists.
bool valid
int32 initial_conflicts
int32 final_conflicts
capstone_fleet_interfaces/FleetRobotPlan[] robots
