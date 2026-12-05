# IDs are unique within one fleet session. Station IDs come from the scenario.
string id
string pickup
string dropoff
# Relative to acceptance, in simulation seconds. Does not change Hungarian costs.
float64 due_in
# Empty/delivery: pickup -> dropoff; navigate: dropoff only, pickup must be empty.
string kind
# Empty: Hungarian selects a robot. Otherwise constrain assignment to this robot.
string requested_robot
