uint8 WAITING=0
uint8 STANDING=1
uint8 TRANSITIONING=2
uint8 WALKING=3
uint8 FAULTED=4
std_msgs/Header header
float64 simulation_time
uint8 state
float64 activation
# Canonical LF LM LR RF RM RR; planned contacts, not observations.
bool[6] planned_contact
float64 maximum_ik_error
bool command_published
string reason
