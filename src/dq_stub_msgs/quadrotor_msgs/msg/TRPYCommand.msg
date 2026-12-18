# Stub: fields copied from KumarRobotics kr_mav_control (kr_mav_msgs/TRPYCommand).
# dq_mpcc uses only thrust [N], angular_velocity [rad/s, body] and aux.enable_motors.
std_msgs/Header header
float64 thrust
float64 roll
float64 pitch
float64 yaw
geometry_msgs/Vector3 angular_velocity
float64[3] kr
float64[3] kom
AuxCommand aux
