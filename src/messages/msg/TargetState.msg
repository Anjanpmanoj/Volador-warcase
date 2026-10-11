std_msgs/Header header
uint32 interface_version

uint32 target_id
uint32 class_id
string class_name

geometry_msgs/Point position
geometry_msgs/Vector3 velocity
float32 confidence

# Track Lifecycle State: 0=TENTATIVE, 1=CONFIRMED, 2=COASTING, 3=LOST
uint8 track_state
string track_state_name

builtin_interfaces/Time last_update_time
float32 time_since_last_update_sec

geometry_msgs/Point predicted_position
geometry_msgs/Vector3 predicted_velocity

float64[9] position_covariance

# Bounding box coordinates normalized to [0,1]
float32 bbox_center_x
float32 bbox_center_y
float32 bbox_width
float32 bbox_height

