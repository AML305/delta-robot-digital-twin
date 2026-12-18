std_msgs/Header header

# STM32 monotonic timestamp of this command sample
# Unit: microsecond
uint64 timestamp_us

# Metadata of the STM32 trajectory/task
uint16 trajectory_index
float64 trajectory_time_s

# Instantaneous mathematical joint command
# q1 = theta1, q2 = theta2, q3 = theta3
# Unit: radian
float64 q1_cmd_rad
float64 q2_cmd_rad
float64 q3_cmd_rad

# State information
# 0 = IDLE / generic PTP
# 1 = PREPOSITION
# 2 = RUNNING
# 3 = FINISHED
# 4 = STOPPED
# 5 = ERROR
uint8 trajectory_state
