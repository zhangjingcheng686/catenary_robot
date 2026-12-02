# Header stamp: generation time on this ROS clock.
# frame_id must be h7_motor_coordinates: motor zero/direction, not URDF coordinates.
std_msgs/Header header
# Copy these three values from the feedback used to compute this action.
uint32 session_id
uint32 control_epoch
uint32 reference_sequence
# int(time.monotonic()*1000) & 0xffffffff on the RDK generating the action.
uint32 generated_time_ms
# H7 order: L1,L2,L3-C,L4-S,R1,R2,R3,R4-C,R5-S.
# Positions rad at 0,1,4,5,6; socket torques Nm at 3,8.
# Claw requests at 2,7: -1 open, 0 stop/rearm, +1 close (unitless).
float32[9] targets
