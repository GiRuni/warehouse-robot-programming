std_msgs/Header header

uint8 IDLE=0
uint8 TO_PICKUP=1
uint8 LOADING=2
uint8 TO_DROPOFF=3
uint8 UNLOADING=4
uint8 TO_CHARGER=5
uint8 CHARGING=6

uint8 state
float32 battery_level
float64 x
float64 y
float64 yaw
int32 current_order_id
uint32 queue_length
