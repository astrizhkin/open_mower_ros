# status codes
uint16 STATUS_ENABLED              =1
uint16 STATUS_CTRL_MODE            =2
uint16 STATUS_LEFT_MOTOR_ERR       =4
uint16 STATUS_RIGHT_MOTOR_ERR      =8

uint16 STATUS_PCB_TEMP_WARN        =16
uint16 STATUS_PCB_TEMP_ERR         =32
uint16 STATUS_LEFT_MOTOR_TEMP_ERR  =64
uint16 STATUS_RIGHT_MOTOR_TEMP_ERR =128

uint16 STATUS_CONN_TIMEOUT         =256
uint16 STATUS_ADC_TIMEOUT          =512
uint16 STATUS_GEN_TIMEOUT          =1024

uint16 STATUS_BATTERY_DEAD         =4096
uint16 STATUS_BATTERY_L1           =8192
uint16 STATUS_BATTERY_L2           =16384

# connection states
uint8 HOVERBOARD_CONNECTION_STATE_DISCONNECTED=0
#uint8 HOVERBOARD_CONNECTION_STATE_WAITING_FOR_FW=1
uint8 HOVERBOARD_CONNECTION_STATE_CONNECTED_ONEWAY=2
uint8 HOVERBOARD_CONNECTION_STATE_CONNECTED=3

uint8 connection_state
#rad/s
# Field names moved to snake_case at the H5 port: the Jazzy rosidl adapter REFUSES
# camelCase fields ("'cmdR' is an invalid field name", measured at the first cold-facing
# build, raw log acceptance/H5/raw/11). h5-brief §0.4 pre-authorized exactly this branch
# ("build is arbiter; refusal -> rename with review flag + README note"). Types, units
# comments, order and constants are untouched; the wire TYPE token hoverboard_driver/…
# is unchanged. The hoverboard driver node that fills these fields is deferred on this
# branch (§0.4 carve-out), so no product consumer exists for the field names yet.
float64 cmd_r
float64 cmd_l
#rad/s
float64 speed_r_meas
float64 speed_l_meas
#rad
float64 wheel_r_cnt
float64 wheel_l_cnt
float64 curr_r_meas
float64 curr_l_meas
float64 motor_r_temp
float64 motor_l_temp
float64 bat_voltage
float64 board_temp
uint16 status

