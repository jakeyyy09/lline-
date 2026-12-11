# tt02_drive 계획 주기(20 Hz) 상태
std_msgs/Header header
float64 odo
string path_mode
string speed_mode
string stop_mode
string reason
string info
string cap_source
string path_source
string path_arbiter        # PathArbiter 결정: new / equivalent_kept / g2_bridge / keep / none
string corner_status
string avoid_reason
float32 v_cap
float32 plan_ms
int8 corner_dir
bool lane_blocked
bool path_ok
bool started            # 주행 허가 상태 (start 수락 ~ stop)
string ready            # 출발 준비: 'ready' 또는 거부 사유 (motion/lidar/lane/yolo_sign_not_ready, dry_run)
bool dry_run
float64 stop_odo
uint32 lane_seq
uint32 path_seq
int32 cone_n            # 전방 확정 라바콘 수
int32 cone_passed       # 통과한 라바콘 수
float32 cone_width      # 라바콘 통로폭 [m] (NaN = 없음)
float32[] path_x        # 확정 경로 (현재 차량좌표, 0.1 m 간격 축약)
float32[] path_y
