# tt02_drive 제어 주기(50 Hz) 상태
std_msgs/Header header
float32 v_target
float32 v_allow
float32 speed
float32 k_cmd
float32 stop_rem
float32 scan_age
float32 pose_age
float32 s_free
int32 throttle_us
int32 steer_us
bool brake
string speed_source
string safety_reason
float32 control_ms
# --- R3 재현 기록: 명령 게시 시각·계산에 쓴 세대/경로/센서 ---
float64 thr_pub_t        # 스로틀 명령 ROS 게시 직후 노드 시각 [s] (하드웨어 출력 시각 아님)
uint64 gen               # 주행 허가 세대
uint32 path_seq          # 스로틀 계산에 쓴 확정 경로 ID (DriveState.path_seq 와 대응)
float64 scan_stamp       # 안전검사에 쓴 스캔 stamp
float64 motion_stamp     # 사용한 자세 stamp
float64 steer_pub_t      # 직전 조향 명령 게시 시각
int32 steer_pub_us       # 직전 게시 조향 us
uint32 steer_path_seq    # 직전 조향 계산에 쓴 경로 ID
float64 steer_motion_stamp
# --- 입력 폐기·대기 누계 ---
uint64 motion_stale
uint64 clock_reset
uint64 scan_stale
uint64 scan_no_pose
uint64 scan_wait_timeout
uint64 scan_replaced
# --- 직전 스캔 변환 진단 (자기차체 필터 실차 확인용) ---
float64 scan_rx_stamp    # 진단 대상 스캔 stamp
int32 scan_n_beams
int32 scan_n_valid       # 센서 측정범위 [range_min, range_max] 안
int32 scan_n_out         # 측정범위 밖 (inf, NaN, 비정상 거리)
int32 scan_n_self        # 차체 외곽 내부로 제거된 점
int32 scan_n_band        # 차체 외곽 밖 3 cm 이내 점 (제거하지 않음. 정지 중 지속되면 돌출부 반사 의심 -> self_boxes 실측)

# R4.0e controller state before publishing to hardware
string speed_phase
float32 speed_ref
float32 ff_us
float32 load_us
float32 demand_us
float32 stall_s
float32 filtered_speed
bool retry_used
