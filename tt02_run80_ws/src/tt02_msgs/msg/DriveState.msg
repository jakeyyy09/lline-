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
string path_arbiter        # TrajectoryPlanner 결정: lattice / new / equivalent_kept / g2_bridge / keep / none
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
# (R3.1) 사후 분석용: 막힘 판정·도로 모델 대비 자세·경로 거부 사유
bool path_blocked       # 실제 추종 중인 코너 원호 경로 전방 점유
float32 block_s         # 차로 기준 첫 점유 거리 [m] (inf = 없음, NaN = 판정 안 함)
float32 path_block_s    # 추종 경로 기준 첫 점유 거리 [m]
float32 road_dl         # 도로 모델 좌/우 주행 가능 경계 [m] (차로 중심선 기준, +좌)
float32 road_dr
float32 veh_d           # 차로 중심선 대비 차량 횡위치 [m]
float32 veh_h           # 차로 중심선 대비 차량 방향 [rad] (+좌)
string arb_reject       # 신규 경로 거부 검사: verify / track (빈 값 = 거부 없음)
float32 arb_dev         # 추종 가능성 rollout 최대 이탈 증가 [m]
float32[] path_x        # 확정 경로 (현재 차량좌표, 0.1 m 간격 축약)
float32[] path_y
