# 인식 1프레임 (tt02_perception -> tt02_drive). header.stamp = 카메라 촬영 시각
std_msgs/Header header
uint32 seq
bool pose_ok            # 촬영 시각 자세 보간 성공
float64 odo
float64 pose_x
float64 pose_y
float64 pose_yaw
LineXY center           # 추출기 주행 경로
bool has_left
bool has_right
int8 left_yellow        # 1 노랑, 0 아님, -1 미상
int8 right_yellow
LineXY left
LineXY right
LineXY[] observed
float32 stop_line_x     # NaN = 없음
float32 fork_x          # NaN = 없음
string info
int8 corner_dir
# 타이밍 [ms]
float32 capture_age_ms
float32 bev_ms
float32 infer_ms
float32 extract_ms
float32 total_ms
uint32 frames_dropped
