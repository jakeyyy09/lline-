"""설치 시 1회 실행하는 오프라인 변환기: BEV 캘리브레이션 npz -> OpenCV yml + valid_mask.png (값 변경 없음).
사용: python3 -I bev_npz_to_yaml.py ~/.ros/tt02_bev_20261208.npz ~/.ros/tt02_bev_20261208.yml
런타임(C++ 노드)은 이 파일을 쓰지 않는다. 원본 npz 는 그대로 보존."""
import sys, os, numpy as np, cv2
src, dst = os.path.expanduser(sys.argv[1]), os.path.expanduser(sys.argv[2])
with np.load(src, allow_pickle=False) as c:
    d = {k: c[k].copy() for k in c.files}
need = ['K', 'D', 'new_K', 'H_bev', 'x_min', 'x_max', 'y_min', 'y_max', 'px_per_m', 'bev_width', 'bev_height', 'valid_mask', 'image_width', 'image_height']
miss = [k for k in need if k not in d]
if miss: sys.exit(f'missing keys: {miss}')
mask = ((d['valid_mask'] > 0).astype(np.uint8) * 255)
assert mask.shape == (int(d['bev_height']), int(d['bev_width'])), 'mask size'
mask_name = os.path.splitext(os.path.basename(dst))[0] + '_valid.png'
cv2.imwrite(os.path.join(os.path.dirname(dst) or '.', mask_name), mask)
fs = cv2.FileStorage(dst, cv2.FILE_STORAGE_WRITE)
for k in ['K', 'D', 'new_K', 'H_bev']: fs.write(k, np.asarray(d[k], dtype=np.float64))
for k in ['x_min', 'x_max', 'y_min', 'y_max', 'px_per_m']: fs.write(k, float(d[k]))
for k in ['bev_width', 'bev_height', 'image_width', 'image_height']: fs.write(k, int(d[k]))
fs.write('valid_mask_file', mask_name); fs.write('source_npz', os.path.basename(src)); fs.release()
print(f'[bev] {src} -> {dst} (+{mask_name})  X={float(d["x_min"]):.2f}~{float(d["x_max"]):.2f} Y={float(d["y_min"]):.2f}~{float(d["y_max"]):.2f} {int(d["bev_width"])}x{int(d["bev_height"])}')
# 자체 검증: 기록한 yml/png 를 다시 읽어 npz 와 값 비교 (불일치 시 실패 종료)
fs = cv2.FileStorage(dst, cv2.FILE_STORAGE_READ)
for k in ['K', 'D', 'new_K', 'H_bev']:
    a, b = fs.getNode(k).mat(), np.asarray(d[k], dtype=np.float64)
    if a is None or a.shape != b.reshape(a.shape).shape or not np.array_equal(a, b.reshape(a.shape)): sys.exit(f'[bev] verify FAIL {k}')
for k in ['x_min', 'x_max', 'y_min', 'y_max', 'px_per_m']:
    if fs.getNode(k).real() != float(d[k]): sys.exit(f'[bev] verify FAIL {k}')
back = cv2.imread(os.path.join(os.path.dirname(dst) or '.', mask_name), cv2.IMREAD_GRAYSCALE)
if back is None or not np.array_equal(back, mask): sys.exit('[bev] verify FAIL valid_mask')
print('[bev] verify OK (K, D, new_K, H_bev, 범위, valid_mask 값 일치)')
