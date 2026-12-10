"""원본 geometry.py(BevProjector) 로 BEV 맵·투영 기준값 생성 -> C++ 대조용.
사용: python3 -I bev_reference.py <geometry.py 사본 디렉터리> <npz> <bev_x_max> <out_dir>"""
import sys, os, numpy as np
sys.path.insert(0, sys.argv[1]); import geometry78 as geo
geo.load_bev_calibration(sys.argv[2]); geo.set_bev_range(float(sys.argv[3]))
p = geo.BevProjector(); out = sys.argv[4]
np.save(os.path.join(out, 'map_x.npy'), p.map_x); np.save(os.path.join(out, 'map_y.npy'), p.map_y)
rng = np.random.default_rng(0); uv = np.c_[rng.uniform(100, 1180, 200), rng.uniform(380, 715, 200)]
xy = np.array([p.image_px_to_vehicle(u, v) for u, v in uv])
np.savetxt(os.path.join(out, 'proj.txt'), np.c_[uv, xy], fmt='%.9f')
img = (rng.uniform(0, 255, (720, 1280, 3))).astype(np.uint8); import cv2
cv2.imwrite(os.path.join(out, 'img.png'), img); cv2.imwrite(os.path.join(out, 'bev_ref.png'), p.warp(img))
print('ref', p.map_x.shape, geo.X_MAX, geo.BEV_H, geo.BEV_W)
