"""원본 branch_logic.find_fork 기준값 (합성 V자/비V자 노란선 마스크) -> C++ 대조용.
사용: python3 -I fork_reference.py <ref_dir(geometry78.py, branch78.py)> <npz> <out_dir>"""
import sys, os, numpy as np, cv2
sys.path.insert(0, sys.argv[1]); import geometry78 as geo; geo.load_bev_calibration(sys.argv[2]); geo.set_bev_range(1.80)
import branch78 as br
out = sys.argv[3]; rng = np.random.default_rng(1); rows = []
def px(x, y): u, v = geo.vehicle_to_bev_px(x, y); return int(round(float(u))), int(round(float(v)))
for i in range(40):
    m = np.zeros((geo.BEV_H, geo.BEV_W), np.uint8)
    kind = i % 4
    ax, ay = rng.uniform(.55, 1.2), rng.uniform(-.3, .3); L = rng.uniform(.3, .6); sp = rng.uniform(.15, .45); th = int(rng.integers(8, 16))
    if kind in (0, 1):   # V자
        cv2.line(m, px(ax, ay), px(ax + L, ay + sp), 255, th); cv2.line(m, px(ax, ay), px(ax + L, ay - sp * rng.uniform(.6, 1.2)), 255, th)
    if kind == 1: cv2.line(m, px(.5, .6), px(1.7, .62), 255, 10)   # + 차로 경계 실선
    if kind == 2: cv2.line(m, px(.5, ay), px(1.7, ay + .05), 255, 10)  # 직선만
    if kind == 3:   # 뒤집힌 V (팔이 뒤로)
        cv2.line(m, px(ax + L, ay), px(ax, ay + sp), 255, th); cv2.line(m, px(ax + L, ay), px(ax, ay - sp), 255, th)
    f = br.find_fork(m)
    cv2.imwrite(os.path.join(out, f'fork_{i:02d}.png'), m)
    rows.append((i, -1, 0, 0) if f is None else (i, 1, f.apex[0], f.apex[1]))
np.savetxt(os.path.join(out, 'fork_ref.txt'), np.array(rows), fmt='%.9f')
print('fork ref', sum(r[1] > 0 for r in rows), 'detected of', len(rows))
