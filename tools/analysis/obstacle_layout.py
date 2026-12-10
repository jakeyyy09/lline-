"""Run78A 장애물 구간(odo 기본 12.5~15.3 m)의 정적 LiDAR 클러스터를 world 좌표로 추출 -> 폐루프 시험 배치 입력.
주의: world 좌표는 엔코더+PWM 곡률 적분 odometry 기반(IMU 없음) -> 드리프트 포함. 배치는 '기록 기반 근사'."""
import sys, numpy as np
d = np.load(sys.argv[1]); P, T = d['points'], d['traj']
t0, t1 = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (12.5, 15.3)  # points[:,2] = 스캔 시점 odo
m = (P[:, 2] >= t0) & (P[:, 2] <= t1); p = P[m]
nfr = len(np.unique(np.round(p[:, 2], 3)))
g = .04; key = np.floor(p[:, :2] / g).astype(int)
cells, inv = np.unique(key, axis=0, return_inverse=True)
fr = np.zeros(len(cells)); 
for c in range(len(cells)): pass
# 셀별 서로 다른 프레임 수
pairs = np.unique(np.c_[inv.ravel(), np.round(p[:, 2], 3) * 1000], axis=0)
cnt = np.bincount(pairs[:, 0].astype(int), minlength=len(cells))
keep = cells[cnt >= max(5, .04 * nfr)]
# 연결요소
from collections import deque
S = {tuple(c) for c in keep}; seen = set(); cl = []
for c in S:
    if c in seen: continue
    q = deque([c]); seen.add(c); comp = []
    while q:
        a = q.popleft(); comp.append(a)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                b = (a[0] + dx, a[1] + dy)
                if b in S and b not in seen: seen.add(b); q.append(b)
    cl.append(np.array(comp) * g + g / 2)
tm = (T[:, 1] >= t0) & (T[:, 1] <= t1); tr = T[tm]  # traj: t, odo, x, y, h
print(f'frames {nfr} traj(t,odo,x,y,h) first {tr[0].round(3)} last {tr[-1].round(3)}')
for c in sorted(cl, key=lambda c: c[:, 0].mean()):
    if len(c) < 3: continue
    lo, hi = c.min(0), c.max(0)
    print(f'cluster n={len(c):3d} center=({c[:,0].mean():.2f},{c[:,1].mean():.2f}) x[{lo[0]:.2f},{hi[0]:.2f}] y[{lo[1]:.2f},{hi[1]:.2f}]')
