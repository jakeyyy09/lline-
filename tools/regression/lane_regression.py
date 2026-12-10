"""차선 추출 회귀 테스트 (오프라인): 합성 BEV 마스크 시퀀스에 Run78A 원본 Python LanePathExtractor 를 실행해
기대값(JSON)과 마스크(PNG)를 만든다. C++ 쪽 test_lane_regression 이 같은 입력으로 결과를 비교한다.
사용: python3 -I lane_regression.py <run78 tt02_autonomy 상위 디렉터리> <bev npz> <libtt02_core.so> <out_dir>
"""
import sys, os, json, math
src, npz, lib, out = sys.argv[1:5]
os.environ['TT02_CORE_LIB'] = lib
sys.path.insert(0, src)
import numpy as np, cv2
from tt02_autonomy import geometry as geo
geo.load_bev_calibration(npz); geo.set_bev_range(1.80)
from tt02_autonomy.lane_logic import LanePathExtractor, detect_stop_line60
from tt02_autonomy.geometry import BevProjector
proj = BevProjector(); valid = proj.valid_mask
H, W = geo.BEV_H, geo.BEV_W
os.makedirs(out, exist_ok=True)

def px(x, y):
    u, v = geo.vehicle_to_bev_px(np.asarray(x), np.asarray(y)); return np.stack([u, v], 1)

def draw(poly, thick_m=.035):
    m = np.zeros((H, W), np.uint8)
    p = px(poly[:, 0], poly[:, 1]).round().astype(np.int32)
    cv2.polylines(m, [p.reshape(-1, 1, 2)], False, 255, max(1, int(thick_m * geo.PX_PER_M)))
    return cv2.bitwise_and(m, valid)

def line_pts(fn, s0, s1, n=400):
    s = np.linspace(s0, s1, n); return np.array([fn(v) for v in s])

def scene(kind, shift):
    """반환: [(mask, is_yellow)], 장면은 차량이 shift[m] 진행한 시점 (차량좌표)."""
    items = []
    if kind == 'straight':
        items.append((line_pts(lambda s: (s - shift % .3, .26), 0, 2.2), True))
        for k in range(8):
            a = k * .30 - shift % .30
            items.append((line_pts(lambda s: (s, -.26), a, a + .15, 40), False))
    elif kind in ('left90', 'right90'):
        d = 1 if kind == 'left90' else -1; R = .55; x0 = 1.2 - shift   # 코너 시작 x
        def bound(off):  # 차로 중심 R, off: + 바깥
            def f(s):
                if s < x0: return (s, d * (-off))
                a = (s - x0) / (R + off) if R + off > .05 else 0
                a = min(a, math.pi / 2); L = (R + off) * math.pi / 2
                if s - x0 <= L: return (x0 + (R + off) * math.sin(a), d * (R - (R + off) * math.cos(a)))
                e = s - x0 - L; return (x0 + (R + off), d * (R + e))
            return f
        items.append((line_pts(bound(-.26), 0, 3.0), True))   # 안쪽 (노랑)
        items.append((line_pts(bound(.26), 0, 3.2), True))    # 바깥 (노랑)
    elif kind == 'zigzag':
        items.append((line_pts(lambda s: (s, .26 + .035 * math.sin(2 * math.pi * (s + shift) / .12)), 0, 2.2, 900), True))
        items.append((line_pts(lambda s: (s, -.26), 0, 2.2), False))
    elif kind == 'single':
        items.append((line_pts(lambda s: (s, .24 - .05 * s), 0, 2.2), True))
    elif kind == 'curve':
        R = 1.4
        items.append((line_pts(lambda s: (R * math.sin(s / R), R - (R - .26) * math.cos(s / (R - .26)) - (.26 - .26)), 0, 1.9), True))
        items.append((line_pts(lambda s: ((R + .26) * math.sin(s / (R + .26)), R - (R + .26) * math.cos(s / (R + .26))), 0, 2.4), True))
    out = []
    for poly, y in items:
        m = draw(poly)
        if m.any(): out.append((m, y))
    return out

cases = []
for kind, nfr, step in [('straight', 6, .05), ('left90', 22, .05), ('right90', 22, .05), ('zigzag', 4, .03), ('single', 3, .05), ('curve', 4, .05)]:
    for geo_only in (False, True):
        ex = LanePathExtractor(lane_width_m=.52, row_step=10, inner_follow=True, inner_offset_m=.25, corner_deg=15.,
                               outer_offset_m=.40, ff_x_max=1.05, ff_min_len_m=.4, zig_win_m=.3, dash_gap_m=.3,
                               outer_fallback=False, outer_corner_offset_m=.30)
        frames = []
        for f in range(nfr):
            sc = scene(kind, f * step)
            inst = [m for m, _ in sc]
            mask = np.zeros((H, W), np.uint8); ymask = np.zeros_like(mask)
            for m, y in sc:
                mask |= m
                if y: ymask |= m
            name = f'{kind}_{int(geo_only)}_{f:02d}'
            for i, m in enumerate(inst): cv2.imwrite(f'{out}/{name}_i{i}.png', m)
            cv2.imwrite(f'{out}/{name}_y.png', ymask)
            import time as _t
            _t.monotonic = (lambda v: (lambda: v))(100. + f * .1)   # 결정적 시각 (C++ 과 동일)
            import tt02_autonomy.lane_logic as LL; LL.time.monotonic = _t.monotonic
            pts = ex.extract(mask, 'center', ymask, instances=inst, geometry_only=geo_only)
            frames.append(dict(name=name, n_inst=len(inst), path=[[float(a), float(b)] for a, b in pts], info=ex.info,
                               cdir=int(ex.cdir), phase=ex.corner_phase, curv_ff=float(ex.curv_ff), curv_ahead=float(ex.curv_ahead),
                               left=(ex.left.tolist() if ex.left is not None else None), right=(ex.right.tolist() if ex.right is not None else None),
                               n_zig=ex.n_zig, n_dash=ex.n_dash, legacy_curve=float(ex.legacy_curve), legacy_x=float(ex.legacy_x),
                               road=ex.road_reference()))
        cases.append(dict(kind=kind, geometry_only=geo_only, frames=frames))
# 정지선
gray = np.full((H, W), 90, np.uint8)
for xline in (1.10, .80):
    v0 = int((geo.X_MAX - xline) * geo.PX_PER_M); gray[v0 - 20:v0, :] = 230
cv2.imwrite(f'{out}/stop_gray.png', gray); cv2.imwrite(f'{out}/valid.png', valid)
L = np.array([[x, .26] for x in np.linspace(.45, 1.8, 50)]); R = np.array([[x, -.26] for x in np.linspace(.45, 1.8, 50)])
sx = detect_stop_line60(gray, L, R, valid, .52)
sx1 = detect_stop_line60(gray, L, None, valid, .52)
json.dump(dict(cases=cases, stop=dict(both=sx, left_only=sx1), bev=dict(x_max=geo.X_MAX, y_max=geo.Y_MAX, w=W, h=H, ppm=geo.PX_PER_M)),
          open(f'{out}/expected.json', 'w'))
with open(f'{out}/manifest.txt','w') as mf:
    for c in cases:
        mf.write(f"CASE {c['kind']} {int(c['geometry_only'])} {len(c['frames'])}\n")
        for i,fr in enumerate(c['frames']): mf.write(f"FRAME {fr['name']} {fr['n_inst']} {100.+i*.1:.3f}\n")
print('cases', len(cases), 'frames', sum(len(c['frames']) for c in cases), 'stop', sx, sx1)
