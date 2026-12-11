#!/usr/bin/env python3
"""Run80 R3 LiDAR 자기차체 필터 실차 확인 도구 (오프라인, 차량 구동 없음).

입력: recorder 의 scan.csv (원본 ranges 전체 기록) + 선택 motion.csv / control.csv / run80.yaml
출력: 차체 외곽 내부(필터 제거) / 외곽 밖 0~5 cm 띠 점 분포, 주행 중 차량좌표계 지속점(차체 부착물 후보),
      노드 실시간 계수(scan_n_self, scan_n_band) 요약. 결과는 화면과 --out 파일에 기록.

판정 원칙
- 필터는 run80.yaml 의 front_m/rear_m/half_width(외곽) 내부와 self_boxes 만 제거한다 (drive_node 와 동일 식).
- 과거 Run78A 741 프레임 분석(외곽 밖 0~5 cm 지속점 0, 외곽 내부 약 92 점/프레임)은 당시 장착 상태의 결과이며
  현재 차량에 그대로 성립한다고 단정하지 않는다. 이 도구의 결과로 현재 차량을 다시 확인한다.
- 주행 중(|speed| >= --moving) 프레임에서 차량좌표계 같은 셀에 계속 찍히는 점은 차체와 함께 움직이는 물체
  (부착물·케이블·범퍼 돌출) 후보다. 정지 프레임에서는 주변 고정물도 지속되므로 후보 판정에 쓰지 않는다.
- 후보는 self_boxes 제안값으로만 출력한다. 적용 여부는 실차 육안 확인 후 사람이 결정한다 (자동 적용 없음).
사용: python3 -I self_filter_check.py scan.csv [--motion motion.csv] [--control control.csv] [--yaml run80.yaml] [--out report.txt]
"""
import argparse, csv, math, re, sys
from collections import defaultdict

csv.field_size_limit(1 << 30)


def load_yaml_params(path):
    """run80.yaml 의 tt02_drive 평면 키만 정규식으로 읽음 (PyYAML 의존 없음)."""
    keys = {'lidar_x': .17, 'lidar_y': 0., 'angle_offset_deg': 180., 'lidar_inverted': False,
            'front_m': .31, 'rear_m': .08, 'half_width': .09, 'self_boxes': [], 'lidar_range_max_fallback': 6.0}
    if not path:
        return keys, 'yaml 미지정: 코드 기본값 사용'
    txt = open(path, encoding='utf-8').read()
    m = re.search(r'^tt02_drive:\s*\n(.*?)(?=^\S)', txt + '\nEND:\n', re.S | re.M)
    body = m.group(1) if m else txt
    for k in list(keys):
        mm = re.search(r'^\s+%s:\s*([^#\n]+)' % re.escape(k), body, re.M)
        if not mm:
            continue
        v = mm.group(1).strip()
        if k == 'self_boxes':
            vals = [float(x) for x in re.findall(r'[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?', v)]
            keys[k] = vals if len(vals) >= 4 else []
        elif k == 'lidar_inverted':
            keys[k] = v.lower() == 'true'
        else:
            keys[k] = float(v)
    return keys, path


def rect_dist(x, y, f):
    dx = max(-f['rear_m'] - x, 0., x - f['front_m']); dy = max(abs(y) - f['half_width'], 0.)
    return math.hypot(dx, dy)


def inside(x, y, f):
    if -f['rear_m'] < x < f['front_m'] and abs(y) < f['half_width']:
        return True
    b = f['self_boxes']
    for i in range(0, len(b) - 3, 4):
        if b[i] <= x <= b[i + 1] and b[i + 2] <= y <= b[i + 3]:
            return True
    return False


def side(x, y, f):
    if x >= f['front_m']: return 'front'
    if x <= -f['rear_m']: return 'rear'
    return 'left' if y > 0 else 'right'


def load_motion(path):
    st, sp = [], []
    if not path:
        return st, sp
    with open(path, newline='') as fh:
        for r in csv.DictReader(fh):
            try:
                st.append(float(r['stamp'])); sp.append(float(r['speed']))
            except (KeyError, ValueError):
                pass
    z = sorted(zip(st, sp)); return [a for a, _ in z], [b for _, b in z]


def speed_at(st, sp, t):
    if not st:
        return None
    import bisect
    i = bisect.bisect_left(st, t)
    c = [j for j in (i - 1, i) if 0 <= j < len(st)]
    j = min(c, key=lambda j: abs(st[j] - t))
    return sp[j] if abs(st[j] - t) < .2 else None


def stat(v):
    if not v: return 'n=0'
    s = sorted(v); n = len(s)
    return 'n=%d mean=%.2f p50=%.1f p95=%.1f max=%.1f' % (n, sum(s) / n, s[n // 2], s[min(n - 1, int(.95 * n))], s[-1])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('scan'); ap.add_argument('--motion'); ap.add_argument('--control'); ap.add_argument('--yaml')
    ap.add_argument('--out'); ap.add_argument('--cells', help='지속 셀 CSV 출력 경로')
    ap.add_argument('--band', type=float, default=.05, help='외곽 밖 검사 띠 [m] (기본 .05)')
    ap.add_argument('--cell', type=float, default=.01, help='지속점 격자 [m] (기본 .01)')
    ap.add_argument('--moving', type=float, default=.10, help='주행 프레임 판정 |speed| 하한 [m/s] (기본 .10)')
    ap.add_argument('--persist', type=float, default=.50, help='지속점 판정 출현 비율 (기본 .50)')
    a = ap.parse_args()
    f, src = load_yaml_params(a.yaml)
    st, sp = load_motion(a.motion)
    rmin, rmax = .05, f['lidar_range_max_fallback']
    off = math.radians(f['angle_offset_deg'])
    n_fr = n_mov = n_stop = n_unk = 0
    per_in, per_band = [], []
    band_hist = defaultdict(int); band_side = defaultdict(int); in_side = defaultdict(int)
    cell_mov = defaultdict(int)
    with open(a.scan, newline='') as fh:
        rd = csv.reader(fh); hdr = next(rd)
        try:
            i_st, i_a0, i_da, i_r = hdr.index('stamp'), hdr.index('angle_min'), hdr.index('angle_inc'), hdr.index('ranges')
        except ValueError:
            sys.exit('scan.csv 헤더 불일치: %s' % hdr)
        i_rmin = hdr.index('range_min') if 'range_min' in hdr else None   # R3.1 이후 기록: 센서 게시 측정범위 (노드와 같은 유효 판정)
        i_rmax = hdr.index('range_max') if 'range_max' in hdr else None
        for row in rd:
            if len(row) <= i_r:
                continue
            try:
                t, a0, da = float(row[i_st]), float(row[i_a0]), float(row[i_da])
                rs = [float(x) for x in row[i_r].split()]
            except ValueError:
                continue
            lo, hi = rmin, rmax
            try:
                if i_rmin is not None and math.isfinite(float(row[i_rmin])): lo = max(rmin, float(row[i_rmin]))
                if i_rmax is not None and float(row[i_rmax]) > lo: hi = float(row[i_rmax])
            except ValueError:
                pass
            n_fr += 1
            v = speed_at(st, sp, t)
            mov = v is not None and abs(v) >= a.moving
            if v is None: n_unk += 1
            elif mov: n_mov += 1
            else: n_stop += 1
            ni = nb = 0; seen = set()
            for i, r in enumerate(rs):
                if not math.isfinite(r) or r < lo or r > hi:
                    continue
                ang = a0 + da * i
                if f['lidar_inverted']: ang = -ang
                ang += off
                x, y = f['lidar_x'] + r * math.cos(ang), f['lidar_y'] + r * math.sin(ang)
                if inside(x, y, f):
                    ni += 1; in_side[side(x, y, f)] += 1
                    continue
                d = rect_dist(x, y, f)
                if d <= a.band:
                    nb += 1; band_hist[min(int(d * 100), int(a.band * 100) - 1)] += 1; band_side[side(x, y, f)] += 1
                if mov and d <= .15:
                    seen.add((math.floor(x / a.cell), math.floor(y / a.cell)))
            for c in seen:
                cell_mov[c] += 1
            per_in.append(ni); per_band.append(nb)
    L = []
    L.append('# LiDAR 자기차체 필터 확인 (Run80 R3, 오프라인 분석)')
    L.append('입력 scan: %s  motion: %s  control: %s  params: %s' % (a.scan, a.motion or '-', a.control or '-', src))
    L.append('외곽[m] front=%.3f rear=%.3f half=%.3f  LiDAR x=%.3f y=%.3f offset=%.1f° inverted=%s  self_boxes=%s'
             % (f['front_m'], f['rear_m'], f['half_width'], f['lidar_x'], f['lidar_y'], f['angle_offset_deg'], f['lidar_inverted'], f['self_boxes'] or '없음'))
    L.append('주의: rear_m 은 [가정]. 외곽 치수·LiDAR 장착 위치가 실제와 다르면 아래 결과도 달라진다.')
    L.append('프레임 %d (주행 %d / 정지 %d / 속도 미상 %d, 주행 판정 |v|>=%.2f m/s)' % (n_fr, n_mov, n_stop, n_unk, a.moving))
    L.append('')
    L.append('## 1. 외곽 내부 점 (필터가 제거하는 점) [점/프레임]  %s' % stat(per_in))
    L.append('   위치별 누계: ' + ', '.join('%s=%d' % kv for kv in sorted(in_side.items())))
    L.append('## 2. 외곽 밖 0~%.0f cm 띠 점 (필터 통과 -> 장애물로 취급) [점/프레임]  %s' % (a.band * 100, stat(per_band)))
    L.append('   거리별 누계: ' + ', '.join('%d~%d cm=%d' % (k, k + 1, band_hist[k]) for k in range(int(a.band * 100))))
    L.append('   방향별 누계: ' + (', '.join('%s=%d' % kv for kv in sorted(band_side.items())) or '없음'))
    L.append('## 3. 주행 프레임 차량좌표계 지속점 (외곽 밖 15 cm 이내, 출현 >= %.0f%%)' % (a.persist * 100))
    cand = []
    if n_mov == 0:
        L.append('   주행 프레임 없음 (motion.csv 미지정 또는 정지 기록) -> 판정 불가. 저속 직진 주행 기록으로 다시 실행.')
    else:
        cand = sorted(((c[0] * a.cell, c[1] * a.cell, k / n_mov) for c, k in cell_mov.items() if k / n_mov >= a.persist), key=lambda q: (q[0], q[1]))
        if not cand:
            L.append('   지속점 없음: 현재 기록에서는 외곽 밖 차체 부착물 반사가 확인되지 않음 -> self_boxes 비워 둠 유지.')
        else:
            xs = [q[0] for q in cand]; ys = [q[1] for q in cand]
            L.append('   지속 셀 %d개: x[%.2f, %.2f] y[%.2f, %.2f] (차량좌표계, 후륜축 원점)' % (len(cand), min(xs), max(xs) + a.cell, min(ys), max(ys) + a.cell))
            for q in cand[:40]:
                L.append('     x=%.2f y=%.2f 출현 %.0f%% 외곽거리 %.1f cm' % (q[0], q[1], q[2] * 100, rect_dist(q[0] + a.cell / 2, q[1] + a.cell / 2, f) * 100))
            L.append('   self_boxes 후보(참고, 자동 적용 안 함): [%.2f, %.2f, %.2f, %.2f]  ->  실차에서 해당 위치 부착물 육안 확인 후에만 run80.yaml 에 기입'
                     % (min(xs) - .01, max(xs) + a.cell + .01, min(ys) - .01, max(ys) + a.cell + .01))
    if a.cells:
        with open(a.cells, 'w', newline='') as fo:
            w = csv.writer(fo); w.writerow(['x', 'y', 'ratio'])
            for c, k in sorted(cell_mov.items()):
                w.writerow(['%.3f' % (c[0] * a.cell), '%.3f' % (c[1] * a.cell), '%.3f' % (k / max(n_mov, 1))])
    if a.control:
        ns, nb = [], []
        with open(a.control, newline='') as fh:
            for r in csv.DictReader(fh):
                try:
                    ns.append(float(r['scan_n_self'])); nb.append(float(r['scan_n_band']))
                except (KeyError, ValueError):
                    pass
        L.append('## 4. 노드 실시간 계수 (control.csv, 제어 주기 표본이라 스캔 중복 포함)')
        L.append('   scan_n_self %s' % stat(ns)); L.append('   scan_n_band %s' % stat(nb))
        if not ns:
            L.append('   열 없음: R3 이전 기록이거나 recorder 미기동')
    L.append('')
    L.append('## 판정 기준 (실차 확인 절차는 docs/ARCHITECTURE_Run80.md R3 절)')
    L.append('- 2번 띠 점이 주행 중 지속(3번 후보 존재)하면: 부착물 반사 또는 외곽 치수 과소 -> 실차 확인 후 외곽(front/rear/half) 실측 또는 self_boxes 기입')
    L.append('- 2번 띠 점이 산발적(지속 없음)이면: 실제 근접 물체/잡음. 필터 범위를 넓히지 않는다 (근접 장애물 누락 위험)')
    L.append('- 1번 내부 점이 0에 가까우면: LiDAR 장착 위치·angle_offset 이 실제와 다를 가능성 -> 정지 상태에서 차체 주변 물체로 좌표 확인')
    out = '\n'.join(L)
    print(out)
    if a.out:
        open(a.out, 'w', encoding='utf-8').write(out + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
