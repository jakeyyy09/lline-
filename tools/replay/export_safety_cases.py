"""Run78A 기록 -> 제어 주기별 안전검사 재현 케이스 (오프라인 도구, 실시간 경로 아님).
사용: python3 -I export_safety_cases.py inputs71.jsonl replay71.jsonl scan.csv scan_stamps71.csv out.txt
각 50Hz 속도제어 샘플마다: 그 시각 최신 자세, 그 시각 사용 중이던 계획 경로(world), 그 시각 수신된 최신 스캔(원시 거리).
"""
import json, sys, bisect, math
inp, rep, scan_csv, stamps_csv, out = sys.argv[1:6]
motion = []; plans = {}; thr = []
for l in open(inp):
    r = json.loads(l); t = r['topic']
    if t == '/vehicle/motion71': motion.append(r['data'] + [r['received']])
    elif t == '/mission/trace75': d = json.loads(r['data']); plans[d['plan_seq']] = d
    elif t == '/control/throttle_trace75': thr.append(r['data'])
replay = {}
for l in open(rep):
    r = json.loads(l); replay[r['seq']] = r
mseq = {int(m[2]): m for m in motion}
mstamp = [m[1] for m in motion]
stamps = []
for i, l in enumerate(open(stamps_csv)):
    if i == 0: continue
    a = l.strip().split(','); stamps.append((float(a[1]), float(a[2])))  # received mono, ros stamp
scans = []
for i, l in enumerate(open(scan_csv)):
    a = l.strip().split(',')
    if len(a) < 4: continue
    scans.append((float(a[1]), float(a[2]), [int(x) for x in a[3:]]))
n = min(len(scans), len(stamps))
scan_rx = [stamps[i][0] for i in range(n)]

def pose_at(ros):
    j = bisect.bisect_right(mstamp, ros) - 1
    if j < 0: return None
    a = motion[j]
    if j + 1 < len(motion) and motion[j + 1][1] > ros and motion[j + 1][1] - a[1] <= .12:
        b = motion[j + 1]; f = (ros - a[1]) / (b[1] - a[1])
        dh = math.atan2(math.sin(b[6] - a[6]), math.cos(b[6] - a[6]))
        return (a[4] + f * (b[4] - a[4]), a[5] + f * (b[5] - a[5]), a[6] + f * dh, a[3] + f * (b[3] - a[3]), a[9] > 0 and b[9] > 0)
    return (a[4], a[5], a[6], a[3], a[9] > 0)

with open(out, 'w') as f:
    for i, (seq, mono, ros, us, auth) in enumerate(thr):
        seq = int(seq); p = plans.get(seq); r = replay.get(seq)
        if p is None or r is None: continue
        j = bisect.bisect_right(mstamp, ros) - 1
        if j < 0: continue
        m = motion[j]
        sel = r.get('selected') or []
        pm = mseq.get(int(p.get('motion78_seq') or -1))
        if pm is None or len(sel) < 5: continue
        c, s = math.cos(pm[6]), math.sin(pm[6])
        world = [(pm[4] + c * x - s * y, pm[5] + s * x + c * y) for x, y in sel]
        k = bisect.bisect_right(scan_rx, mono) - 1
        if k < 0: continue
        sros = stamps[k][1]; sp = pose_at(sros)
        if sp is None: continue
        amin, ainc, rng = scans[k]
        plan_ros = ros - (mono - p['plan_sent'])
        old_scan = p.get('scan_ros')
        tgt = r.get('target') or 0.
        f.write(f"CASE {i} {ros:.6f} {mono:.6f} {seq} {tgt:.4f} {m[8]:.4f} {m[7]:.5f} {m[1]:.6f} {m[4]:.5f} {m[5]:.5f} {m[6]:.6f} {int(m[9] > 0)} "
                f"{plan_ros:.6f} {sros:.6f} {sp[0]:.5f} {sp[1]:.5f} {sp[2]:.6f} {int(sp[4])} {amin:.6f} {ainc:.8f} "
                f"{(ros - old_scan) * 1000 if old_scan else -1:.1f} {int(us)} {int(auth)}\n")
        f.write("PATH " + " ".join(f"{x:.4f} {y:.4f}" for x, y in world) + "\n")
        f.write("SCAN " + " ".join(str(v) for v in rng) + "\n")
print('cases written', out)
