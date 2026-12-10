"""Python 원본 기대값(expected.json) vs C++ 결과(cpp.txt) 비교. 사용: compare_lane.py dir cpp.txt"""
import sys, json, numpy as np
d, cpp = sys.argv[1:3]
E = json.load(open(f'{d}/expected.json'))
frames = []; cur = None
for l in open(cpp):
    a = l.split()
    if a[0] == 'FRAME': cur = dict(name=a[1], info=a[2], cdir=int(a[3]), phase=a[4], curv_ff=float(a[5]), curv_ahead=float(a[6]), n_zig=int(a[7]), n_dash=int(a[8])); frames.append(cur)
    elif a[0] in ('PATH', 'LEFT', 'RIGHT', 'ROAD'):
        n = int(a[1]); cur[a[0].lower()] = np.array(a[2:2 + 2 * n], float).reshape(-1, 2)
    elif a[0] == 'STOP': stop = (float(a[1]), float(a[2]))
exp = [f for c in E['cases'] for f in c['frames']]
def dist(a, b):
    a = np.asarray(a if a is not None else [], float).reshape(-1, 2); b = np.asarray(b if b is not None else [], float).reshape(-1, 2)
    if len(a) == 0 and len(b) == 0: return 0.
    if len(a) == 0 or len(b) == 0: return np.inf
    return float(max(np.min(np.linalg.norm(a[:, None] - b[None], axis=2), axis=1).max(), np.min(np.linalg.norm(b[:, None] - a[None], axis=2), axis=1).max()))
bad = 0; worst = {}
for e, c in zip(exp, frames):
    assert e['name'] == c['name']
    dp = dist(e['path'], c['path']); dl = dist(e['left'], c['left']); dr = dist(e['right'], c['right']); dd = dist(e['road'], c['road'])
    ok = e['info'] == c['info'] and e['cdir'] == c['cdir'] and e['phase'] == c['phase'] and dp < .01 and dl < .01 and dr < .01 and dd < .01 \
        and abs(e['curv_ff'] - c['curv_ff']) < 1e-3 and e['n_zig'] == c['n_zig'] and e['n_dash'] == c['n_dash']
    k = e['name'].rsplit('_', 1)[0]; worst[k] = max(worst.get(k, 0), dp if np.isfinite(dp) else 9)
    if not ok:
        bad += 1
        print('DIFF', e['name'], 'info', e['info'], c['info'], 'cdir', e['cdir'], c['cdir'], 'phase', e['phase'], c['phase'],
              'path %.4f left %.4f right %.4f road %.4f' % (dp, dl, dr, dd), 'ff %.4f %.4f' % (e['curv_ff'], c['curv_ff']), 'zig', e['n_zig'], c['n_zig'], 'dash', e['n_dash'], c['n_dash'], 'npath', len(e['path']), len(c.get('path', [])))
print('frames', len(exp), 'mismatch', bad)
print('max path Hausdorff per case [m]:', {k: round(v, 5) for k, v in worst.items()})
print('stop line python', E['stop'], 'cpp', stop)
