#!/usr/bin/env python3
"""Run80 YOLO 사이드카: Ultralytics 추론만 수행 (차선 seg + 표지판). 실시간 처리부의 유일한 Python 구성요소.
- 모델·엔진·추론 인자는 Run78A 와 동일: YOLO(path, task='segment'), imgsz 640,
  차선 predict(bev, conf=0.35, retina_masks=False), 표지판 predict(img, conf=min(0.25, 0.15)).
- 입력/출력: 공유메모리(/dev/shm) + UNIX SOCK_SEQPACKET 고정 구조체 (src/yolo_ipc.hpp 와 동일 배치).
- 단일 스레드: 대기 중 요청은 차선 먼저 처리 -> GPU 경합/차선 우선/표지판 주기 제한(노드 측 10 Hz).
"""
import argparse, mmap, os, socket, struct, sys, time
import numpy as np

MAGIC, VERSION = 0x54543830, 1
HEADER = 4096; LANE_IMG = HEADER; LANE_IMG_MAX = 4 << 20; SIGN_IMG = LANE_IMG + LANE_IMG_MAX; SIGN_IMG_MAX = 4 << 20
LANE_META = SIGN_IMG + SIGN_IMG_MAX; MAX_INST = 32; LANE_MASK = LANE_META + 4096; LANE_MASK_MAX = 16 << 20
SIGN_RES = LANE_MASK + LANE_MASK_MAX; MAX_BOX = 256; TOTAL = SIGN_RES + 65536
REQ = struct.Struct('<cIdII'); REP = struct.Struct('<cIdIIIffi')

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--lane-model', required=True); ap.add_argument('--sign-model', required=True)
    ap.add_argument('--imgsz', type=int, default=640); ap.add_argument('--lane-conf', type=float, default=.35)
    ap.add_argument('--sign-conf', type=float, default=.25); ap.add_argument('--obstacle-conf', type=float, default=.15)
    ap.add_argument('--device', default='0'); ap.add_argument('--sock', default='/tmp/tt02_run80_yolo.sock')
    ap.add_argument('--shm', default='tt02_run80_yolo')
    a, _ = ap.parse_known_args()   # ros2 launch 가 붙이는 --ros-args 무시
    from ultralytics import YOLO
    lane = YOLO(a.lane_model, task='segment'); sign = YOLO(a.sign_model, task='segment')
    # 예열 (첫 프레임 지연 제거)
    lane.predict(np.zeros((676, 1031, 3), np.uint8), imgsz=a.imgsz, conf=a.lane_conf, device=a.device, verbose=False, retina_masks=False)
    sign.predict(np.zeros((720, 1280, 3), np.uint8), imgsz=a.imgsz, conf=min(a.sign_conf, a.obstacle_conf), device=a.device, verbose=False)
    path = '/dev/shm/' + a.shm
    fd = os.open(path, os.O_CREAT | os.O_RDWR, 0o600); os.ftruncate(fd, TOTAL)
    mm = mmap.mmap(fd, TOTAL); os.close(fd)
    ln = [lane.names[i] for i in sorted(lane.names)]; sn = [sign.names[i] for i in sorted(sign.names)]
    lb = '\n'.join(ln).encode()[:1023]; sb = '\n'.join(sn).encode()[:2047]
    hdr = struct.pack('<IIQII', MAGIC, VERSION, TOTAL, len(ln), len(sn)) + lb.ljust(1024, b'\0') + sb.ljust(2048, b'\0')
    mm[0:len(hdr)] = hdr
    if os.path.exists(a.sock): os.unlink(a.sock)
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET); srv.bind(a.sock); os.chmod(a.sock, 0o600); srv.listen(1)
    print(f'[yolo_worker] ready lane={a.lane_model} ({ln}) sign={a.sign_model} ({len(sn)} classes) shm={path}', flush=True)
    lane_img = np.ndarray((LANE_IMG_MAX,), np.uint8, mm, LANE_IMG); sign_img = np.ndarray((SIGN_IMG_MAX,), np.uint8, mm, SIGN_IMG)
    meta = np.ndarray((MAX_INST, 2), np.float32, mm, LANE_META); masks = np.ndarray((LANE_MASK_MAX,), np.uint8, mm, LANE_MASK)
    boxes = np.ndarray((MAX_BOX, 6), np.float32, mm, SIGN_RES)
    while True:
        conn, _ = srv.accept(); conn.setblocking(True); pending = {}
        try:
            while True:
                if not pending:
                    m = conn.recv(64)
                    if not m: break
                    r = REQ.unpack(m); pending[r[0]] = (r, time.monotonic())
                conn.setblocking(False)
                try:
                    while True:
                        m = conn.recv(64)
                        if not m: raise ConnectionError
                        r = REQ.unpack(m); pending[r[0]] = (r, time.monotonic())   # 같은 종류는 최신만 유지
                except BlockingIOError: pass
                conn.setblocking(True)
                key = b'L' if b'L' in pending else b'S'
                (typ, seq, stamp, w, h), t_rx = pending.pop(key); wait = (time.monotonic() - t_rx) * 1000.
                t0 = time.monotonic(); status = 0; n = mh = mw = 0
                try:
                    if typ == b'L':
                        img = lane_img[:w * h * 3].reshape(h, w, 3)
                        res = lane.predict(img, imgsz=a.imgsz, conf=a.lane_conf, device=a.device, verbose=False, retina_masks=False)[0]
                        if res.masks is not None:
                            data = res.masks.data.detach().cpu().numpy(); cls = res.boxes.cls.cpu().numpy(); cf = res.boxes.conf.cpu().numpy()
                            n = min(len(data), MAX_INST); mh, mw = data.shape[1], data.shape[2]
                            n = min(n, LANE_MASK_MAX // (mh * mw))
                            masks[:n * mh * mw] = (data[:n] > 0).astype(np.uint8).ravel()
                            meta[:n, 0] = cls[:n]; meta[:n, 1] = cf[:n]
                    else:
                        img = sign_img[:w * h * 3].reshape(h, w, 3)
                        res = sign.predict(img, imgsz=a.imgsz, conf=min(a.sign_conf, a.obstacle_conf), device=a.device, verbose=False)[0]
                        b = res.boxes.xyxy.cpu().numpy(); c = res.boxes.cls.cpu().numpy(); s = res.boxes.conf.cpu().numpy()
                        n = min(len(b), MAX_BOX)
                        if n: boxes[:n, :4] = b[:n]; boxes[:n, 4] = s[:n]; boxes[:n, 5] = c[:n]
                except Exception as e:   # noqa: BLE001
                    status = 1; print(f'[yolo_worker] {typ} error: {e}', file=sys.stderr, flush=True)
                conn.send(REP.pack(typ, seq, stamp, n, mh, mw, (time.monotonic() - t0) * 1000., wait, status))
        except (ConnectionError, OSError):
            pass
        finally:
            conn.close()

if __name__ == '__main__':
    main()
