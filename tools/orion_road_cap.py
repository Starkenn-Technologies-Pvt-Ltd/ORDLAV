"""Orion on-road capture with a dashcam, and camera/radar overlay for calibration.

record: saves the full dashcam video and every CAN frame, both on the host clock,
        so any video frame can later be paired with the radar frame of that moment.
    python tools/orion_road_cap.py record [--camera 1] [--minutes 20] [--out recordings]
    Stops after --minutes, on Ctrl+C, or when a file named STOP appears in the
    session folder. Writes <session>/video.avi, video_t.csv (frame, host time),
    can_raw.csv (host time, id, data) and meta.txt.

render: draws the radar on video frames with a given mounting geometry.
    python tools/orion_road_cap.py render <session> [--every 2] [--start 0] [--end 1e9]
           [--hfov 90] [--cam-dx 1.8] [--cam-dy 0] [--cam-dz 0.8] [--radar-h 0.5]
           [--yaw 0] [--pitch 0] [--az-offset 0] [--out DIR] [--video]

Geometry (metres, degrees), radar frame: x forward, y LEFT (Orion convention).
    cam-dx    camera BEHIND the radar        cam-dy  camera LEFT of the radar
    cam-dz    camera ABOVE the radar         radar-h radar above the road
    yaw       camera turned LEFT of radar boresight
    pitch     camera tilted DOWN
    az-offset added to every radar azimuth (radar mounting yaw)
Targets are drawn at radar height; the box below each track stands on the road.
"""
import argparse, csv, math, os, sys, threading, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import orion_monitor as om


# ------------------------------------------------------------------ record
def record(a):
    import can, cv2
    sess = os.path.join(a.out, time.strftime('road_%Y%m%d_%H%M%S'))
    os.makedirs(sess, exist_ok=True)
    stop_file = os.path.join(sess, 'STOP')

    def open_cam():
        c = cv2.VideoCapture(int(a.camera), cv2.CAP_DSHOW)
        c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))   # raw YUY2 caps the USB dashcam at 5 fps
        c.set(cv2.CAP_PROP_FRAME_WIDTH, a.width); c.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
        return c
    cap = open_cam()
    if not cap.isOpened():
        sys.exit('camera %s did not open' % a.camera)
    ok, frame = cap.read()
    if not ok:
        sys.exit('camera returned no frame')
    H, W = frame.shape[:2]
    vw = cv2.VideoWriter(os.path.join(sess, 'video.avi'), cv2.VideoWriter_fourcc(*'MJPG'), a.fps, (W, H))
    vt = open(os.path.join(sess, 'video_t.csv'), 'w', newline=''); vt.write('frame,t\n')

    bus = can.Bus(interface='kvaser', channel=a.channel, bitrate=500000)
    cf = open(os.path.join(sess, 'can_raw.csv'), 'w', newline=''); cf.write('t,id,data\n')
    stats = {'can': 0, 'hdr': 0, 'video': 0}
    running = [True]

    def can_loop():
        while running[0]:
            try:
                m = bus.recv(0.1)
            except Exception as ex:                      # USB drop: note it and keep the video going
                print('CAN error:', ex, flush=True); time.sleep(0.5); continue
            if m is None or m.is_error_frame:
                continue
            cf.write('%.4f,%X,%s\n' % (time.time(), m.arbitration_id, bytes(m.data).hex()))
            stats['can'] += 1
            if m.arbitration_id == 0x700:
                stats['hdr'] += 1

    th = threading.Thread(target=can_loop, daemon=True); th.start()
    with open(os.path.join(sess, 'meta.txt'), 'w') as mf:
        mf.write('started %s\ncamera %s %dx%d\nkvaser channel %d\n' % (time.ctime(), a.camera, W, H, a.channel))
    print('recording to', sess, '| %dx%d | stop: Ctrl+C or create %s' % (W, H, stop_file), flush=True)

    t0 = time.time(); last = t0; slow = 0; reopens = 0
    try:
        while time.time() - t0 < a.minutes * 60 and not os.path.exists(stop_file):
            tr = time.time()
            ok, frame = cap.read()
            now = time.time()
            # the dashcam sometimes stalls: every read then waits ~1 s for a timeout. Reopen it.
            slow = slow + 1 if (now - tr > 0.4 or not ok) else 0
            if slow >= 3:
                cap.release(); time.sleep(0.5); cap = open_cam(); slow = 0; reopens += 1
                print('%5.0fs  camera stalled, reopened (%d)' % (now - t0, reopens), flush=True)
                continue
            if not ok or now - tr > 0.4:
                continue
            vw.write(frame); vt.write('%d,%.4f\n' % (stats['video'], now)); stats['video'] += 1
            if now - last >= 10:
                last = now
                el = now - t0
                print('%5.0fs  video %d (%.1f fps)  radar frames %d (%.1f fps)  CAN msgs %d' % (
                    el, stats['video'], stats['video'] / el, stats['hdr'], stats['hdr'] / el, stats['can']), flush=True)
                cf.flush(); vt.flush()
    except KeyboardInterrupt:
        pass
    running[0] = False; th.join(1.0)
    el = time.time() - t0
    vw.release(); cap.release(); bus.shutdown(); cf.close(); vt.close()
    with open(os.path.join(sess, 'meta.txt'), 'a') as mf:
        mf.write('camera reopens %d\n' % reopens)
        mf.write('stopped %s\nduration %.1f s\nvideo frames %d\nradar frames %d\nCAN msgs %d\n' % (
            time.ctime(), el, stats['video'], stats['hdr'], stats['can']))
    print('done: %.0f s, video %d frames, radar %d frames, CAN %d msgs -> %s' % (
        el, stats['video'], stats['hdr'], stats['can'], sess), flush=True)


# ------------------------------------------------------------------ render
def load_radar(sess):
    """Group CAN rows into radar frames: list of (t, points, tracks), t = time of the 0x700 that closed it."""
    frames, pts, trk = [], [], {}
    with open(os.path.join(sess, 'can_raw.csv')) as f:
        next(f)
        for line in f:
            t, i, d = line.rstrip().split(',')
            i = int(i, 16); d = bytes.fromhex(d); t = float(t)
            if i == 0x720:
                pts.append(om.decode_point(d))
            elif i == 0x710:
                x = om.decode_track(d); trk[x['id']] = x
            elif i == 0x700:
                frames.append((t, pts, list(trk.values()))); pts, trk = [], {}
    return frames


class Geometry:
    def __init__(self, a, W, H):
        self.a = a; self.W = W; self.H = H
        self.f = (W / 2.0) / math.tan(math.radians(a.hfov / 2.0))
        self.cy, self.sy = math.cos(math.radians(a.yaw)), math.sin(math.radians(a.yaw))
        self.cp, self.sp = math.cos(math.radians(a.pitch)), math.sin(math.radians(a.pitch))

    def to_cam(self, x, y, z):
        """Radar-frame point (x fwd, y left, z up, metres, z=0 at radar) -> pixel, or None if behind."""
        a = self.a
        X, Y, Z = x + a.cam_dx, y - a.cam_dy, z - a.cam_dz
        X, Y = self.cy * X + self.sy * Y, -self.sy * X + self.cy * Y      # undo camera yaw (left +)
        X, Z = self.cp * X - self.sp * Z, self.sp * X + self.cp * Z      # undo camera pitch (down +)
        if X < 0.5:
            return None
        return self.W / 2.0 - self.f * Y / X, self.H / 2.0 - self.f * Z / X

    def rot(self, x, y):
        """Radar x, y (y left) rotated by az-offset into the car frame."""
        o = math.radians(self.a.az_offset)
        return x * math.cos(o) - y * math.sin(o), x * math.sin(o) + y * math.cos(o)

    def polar(self, rng, az_deg, z=0.0):
        az = math.radians(az_deg + self.a.az_offset)
        return self.to_cam(rng * math.cos(az), rng * math.sin(az), z)


class Stabilizer:
    """Warps each frame so the car's hood and dashboard sit where they are in a reference frame.

    The dashcam was not rigidly mounted, so the camera moved against the car (and so
    against the radar). The hood/dashboard band is fixed to the car; aligning it with
    ECC (affine, coarse-to-fine) puts every frame back in one camera geometry.
    """

    def __init__(self, ref_bgr, band=(265, 470)):
        import cv2, numpy as np
        self.cv2, self.np = cv2, np
        self.R = self._prep(ref_bgr)
        self.mask = np.zeros(self.R.shape, np.uint8)
        self.mask[band[0]:band[1], 10:self.R.shape[1] - 10] = 255
        self.W = np.eye(2, 3, dtype=np.float32)

    def _prep(self, img):
        cv2 = self.cv2 if hasattr(self, 'cv2') else __import__('cv2')
        return cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (5, 5), 0).astype('float32')

    def align(self, img):
        """Returns (warped image in reference geometry, ecc score, ok)."""
        cv2, np = self.cv2, self.np
        G = self._prep(img)
        best = (-1.0, None)
        for init in (self.W.copy(), np.eye(2, 3, dtype=np.float32)):
            W = init
            try:
                for lvl in (2, 1, 0):
                    s = 2 ** lvl
                    Rs = cv2.resize(self.R, None, fx=1 / s, fy=1 / s)
                    Gs = cv2.resize(G, None, fx=1 / s, fy=1 / s)
                    Ms = cv2.resize(self.mask, None, fx=1 / s, fy=1 / s, interpolation=cv2.INTER_NEAREST)
                    Ws = W.copy(); Ws[:, 2] /= s
                    cc, Ws = cv2.findTransformECC(Rs, Gs, Ws, cv2.MOTION_AFFINE,
                                                  (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 60, 1e-5), Ms, 5)
                    W = Ws.copy(); W[:, 2] *= s
            except cv2.error:
                cc = -1.0
            lin = W[:, :2]
            sane = abs(np.linalg.det(lin) - 1) < 0.25 and abs(lin[0, 1]) < 0.15 and abs(lin[1, 0]) < 0.15
            if sane and cc > best[0]:
                best = (cc, W)
            if best[0] > 0.9:
                break
        cc, W = best
        ok = W is not None and cc > 0.85
        if ok:
            self.W = W
        out = cv2.warpAffine(img, W if W is not None else self.W, (img.shape[1], img.shape[0]),
                             flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
        return out, cc, ok


def render(a):
    import cv2
    sess = a.session
    frames = load_radar(sess)
    vt = [float(r['t']) for r in csv.DictReader(open(os.path.join(sess, 'video_t.csv')))]
    if not frames or not vt:
        sys.exit('no radar frames or no video in %s' % sess)
    out = a.out or os.path.join(sess, 'overlay_%s' % time.strftime('%H%M%S'))
    os.makedirs(out, exist_ok=True)
    cap = cv2.VideoCapture(os.path.join(sess, 'video.avi'))
    W = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)); H = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    g = Geometry(a, W, H)
    vw = cv2.VideoWriter(os.path.join(out, 'overlay.avi'), cv2.VideoWriter_fourcc(*'MJPG'), 10, (W, H)) if a.video else None
    with open(os.path.join(out, 'params.txt'), 'w') as pf:
        pf.write(' '.join('--%s %s' % (k.replace('_', '-'), v) for k, v in sorted(vars(a).items())
                          if k in ('hfov', 'cam_dx', 'cam_dy', 'cam_dz', 'radar_h', 'yaw', 'pitch', 'az_offset')) + '\n')
    t_start = vt[0]; step = a.every; next_t = a.start; k = 0; fi = 0; n_out = 0
    font = cv2.FONT_HERSHEY_SIMPLEX
    stab = None
    if a.stab_ref >= 0:
        rcap = cv2.VideoCapture(os.path.join(sess, 'video.avi'))
        for _ in range(a.stab_ref + 1):
            ok, ref = rcap.read()
        rcap.release()
        stab = Stabilizer(ref)
    slog = open(os.path.join(out, 'tracks.csv'), 'w', newline='')
    slog.write('t,ecc,id,x,y,vx,motion,u_bottom,v_bottom\n')
    while True:
        ok, img = cap.read()
        if not ok or fi >= len(vt):
            break
        rel = vt[fi] - t_start; fi += 1
        if rel < next_t or rel > a.end:
            if rel > a.end:
                break
            continue
        next_t = rel + step
        while k + 1 < len(frames) and frames[k + 1][0] <= vt[fi - 1]:
            k += 1
        ft, pts, trk = frames[k]
        lag = vt[fi - 1] - ft
        ecc = 1.0
        if stab:
            img, ecc, sok = stab.align(img)
            if not sok:
                continue                                          # camera off its mount: skip
        if a.grid:
            for gx in range(0, W, 50):
                cv2.line(img, (gx, 24), (gx, H), (255, 255, 255), 1 if gx % 100 else 1, cv2.LINE_4)
                cv2.putText(img, str(gx), (gx + 2, 36), font, 0.35, (255, 255, 255), 1)
            for gy in range(50, H, 50):
                cv2.line(img, (0, gy), (W, gy), (255, 255, 255), 1, cv2.LINE_4)
                cv2.putText(img, str(gy), (2, gy - 2), font, 0.35, (255, 255, 255), 1)
        # horizon and 10 m / 20 m / 40 m road lines
        for d, col in ((10, (90, 90, 90)), (20, (90, 90, 90)), (40, (90, 90, 90)), (80, (60, 60, 60))):
            p1 = g.to_cam(d, 6, -a.radar_h); p2 = g.to_cam(d, -6, -a.radar_h)
            if p1 and p2:
                cv2.line(img, tuple(map(int, p1)), tuple(map(int, p2)), col, 1)
                cv2.putText(img, '%dm' % d, (int(p2[0]) + 4, int(p2[1])), font, 0.45, col, 1)
        for lat in (-1.75, 1.75):                                     # ego lane edges
            p1 = g.to_cam(5, lat, -a.radar_h); p2 = g.to_cam(80, lat, -a.radar_h)
            if p1 and p2:
                cv2.line(img, tuple(map(int, p1)), tuple(map(int, p2)), (0, 140, 255), 1)
        for q in ([] if a.tracks_only else pts):
            p = g.polar(q['range'], q['az_deg'])
            if not p or not (0 <= p[0] < W):
                continue
            u, v = int(p[0]), int(p[1])
            if q['reject']:
                cv2.circle(img, (u, v), 3, (255, 200, 120), -1)
            else:
                col = (80, 80, 255) if abs(q['vel']) > 0.5 else (120, 255, 60)
                cv2.circle(img, (u, v), 7, col, -1); cv2.circle(img, (u, v), 7, (0, 0, 0), 1)
                cv2.putText(img, '%.1fm %+.0f %+.1f' % (q['range'], q['az_deg'], q['vel']), (u + 9, v + 4),
                            font, 0.45, col, 1, cv2.LINE_AA)
        for t in trk:
            yl = t['y']                                               # Orion track y: left positive
            xc, yc = g.rot(t['x'], yl)
            top = g.to_cam(xc, yc, -a.radar_h + 1.5); bot = g.to_cam(xc, yc, -a.radar_h)
            if not top or not bot:
                continue
            half = 0.9 * g.f / max(t['x'] + a.cam_dx, 1)
            x0, x1 = int(bot[0] - half), int(bot[0] + half)
            cv2.rectangle(img, (x0, int(top[1])), (x1, int(bot[1])), (0, 220, 255), 2)
            cv2.putText(img, 'T%d %.1fm %+.1fm %+.1fm/s' % (t['id'], t['x'], yl, t['vx']), (x0, int(top[1]) - 5),
                        font, 0.5, (0, 220, 255), 1, cv2.LINE_AA)
            slog.write('%.2f,%.3f,%d,%.2f,%.2f,%.2f,%s,%.0f,%.0f\n' % (rel, ecc, t['id'], t['x'], yl, t['vx'], t['motion'],
                                                                bot[0], bot[1]))
        hdr = 't=%.1fs ecc %.2f  lag %+.0fms  pts %d acc %d  trk %d | %s' % (
            rel, ecc, lag * 1000, len(pts), sum(1 for q in pts if not q['reject']), len(trk),
            open(os.path.join(out, 'params.txt')).read().strip())
        cv2.rectangle(img, (0, 0), (W, 24), (0, 0, 0), -1)
        cv2.putText(img, hdr, (6, 17), font, 0.45, (80, 235, 255), 1, cv2.LINE_AA)
        if a.video:
            vw.write(img)
        else:
            cv2.imwrite(os.path.join(out, 'f_%06.1f.jpg' % rel), img)
        n_out += 1
    if vw:
        vw.release()
    slog.close()
    print('%d overlay frames -> %s (%d radar frames, %d video frames)' % (n_out, out, len(frames), len(vt)))


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('record')
    r.add_argument('--camera', default='1'); r.add_argument('--channel', type=int, default=0)
    r.add_argument('--minutes', type=float, default=20); r.add_argument('--out', default='recordings')
    # USB dashcam (CameraWN.LHD): 640x480 runs at 25 fps, 1280x720 only at 5 fps
    r.add_argument('--width', type=int, default=640); r.add_argument('--height', type=int, default=480)
    r.add_argument('--fps', type=float, default=25, help='nominal fps written in the AVI header; video_t.csv has real times')
    d = sub.add_parser('render')
    d.add_argument('session')
    d.add_argument('--every', type=float, default=2.0, help='s between rendered frames')
    d.add_argument('--start', type=float, default=0); d.add_argument('--end', type=float, default=1e9)
    for k, v in (('hfov', 90.0), ('cam-dx', 1.8), ('cam-dy', 0.0), ('cam-dz', 0.8), ('radar-h', 0.5),
                 ('yaw', 0.0), ('pitch', 0.0), ('az-offset', 0.0)):
        d.add_argument('--' + k, type=float, default=v)
    d.add_argument('--out', default=None); d.add_argument('--video', action='store_true')
    d.add_argument('--stab-ref', type=int, default=-1, help='video frame index to stabilise to (hood/dashboard); -1 = off')
    d.add_argument('--grid', action='store_true', help='pixel grid every 50 px, for picking image positions')
    d.add_argument('--tracks-only', action='store_true', help='draw tracks, not points')
    a = ap.parse_args()
    record(a) if a.cmd == 'record' else render(a)


if __name__ == '__main__':
    main()
