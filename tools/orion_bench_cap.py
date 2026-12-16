"""Orion bench capture with the webcam.

Records CAN for N seconds and, every --snap seconds, saves a webcam image with the
radar's current frame drawn ON the scene: every point is projected to the image
column of its azimuth (accepted points large and labelled with range / angle /
velocity / SNR, rejected points as faint dots), tracks as yellow boxes, plus a
text panel. Also writes pairs.csv and prints a summary.

Projection (camera assumed at the radar, looking along boresight, no roll):
    u = cx - f * tan(az + az_offset)        az positive = LEFT (Orion convention)
    v = cy + f * (cam_height / range)       nearer targets drawn lower
    f = (W / 2) / tan(hfov / 2)
hfov, az_offset and cam_height are not calibrated yet; set them with the flags.

Usage: python tools/orion_bench_cap.py <name> <seconds> [--out DIR] [--truth "wall:3.7"]
                           [--camera 0] [--hfov 70] [--az-offset 0]
                           [--cam-height 0.15] [--snap 1.5]
"""
import argparse, can, time, collections, sys, csv, math, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import orion_monitor as om
import camera_check as cc
from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QGuiApplication, QImage, QPainter, QPen

ap = argparse.ArgumentParser()
ap.add_argument('name'); ap.add_argument('seconds', type=float)
ap.add_argument('--camera', default='0')
ap.add_argument('--hfov', type=float, default=70.0, help='camera horizontal field of view, deg')
ap.add_argument('--az-offset', type=float, default=0.0, help='deg added to radar azimuth before projecting')
ap.add_argument('--cam-height', type=float, default=0.15, help='m, camera above the targets (vertical placement only)')
ap.add_argument('--snap', type=float, default=1.5)
ap.add_argument('--out', default='.', help='folder for <name>_raw.csv and <name>_cam/')
ap.add_argument('--channel', type=int, default=0, help='Kvaser channel')
ap.add_argument('--bev-range', type=float, default=10.0, help='m, range shown in the top-down panel')
ap.add_argument('--truth', default='', help='tape-measured references, e.g. "bottle:1.5,wall:3.7" (m, on boresight)')
args = ap.parse_args()

BASE = args.out; os.makedirs(BASE, exist_ok=True)
OUT = os.path.join(BASE, args.name + '_cam'); os.makedirs(OUT, exist_ok=True)
app = QGuiApplication(sys.argv[:1])
cam = cc.Camera(args.camera)
pairs = csv.writer(open(os.path.join(OUT, 'pairs.csv'), 'w', newline=''))
pairs.writerow(['t_s', 'image', 'frame', 'tracks(id:x,y,vx)', 'accepted(range,az,vel,snr)', 'n_rejected'])


def project(rng, az_deg, W, H):
    f = (W / 2.0) / math.tan(math.radians(args.hfov / 2.0))
    a = math.radians(az_deg + args.az_offset)
    u = W / 2.0 - f * math.tan(a)
    v = H / 2.0 + f * (args.cam_height / max(rng, 0.3))
    return u, min(max(v, 0), H - 1)


TRUTH = [(n, float(r)) for n, r in (x.split(':') for x in args.truth.split(',') if x)]


def draw_bev(p, x0, y0, w, h, pts, tracks, fs):
    """Visualizer-style top-down view: range up, lateral right positive, 1 m grid."""
    R = args.bev_range; L = R / 2.0
    pad_l, pad_b, pad_t = 34, 26, 20
    gx, gy, gw, gh = x0 + pad_l, y0 + pad_t, w - pad_l - 8, h - pad_t - pad_b
    sx = gw / (2 * L); sy = gh / R
    def to(lat, rng):
        return QPointF(gx + (lat + L) * sx, gy + gh - rng * sy)
    p.setPen(Qt.NoPen); p.setBrush(QColor(8, 14, 24, 215)); p.drawRect(QRectF(x0, y0, w, h))
    p.setFont(QFont('Consolas', fs - 3))
    for k in range(0, int(R) + 1):
        p.setPen(QPen(QColor(90, 110, 130, 160 if k % 5 == 0 else 70), 1))
        a = to(-L, k); b = to(L, k); p.drawLine(a, b)
        p.setPen(QColor(170, 185, 200)); p.drawText(QPointF(x0 + 4, a.y() + 4), '%d' % k)
    for k in range(-int(L), int(L) + 1):
        p.setPen(QPen(QColor(90, 110, 130, 160 if k == 0 else 70), 1))
        a = to(k, 0); b = to(k, R); p.drawLine(a, b)
        p.setPen(QColor(170, 185, 200)); p.drawText(QPointF(a.x() - 6, gy + gh + 14), '%+d' % k if k else '0')
    p.setPen(QColor(200, 210, 220)); p.setFont(QFont('Consolas', fs - 2, QFont.Bold))
    p.drawText(QPointF(x0 + 4, y0 + 14), 'RANGE (m)  top view')
    p.drawText(QPointF(x0 + w - 110, y0 + h - 2), 'LATERAL (m)')
    # radar FOV +-60 deg and +-10 deg guides
    o = to(0, 0)
    for a, al in ((60, 120), (-60, 120), (10, 50), (-10, 50), (20, 50), (-20, 50), (30, 50), (-30, 50)):
        t = math.radians(a); r = min(R, L / max(abs(math.sin(t)), 1e-6))
        p.setPen(QPen(QColor(60, 200, 160, al), 1, Qt.DashLine)); p.drawLine(o, to(-r * math.sin(t), r * math.cos(t)))
    # tape-measured references
    p.setFont(QFont('Consolas', fs - 2, QFont.Bold))
    for n, r in TRUTH:
        p.setPen(QPen(QColor(255, 255, 255, 200), 2, Qt.DotLine)); p.drawLine(to(-L, r), to(L, r))
        p.setPen(QColor(255, 255, 255)); p.drawText(to(-L, r) + QPointF(4, -4), 'tape: %s %.2fm' % (n, r))
    p.setPen(Qt.NoPen)
    for q in pts:
        if q['range'] > R: continue
        a = math.radians(q['az_deg']); pt = to(-q['range'] * math.sin(a), q['range'] * math.cos(a))
        if q['reject']:
            p.setBrush(QColor(120, 200, 255, 150 if abs(q['vel']) < 0.2 else 60)); p.drawEllipse(pt, 3, 3)
        else:
            p.setBrush(QColor(255, 80, 80) if abs(q['vel']) > 0.3 else QColor(60, 255, 120)); p.drawEllipse(pt, 6, 6)
    for t in tracks:
        if math.hypot(t['x'], t['y']) > R: continue
        c = to(-t['y'], t['x'])
        p.setBrush(Qt.NoBrush); p.setPen(QPen(QColor(255, 220, 0), 2)); p.drawRect(QRectF(c.x() - 9, c.y() - 9, 18, 18))
        p.drawText(c + QPointF(11, 4), 'T%d' % t['id'])
    p.setBrush(QColor(60, 200, 160)); p.setPen(Qt.NoPen)
    p.drawPolygon(*[o + QPointF(-7, 2), o + QPointF(7, 2), o + QPointF(0, -10)])


def draw(jpeg, path, title, pts, tracks):
    img = QImage.fromData(jpeg).convertToFormat(QImage.Format_RGB32)
    W, H = img.width(), img.height()
    p = QPainter(img); p.setRenderHint(QPainter.Antialiasing)
    fs = max(11, H // 48)
    # field-of-view guides every 10 deg
    p.setPen(QPen(QColor(255, 255, 255, 60), 1, Qt.DashLine)); p.setFont(QFont('Consolas', fs - 2))
    for a in range(-30, 31, 10):
        u, _ = project(10, a, W, H)
        if 0 <= u < W:
            p.drawLine(QPointF(u, H * 0.30), QPointF(u, H - 1))
            p.drawText(QPointF(u + 3, H - 6), '%+d' % a)
    # rejected points: faint dots
    p.setPen(Qt.NoPen)
    for q in pts:
        if q['reject']:
            u, v = project(q['range'], q['az_deg'], W, H)
            if 0 <= u < W:
                p.setBrush(QColor(120, 200, 255, 90)); p.drawEllipse(QPointF(u, v), 4, 4)
    # tracks: yellow boxes
    for t in tracks:
        rng = math.hypot(t['x'], t['y']); az = math.degrees(math.atan2(t['y'], t['x']))
        u, v = project(rng, az, W, H)
        if 0 <= u < W:
            s = max(18, int(60 / max(rng, 0.5)))
            p.setBrush(Qt.NoBrush); p.setPen(QPen(QColor(255, 220, 0), 3))
            p.drawRect(QRectF(u - s, v - s, 2 * s, 2 * s))
            p.setFont(QFont('Consolas', fs, QFont.Bold))
            p.drawText(QPointF(u - s, v - s - 4), 'T%d %.2fm %+.1f\u00b0' % (t['id'], rng, az))
    # accepted points: big, labelled
    p.setFont(QFont('Consolas', fs, QFont.Bold))
    k = -1; used = []
    for q in sorted(pts, key=lambda q: q['range']):
        if q['reject']:
            continue
        k += 1
        u, v = project(q['range'], q['az_deg'], W, H)
        if not (0 <= u < W):
            continue
        col = QColor(255, 80, 80) if abs(q['vel']) > 0.3 else QColor(60, 255, 120)
        p.setPen(QPen(Qt.black, 2)); p.setBrush(col); p.drawEllipse(QPointF(u, v), 9, 9)
        lab = '%.2fm %+.1f\u00b0 %+.2fm/s %.0fdB' % (q['range'], q['az_deg'], q['vel'], q['snr_db'])
        tw = p.fontMetrics().width(lab) + 8
        ly = v + 22
        while any(QRectF(u + 10, ly - fs - 2, tw, fs + 8).intersects(r) for r in used):
            ly += fs + 10
        used.append(QRectF(u + 10, ly - fs - 2, tw, fs + 8))
        p.setPen(QPen(col, 1)); p.drawLine(QPointF(u, v + 9), QPointF(u + 10, ly - 4))
        p.setPen(Qt.NoPen); p.setBrush(QColor(0, 0, 0, 170)); p.drawRect(QRectF(u + 10, ly - fs - 2, tw, fs + 8))
        p.setPen(col); p.drawText(QPointF(u + 14, ly + 2), lab)
    # top-down panel, bottom-right
    bw, bh = int(W * 0.30), int(H * 0.62)
    draw_bev(p, W - bw - 6, H - bh - 6, bw, bh, pts, tracks, fs)
    # header panel
    lines = [title, 'accepted %d (green static / red moving) | rejected %d (blue dots) | tracks %d (yellow)'
             % (sum(1 for q in pts if not q['reject']), sum(1 for q in pts if q['reject']), len(tracks)),
             'overlay: hfov %.0f\u00b0 az_offset %+.1f\u00b0 (uncalibrated)   tape: %s' % (args.hfov, args.az_offset,
             ', '.join('%s %.2fm' % t for t in TRUTH) or 'none')]
    p.setPen(Qt.NoPen); p.setBrush(QColor(0, 0, 0, 170)); p.drawRect(QRectF(0, 0, W, (len(lines) + 0.6) * (fs + 8)))
    p.setPen(QColor(255, 235, 80)); p.setFont(QFont('Consolas', fs, QFont.Bold))
    for i, l in enumerate(lines):
        p.drawText(QPointF(8, (i + 1) * (fs + 8)), l)
    p.end()
    img.save(path, 'JPG', 90)


bus = can.Bus(interface='kvaser', channel=args.channel, bitrate=500000)
f = open(os.path.join(BASE, args.name + '_raw.csv'), 'w'); f.write('t,id,data\n')
t0 = time.time(); pts_all = []; trk = []; hdr = []; st = {}
cur_tracks = {}; cur_pts = []; frame_pts = []; cur_frame = None; next_snap = 0.5; n_snap = 0
while time.time() - t0 < args.seconds:
    m = bus.recv(0.05)
    now = time.time() - t0
    if m is not None and not m.is_error_frame:
        i = m.arbitration_id; d = bytes(m.data)
        f.write('%.4f,%X,%s\n' % (m.timestamp, i, d.hex()))
        if i == 0x720:
            q = om.decode_point(d); pts_all.append(q); frame_pts.append(q)
        elif i == 0x710:
            x = om.decode_track(d); x['t'] = now; trk.append(x); cur_tracks[x['id']] = x
        elif i == 0x700:
            hh = om.decode_frame_hdr(d); hdr.append(hh)
            cur_pts, frame_pts = frame_pts, []
            cur_frame = hh['frame']
            cur_tracks = {k: v for k, v in cur_tracks.items() if now - v['t'] < 0.3}
        elif i == 0x701: st.update(om.decode_status(d))
        elif i == 0x709: st.update(om.decode_dbg_detect(d))
        elif i == 0x708: st.update(om.decode_dbg_timing(d))
    if now >= next_snap:
        next_snap += args.snap
        try:
            jpg = cam.jpeg()
        except Exception as ex:
            print('camera error:', ex); continue
        tl = sorted(cur_tracks.values(), key=lambda q: q['x'])
        acc = sorted([q for q in cur_pts if not q['reject']], key=lambda q: q['range'])
        name = 'snap_%03d.jpg' % n_snap; n_snap += 1
        draw(jpg, os.path.join(OUT, name),
             '%s  t=%.1fs  radar frame %s  Orion %s' % (args.name, now, cur_frame, st.get('fw', '?')),
             list(cur_pts), tl)
        pairs.writerow(['%.2f' % now, name, cur_frame,
                        ' ; '.join('%d:%.2f,%+.2f,%+.2f' % (q['id'], q['x'], q['y'], q['vx']) for q in tl),
                        ' ; '.join('%.2f,%+.1f,%+.2f,%.1f' % (q['range'], q['az_deg'], q['vel'], q['snr_db']) for q in acc),
                        sum(1 for q in cur_pts if q['reject'])])
bus.shutdown()

nf = max(len(hdr), 1)
print('%s: %d frames (%.1f fps), state=%s fw=%s backend=%.1f ms cfar_hits=%s cands=%s' % (
    args.name, len(hdr), len(hdr) / args.seconds, st.get('state'), st.get('fw'), st.get('t_backend_ms', -1),
    st.get('cfar_hits'), st.get('candidates')))
print('camera: %d snapshots in %s' % (n_snap, OUT))
acc = [p for p in pts_all if p['reject'] == '']
print('points: %d sent, %d accepted (%.1f/frame)' % (len(pts_all), len(acc), len(acc) / nf))
cl = collections.defaultdict(list)
for p in acc: cl[round(p['range'] / 0.25) * 0.25].append(p)
print('accepted clusters in >=20% of frames (range m | frames% | az deg | vel m/s | snr dB):')
for r in sorted(cl):
    ps = cl[r]
    if len(ps) < 0.2 * nf: continue
    med = lambda k: sorted(q[k] for q in ps)[len(ps) // 2]
    print('  %5.2f | %4.0f%% | %+6.1f | %+5.2f | %5.1f' % (r, 100.0 * len(ps) / nf, med('az_deg'), med('vel'), med('snr_db')))
ids = collections.defaultdict(list)
for x in trk: ids[x['id']].append(x)
print('tracks (id: n, x m, y m, vx m/s, motion):')
for k, v in sorted(ids.items(), key=lambda kv: -len(kv[1]))[:8]:
    med = lambda key: sorted(q[key] for q in v)[len(v) // 2]
    print('  %2d: %4d  x=%5.2f y=%+5.2f vx=%+5.2f %s' % (k, len(v), med('x'), med('y'), med('vx'),
          collections.Counter(q['motion'] for q in v).most_common(1)[0][0]))
