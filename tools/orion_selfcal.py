"""Self-calibration of the Orion radar and the dashcam from an on-road session, no tape needed.

doppler: radar mounting yaw and ego speed from stationary returns.
    A stationary target at true azimuth az seen from a car moving forward at V has
    radial velocity  vel = -V * cos(az + yaw_offset)  (wrapped to the radar's +-vmax).
    Every frame gives V; the offset that makes the most points fit across all frames
    is the radar's yaw relative to the direction of travel.
        python tools/orion_selfcal.py doppler <session> [--vmax 15.2]
    Writes <session>/ego_speed.csv (t, V m/s, inliers).

foe: the camera's focus of expansion (the pixel the car drives towards) from optical
    flow while driving straight. Its column gives the camera yaw, its row the horizon.
        python tools/orion_selfcal.py foe <session> [--min-speed 3]
"""
import argparse, csv, math, os, statistics as st, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import orion_road_cap as rc


def wrap(x, vmax):
    return (x + vmax) % (2 * vmax) - vmax


def frame_fit(pts, off, vmax, tol):
    """Best ego speed V for one frame at a given yaw offset: (inliers, V)."""
    c = [math.cos(math.radians(q['az_deg'] + off)) for q in pts]
    best = (0, 0.0)
    for q, ci in zip(pts, c):                       # each point proposes a V
        if ci < 0.3:
            continue
        V = -q['vel'] / ci
        if not (0.5 < V < 45):
            continue
        n = sum(1 for p, cj in zip(pts, c) if abs(wrap(p['vel'] + V * cj, vmax)) < tol)
        if n > best[0]:
            best = (n, V)
    if best[0] >= 4:                                 # refine V on its inliers
        inl = [(p, cj) for p, cj in zip(pts, c) if abs(wrap(p['vel'] + best[1] * cj, vmax)) < tol]
        num = sum(-p['vel'] * cj for p, cj in inl); den = sum(cj * cj for p, cj in inl)
        best = (best[0], num / den)
    return best


def doppler(a):
    frames = rc.load_radar(a.session)
    use = []
    for t, pts, _ in frames:
        acc = [q for q in pts if not q['reject'] and abs(q['vel']) > 0.05]
        if len(acc) >= 6 and (max(q['az_deg'] for q in acc) - min(q['az_deg'] for q in acc)) >= 20:
            use.append((t, acc))
    if not use:
        sys.exit('no moving frames with spread-out stationary returns')
    sample = use[::max(1, len(use) // 400)]
    score = []
    for k in range(-60, 61):                         # -15..+15 deg, 0.25 deg step
        off = k * 0.25
        score.append((sum(frame_fit(p, off, a.vmax, a.tol)[0] for _, p in sample), off))
    score.sort(reverse=True)
    best = score[0][1]
    near = [s for s in score if abs(s[1] - best) <= 2.0]
    print('frames used %d (sampled %d)' % (len(use), len(sample)))
    print('radar yaw offset to direction of travel: %+.2f deg  (inliers %d; next best %+.2f deg: %d)'
          % (best, score[0][0], score[1][1], score[1][0]))
    print('  score around best:', ' '.join('%+.2f:%d' % (o, n) for n, o in sorted(near, key=lambda s: s[1])))
    out = os.path.join(a.session, 'ego_speed.csv')
    with open(out, 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['t', 'v_mps', 'inliers', 'points'])
        t0 = frames[0][0]
        for t, p in use:
            n, V = frame_fit(p, best, a.vmax, a.tol)
            if n >= 4:
                w.writerow(['%.3f' % (t - t0), '%.2f' % V, n, len(p)])
    vs = [float(r['v_mps']) for r in csv.DictReader(open(out))]
    if vs:
        print('ego speed: median %.1f m/s (%.0f km/h), max %.1f m/s (%.0f km/h), %d frames -> %s'
              % (st.median(vs), st.median(vs) * 3.6, max(vs), max(vs) * 3.6, len(vs), out))


def foe(a):
    import cv2, numpy as np
    sess = a.session
    vt = [float(r['t']) for r in csv.DictReader(open(os.path.join(sess, 'video_t.csv')))]
    spd = {}
    p = os.path.join(sess, 'ego_speed.csv')
    if os.path.exists(p):
        t0 = rc.load_radar(sess)[0][0]
        for r in csv.DictReader(open(p)):
            spd[round(float(r['t']) + t0, 1)] = float(r['v_mps'])
    def speed_at(t):
        for d in (0, -0.1, 0.1, -0.2, 0.2):
            if round(t + d, 1) in spd:
                return spd[round(t + d, 1)]
        return None
    cap = cv2.VideoCapture(os.path.join(sess, 'video.avi'))
    prev = None; res = []; fi = -1; gap = a.gap
    hist = []
    while True:
        ok, img = cap.read(); fi += 1
        if not ok or fi >= len(vt):
            break
        g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        hist.append(g)
        if len(hist) <= gap:
            continue
        g0 = hist.pop(0)
        if fi % a.step:
            continue
        V = speed_at(vt[fi])
        if spd and (V is None or V < a.min_speed):
            continue
        H, W = g.shape
        p0 = cv2.goodFeaturesToTrack(g0, 400, 0.01, 8)
        if p0 is None:
            continue
        p1, stt, _ = cv2.calcOpticalFlowPyrLK(g0, g, p0, None, winSize=(21, 21), maxLevel=3)
        P = p0[stt[:, 0] == 1, 0]; Q = p1[stt[:, 0] == 1, 0]
        d = Q - P; m = np.linalg.norm(d, axis=1)
        keep = m > 1.5                                  # static hood / dashboard / windscreen dirt drop out
        P, d, m = P[keep], d[keep], m[keep]
        if len(P) < 25:
            continue
        nrm = np.stack([-d[:, 1], d[:, 0]], 1) / m[:, None]   # line normal; FOE x satisfies n.(x-P)=0
        bnd = (nrm * P).sum(1)
        rng = np.random.default_rng(fi); best = None
        for _ in range(200):
            i, j = rng.choice(len(P), 2, replace=False)
            A = nrm[[i, j]]
            if abs(np.linalg.det(A)) < 0.2:
                continue
            x = np.linalg.solve(A, bnd[[i, j]])
            r = np.abs(nrm @ x - bnd)
            # flow must point AWAY from the FOE (expansion)
            outward = ((P - x) * d).sum(1) > 0
            inl = (r < 2.0) & outward
            if best is None or inl.sum() > best[0]:
                best = (inl.sum(), x, inl)
        if best is None or best[0] < max(20, 0.5 * len(P)):
            continue
        inl = best[2]
        x, *_ = np.linalg.lstsq(nrm[inl], bnd[inl], rcond=None)
        if 0 <= x[0] < W and 0 <= x[1] < H:
            res.append((vt[fi], x[0], x[1], int(best[0]), len(P), V))
    if not res:
        sys.exit('no usable frames for the FOE')
    xs = [r[1] for r in res]; ys = [r[2] for r in res]
    mx, my = st.median(xs), st.median(ys)
    good = [r for r in res if abs(r[1] - mx) < 40 and abs(r[2] - my) < 40]   # drop turns
    fx, fy = st.median(r[1] for r in good), st.median(r[2] for r in good)
    print('FOE from %d frames (%d straight): column %.1f, row %.1f  (image %dx%d)'
          % (len(res), len(good), fx, fy, W, H))
    print('  spread (IQR): col %.1f px, row %.1f px' % (
        np.percentile([r[1] for r in good], 75) - np.percentile([r[1] for r in good], 25),
        np.percentile([r[2] for r in good], 75) - np.percentile([r[2] for r in good], 25)))
    with open(os.path.join(sess, 'foe.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['t', 'col', 'row', 'inliers', 'tracks', 'v_mps'])
        for r in res:
            w.writerow(['%.3f' % (r[0] - vt[0]), '%.1f' % r[1], '%.1f' % r[2], r[3], r[4], r[5]])


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    d = sub.add_parser('doppler'); d.add_argument('session')
    d.add_argument('--vmax', type=float, default=15.2, help='unambiguous velocity, m/s')
    d.add_argument('--tol', type=float, default=0.15, help='m/s, inlier tolerance')
    f = sub.add_parser('foe'); f.add_argument('session')
    f.add_argument('--min-speed', type=float, default=3.0, help='m/s; needs ego_speed.csv from doppler')
    f.add_argument('--gap', type=int, default=3, help='video frames between the two flow images')
    f.add_argument('--step', type=int, default=5, help='use every Nth video frame')
    a = ap.parse_args()
    doppler(a) if a.cmd == 'doppler' else foe(a)


if __name__ == '__main__':
    main()
