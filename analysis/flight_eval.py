# detection, 3D multi-track and landing prediction on stereo flights, scored against flight_label.py labels
#   flight_eval.py <take> [<take> ...] [--out <dir>] [--alpha A] [--confirm N] [--head-offset M] [--head-gain S]
#                  [--tag name] [--no-video]
#
# detector (MOG2_DETECTOR_HANDOFF.md, mog2_c8_h100): MOG2 on the 8 bit half resolution colour image blurred
# with sigma 1.5, history 100, varThreshold 64, no shadows, first frame skipped. blobs are kept at 16-900 half
# resolution px with plain yellowness >= 0.3 in both cameras; a blob is strict at the handoff's 32-900 px and
# yellowness >= 0.4. left and right blobs on the same rectified rows (gap at most 4 px, areas within 3x, depth
# 0.5-30 m, 4-80 cm^2 at that depth) make a 3D point.
# tracker (track3d.py, E05's base setting): new tracks start only from strict pairs in two consecutive frames
# moving at 0.5-80 m/s; a track then takes any pair inside its chi square gate. the EKF runs in the left
# rectified camera frame, measures left x, left y and disparity in px, with drag plus gravity, gravity being
# 9.81 m/s^2 straight down the labelled floor's normal and alpha from config/ekf.yaml. a track confirms after
# --confirm points above 2.5 m/s, and from then on each frame it takes a point is reported. coasted frames are
# never reported.
# prediction: on every frame a confirmed track takes a point, the one with the most points is the shuttle and
# its state is integrated forward (rk4, 1 ms) until it is as high above the floor as the labelled landing
# point, as landing_predictor does with target_intercept_y. error is the horizontal distance (in the floor
# plane) to the labelled landing point, split into range (along the camera's view across the floor) and
# lateral; eta error is the predicted minus the labelled impact time.
# head shift: the blob centroid sits behind the cork, which leads in flight and carries most of the mass, so
# --head-offset moves each 3D point that many metres along the track's predicted direction of flight (and
# --head-gain adds that many seconds times its velocity) before it is gated and fed to the EKF.
# detections are cached in <take>/flight_eval/blobs_<settings>.npz.
# writes <take>/flight_eval/{tracks,predictions}[_tag].csv, overlay[_tag].mp4, trail[_tag].png and, in --out,
# prediction_error[_tag].png and summary[_tag].csv.
import sys, csv, pathlib, argparse, numpy as np, yaml, cv2
from flight_common import load_take, Rectifier, triangulate, fit_floor, load_labels, load_cal, rect, tri

cv2.setNumThreads(1)
ROOT = pathlib.Path(__file__).resolve().parent.parent
BLUR, HISTORY, VAR = 1.5, 100, 64
COLOURS = ['#2a78d6', '#eb6834', '#1baf7a']


# ── detection ────────────────────────────────────────────────────────────────────

def detect(F, a):
    # blobs per frame: rows of cx, cy, x0, y0, w, h (full resolution px), area (half resolution px), yellowness
    mog = cv2.createBackgroundSubtractorMOG2(history=HISTORY, varThreshold=VAR, detectShadows=False)
    out = []
    for i in range(len(F)):
        raw = np.asarray(F[i])
        R, B = raw[0::2, 0::2], raw[1::2, 1::2]
        G = cv2.addWeighted(raw[0::2, 1::2], 0.5, raw[1::2, 0::2], 0.5, 0)
        mask = mog.apply(cv2.GaussianBlur(cv2.merge([B, G, R]), (0, 0), BLUR))
        if i == 0:  # MOG2 marks the whole first frame as foreground
            out.append(np.zeros((0, 8)))
            continue
        nl, lb, st, ce = cv2.connectedComponentsWithStats((mask > 0).astype(np.uint8), connectivity=8)
        area = st[:, cv2.CC_STAT_AREA]
        keep = np.flatnonzero((area >= a.amin) & (area <= a.amax))
        keep = keep[keep > 0]
        if not len(keep):
            out.append(np.zeros((0, 8)))
            continue
        # plain yellowness: mean raw colour of the blob's own cells
        idx = lb.ravel()
        sums = [np.bincount(idx, ch.ravel().astype(np.float64), nl) for ch in (R, G, B)]
        r, g, b = (s[keep] / area[keep] for s in sums)
        rg = 0.5 * (r + g)
        yel = (rg - b) / (rg + b + 1)
        k = yel >= a.yel_gate
        keep, yel = keep[k], yel[k]
        rows = np.column_stack([2 * ce[keep] + 0.5, 2 * st[keep, :4], area[keep], yel])
        out.append(rows)
    return out


def detections(take, L, R, od, a):
    # both cameras' blobs, from the cache when the detector settings match
    p = od / f'blobs_a{a.amin}-{a.amax}_y{a.yel_gate:g}.npz'
    if p.exists():
        z = np.load(p)
        n = len(L)
        return [[z[f'{k}{f}'] for f in range(n)] for k in ('l', 'r')]
    BL, BR = detect(L, a), detect(R, a)
    np.savez(p, **{f'l{f}': b for f, b in enumerate(BL)}, **{f'r{f}': b for f, b in enumerate(BR)})
    return BL, BR


def strict(b, a):
    return (b[:, 6] >= a.amin_strict) & (b[:, 7] >= a.yel_acq)


def pairs(bl, br, c, a):
    # every stereo pair in one frame: z = (left x, left y, disparity) rectified, the left blob's box, strict flag
    if not len(bl) or not len(br):
        return None
    def span(b, i):
        top = rect(np.column_stack([b[:, 0], b[:, 3]]), c, i)[:, 1]
        bot = rect(np.column_stack([b[:, 0], b[:, 3] + b[:, 5]]), c, i)[:, 1]
        return rect(b[:, :2], c, i), top, bot
    (cl, tl, btl), (cr, tr, btr) = span(bl, 1), span(br, 2)
    i, j = np.meshgrid(np.arange(len(bl)), np.arange(len(br)), indexing='ij')
    i, j = i.ravel(), j.ravel()
    gap = np.maximum(tl[i], tr[j]) - np.minimum(btl[i], btr[j])
    d = cl[i, 0] - cr[j, 0]
    ar = bl[i, 6] / br[j, 6]
    with np.errstate(divide='ignore', invalid='ignore'):
        Z = c['f'] * c['B'] / (d - c['dcx'])
    cm2 = bl[i, 6] * 4 * (Z / c['f']) ** 2 * 1e4
    ok = ((gap <= 4) & (Z > 0.5) & (Z < 30) & (ar <= 3) & (ar >= 1 / 3) & (cm2 >= a.smin) & (cm2 <= a.smax))
    i, j, d = i[ok], j[ok], d[ok]
    if not len(i):
        return None
    return dict(z=np.column_stack([cl[i, 0], cl[i, 1], d]), box=bl[i, 2:6], blob=i,
                strict=strict(bl[i], a) & strict(br[j], a), right=br[j, :2])


# ── tracking (track3d.py's tracker on one set of pairs) ──────────────────────────

class Ekf:
    def __init__(s, c, g, alpha, sig, sig_a):
        s.c, s.g, s.alpha, s.R, s.sig_a = c, g, alpha, np.diag(np.square(sig)), sig_a

    def step(s, S, dt):
        def d(S):
            v = S[:, 3:]
            return np.hstack([v, s.g - s.alpha * np.linalg.norm(v, axis=1, keepdims=True) * v])
        k1 = d(S); k2 = d(S + 0.5 * dt * k1); k3 = d(S + 0.5 * dt * k2); k4 = d(S + dt * k3)
        return S + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)

    def predict(s, x, P, dt):
        eps = 1e-6 * np.maximum(1, np.abs(x))
        X = s.step(np.vstack([x, x + np.diag(eps)]), dt)
        F = ((X[1:] - X[0]) / eps[:, None]).T
        I = np.eye(3)
        Q = s.sig_a ** 2 * np.block([[dt ** 3 / 3 * I, dt ** 2 / 2 * I], [dt ** 2 / 2 * I, dt * I]])
        return X[0], F @ P @ F.T + Q

    def h(s, x):
        c = s.c
        X, Y, Z = x[:3]
        z = np.array([c['f'] * X / Z + c['cx'], c['f'] * Y / Z + c['cy'], c['f'] * c['B'] / Z + c['dcx']])
        H = np.zeros((3, 6))
        H[0, 0], H[0, 2] = c['f'] / Z, -c['f'] * X / Z ** 2
        H[1, 1], H[1, 2] = c['f'] / Z, -c['f'] * Y / Z ** 2
        H[2, 2] = -c['f'] * c['B'] / Z ** 2
        return z, H

    def project(s, X):
        # rows of 3D points to rows of (left x, left y, disparity)
        c = s.c
        return np.column_stack([c['f'] * X[:, 0] / X[:, 2] + c['cx'], c['f'] * X[:, 1] / X[:, 2] + c['cy'],
                                c['f'] * c['B'] / X[:, 2] + c['dcx']])

    def point(s, z):
        c = s.c
        p = tri(z[None], c)[0]
        Z = p[2]
        dZ = -Z ** 2 / (c['f'] * c['B'])
        J = np.array([[Z / c['f'], 0, (z[0] - c['cx']) / c['f'] * dZ],
                      [0, Z / c['f'], (z[1] - c['cy']) / c['f'] * dZ],
                      [0, 0, dZ]])
        return p, J @ s.R @ J.T


def head_shift(v, a):
    # where the cork is from the blob centroid: --head-offset m along the direction of flight plus --head-gain s
    # times the velocity, the cork being assumed to lead
    sp = np.linalg.norm(v)
    return (a.head_offset * v / sp if sp > 1e-9 else 0) + a.head_gain * v


def track(P, ts, ekf, a):
    # per frame: list of (track id, confirmed, hits, state after update, covariance, pair index, measurement fed)
    # for tracks that took a point. with a head shift each track moves every pair's 3D point along its own
    # predicted velocity before gating and updating, so the filter follows the cork instead of the blob centre
    shifting = a.head_offset != 0 or a.head_gain != 0
    tracks, singles, out, next_id = [], [], [], 0
    for f in range(len(ts)):
        dt = ts[f] - ts[f - 1] if f else 1 / 70
        for tr in tracks:
            tr['x'], tr['P'] = ekf.predict(tr['x'], tr['P'], dt)
        g = P[f]
        cand, took, used, rep = [], set(), set(), []
        if g is not None:
            X = tri(g['z'], ekf.c) if shifting else None
            for k, tr in enumerate(tracks):
                zp, H = ekf.h(tr['x'])
                S = H @ tr['P'] @ H.T + ekf.R
                z = ekf.project(X + head_shift(tr['x'][3:], a)) if shifting else g['z']
                y = z - zp
                nis = np.einsum('ij,jk,ik->i', y, np.linalg.inv(S), y)
                for j in np.flatnonzero(nis < a.chi2):
                    cand.append((not tr['confirmed'], tr['born'], nis[j], k, j, H, S, z[j]))
        cand.sort(key=lambda q: q[:3])
        for _, _, nis, k, j, H, S, z in cand:
            if k in took or j in used: continue
            tr = tracks[k]
            K = tr['P'] @ H.T @ np.linalg.inv(S)
            zp, _ = ekf.h(tr['x'])
            tr['x'] = tr['x'] + K @ (z - zp)
            IKH = np.eye(6) - K @ H
            tr['P'] = IKH @ tr['P'] @ IKH.T + K @ ekf.R @ K.T
            tr['hits'] += 1
            tr['miss'] = 0
            took.add(k); used.add(j)
            if not tr['confirmed'] and tr['hits'] >= a.confirm and np.linalg.norm(tr['x'][3:]) >= a.v_confirm:
                tr['confirmed'] = True
            rep.append((tr['id'], tr['confirmed'], tr['hits'], tr['x'].copy(), tr['P'].copy(), j, z))
        for k, tr in enumerate(tracks):
            if k not in took: tr['miss'] += 1
        tracks = [tr for tr in tracks if tr['miss'] <= (a.miss_conf if tr['confirmed'] else a.miss_tent)]
        # new tracks from strict pairs nobody took, matched with last frame's leftovers
        new_singles = []
        if g is not None:
            for j in np.flatnonzero(g['strict']):
                if j in used: continue
                p, Pp = ekf.point(g['z'][j])
                for sf, sp, sPp in singles:
                    if sf != f - 1: continue
                    v = (p - sp) / dt
                    if not (a.v_min <= np.linalg.norm(v) <= a.v_max): continue
                    P0 = np.block([[Pp, Pp / dt], [Pp / dt, (Pp + sPp) / dt ** 2]])
                    tracks.append(dict(x=np.concatenate([p, v]), P=P0, hits=2, miss=0, confirmed=False, born=f, id=next_id))
                    next_id += 1
                new_singles.append((f, p, Pp))
        singles = new_singles
        if len(tracks) > a.max_tracks:
            tracks.sort(key=lambda tr: (not tr['confirmed'], -tr['hits']))
            tracks = tracks[:a.max_tracks]
        out.append(rep)
    return out


# ── prediction ───────────────────────────────────────────────────────────────────

def predict_landing(ekf, x, height, target, max_t=3.0, h=1e-3):
    # rk4 forward until height(p) drops to target; landing point and time, or None
    s, t = x[None].copy(), 0.0
    if height(s[0, :3]) <= target:
        return None
    while t < max_t:
        n = ekf.step(s, h)
        hs, hn = height(s[0, :3]), height(n[0, :3])
        if hn <= target:
            fr = (hs - target) / (hs - hn)
            return s[0, :3] + fr * (n[0, :3] - s[0, :3]), t + fr * h
        s, t = n, t + h
    return None


def run(take, c, a):
    take = pathlib.Path(take)
    lab = load_labels(take)
    for k in ('floor', 'landing', 'impact_frame', 'launch_frame'):
        if k not in lab or (k == 'floor' and len(lab[k]) < 3):
            raise SystemExit(f'{take.name}: {k} is not labelled yet, run flight_label.py first')
    L, R, ts, W, H = load_take(take)
    nrm, p0, res = fit_floor(triangulate(lab['floor'], c))
    height = lambda p: nrm @ (p - p0)
    land = triangulate(lab['landing'], c)[0]
    target = height(land)
    t_imp, t_launch = ts[lab['impact_frame']], ts[lab['launch_frame']]
    # range axis: the camera's optical axis laid on the floor; lateral is across it
    fwd = np.array([0, 0, 1.0]) - nrm[2] * nrm
    fwd /= np.linalg.norm(fwd)
    lat = np.cross(nrm, fwd)

    print(f'{take.name}: floor rms {1000 * np.sqrt(np.mean(res ** 2)):.0f} mm over {len(res)} points, camera '
          f'{height(np.zeros(3)):.2f} m up; landing {1000 * target:.0f} mm above floor, '
          f'{np.linalg.norm(land - nrm * height(land)):.2f} m out; flight frames {lab["launch_frame"]}-{lab["impact_frame"]}')

    od = take / 'flight_eval'
    od.mkdir(exist_ok=True)
    BL, BR = detections(take, L, R, od, a)
    P = [pairs(bl, br, c, a) for bl, br in zip(BL, BR)]
    ekf = Ekf(c, -9.81 * nrm, a.alpha, a.sig, a.sig_a)
    reps = track(P, ts, ekf, a)

    sfx = f'_{a.tag}' if a.tag else ''
    preds, chosen = [], {}
    with open(od / f'tracks{sfx}.csv', 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['frame', 't', 'track', 'confirmed', 'hits', 'x', 'y', 'z', 'vx', 'vy', 'vz', 'height',
                    'lx', 'ly', 'disp', 'fed_lx', 'fed_ly', 'fed_disp'])
        for f, rep in enumerate(reps):
            for tid, conf, hits, x, Pc, j, z in rep:
                w.writerow([f, f'{ts[f] - t_launch:.4f}', tid, int(conf), hits] + [f'{v:.4f}' for v in x]
                           + [f'{height(x[:3]):.4f}'] + [f'{v:.1f}' for v in P[f]['z'][j]] + [f'{v:.1f}' for v in z])
            conf = [r for r in rep if r[1]]
            if not conf: continue
            tid, _, hits, x, Pc, j, z = max(conf, key=lambda r: r[2])
            chosen[f] = (tid, x, j)
            pl = predict_landing(ekf, x, height, target)
            row = dict(frame=f, t=ts[f] - t_launch, to_impact=t_imp - ts[f], track=tid, hits=hits,
                       x=x, speed=np.linalg.norm(x[3:]), valid=pl is not None)
            if pl is not None:
                d = pl[0] - land
                # along: the error along the shuttle's horizontal direction of flight, positive past the label
                u = x[3:] - nrm * (nrm @ x[3:])
                u /= max(np.linalg.norm(u), 1e-9)
                row.update(pred=pl[0], eta=pl[1], err=np.linalg.norm(d - nrm * (nrm @ d)),
                           err_range=fwd @ d, err_lat=lat @ d, err_along=u @ d, eta_err=ts[f] + pl[1] - t_imp)
            preds.append(row)

    with open(od / f'predictions{sfx}.csv', 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['frame', 't_since_launch', 't_to_impact', 'track', 'hits', 'speed', 'valid', 'pred_x', 'pred_y', 'pred_z',
                    'err_m', 'err_range_m', 'err_lateral_m', 'err_along_m', 'eta_s', 'eta_err_s'])
        for r in preds:
            pv = r.get('pred', [np.nan] * 3)
            w.writerow([r['frame'], f'{r["t"]:.4f}', f'{r["to_impact"]:.4f}', r['track'], r['hits'], f'{r["speed"]:.2f}',
                        int(r['valid'])] + [f'{v:.4f}' for v in pv]
                       + [f'{r.get(k, np.nan):.4f}' for k in ('err', 'err_range', 'err_lat', 'err_along', 'eta', 'eta_err')])

    # detection and tracking over the flight
    fl = np.arange(lab['launch_frame'] + 1, lab['impact_frame'] + 1)
    n_fl = len(fl)
    left_strict = sum(bool(len(BL[f])) and strict(BL[f], a).any() for f in fl)
    paired = sum(P[f] is not None for f in fl)
    rep_f = [f for f in fl if f in chosen]
    ids = {chosen[f][0] for f in rep_f}
    outside = [f for f in chosen if f < fl[0] or f > fl[-1]]
    fps = 1 / np.median(np.diff(ts))
    first = (rep_f[0] - fl[0]) if rep_f else None
    last = (fl[-1] - rep_f[-1]) if rep_f else None
    print(f'  flight {n_fl} frames: a strict left blob in {left_strict}, a stereo pair in {paired}, '
          f'tracked (confirmed) in {len(rep_f)} ({100 * len(rep_f) / n_fl:.0f}%) by {len(ids)} track(s) {sorted(ids)}')
    if rep_f:
        print(f'  first report {first} frames ({1000 * first / fps:.0f} ms) after launch, last {last} frames '
              f'({1000 * last / fps:.0f} ms) before impact; {len(outside)} reports outside the flight')
    v = [r for r in preds if r.get('valid') and fl[0] <= r['frame'] <= fl[-1]]
    if v:
        e = np.array([r['err'] for r in v])
        print(f'  landing error: first {100 * e[0]:.0f} cm at {v[0]["to_impact"]:.2f} s to impact, '
              f'last {100 * e[-1]:.0f} cm at {v[-1]["to_impact"]:.2f} s, median {100 * np.median(e):.0f} cm')

    if not a.no_video:
        draw(take, L, ts, c, BL, P, reps, chosen, preds, land, lab, a)
    return dict(take=take.name, preds=preds, flight=n_fl, left_strict=left_strict, paired=paired, tracked=len(rep_f),
                tracks=len(ids), first=first, last=last, outside=len(outside), fps=fps)


# ── pictures ─────────────────────────────────────────────────────────────────────

def draw(take, L, ts, c, BL, P, reps, chosen, preds, land, lab, a):
    rectifier = Rectifier(c, L.shape[2], L.shape[1])
    proj = lambda p: (int(c['f'] * p[0] / p[2] + c['cx']), int(c['f'] * p[1] / p[2] + c['cy']))
    by_frame = {r['frame']: r for r in preds}
    od = take / 'flight_eval'
    sfx = f'_{a.tag}' if a.tag else ''
    vw = cv2.VideoWriter(str(od / f'overlay{sfx}.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), 15, (960, 600))
    trail = []
    for f in range(len(L)):
        img = cv2.convertScaleAbs(rectifier.image(L[f], 1), alpha=1.8)
        if len(BL[f]):  # every kept left blob, rectified
            for p in rect(BL[f][:, :2], c, 1):
                cv2.circle(img, (int(p[0]), int(p[1])), 14, (160, 160, 160), 2)
        if P[f] is not None:
            for z, s_ in zip(P[f]['z'], P[f]['strict']):
                cv2.circle(img, (int(z[0]), int(z[1])), 20, (0, 255, 255) if s_ else (0, 160, 255), 2)
        for tid, conf, hits, x, Pc, j, z in reps[f]:
            if not conf:
                cv2.drawMarker(img, proj(x), (255, 128, 0), cv2.MARKER_TILTED_CROSS, 24, 2)
        if f in chosen:
            trail.append(proj(chosen[f][1]))
        for q in trail:
            cv2.circle(img, q, 4, (0, 255, 0), -1)
        r = by_frame.get(f)
        if r is not None and r.get('valid'):
            cv2.drawMarker(img, proj(r['pred']), (0, 0, 255), cv2.MARKER_CROSS, 40, 3)
        cv2.drawMarker(img, proj(land), (255, 0, 255), cv2.MARKER_DIAMOND, 30, 2)
        txt = f'{take.name}  frame {f}  t {ts[f] - ts[lab["launch_frame"]]:+.3f} s'
        if r is not None and r.get('valid'):
            txt += f'   landing error {100 * r["err"]:.0f} cm   eta error {1000 * r["eta_err"]:+.0f} ms'
        cv2.putText(img, txt, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.3, (255, 255, 255), 3)
        cv2.putText(img, 'grey: blob  yellow/orange: stereo pair (strict/loose)  blue x: unconfirmed track  '
                         'green: shuttle track  red +: predicted landing  magenta: labelled landing',
                    (20, 1170), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        if f == lab['impact_frame']:
            cv2.imwrite(str(od / f'trail{sfx}.png'), img)
        vw.write(cv2.resize(img, (960, 600), interpolation=cv2.INTER_AREA))
    vw.release()


def plot(results, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 10, 'axes.edgecolor': '#52514e', 'axes.labelcolor': '#0b0b0b',
                         'xtick.color': '#52514e', 'ytick.color': '#52514e', 'axes.spines.top': False,
                         'axes.spines.right': False})
    fig, ax = plt.subplots(2, 1, figsize=(9, 7.5), sharex=True, gridspec_kw=dict(height_ratios=[3, 2]))
    fig.patch.set_facecolor('#fcfcfb')
    markers = ['o', 's', '^']
    tmax = 0
    for k, r in enumerate(results):
        v = [p for p in r['preds'] if p.get('valid') and p['to_impact'] >= 0]
        if not v: continue
        t = np.array([p['to_impact'] for p in v])
        e = np.array([100 * p['err'] for p in v])
        eta = np.array([1000 * p['eta_err'] for p in v])
        tmax = max(tmax, t.max())
        col, mk = COLOURS[k % 3], markers[k % 3]
        name = r['take'].split('_')[-1]
        for axis, y in ((ax[0], e), (ax[1], eta)):
            axis.plot(t, y, color=col, lw=2, marker=mk, ms=4, label=name)
        ax[0].annotate(name, (t[-1], e[-1]), xytext=(6, 0), textcoords='offset points', color='#0b0b0b', va='center')
    for axis in ax:
        axis.set_facecolor('#fcfcfb')
        axis.grid(True, color='#e4e3df', lw=0.8)
        axis.set_axisbelow(True)
    ax[1].axhline(0, color='#52514e', lw=1)
    ax[0].set_ylim(bottom=0)
    ax[0].set_ylabel('landing error in the floor plane (cm)')
    ax[1].set_ylabel('impact time error (ms)\npredicted minus labelled')
    ax[1].set_xlabel('time to impact (s)')
    ax[1].set_xlim(tmax * 1.03 + 0.01, 0)
    ax[0].legend(frameon=False, loc='upper right')
    ax[0].set_title('Landing prediction error against time left in the flight', loc='left', color='#0b0b0b')
    fig.tight_layout()
    fig.savefig(out, dpi=150, facecolor=fig.get_facecolor())
    print(f'wrote {out}')


def parser():
    # every setting, shared with flight_head_sweep.py
    e = yaml.safe_load(open(ROOT / 'config' / 'ekf.yaml'))
    ap = argparse.ArgumentParser()
    ap.add_argument('takes', nargs='+')
    ap.add_argument('--out', help='folder for the combined plot and summary (default: next to the takes)')
    ap.add_argument('--alpha', type=float, default=e['alpha'], help='drag per m (config/ekf.yaml)')
    ap.add_argument('--amin', type=int, default=16)
    ap.add_argument('--amin-strict', type=int, default=32)
    ap.add_argument('--amax', type=int, default=900)
    ap.add_argument('--yel-acq', type=float, default=0.4)
    ap.add_argument('--yel-gate', type=float, default=0.3)
    ap.add_argument('--smin', type=float, default=4, help='smallest blob in cm^2 at its depth')
    ap.add_argument('--smax', type=float, default=80, help='largest blob in cm^2 at its depth')
    ap.add_argument('--sig', type=float, nargs=3, default=[5, 5, 3], help='measurement noise px: x, y, disparity')
    ap.add_argument('--sig-a', type=float, default=2, help='model error, m/s^2')
    ap.add_argument('--chi2', type=float, default=16)
    ap.add_argument('--confirm', type=int, default=8)
    ap.add_argument('--v-confirm', type=float, default=2.5)
    ap.add_argument('--v-min', type=float, default=0.5)
    ap.add_argument('--v-max', type=float, default=80)
    ap.add_argument('--miss-conf', type=int, default=4)
    ap.add_argument('--miss-tent', type=int, default=1)
    ap.add_argument('--max-tracks', type=int, default=200)
    ap.add_argument('--head-offset', type=float, default=0, help='m to move each point along the direction of flight')
    ap.add_argument('--head-gain', type=float, default=0, help='s times the velocity to move each point by')
    ap.add_argument('--tag', default='', help='suffix for the output files')
    ap.add_argument('--no-video', action='store_true')
    return ap


def main():
    a = parser().parse_args()
    c = load_cal()
    print(f'alpha {a.alpha}, confirm after {a.confirm} points, model error {a.sig_a} m/s^2, noise {a.sig} px, '
          f'head shift {100 * a.head_offset:g} cm + {1000 * a.head_gain:g} ms x velocity')
    results = [run(t, c, a) for t in a.takes]
    out = pathlib.Path(a.out) if a.out else pathlib.Path(a.takes[0]).resolve().parent / '479_stereo_flight_eval'
    out.mkdir(exist_ok=True)
    sfx = f'_{a.tag}' if a.tag else ''
    plot(results, out / f'prediction_error{sfx}.png')
    with open(out / f'summary{sfx}.csv', 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['take', 'flight_frames', 'left_strict', 'stereo_pair', 'tracked', 'tracks', 'first_report_frames',
                    'last_report_frames_before_impact', 'reports_outside_flight', 'final_err_cm', 'median_err_cm'])
        for r in results:
            v = [p['err'] for p in r['preds'] if p.get('valid') and p['to_impact'] >= 0]
            w.writerow([r['take'], r['flight'], r['left_strict'], r['paired'], r['tracked'], r['tracks'], r['first'], r['last'],
                        r['outside'], f'{100 * v[-1]:.1f}' if v else '', f'{100 * np.median(v):.1f}' if v else ''])
    print(f'wrote {out / f"summary{sfx}.csv"}')


if __name__ == '__main__':
    main()
