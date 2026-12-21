# Robot pose from its 4 LEDs (2 red, 2 blue) in a stereo recording.
#   robot_localize.py <recording> [--cal config/calibration_2026-11-25_lens.yaml] [--red r_min,b_max] [--blue b_min,r_max]
#                     [--size min,max] [--epi 6] [--red-side left|right] [--rise 0.10] [--front-height 0.16]
#                     [--level robot | --tilt DEG] [--fit free|upright|floor|reproj] [--cam-height 0.58]
#                     [--back-z 4.54] [--tag name]
# 2026-11-25 clips: --rise 0.05 --front-height 0.22.
#
# Axes are OpenCV's (x right, y down, z forward).
#   robot frame  origin on the floor under the centre of the 4 LEDs; x the robot's right, z its forward. The cameras
#                see the robot's back, so the front pair is the farther one, --rise higher than the back pair.
#   level frame  y along gravity, z camera 1's optical axis made level, origin midway between the cameras.
#                --level robot (default): "down" is the robot's, averaged over a first pass of free fits (robot flat);
#                --tilt DEG: camera 1 tilted DEG up with a level baseline.
# Per frame:
#   1. leds.regions in each raw image, brightness-weighted centroids
#   2. match same-colour regions across the cameras: within --epi px of the epipolar line, 1-10 m away
#   3. triangulate (undistort with each camera's lens, cv2.triangulatePoints)
#   4. try every 2 red + 2 blue assignment, front/back both ways; keep the lowest-error fit within 30 deg of upright
# --fit:
#   free     Kabsch on the triangulated points (6 DOF)
#   upright  rotation about the vertical + translation (4 DOF)
#   floor    upright with the height held --cam-height below the cameras (3 DOF: x, z, heading)
#   reproj   free, then refined by Levenberg-Marquardt on the pixel error of the 8 detected centroids (6 DOF)
# Every fit also reports its reprojection rms. Saves <recording>/robot_localize[_tag].json / .csv,
# _frame0.jpg (fitted layout over both images) and _centroids_frame0.png (LED close-ups).
import sys, json, itertools, pathlib, numpy as np, cv2
import leds, rec_any, leds_stereo as ls

ROOT = pathlib.Path(__file__).resolve().parent.parent
EPI = 6.0          # epipolar gate, px (the 2026-11-25 calibration leaves ~3 px near the image edge)
DOWN_PRIOR = np.array([-1.0, 0.0, 0.0])   # world down in camera 1's frame, roughly (camera on its side)
UPRIGHT_DEG = 30.0  # reject fits whose robot down is further than this from the expected down (mirrored robot)
ZMIN, ZMAX = 1.0, 10.0   # accepted triangulated depth, m
W_LAT, L_FB = 0.30, 0.47  # red-blue and front-back LED spacing, m
RISE = 0.10       # front pair height above the back pair, m (set_model)
NAMES = ['front_red', 'front_blue', 'back_red', 'back_blue']
MODEL = {}


def set_model(red_side=+1, front_height=0.16, rise=0.10):
    # LED positions in the robot frame (heights are negative y). red_side +1 = red on the robot's right.
    global MODEL, RISE
    RISE = rise
    back_height = front_height - rise
    MODEL = {
        'front_red':  np.array([red_side * W_LAT / 2, -front_height, +L_FB / 2]),
        'front_blue': np.array([-red_side * W_LAT / 2, -front_height, +L_FB / 2]),
        'back_red':   np.array([red_side * W_LAT / 2, -back_height, -L_FB / 2]),
        'back_blue':  np.array([-red_side * W_LAT / 2, -back_height, -L_FB / 2]),
    }


def opt(args, name, default, conv):
    if name in args:
        i = args.index(name); v = conv(args[i + 1]); del args[i:i + 2]; return v
    return default


def rms(P, Rm, t, Q):
    # 3D rms between the posed layout R P + t and the triangulated points Q
    return float(np.sqrt(np.mean(np.sum((P @ Rm.T + t - Q) ** 2, 1))))


def fit_free(P, Q, _=None):
    # Kabsch: least-squares rotation R and translation t with Q ~ R P + t (rows are points); closed form via SVD
    pc, qc = P.mean(0), Q.mean(0)
    U, S, Vt = np.linalg.svd((P - pc).T @ (Q - qc))
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    Rm = Vt.T @ np.diag([1, 1, d]) @ U.T
    t = qc - Rm @ pc
    return Rm, t, rms(P, Rm, t, Q)


def _yaw(P, Q):
    # best rotation about y (the vertical) from the x-z parts of the centred points
    a, b = P - P.mean(0), Q - Q.mean(0)
    th = np.arctan2(np.sum(b[:, 0] * a[:, 2] - b[:, 2] * a[:, 0]), np.sum(b[:, 0] * a[:, 0] + b[:, 2] * a[:, 2]))
    return np.array([[np.cos(th), 0, np.sin(th)], [0, 1, 0], [-np.sin(th), 0, np.cos(th)]])


def fit_upright(P, Q, _=None):
    Rm = _yaw(P, Q)
    t = Q.mean(0) - Rm @ P.mean(0)
    return Rm, t, rms(P, Rm, t, Q)


def fit_floor(P, Q, floor_y):
    # as upright, with the robot origin held at height floor_y in the level frame
    Rm = _yaw(P, Q)
    t = Q.mean(0) - Rm @ P.mean(0)
    t[1] = floor_y
    return Rm, t, rms(P, Rm, t, Q)


FITS = dict(free=fit_free, upright=fit_upright, floor=fit_floor, reproj=fit_free)   # reproj starts from free


def project(c, Xc):
    # camera 1 frame points -> distorted pixels in camera 1 and camera 2
    p1, _ = cv2.projectPoints(Xc, np.zeros(3), np.zeros(3), c['M1'], c['D1'])
    p2, _ = cv2.projectPoints(Xc, cv2.Rodrigues(c['R'])[0], c['T'].ravel(), c['M2'], c['D2'])
    return p1.reshape(-1, 2), p2.reshape(-1, 2)


def reproj_residuals(c, model, Rc, tc, obs1, obs2):
    # 16 pixel residuals: posed layout projected into both cameras minus the detected centroids
    p1, p2 = project(c, model @ Rc.T + tc)
    return np.concatenate([(p1 - obs1).ravel(), (p2 - obs2).ravel()])


def fit_reproj(c, model, Rc, tc, obs1, obs2, iters=50):
    # Levenberg-Marquardt on the pose in camera 1's frame (rotation vector + position) against reproj_residuals,
    # numerical Jacobian, starting from the given pose (the Kabsch fit)
    x = np.concatenate([cv2.Rodrigues(Rc)[0].ravel(), tc])
    pose = lambda v: (cv2.Rodrigues(v[:3])[0], v[3:])
    r = reproj_residuals(c, model, *pose(x), obs1, obs2)
    lam = 1e-3
    for _ in range(iters):
        J = np.empty((len(r), 6))
        for k in range(6):
            dx = np.zeros(6)
            dx[k] = 1e-6 if k < 3 else 1e-6
            J[:, k] = (reproj_residuals(c, model, *pose(x + dx), obs1, obs2) - r) / dx[k]
        A, g = J.T @ J, J.T @ r
        step = -np.linalg.solve(A + lam * np.diag(np.diag(A)), g)
        r_new = reproj_residuals(c, model, *pose(x + step), obs1, obs2)
        if r_new @ r_new < r @ r:
            x, r, lam = x + step, r_new, lam / 10
            if np.abs(step).max() < 1e-10:
                break
        else:
            lam *= 10
    Rc, tc = pose(x)
    return Rc, tc, r


def load_cal(path):
    # stereo calibration plus the essential matrix, projection matrices and camera 2's centre (camera 1 frame)
    fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    c = {k: fs.getNode(k).mat() for k in ('M1', 'D1', 'M2', 'D2', 'R', 'T')}
    T = c['T'].ravel()
    c['E'] = np.array([[0, -T[2], T[1]], [T[2], 0, -T[0]], [-T[1], T[0], 0]]) @ c['R']
    c['P1'] = np.hstack([np.eye(3), np.zeros((3, 1))])
    c['P2'] = np.hstack([c['R'], c['T'].reshape(3, 1)])
    c['C2'] = -c['R'].T @ T          # camera 2's centre in camera 1's frame
    return c


def match(c, xy1, xy2):
    # every camera 1 x camera 2 pair passing the epipolar and depth gates: (i, j, X in camera 1 frame, epi px)
    if not len(xy1) or not len(xy2):
        return []
    u1 = cv2.undistortPoints(xy1.reshape(-1, 1, 2).astype(np.float64), c['M1'], c['D1']).reshape(-1, 2)
    u2 = cv2.undistortPoints(xy2.reshape(-1, 1, 2).astype(np.float64), c['M2'], c['D2']).reshape(-1, 2)
    out = []
    for i, j in itertools.product(range(len(u1)), range(len(u2))):
        a, b = np.array([*u1[i], 1]), np.array([*u2[j], 1])
        line = c['E'] @ a
        epi = abs(b @ line) / np.hypot(line[0], line[1]) * c['M2'][0, 0]
        if epi > EPI:
            continue
        X = cv2.triangulatePoints(c['P1'], c['P2'], u1[i].reshape(2, 1), u2[j].reshape(2, 1))
        X = (X[:3] / X[3]).ravel()
        if ZMIN <= X[2] <= ZMAX:
            out.append((i, j, X, float(epi)))
    return out


def best_robot(red, blue, fit, prior, arg=None):
    # brute force: the 2 red + 2 blue matches (no region used twice) and front/back order fitting the layout best;
    # returns (error, R, t, Q, used) or None
    model = np.array([MODEL[n] for n in NAMES])
    best = None
    for r1, r2 in itertools.combinations(red, 2):
        if r1[0] == r2[0] or r1[1] == r2[1]:
            continue
        for b1, b2 in itertools.combinations(blue, 2):
            if b1[0] == b2[0] or b1[1] == b2[1]:
                continue
            for rf, rb in ((r1, r2), (r2, r1)):
                for bf, bb in ((b1, b2), (b2, b1)):
                    Q = np.array([rf[2], bf[2], rb[2], bb[2]])   # front_red, front_blue, back_red, back_blue
                    Rm, t, e = fit(model, Q, arg)
                    if Rm[:, 1] @ prior < np.cos(np.radians(UPRIGHT_DEG)):
                        continue
                    if best is None or e < best[0]:
                        best = (e, Rm, t, Q, dict(front_red=rf, front_blue=bf, back_red=rb, back_blue=bb))
    return best


def level_from_down(down):
    # rotation camera 1 -> level frame: y along down, z camera 1's optical axis made level
    y = down / np.linalg.norm(down)
    z = np.array([0, 0, 1.0]) - y * y[2]
    z /= np.linalg.norm(z)
    return np.vstack([np.cross(y, z), y, z])


def level_from_tilt(c, tilt_deg):
    # level frame from the mounting: camera 1 tilt_deg up, baseline horizontal (of two solutions, the one nearer DOWN_PRIOR)
    b = c['C2'] / np.linalg.norm(c['C2'])
    zc = np.array([0, 0, 1.0])
    e1 = zc - (zc @ b) * b
    s1 = np.linalg.norm(e1)
    e1 /= s1
    e2 = np.cross(b, e1)
    ca = -np.sin(np.radians(tilt_deg)) / s1
    if abs(ca) > 1:
        sys.exit('--tilt not possible with this baseline direction')
    downs = [ca * e1 + sg * np.sqrt(1 - ca * ca) * e2 for sg in (1, -1)]
    return level_from_down(max(downs, key=lambda v: v @ DOWN_PRIOR))


def main():
    args = sys.argv[1:]
    cal = opt(args, '--cal', ROOT / 'config' / 'calibration_2026-11-25_lens.yaml', pathlib.Path)
    tr = opt(args, '--red', (0.6, 0.15), lambda v: tuple(map(float, v.split(','))))
    tb = opt(args, '--blue', (0.35, 0.15), lambda v: tuple(map(float, v.split(','))))
    leds.SIZE = opt(args, '--size', [3, 300], lambda v: list(map(int, v.split(','))))
    global EPI
    EPI = opt(args, '--epi', EPI, float)
    red_side = {'left': -1, 'right': +1}[opt(args, '--red-side', 'right', str)]
    rise = opt(args, '--rise', 0.10, float)
    tilt_in = opt(args, '--tilt', None, float)
    level = opt(args, '--level', 'robot', str)
    if tilt_in is not None:
        level = 'mount'
    fit_name = opt(args, '--fit', 'free', str)
    cam_h = opt(args, '--cam-height', None, float)
    front_h = opt(args, '--front-height', 0.16, float)
    back_z = opt(args, '--back-z', None, float)
    tag = opt(args, '--tag', '', str)
    if fit_name == 'floor' and cam_h is None:
        sys.exit('--fit floor needs --cam-height')
    set_model(red_side, front_h, rise)
    d = pathlib.Path(args[0])
    c = load_cal(cal)
    origin = c['C2'] / 2                         # midway between the optical centres, camera 1 frame
    f1, _ = rec_any.load(d, 'primary')
    f2, _ = rec_any.load(d, 'secondary')
    n = min(len(f1), len(f2))

    # detection and matching, once
    frames = []
    for k in range(n):
        reg = {}
        for cam, f in (('1', f1), ('2', f2)):
            cc, ch, bright = ls.chroma(f[k])
            reg[cam] = (leds.regions(cc, ls.red_mask(ch, bright, tr), 'red'), leds.regions(cc, ls.blue_mask(ch, bright, tb), 'blue'))
        frames.append(dict(frame=k, reg=reg, red=match(c, ls.xy(reg['1'][0]), ls.xy(reg['2'][0])),
                           blue=match(c, ls.xy(reg['1'][1]), ls.xy(reg['2'][1]))))

    # level frame
    if level == 'mount':
        R_lc = level_from_tilt(c, tilt_in)
        frame_src = f'the mounting (camera 1 tilted {tilt_in} deg up, baseline horizontal)'
    else:
        # first pass: free fit per frame, the robot's down axis averaged
        downs = [fit[1][:, 1] for fit in (best_robot(fr['red'], fr['blue'], fit_free, DOWN_PRIOR) for fr in frames) if fit]
        if not downs:
            sys.exit('no frame with a robot fit')
        R_lc = level_from_down(np.mean(downs, 0))
        frame_src = 'the robot (flat on the floor; first pass free fit, averaged over the frames)'
    x, y, z = R_lc
    tilt = float(np.degrees(np.arcsin(np.clip(-y[2], -1, 1))))   # camera 1's optical axis above level (+ = up)
    base = c['C2'] @ R_lc.T                                      # baseline in the level frame
    base_slope = float(np.degrees(np.arcsin(base[1] / np.linalg.norm(base))))   # + = camera 2 lower than camera 1

    def lv(X):
        return (np.asarray(X) - origin) @ R_lc.T

    # fit in the level frame
    up_prior = np.array([0, 1.0, 0])
    rows = []
    for fr in frames:
        red = [(i, j, lv(X), e) for i, j, X, e in fr['red']]
        blue = [(i, j, lv(X), e) for i, j, X, e in fr['blue']]
        fit = best_robot(red, blue, FITS[fit_name], up_prior, cam_h)
        fr['fit'] = fit
        if fit is None:
            print(f"frame {fr['frame']}: no robot ({len(red)} red, {len(blue)} blue matches)")
            continue
        e, Rm, t, Q, used = fit
        model = np.array([MODEL[nm] for nm in NAMES])
        obs1 = np.array([[fr['reg']['1'][0 if 'red' in nm else 1][used[nm][0]][k] for k in ('x_wtd', 'y_wtd')] for nm in NAMES])
        obs2 = np.array([[fr['reg']['2'][0 if 'red' in nm else 1][used[nm][1]][k] for k in ('x_wtd', 'y_wtd')] for nm in NAMES])
        Rc, tc = R_lc.T @ Rm, R_lc.T @ t + origin                    # pose in camera 1's frame
        if fit_name == 'reproj':
            Rc, tc, _ = fit_reproj(c, model, Rc, tc, obs1, obs2)
            Rm, t = R_lc @ Rc, R_lc @ (tc - origin)                  # back to the level frame
            e = rms(model, Rm, t, Q)                                 # 3D rms against the triangulated LEDs
            fr['fit'] = (e, Rm, t, Q, used)
        res = reproj_residuals(c, model, Rc, tc, obs1, obs2).reshape(-1, 2)
        fwd, right = Rm[:, 2], Rm[:, 0]
        row = dict(frame=fr['frame'], rms_mm=1000 * e, centre=t.tolist(),
                   reproj_px=float(np.sqrt(np.mean(np.sum(res ** 2, 1)))),
                   reproj_each_px=np.hypot(res[:, 0], res[:, 1]).tolist(),
                   yaw_deg=float(np.degrees(np.arctan2(fwd[0], fwd[2]))),
                   pitch_deg=float(np.degrees(np.arcsin(np.clip(-fwd[1], -1, 1)))),
                   roll_deg=float(np.degrees(np.arcsin(np.clip(right[1], -1, 1)))),
                   **{nm: Q[i].tolist() for i, nm in enumerate(NAMES)},
                   width_front=float(np.linalg.norm(Q[0] - Q[1])), width_back=float(np.linalg.norm(Q[2] - Q[3])),
                   length_red=float(np.linalg.norm(Q[0] - Q[2])), length_blue=float(np.linalg.norm(Q[1] - Q[3])),
                   back_z=float((Q[2][2] + Q[3][2]) / 2), epi_px=[float(used[nm][3]) for nm in NAMES],
                   n_matches=[len(red), len(blue)])
        rows.append(row)
    if not rows:
        sys.exit('no frame with a robot fit')

    A = lambda k: np.array([r[k] for r in rows])
    cen = A('centre')
    bz = A('back_z').mean()
    lines = [
        f"{d.name}: {len(rows)}/{n} frames with a robot fit",
        f"calibration {cal.name}; thresholds red {tr}, blue {tb}; size {leds.SIZE} cells; epipolar gate {EPI} px",
        f"level frame from {frame_src}: camera 1's optical axis {tilt:+.2f} deg from level (+ = up); baseline {1000 * np.linalg.norm(base):.1f} mm, "
        f"{base_slope:+.2f} deg from level (+ = camera 2 lower)",
        f"fit: {fit_name}" + (f" (robot centre held {cam_h} m below the cameras' centre)" if fit_name == 'floor' else '')
        + f"; layout: red-blue {W_LAT} m, front-back {L_FB} m, front LEDs {front_h} m and back {front_h - rise:.2f} m above the floor (red on the robot's {'right' if red_side > 0 else 'left'})",
        f"robot centre on the floor (m): x {cen[:, 0].mean():+.4f}  y {cen[:, 1].mean():+.4f}  z {cen[:, 2].mean():.4f}   "
        f"frame to frame std (mm): {1000 * cen[:, 0].std():.2f} {1000 * cen[:, 1].std():.2f} {1000 * cen[:, 2].std():.2f}"
        + (f"; implied camera height {cen[:, 1].mean():.3f} m (tape {cam_h})" if cam_h and fit_name != 'floor' else ''),
        f"heading {A('yaw_deg').mean():+.2f} deg (std {A('yaw_deg').std():.2f}; 0 = facing away from the cameras, +-180 = facing them)",
    ]
    if fit_name == 'free':
        lines.append(f"robot pitch {A('pitch_deg').mean():+.2f} deg (+ = nose up), roll {A('roll_deg').mean():+.2f} deg (+ = right side down)"
                     + (' [zero by construction in the robot level frame]' if level == 'robot' else ''))
    lines += [
        f"fit rms {A('rms_mm').mean():.1f} mm (max {A('rms_mm').max():.1f}) against the triangulated LEDs; "
        f"reprojection rms {A('reproj_px').mean():.2f} px (max {A('reproj_px').max():.2f}) against the 8 detected centroids",
        "reprojection per LED (px, camera 1 / camera 2): " + ', '.join(
            f"{nm} {A('reproj_each_px')[:, i].mean():.2f} / {A('reproj_each_px')[:, 4 + i].mean():.2f}" for i, nm in enumerate(NAMES)),
        f"triangulated spacings (m): red-blue front {A('width_front').mean():.4f} back {A('width_back').mean():.4f} (layout {W_LAT}); "
        f"front-back red {A('length_red').mean():.4f} blue {A('length_blue').mean():.4f} (layout {np.hypot(L_FB, rise):.4f} with the rise)",
        f"back LEDs at depth z = {bz:.4f} m" + (f" (tape {back_z} m: {100 * (bz - back_z):+.1f} cm, {100 * (bz / back_z - 1):+.2f}%)" if back_z else ''),
    ]
    for i, nm in enumerate(NAMES):
        p = A(nm)
        lines.append(f"  {nm:10s} x {p[:, 0].mean():+.4f}  y {p[:, 1].mean():+.4f}  z {p[:, 2].mean():.4f}"
                     + (f"   {100 * (cam_h - p[:, 1].mean()):.1f} cm above the floor (layout {100 * -MODEL[nm][1]:.0f})" if cam_h else '')
                     + f"   epipolar {np.mean([r['epi_px'][i] for r in rows]):.2f} px")
    lines.append(f"matches per frame (red, blue): median {np.median(A('n_matches')[:, 0]):.0f}, {np.median(A('n_matches')[:, 1]):.0f}")
    print('\n'.join(lines))

    stem = 'robot_localize' + (f'_{tag}' if tag else '')
    json.dump(dict(recording=d.name, calibration=str(cal), thresholds=dict(red=tr, blue=tb), size=leds.SIZE, epi_px=EPI,
                   level_frame_from=frame_src, level=level, tilt_given_deg=tilt_in, fit=fit_name, cam_height=cam_h,
                   front_height=front_h, rise=rise, red_side=red_side, layout={k: v.tolist() for k, v in MODEL.items()}, R_level_from_cam1=R_lc.tolist(),
                   origin_cam1=origin.tolist(), camera_tilt_deg=tilt, baseline_slope_deg=base_slope, summary=lines,
                   frames=rows), open(d / f'{stem}.json', 'w'), indent=1)
    with open(d / f'{stem}.csv', 'w') as fh:
        cols = ['frame', 'rms_mm', 'yaw_deg', 'pitch_deg', 'roll_deg', 'back_z'] + [f'centre_{a}' for a in 'xyz'] \
            + [f'{nm}_{a}' for nm in NAMES for a in 'xyz']
        fh.write(','.join(cols) + '\n')
        for r in rows:
            vals = [r['frame'], r['rms_mm'], r['yaw_deg'], r['pitch_deg'], r['roll_deg'], r['back_z'], *r['centre'],
                    *[v for nm in NAMES for v in r[nm]]]
            fh.write(','.join(f'{v:.6g}' for v in vals) + '\n')

    # pictures of the first fitted frame: the fitted layout reprojected into both cameras
    fr = next(f for f in frames if f.get('fit'))
    e, Rm, t, Q, used = fr['fit']
    fitted = (np.array([MODEL[nm] for nm in NAMES]) @ Rm.T + t) @ R_lc + origin
    cams = (('1', f1, c['M1'], c['D1'], np.zeros(3), np.zeros(3), 0),
            ('2', f2, c['M2'], c['D2'], cv2.Rodrigues(c['R'])[0].ravel(), c['T'].ravel(), 1))
    tiles, rows_img = [], []
    labels = dict(front_red='FR', front_blue='FB', back_red='BR', back_blue='BB')
    Z, HALF = 10, 20
    for cam, f, M, D, rv, tv, k in cams:
        img = rec_any.rec.bgr(f[fr['frame']])
        pr, _ = cv2.projectPoints(fitted, rv, tv, M, D)
        pr = pr.reshape(-1, 2)
        over = img.copy()
        for regs, col in ((fr['reg'][cam][0], (0, 0, 255)), (fr['reg'][cam][1], (255, 128, 0))):
            for r in regs:
                cv2.circle(over, (int(r['x_wtd']), int(r['y_wtd'])), 6, col, 1)
        for px, py in pr:
            cv2.circle(over, (int(round(px)), int(round(py))), 16, (0, 255, 0), 2)
        over = cv2.rotate(over, cv2.ROTATE_90_COUNTERCLOCKWISE)
        cv2.putText(over, f'camera {cam}', (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 2, (255, 255, 255), 3)
        tiles.append(cv2.resize(over, (600, 960), interpolation=cv2.INTER_AREA))
        crops = []
        for idx, nm in enumerate(NAMES):
            colour = 0 if 'red' in nm else 1
            reg = fr['reg'][cam][colour][used[nm][k]]
            X0, Y0 = int(round(reg['x_wtd'])), int(round(reg['y_wtd']))
            print(f"frame {fr['frame']} camera {cam} {nm:10s}: centroid ({reg['x_wtd']:.1f}, {reg['y_wtd']:.1f}), fitted LED "
                  f"({pr[idx][0]:.1f}, {pr[idx][1]:.1f}), {np.hypot(pr[idx][0] - reg['x_wtd'], pr[idx][1] - reg['y_wtd']):.2f} px apart")
            ox, oy = max(X0 - HALF, 0), max(Y0 - HALF, 0)
            big = cv2.resize(img[oy:Y0 + HALF, ox:X0 + HALF], None, fx=Z, fy=Z, interpolation=cv2.INTER_NEAREST)
            at = lambda px, py: (int(round((px - ox + 0.5) * Z)), int(round((py - oy + 0.5) * Z)))
            for r in fr['reg'][cam][colour]:
                cv2.drawMarker(big, at(r['x_wtd'], r['y_wtd']), (0, 0, 255) if colour == 0 else (255, 128, 0), cv2.MARKER_CROSS, 20, 1)
            cv2.drawMarker(big, at(reg['x_wtd'], reg['y_wtd']), (255, 255, 255), cv2.MARKER_CROSS, 50, 3)
            cv2.circle(big, at(*pr[idx]), 2 * Z, (0, 255, 0), 2)
            big = cv2.rotate(big, cv2.ROTATE_90_COUNTERCLOCKWISE)
            cv2.putText(big, f'cam {cam} {labels[nm]} ({reg["x_wtd"]:.1f}, {reg["y_wtd"]:.1f})', (8, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            crops.append(cv2.copyMakeBorder(cv2.resize(big, (2 * HALF * Z, 2 * HALF * Z)), 4, 4, 4, 4,
                                            cv2.BORDER_CONSTANT, value=(255, 255, 255)))
        rows_img.append(np.hstack(crops))
    cv2.imwrite(str(d / f'{stem}_frame0.jpg'), np.hstack(tiles))
    cv2.imwrite(str(d / f'{stem}_centroids_frame0.png'), np.vstack(rows_img))


if __name__ == '__main__':
    main()
