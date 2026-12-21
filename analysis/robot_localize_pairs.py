# Robot x, z and heading from any 2-4 LEDs seen by both cameras (occlusion test), robot flat on the floor.
#   robot_localize_pairs.py <out_dir> <recording for the level frame> [<recording> ...] [--rise 0.10]
#                           [--front-height 0.16] [--red-side right|left]
# Layout and axes as robot_localize.py. 2026-11-25 clips: --rise 0.05 --front-height 0.22.
# The level frame and the robot's floor height come from 4-LED fits on the first recording and are then frozen.
# LEDs are hidden (in both cameras or one) before matching; every frame is solved on its own, no prior pose.
# Candidates are gated on LED heights, pairwise floor spacing and fit residual, then
#   V1  closed-form fit in the floor plane (2D Kabsch; for 2 LEDs, the midpoint + perpendicular)
#   V2  V1 refined with each triangulated LED weighted by its inverse covariance; shared height offset as a nuisance
# Scored against robot_localize.py's 4-LED Kabsch and reproj fits (neither is ground truth).
# Saves <out_dir>/robot_localize_pairs.json.
import sys, json, itertools, pathlib, numpy as np, cv2
import robot_localize as rl, leds, leds_stereo as ls, rec_any

SIGMA_PX = 1.0       # centroid noise, px (V2 weights); the calibration's ~3 px epipolar bias is not modelled
TOL_LEN = 0.04       # m, horizontal spacing between two LEDs
TOL_REL = 0.025      # m, height of each LED about the candidate's mean height error
TOL_ONE_ROW = None   # m, mean height error, only front or only back LEDs: half the rise, set in main
TOL_MIXED = 0.06     # m, mean height error, front and back LEDs (relative heights do the labelling)
SIG_H = 0.02         # m, prior on the mean height error
AMB_CHI, AMB_M, AMB_DEG = 4.0, 0.10, 10.0   # runner-up within AMB_CHI cost but AMB_M / AMB_DEG away = ambiguous
N = ['FR', 'FB', 'BR', 'BB']
wrap = lambda a: (a + 180) % 360 - 180


def Ry(a):
    # rotation about the vertical (y) axis
    return np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])


def detect(d):
    # per frame, per camera: [red centroids, blue centroids] at the fixed thresholds
    f1, _ = rec_any.load(d, 'primary')
    f2, _ = rec_any.load(d, 'secondary')
    out = []
    for k in range(min(len(f1), len(f2))):
        g = []
        for f in (f1, f2):
            cc, ch, b = ls.chroma(f[k])
            g.append([ls.xy(leds.regions(cc, ls.red_mask(ch, b, (.6, .15)), 'red')),
                      ls.xy(leds.regions(cc, ls.blue_mask(ch, b, (.35, .15)), 'blue'))])
        out.append(g)
    return out


def tri(c, p, q):
    # one pixel pair (camera 1, camera 2) -> 3D point in camera 1's frame
    u = cv2.undistortPoints(np.array(p, float).reshape(1, 1, 2), c['M1'], c['D1']).reshape(2, 1)
    v = cv2.undistortPoints(np.array(q, float).reshape(1, 1, 2), c['M2'], c['D2']).reshape(2, 1)
    X = cv2.triangulatePoints(c['P1'], c['P2'], u, v)
    return (X[:3] / X[3]).ravel()


def cov(c, L, p, q):
    # 3x3 covariance of a triangulated LED in the level frame: J J^T SIGMA_PX^2, J by central differences
    v = np.r_[p, q].astype(float)
    J = np.empty((3, 4))
    for k in range(4):
        e = np.zeros(4); e[k] = .5
        J[:, k] = tri(c, (v + e)[:2], (v + e)[2:]) - tri(c, (v - e)[:2], (v - e)[2:])
    J = L @ J
    return J @ J.T * SIGMA_PX ** 2 + np.eye(3) * 1e-8


def residual(P, Q, a, x, z, dy):
    # triangulated minus posed layout for heading a, floor position x, z and height offset dy
    return Q - (P @ Ry(a).T + np.array([x, dy, z]))


def v1(P, Q):
    # closed-form heading and position in the floor plane (2D Kabsch)
    R = rl._yaw(P, Q)
    t = Q.mean(0) - R @ P.mean(0)
    return np.arctan2(R[0, 2], R[2, 2]), t[0], t[2], t[1]


def cost(P, Q, Wi, s, y0):
    # covariance-weighted squared error (Mahalanobis) plus the height-offset prior
    r = residual(P, Q, *s)
    return float(np.einsum('ni,nij,nj', r, Wi, r) + ((s[3] - y0) / SIG_H) ** 2)


def v2(P, Q, Wi, s, y0):
    # Levenberg-Marquardt on cost from V1's start; returns the pose and the std of heading, x, z
    s = np.array(s, float)
    Lw = [np.linalg.cholesky(w).T for w in Wi]
    f = lambda s: np.r_[np.concatenate([l @ r for l, r in zip(Lw, residual(P, Q, *s))]), (s[3] - y0) / SIG_H]
    r, lam = f(s), 1e-3
    for _ in range(50):
        J = np.array([(f(s + 1e-6 * e) - r) / 1e-6 for e in np.eye(4)]).T
        A = J.T @ J
        st = -np.linalg.solve(A + lam * np.diag(np.diag(A)), J.T @ r)
        n = f(s + st)
        if n @ n < r @ r:
            s, r, lam = s + st, n, lam / 10
            if abs(st).max() < 1e-9: break
        else:
            lam *= 10
            if lam > 1e8: break
    return tuple(s), np.sqrt(np.diag(np.linalg.inv(A))[:3])


def localize(c, L, P, y0, red, blue, frame):
    # best candidate using as many LEDs as possible (4, then 3, then 2); red, blue: (i, j, X level frame) matches.
    # Returns ('ok' | 'ambiguous' | 'none', (cost, LED subset, matches, V1 pose, V2 pose, V2 std))
    pool = []
    for k in range(4):
        pool.append([m for m in (blue if k % 2 else red) if abs(m[2][1] - (P[k][1] + y0)) < TOL_MIXED + TOL_REL])
    okpair = {}
    D = np.hypot(*(P[:, None] - P[None])[..., [0, 2]].transpose(2, 0, 1))
    def good(k, a, l, b):
        key = (k, a[0], a[1], l, b[0], b[1])
        if key not in okpair:
            okpair[key] = not (k % 2 == l % 2 and (a[0] == b[0] or a[1] == b[1])) and \
                abs(np.hypot(*(a[2] - b[2])[[0, 2]]) - D[k, l]) < TOL_LEN
        return okpair[key]
    C = {}
    def W(k, m):
        key = (k % 2, m[0], m[1])
        if key not in C:
            C[key] = np.linalg.inv(cov(c, L, frame[0][k % 2][m[0]], frame[1][k % 2][m[1]]))
        return C[key]
    for n in (4, 3, 2):
        cand = []
        for S in itertools.combinations(range(4), n):
            part = [()]
            for q, k in enumerate(S):
                part = [p + (m,) for p in part for m in pool[k] if all(good(S[a], p[a], k, m) for a in range(q))]
            for ms in part:
                Ps, Q = P[list(S)], np.array([m[2] for m in ms])
                dev = Q[:, 1] - Ps[:, 1] - y0
                one = max(S) < 2 or min(S) >= 2
                if abs(dev.mean()) > (TOL_ONE_ROW if one else TOL_MIXED) or abs(dev - dev.mean()).max() > TOL_REL:
                    continue
                s = v1(Ps, Q)
                if n > 2 and np.hypot(*residual(Ps, Q, *s)[:, [0, 2]].T).max() > TOL_LEN:
                    continue
                Wi = np.array([W(k, m) for k, m in zip(S, ms)])
                s2, sd = v2(Ps, Q, Wi, s, y0)
                cand.append((cost(Ps, Q, Wi, s2, y0), S, ms, s, s2, sd))
        if cand:
            cand.sort(key=lambda q: q[0])
            b = cand[0]
            amb = any(q[0] - b[0] < AMB_CHI and (np.hypot(q[4][1] - b[4][1], q[4][2] - b[4][2]) > AMB_M or
                      abs(wrap(np.degrees(q[4][0] - b[4][0]))) > AMB_DEG) for q in cand[1:])
            return ('ambiguous' if amb else 'ok'), b
    return 'none', None


def main():
    global TOL_ONE_ROW
    args = sys.argv[1:]
    rise = rl.opt(args, '--rise', 0.10, float)
    front_h = rl.opt(args, '--front-height', 0.16, float)
    red_side = {'left': -1, 'right': +1}[rl.opt(args, '--red-side', 'right', str)]
    TOL_ONE_ROW = rise / 2
    out = pathlib.Path(args[0]); out.mkdir(parents=True, exist_ok=True)
    recs = [pathlib.Path(a) for a in args[1:]]
    leds.SIZE = [3, 300]; rl.EPI = 6.0
    rl.set_model(red_side, front_h, rise)
    print(f"layout: red on the robot's {'right' if red_side > 0 else 'left'}, front pair {rise} m higher, "
          f"front LEDs {front_h} m up; heading 0 = facing away from the cameras")
    P = np.array([rl.MODEL[n] for n in rl.NAMES])
    c = rl.load_cal(rl.ROOT / 'config' / 'calibration_2026-11-25_lens.yaml')
    O = c['C2'] / 2
    cases = [S for n in (4, 3, 2) for S in itertools.combinations(range(4), n)]
    L = y0 = None
    summary = {}
    for d in recs:
        fr = detect(d)
        M = [[rl.match(c, g[0][k], g[1][k]) for k in (0, 1)] for g in fr]
        if L is None:
            fits = [rl.best_robot(m[0], m[1], rl.fit_free, rl.DOWN_PRIOR) for m in M]
            L = rl.level_from_down(np.mean([f[1][:, 1] for f in fits if f], 0))
            y0 = float(np.mean([((f[2] - O) @ L.T)[1] for f in fits if f]))
            print(f'frozen: robot origin {y0:.4f} m below the cameras, from {d.name}')
        lv = [[[(i, j, (X - O) @ L.T, e) for i, j, X, e in q] for q in m] for m in M]
        # reference: free fit of 4, matches within 15 cm of the LED heights (looser than the algorithm's own gates)
        ref = []
        for g, m, q in zip(fr, M, lv):
            near = [[a for a in k if -.15 < a[2][1] - y0 - P[:, 1].min() and a[2][1] - y0 - P[:, 1].max() < .15] for k in q]
            f = rl.best_robot(near[0], near[1], rl.fit_free, np.array([0, 1., 0]))
            if f is None or f[0] > .03:
                ref.append(None); continue
            u = [f[4][n] for n in rl.NAMES]
            o1 = np.array([g[0][k % 2][u[k][0]] for k in range(4)]); o2 = np.array([g[1][k % 2][u[k][1]] for k in range(4)])
            Rc, tc, _ = rl.fit_reproj(c, P, L.T @ f[1], L.T @ f[2] + O, o1, o2)
            Ri, ti = L @ Rc, L @ (tc - O)
            h = lambda R: np.degrees(np.arctan2(R[0, 2], R[2, 2]))
            tilt = lambda R: np.degrees(np.arccos(np.clip(R[1, 1], -1, 1)))
            ref.append(dict(u=u, kab=(f[2][0], f[2][2], h(f[1])), img=(ti[0], ti[2], h(Ri)), dy=f[2][1] - y0,
                            tilt=tilt(f[1]), rms=f[0]))
        good = [r for r in ref if r]
        tag = d.name
        print(f'\n=== {tag}: {len(good)}/{len(fr)} frames with a 4-LED reference')
        if not good: continue
        g = lambda k: np.array([r[k] for r in good])
        kab = np.array([r['kab'] for r in good])
        print(f"  4-LED check: height error mean {1000*g('dy').mean():+.1f} max|{1000*abs(g('dy')).max():.1f}| mm; tilt off level "
              f"median {np.median(g('tilt')):.2f} max {g('tilt').max():.2f} deg; rms median {1000*np.median(g('rms')):.1f} mm")
        print(f"  range x {kab[:,0].min():.2f}..{kab[:,0].max():.2f}  z {kab[:,1].min():.2f}..{kab[:,1].max():.2f}  heading (facing away = 0) "
              f"{wrap(kab[:,2]).min():.1f}..{wrap(kab[:,2]).max():.1f}")
        print('  hide  visible       ok  partial wrong ambig none  of | V1 vs Kabsch: xz mm med/p95  head med/p95 | V1 vs image | V2 vs Kabsch | V2 vs image')
        rows = []
        for S in cases:
            for hide in (('both', 'cam1', 'cam2') if len(S) < 4 else ('-',)):
                cnt = dict(ok=0, partial=0, wrong=0, ambiguous=0, none=0); E = {k: [] for k in ('1k', '1i', '2k', '2i')}; WR = []
                for k, r in enumerate(ref):
                    if r is None: continue
                    pools = []
                    for col in (0, 1):
                        hid = [r['u'][l] for l in range(4) if l not in S and l % 2 == col]
                        b1 = {h[0] for h in hid} if hide in ('both', 'cam1') else set()
                        b2 = {h[1] for h in hid} if hide in ('both', 'cam2') else set()
                        pools.append([m for m in lv[k][col] if m[0] not in b1 and m[1] not in b2])
                    st, b = localize(c, L, P, y0, pools[0], pools[1], fr[k])
                    if st == 'ok':
                        hit = [(m[0], m[1]) == tuple(r['u'][l][:2]) for l, m in zip(b[1], b[2])]
                        st = 'wrong' if not all(hit) else ('ok' if len(b[1]) == len(S) else 'partial')
                    cnt[st] += 1
                    if st in ('ok', 'partial', 'wrong'):
                        err = lambda s, t: (1000 * np.hypot(s[1] - t[0], s[2] - t[1]), abs(wrap(np.degrees(s[0]) - t[2])))
                        if st == 'wrong': WR.append(err(b[4], r['kab']))
                        else:
                            for q, s in (('1', b[3]), ('2', b[4])):
                                E[q + 'k'].append(err(s, r['kab'])); E[q + 'i'].append(err(s, r['img']))
                fm = lambda e: ('%6.1f/%6.1f %5.2f/%5.2f' % (*np.percentile(np.array(e)[:, 0], [50, 95]), *np.percentile(np.array(e)[:, 1], [50, 95]))) if e else ' ' * 25
                name = '+'.join(N[q] for q in S)
                print(f"  {hide:5s} {name:12s} " + ' '.join(f'{v:5d}' for v in cnt.values()) + f' {len(good):4d} | ' + ' | '.join(fm(E[q]) for q in ('1k', '1i', '2k', '2i'))
                      + (f'  wrong: xz med {np.median(np.array(WR)[:,0]):.0f} mm' if WR else ''), flush=True)
                rows.append(dict(hide=hide, visible=name, **cnt, frames=len(good), errors={q: np.array(v).tolist() for q, v in E.items()}, wrong_err=np.array(WR).tolist()))
        summary[tag] = rows
        json.dump(summary, open(out / 'robot_localize_pairs.json', 'w'))


if __name__ == '__main__':
    main()
