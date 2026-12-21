# Triangulated robot LED positions with no pose fit, for checking triangulation against tape measurements.
#   led_points.py <recording> [--level-from <robot_localize json>] [--cal ...] [--red ..] [--blue ..] [--size ..]
#                 [--epi 6] [--back-pair] [--rise 0.10] [--front-height 0.16] [--red-side right|left]
# Detection, matching and triangulation as robot_localize.py. The layout is used only to pick out the robot's LEDs;
# the reported points are the triangulated centroids themselves, in the level frame stored in --level-from.
# --back-pair  only the near (back) pair: red and blue 30 cm +-15% apart, heights within 5 cm.
# 2026-11-25 clips: --rise 0.05 --front-height 0.22. Saves <recording>/led_points.json and .csv.
import sys, json, pathlib, numpy as np
import leds, rec_any, leds_stereo as ls
import robot_localize as rl

DEFAULT_LEVEL = pathlib.Path(r'C:\Users\justi\479_led_recordings\stereo_robot_4leds_70fps_exp4000_gain9_2026-11-25_121256_1s'
                             r'\robot_localize_kabsch.json')


def main():
    args = sys.argv[1:]
    cal = rl.opt(args, '--cal', rl.ROOT / 'config' / 'calibration_2026-11-25_lens.yaml', pathlib.Path)
    tr = rl.opt(args, '--red', (0.6, 0.15), lambda v: tuple(map(float, v.split(','))))
    tb = rl.opt(args, '--blue', (0.35, 0.15), lambda v: tuple(map(float, v.split(','))))
    leds.SIZE = rl.opt(args, '--size', [3, 300], lambda v: list(map(int, v.split(','))))
    rl.EPI = rl.opt(args, '--epi', rl.EPI, float)
    level_from = rl.opt(args, '--level-from', DEFAULT_LEVEL, pathlib.Path)
    rl.set_model({'left': -1, 'right': +1}[rl.opt(args, '--red-side', 'right', str)],
                 rl.opt(args, '--front-height', 0.16, float), rl.opt(args, '--rise', 0.10, float))
    back_pair = '--back-pair' in args
    if back_pair:
        args.remove('--back-pair')
    d = pathlib.Path(args[0])
    c = rl.load_cal(cal)
    origin = c['C2'] / 2
    lj = json.load(open(level_from))
    R_lc = np.array(lj['R_level_from_cam1'])
    if not np.allclose(np.array(lj['origin_cam1']), origin, atol=1e-6):
        print('warning: the level frame file was made with a different calibration')
    f1, _ = rec_any.load(d, 'primary')
    f2, _ = rec_any.load(d, 'secondary')
    n = min(len(f1), len(f2))
    rows = []
    for k in range(n):
        reg = {}
        for cam, f in (('1', f1), ('2', f2)):
            cc, ch, bright = ls.chroma(f[k])
            reg[cam] = (leds.regions(cc, ls.red_mask(ch, bright, tr), 'red'), leds.regions(cc, ls.blue_mask(ch, bright, tb), 'blue'))
        lv = lambda ms: [(i, j, (X - origin) @ R_lc.T, e) for i, j, X, e in ms]
        red = lv(rl.match(c, ls.xy(reg['1'][0]), ls.xy(reg['2'][0])))
        blue = lv(rl.match(c, ls.xy(reg['1'][1]), ls.xy(reg['2'][1])))
        if back_pair:
            best = None
            for r in red:
                for b in blue:
                    dd, dy = np.linalg.norm(r[2] - b[2]), abs(r[2][1] - b[2][1])
                    if abs(dd - rl.W_LAT) <= 0.15 * rl.W_LAT and dy <= 0.05:
                        if best is None or abs(dd - rl.W_LAT) < best[0]:
                            best = (abs(dd - rl.W_LAT), dict(back_red=r, back_blue=b))
            if best is None:
                print(f'frame {k}: back pair not found ({len(red)} red, {len(blue)} blue matches)')
                continue
            used, names = best[1], ['back_red', 'back_blue']
        else:
            fit = rl.best_robot(red, blue, rl.fit_free, np.array([0, 1.0, 0]))   # only to pick the 4 LEDs and their order
            if fit is None:
                print(f'frame {k}: robot LEDs not found ({len(red)} red, {len(blue)} blue matches)')
                continue
            used, names = fit[4], rl.NAMES
        row = dict(frame=k)
        for nm in names:
            i, j, X, e = used[nm]
            colour = 0 if 'red' in nm else 1
            r1, r2 = reg['1'][colour][i], reg['2'][colour][j]
            row[nm] = dict(xyz=X.tolist(), epi_px=e, px1=[r1['x_wtd'], r1['y_wtd']], px2=[r2['x_wtd'], r2['y_wtd']])
        rows.append(row)
    if not rows:
        sys.exit('robot LEDs not found in any frame')

    print(f"{d.name}: robot LEDs found in {len(rows)}/{n} frames; calibration {cal.name}; level frame from {level_from.parent.name}")
    print("coordinates from the midpoint between the cameras: x lateral (+ right), y vertical (+ down), z level depth (m)")
    out = {}
    names = [nm for nm in rl.NAMES if nm in rows[0]]
    for nm in names:
        P = np.array([r[nm]['xyz'] for r in rows])
        m, s = P.mean(0), P.std(0)
        e = np.mean([r[nm]['epi_px'] for r in rows])
        p1 = np.mean([r[nm]['px1'] for r in rows], 0); p2 = np.mean([r[nm]['px2'] for r in rows], 0)
        out[nm] = dict(mean=m.tolist(), std=s.tolist(), epi_px=float(e), px1=p1.tolist(), px2=p2.tolist())
        print(f"  {nm:10s} x {m[0]:+.4f}  y {m[1]:+.4f}  z {m[2]:.4f}   (std mm {1000 * s[0]:.2f} {1000 * s[1]:.2f} {1000 * s[2]:.2f}; "
              f"epipolar {e:.2f} px; camera 1 ({p1[0]:.1f}, {p1[1]:.1f}), camera 2 ({p2[0]:.1f}, {p2[1]:.1f}))")
    for side in ('front', 'back'):
        if f'{side}_red' not in out:
            continue
        pr, pb = np.array(out[f'{side}_red']['mean']), np.array(out[f'{side}_blue']['mean'])
        print(f"{side} pair: red to blue {100 * np.linalg.norm(pr - pb):.1f} cm; mean depth z {(pr[2] + pb[2]) / 2:.4f} m; "
              f"mean height {-(pr[1] + pb[1]) / 2:+.4f} m above the cameras' midpoint")
    json.dump(dict(recording=d.name, calibration=str(cal), level_from=str(level_from), R_level_from_cam1=R_lc.tolist(),
                   leds=out, frames=rows), open(d / 'led_points.json', 'w'), indent=1)
    with open(d / 'led_points.csv', 'w') as fh:
        fh.write('frame,' + ','.join(f'{nm}_{a}' for nm in names for a in 'xyz') + '\n')
        for r in rows:
            fh.write(f"{r['frame']}," + ','.join(f'{v:.6g}' for nm in names for v in r[nm]['xyz']) + '\n')


if __name__ == '__main__':
    main()
