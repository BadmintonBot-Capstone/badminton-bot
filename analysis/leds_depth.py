# 3D position of the red and blue LED in the 2026-11-13 diffused stereo clips (side-by-side rig, no robot model).
#   leds_depth.py <recording or folder> [...] [--jobs 4] [--row-gate 2]
# Needs leds_stereo.json (its thresholds); labels/leds.csv only for reporting. Per frame: the spacing filter picks
# the pair in each camera, core centroids are rectified (flight_common, calibration_before_2026-11-25.yaml), dropped
# when their rows differ by more than --row-gate px, and triangulated. Origin midway between the cameras, x right,
# y down, z out, metres.
# Reports each LED's mean xyz and depth jitter; per pair the 3D red-blue distance (36 cm) and the distance from the
# origin to the LED line (tape: 4.68 m). Saves <recording>/leds_depth.json and <first folder>/leds_depth_summary.csv.
import sys, json, pathlib, numpy as np
from concurrent.futures import ProcessPoolExecutor
import leds, rec_any, led_label, leds_stereo as ls, flight_common as fc

ROW_GATE = 2.0


def perp(a, b):
    # distance from the origin to the line through a and b
    return float(np.linalg.norm(np.cross(a, b)) / np.linalg.norm(b - a))


def analyse(d, row_gate):
    d = pathlib.Path(d)
    if not (d / 'leds_stereo.json').exists():
        return dict(recording=d.name, error='no leds_stereo.json (run leds_stereo.py first)')
    s = json.load(open(d / 'leds_stereo.json'))['search']
    tr, tb = (s['red']['r_min'], s['red']['b_max']), (s['blue']['b_min'], s['blue']['r_max'])
    lab = led_label.load_labels(d)
    c = fc.load_cal()
    D = ls.expected_spacing()
    frames = {cam: rec_any.load(d, cam)[0] for cam in fc.CAMS}
    n = min(len(f) for f in frames.values())

    pts = {led: [] for led in ('red', 'blue')}   # per frame with a 3D point: x y z, row difference, picked the labelled LED
    pairs3d, perp3d, perpxz, no_pair, gated = [], [], [], 0, {'red': 0, 'blue': 0}
    for i in range(n):
        sel = {}
        for k, cam in enumerate(fc.CAMS):
            cc, ch, bright = ls.chroma(frames[cam][i])
            R, B = leds.regions(cc, ls.red_mask(ch, bright, tr), 'red'), leds.regions(cc, ls.blue_mask(ch, bright, tb), 'blue')
            pp = ls.pick_pair(ls.xy(R), ls.xy(B), D[cam])
            if pp is None:
                break
            sel[cam] = dict(red=R[pp[0]], blue=B[pp[1]])
        if len(sel) < 2:
            no_pair += 1
            continue
        P = {}
        for led in ('red', 'blue'):
            q = {cam: fc.rect(np.array([sel[cam][led]['x_core'], sel[cam][led]['y_core']]), c, k + 1)[0] for k, cam in enumerate(fc.CAMS)}
            dy = q['primary'][1] - q['secondary'][1]
            if abs(dy) > row_gate:
                gated[led] += 1
                continue
            X = fc.tri(np.array([q['primary'][0], q['primary'][1], q['primary'][0] - q['secondary'][0]]), c)
            X = X - np.array([c['B'] / 2, 0, 0])
            right = all(ls.near((sel[cam][led]['x_wtd'], sel[cam][led]['y_wtd']), lab[(cam, led)]) for cam in fc.CAMS) if lab else None
            pts[led].append((*X, dy, right))
            P[led] = X
        if len(P) == 2:
            pairs3d.append(float(np.linalg.norm(P['blue'] - P['red'])))
            perp3d.append(perp(P['red'], P['blue']))
            perpxz.append(perp(P['red'] * [1, 0, 1], P['blue'] * [1, 0, 1]))

    out = dict(recording=d.name, frames=n, no_pair=no_pair, row_gate=row_gate, baseline_m=float(c['B']), f_px=float(c['f']), leds={})
    for led, v in pts.items():
        a = np.array([p[:4] for p in v]).reshape(-1, 4)
        ok = [p[4] for p in v]
        out['leds'][led] = dict(frames=len(v), gated=gated[led], not_labelled_led=int(sum(1 for o in ok if o is False)),
                                mean_xyz=a[:, :3].mean(0).tolist() if len(a) else None,
                                z_std=float(a[:, 2].std()) if len(a) else None,
                                row_diff=float(a[:, 3].mean()) if len(a) else None)
        # the same from the hand labels, for reference (labels sit on a 2 px grid)
        if lab:
            q = [fc.rect(np.array(lab[(cam, led)]), c, k + 1)[0] for k, cam in enumerate(fc.CAMS)]
            X = fc.tri(np.array([q[0][0], q[0][1], q[0][0] - q[1][0]]), c) - np.array([c['B'] / 2, 0, 0])
            out['leds'][led]['label_xyz'] = X.tolist()
    out['pair'] = dict(frames=len(pairs3d), dist_mean=float(np.mean(pairs3d)) if pairs3d else None,
                       dist_std=float(np.std(pairs3d)) if pairs3d else None,
                       perp_3d=float(np.mean(perp3d)) if perp3d else None, perp_xz=float(np.mean(perpxz)) if perpxz else None)
    json.dump(out, open(d / 'leds_depth.json', 'w'), indent=1)
    return out


def main():
    args, jobs, row_gate = sys.argv[1:], 4, ROW_GATE
    for opt in ('--jobs', '--row-gate'):
        if opt in args:
            i = args.index(opt); v = args[i + 1]; del args[i:i + 2]
            if opt == '--jobs': jobs = int(v)
            else: row_gate = float(v)
    recs = led_label.recordings(args)
    with ProcessPoolExecutor(jobs) as ex:
        results = list(ex.map(analyse, recs, [row_gate] * len(recs)))

    print(f'\nper LED: origin midway between the cameras, x right, y down, z out, metres; row gate {row_gate} px')
    print(f"{'recording':52s} led  frames  gated  wrong     x        y        z      z std mm  row diff px  |  label z")
    rows = []
    for r in results:
        if 'error' in r:
            print(f"{r['recording']:52s} {r['error']}"); continue
        for led, v in r['leds'].items():
            xyz = v['mean_xyz'] or [np.nan] * 3
            lz = v.get('label_xyz', [np.nan] * 3)[2]
            print(f"{r['recording']:52s} {led:4s} {v['frames']:5d}  {v['gated']:5d}  {v['not_labelled_led']:5d}  {xyz[0]:+.4f}  {xyz[1]:+.4f}  {xyz[2]:.4f}"
                  f"   {1000 * (v['z_std'] or np.nan):6.2f}     {v['row_diff'] if v['row_diff'] is not None else np.nan:+6.2f}    |  {lz:.4f}")
            rows.append(dict(recording=r['recording'], led=led, frames=v['frames'], gated=v['gated'], wrong=v['not_labelled_led'],
                             x=xyz[0], y=xyz[1], z=xyz[2], z_std=v['z_std'], row_diff=v['row_diff'], label_z=lz,
                             pair_frames=r['pair']['frames'], pair_dist=r['pair']['dist_mean'], pair_dist_std=r['pair']['dist_std'],
                             perp_3d=r['pair']['perp_3d'], perp_xz=r['pair']['perp_xz'], no_pair=r['no_pair']))
    print('\npair: red to blue 3D distance (36 cm on the rig), perpendicular distance from the origin to the LED line (tape: ~4.68 m)')
    print(f"{'recording':52s} frames  dist cm  std mm   perp 3D m  perp x-z m")
    for r in results:
        if 'error' in r:
            continue
        p = r['pair']
        f = lambda v, s: '-' if v is None else s.format(v)
        print(f"{r['recording']:52s} {p['frames']:6d}  {f(p['dist_mean'] and 100 * p['dist_mean'], '{:7.3f}')}  {f(p['dist_std'] and 1000 * p['dist_std'], '{:6.2f}')}"
              f"   {f(p['perp_3d'], '{:8.4f}')}   {f(p['perp_xz'], '{:8.4f}')}")
    if rows:
        out = pathlib.Path(args[0]) / 'leds_depth_summary.csv'
        with open(out, 'w') as fh:
            fh.write(','.join(rows[0]) + '\n')
            for row in rows:
                fh.write(','.join('' if v is None else (f'{v:.6g}' if isinstance(v, float) else str(v)) for v in row.values()) + '\n')
        print(f'\nsaved {out}')


if __name__ == '__main__':
    main()
