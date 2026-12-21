# Colour thresholds and centroid accuracy on hand-labelled stereo clips (one red + one blue LED, 36 cm apart, 4.68 m).
#   leds_stereo.py <recording or folder> [...] [--step 5] [--jobs 4] [--reuse-thresholds]
# Needs labels/leds.csv (led_label.py). Also the home of helpers other scripts import: chroma, red_mask, blue_mask,
# xy, pick_pair (the 36 cm spacing filter).
# 1. Grid search over red and blue thresholds on every --step'th frame: keep the combinations whose spacing filter
#    picks the labelled pair on every frame, then the fewest false regions, then the least jitter.
#    --reuse-thresholds takes them from an earlier leds_stereo.json instead.
# 2. Every frame at those thresholds, closing on and off: LEDs found, centroid error to the label (unw / wtd / core),
#    jitter, clipping, red-blue distance.
# Saves <recording>/leds_stereo.json and <first folder>/leds_stereo_summary.csv.
import sys, json, pathlib, itertools, numpy as np, cv2
from concurrent.futures import ProcessPoolExecutor
import leds, rec_any, led_label

SPACING_M, DIST_M, TOL_D, TOL_ROW, MATCH = 0.36, 4.68, 0.15, 0.25, 8.0
RED_GRID = list(itertools.product([0.45, 0.50, 0.55, 0.60, 0.65, 0.70, 0.75, 0.80], [0.05, 0.10, 0.15, 0.20]))   # r_min, b_max
BLUE_GRID = list(itertools.product([0.35, 0.40, 0.45, 0.50, 0.55, 0.60, 0.65, 0.70], [0.10, 0.15, 0.20, 0.25]))  # b_min, r_max
CAL = pathlib.Path(__file__).resolve().parent.parent / 'config' / 'calibration.yaml'


def expected_spacing():
    fs = cv2.FileStorage(str(CAL), cv2.FILE_STORAGE_READ)
    return {cam: fs.getNode(k).mat()[0, 0] * SPACING_M / DIST_M for cam, k in (('primary', 'M1'), ('secondary', 'M2'))}


def chroma(frame):
    c = leds.rgb2(frame)
    return c, c / (c.sum(2, keepdims=True) + 1e-6), c.max(2) > leds.FLOOR


def red_mask(ch, bright, t):
    return bright & (ch[..., 0] >= t[0]) & (ch[..., 2] <= t[1])


def blue_mask(ch, bright, t):
    return bright & (ch[..., 2] >= t[0]) & (ch[..., 0] <= t[1])


def xy(regs, kind='wtd'):
    return np.array([(r[f'x_{kind}'], r[f'y_{kind}']) for r in regs]).reshape(-1, 2)


def pick_pair(red, blue, D):
    # index of the red and blue region the spacing filter picks, or None
    if not len(red) or not len(blue):
        return None
    d = blue[None, :, :] - red[:, None, :]
    dist, dy = np.hypot(d[..., 0], d[..., 1]), np.abs(d[..., 1])
    ok = (np.abs(dist - D) <= TOL_D * D) & (dy <= TOL_ROW * D)
    if not ok.any():
        return None
    cost = np.where(ok, np.abs(dist - D), np.inf)
    return np.unravel_index(cost.argmin(), cost.shape)


def near(p, label):
    return np.hypot(p[0] - label[0], p[1] - label[1]) <= MATCH


def search(f, cam, lab, D, step):
    # per searched frame: centroids of every red region for each red threshold, and of every blue one for each blue
    rows = []
    for i in range(0, len(f), step):
        c, ch, bright = chroma(f[i])
        rows.append(([xy(leds.regions(c, red_mask(ch, bright, t), 'red')) for t in RED_GRID],
                     [xy(leds.regions(c, blue_mask(ch, bright, t), 'blue')) for t in BLUE_GRID]))
    lr, lb = lab[(cam, 'red')], lab[(cam, 'blue')]
    nr, nb = len(RED_GRID), len(BLUE_GRID)
    right = np.zeros((nr, nb, len(rows)), bool)
    false_r, false_b = np.zeros((nr, len(rows))), np.zeros((nb, len(rows)))
    pos_r, pos_b = np.full((nr, len(rows), 2), np.nan), np.full((nb, len(rows), 2), np.nan)
    for k, (reds, blues) in enumerate(rows):
        for a, R in enumerate(reds):
            hit = [j for j, p in enumerate(R) if near(p, lr)]
            false_r[a, k] = len(R) - (1 if hit else 0)
            if hit: pos_r[a, k] = R[hit[0]]
        for b, B in enumerate(blues):
            hit = [j for j, p in enumerate(B) if near(p, lb)]
            false_b[b, k] = len(B) - (1 if hit else 0)
            if hit: pos_b[b, k] = B[hit[0]]
        for a, R in enumerate(reds):
            for b, B in enumerate(blues):
                pp = pick_pair(R, B, D)
                right[a, b, k] = pp is not None and near(R[pp[0]], lr) and near(B[pp[1]], lb)
    return right, false_r, false_b, pos_r, pos_b


def jitter(p):
    p = p[~np.isnan(p[:, 0])]
    return float(np.hypot(*p.std(0))) if len(p) > 1 else float('nan')


def analyse(d, step, reuse=False):
    d = pathlib.Path(d)
    lab = led_label.load_labels(d)
    missing = [k for k in itertools.product(('primary', 'secondary'), ('red', 'blue')) if k not in lab]
    if missing:
        return dict(recording=d.name, error=f'missing labels: {missing}')
    D = expected_spacing()
    fx = {cam: D[cam] * DIST_M / SPACING_M for cam in D}
    frames = {cam: rec_any.load(d, cam)[0] for cam in D}

    if reuse and (d / 'leds_stereo.json').exists():
        search_out = json.load(open(d / 'leds_stereo.json'))['search']
        tr = (search_out['red']['r_min'], search_out['red']['b_max'])
        tb = (search_out['blue']['b_min'], search_out['blue']['r_max'])
    else:
        search_out, tr, tb = threshold_search(frames, lab, D, step)

    # 2. every frame at the chosen thresholds, with and without the closing
    out = dict(recording=d.name, expected_spacing_px={c: float(D[c]) for c in D}, search=search_out, cameras={})
    for cam, f in frames.items():
        out['cameras'][cam] = evaluate(f, cam, lab, D[cam], fx[cam], tr, tb)
    json.dump(out, open(d / 'leds_stereo.json', 'w'), indent=1)
    return out


def threshold_search(frames, lab, D, step):
    # 1. threshold search, both cameras together
    res = {cam: search(frames[cam], cam, lab, D[cam], step) for cam in D}
    right = np.concatenate([res[c][0] for c in D], axis=2)
    false_r = np.concatenate([res[c][1] for c in D], axis=1).mean(1)
    false_b = np.concatenate([res[c][2] for c in D], axis=1).mean(1)
    jit_r = np.array([sum(jitter(res[c][3][a]) for c in D) for a in range(len(RED_GRID))])
    jit_b = np.array([sum(jitter(res[c][4][b]) for c in D) for b in range(len(BLUE_GRID))])
    rate = right.mean(2)
    best = rate.max()
    cand = [(false_r[a] + false_b[b], np.nan_to_num(jit_r[a] + jit_b[b], nan=1e9), a, b)
            for a, b in zip(*np.nonzero(rate >= best - 1e-9))]
    _, _, a, b = min(cand)
    tr, tb = RED_GRID[a], BLUE_GRID[b]
    search_out = dict(step=step, frames_searched=int(right.shape[2]), right_rate=float(best),
                      combos_right_everywhere=int((rate >= 1 - 1e-9).sum()), combos=int(rate.size),
                      red=dict(r_min=tr[0], b_max=tr[1], false_per_frame=float(false_r[a]),
                               at_grid_edge=tr[0] in (RED_GRID[0][0], RED_GRID[-1][0]) or tr[1] in (0.05, 0.20)),
                      blue=dict(b_min=tb[0], r_max=tb[1], false_per_frame=float(false_b[b]),
                                at_grid_edge=tb[0] in (BLUE_GRID[0][0], BLUE_GRID[-1][0]) or tb[1] in (0.10, 0.25)))
    return search_out, tr, tb


KINDS = ('unw', 'wtd', 'core')


def evaluate(f, cam, lab, D, fx, tr, tb):
    # every frame of one camera, with and without the closing
    acc = {(led, mode): dict(found=0, unw=[], wtd=[], core=[], core_used=[], area=[], clipped=[], white=[], peak=[])
           for led in ('red', 'blue') for mode in ('closed', 'open')}
    pair = {mode: dict(right=0, wrong=0, none=0) for mode in ('closed', 'open')}
    both = {led: [] for led in ('red', 'blue')}   # offset between modes, frames where both modes found the LED
    dist = {mode: {k: [] for k in KINDS} for mode in ('closed', 'open')}   # red to blue, frames with the right pair
    for i in range(len(f)):
        c, ch, bright = chroma(f[i])
        mr, mb = red_mask(ch, bright, tr), blue_mask(ch, bright, tb)
        got = {}
        for mode in ('closed', 'open'):
            R, B = leds.regions(c, mr, 'red', mode == 'closed'), leds.regions(c, mb, 'blue', mode == 'closed')
            pp = pick_pair(xy(R), xy(B), D)
            if pp is None:
                pair[mode]['none'] += 1
                continue
            sel = dict(red=R[pp[0]], blue=B[pp[1]])
            ok = {led: near((sel[led]['x_wtd'], sel[led]['y_wtd']), lab[(cam, led)]) for led in sel}
            pair[mode]['right' if all(ok.values()) else 'wrong'] += 1
            if all(ok.values()):
                for k in KINDS:
                    dist[mode][k].append(np.hypot(sel['blue'][f'x_{k}'] - sel['red'][f'x_{k}'], sel['blue'][f'y_{k}'] - sel['red'][f'y_{k}']))
            for led, r in sel.items():
                if not ok[led]:
                    continue
                A, L = acc[(led, mode)], lab[(cam, led)]
                A['found'] += 1
                for k in KINDS:
                    A[k].append((r[f'x_{k}'], r[f'y_{k}']))
                A['area'].append(r['area']); A['clipped'].append(r['clipped']); A['white'].append(r['white']); A['peak'].append(r['peak'])
                A['core_used'].append(r['core_used'])
                got[(led, mode)] = r
        for led in ('red', 'blue'):
            if (led, 'closed') in got and (led, 'open') in got:
                g, o = got[(led, 'closed')], got[(led, 'open')]
                both[led].append(tuple(np.hypot(g[f'x_{k}'] - o[f'x_{k}'], g[f'y_{k}'] - o[f'y_{k}']) for k in KINDS))
    lr, lb = np.array(lab[(cam, 'red')]), np.array(lab[(cam, 'blue')])
    label_px = float(np.hypot(*(lb - lr)))
    cam_out = dict(frames=len(f), pairs=pair, leds={},
                   distance=dict(label_px=label_px, label_cm=label_px * DIST_M / fx * 100, fx=float(fx),
                                 **{mode: {k: dict(frames=len(v), mean_px=float(np.mean(v)) if v else None,
                                                   std_px=float(np.std(v)) if v else None,
                                                   mean_cm=float(np.mean(v)) * DIST_M / fx * 100 if v else None)
                                           for k, v in dist[mode].items()} for mode in dist}))
    for led in ('red', 'blue'):
        L = np.array(lab[(cam, led)])
        led_out = dict(label=L.tolist())
        for mode in ('closed', 'open'):
            A = acc[(led, mode)]
            e = {}
            for kind in KINDS:
                p = np.array(A[kind]).reshape(-1, 2)
                err = np.hypot(*(p - L).T) if len(p) else np.array([])
                e[kind] = dict(mean_err=float(err.mean()) if len(err) else None, median_err=float(np.median(err)) if len(err) else None,
                               mean_xy=p.mean(0).tolist() if len(p) else None, jitter=jitter(p) if len(p) else None)
            led_out[mode] = dict(found=A['found'], **e, core_used=float(np.mean(A['core_used'])) if A['core_used'] else None,
                                 area=float(np.median(A['area'])) if A['area'] else None,
                                 clipped=float(np.mean(A['clipped'])) if A['clipped'] else None,
                                 white=float(np.mean(A['white'])) if A['white'] else None,
                                 peak=np.max(A['peak'], 0).tolist() if A['peak'] else None)
        o = np.array(both[led]).reshape(-1, len(KINDS))
        led_out['offset_closed_vs_open'] = dict(frames=len(o), **{k: float(o[:, j].mean()) if len(o) else None for j, k in enumerate(KINDS)})
        cam_out['leds'][led] = led_out
    return cam_out


def fmt(v, f='{:.2f}'):
    return '-' if v is None else f.format(v)


def main():
    args, step, jobs = sys.argv[1:], 5, 4
    reuse = '--reuse-thresholds' in args
    if reuse:
        args.remove('--reuse-thresholds')
    for opt in ('--step', '--jobs'):
        if opt in args:
            i = args.index(opt); v = int(args[i + 1]); del args[i:i + 2]
            step, jobs = (v, jobs) if opt == '--step' else (step, v)
    recs = led_label.recordings(args)
    with ProcessPoolExecutor(jobs) as ex:
        results = list(ex.map(analyse, recs, [step] * len(recs), [reuse] * len(recs)))

    rows = []
    print('\nthresholds' + (' (from the earlier search)' if reuse else f' (searched on every {step}th frame of both cameras)'))
    print(f"{'recording':52s} right  red r>= b<=  false  blue b>= r<=  false")
    for r in results:
        if 'error' in r:
            print(f"{r['recording']:52s} {r['error']}"); continue
        s = r['search']
        print(f"{r['recording']:52s} {s['right_rate']:5.0%}  {s['red']['r_min']:.2f} {s['red']['b_max']:.2f}{'*' if s['red']['at_grid_edge'] else ' '} {s['red']['false_per_frame']:5.1f}"
              f"   {s['blue']['b_min']:.2f} {s['blue']['r_max']:.2f}{'*' if s['blue']['at_grid_edge'] else ' '} {s['blue']['false_per_frame']:5.1f}")
    print('* at the edge of the searched grid\n')
    print('centroid error to the label, mean px, closing on / off: unweighted, weighted, core (attached bright core, else weighted)')
    print(f"{'recording':52s} {'camera':9s} {'led':4s} found c/o   err unw c/o   err wtd c/o   err core c/o   jit core c/o  core used  area  clipped  white")
    for r in results:
        if 'error' in r:
            continue
        for cam, co in r['cameras'].items():
            dc = co['distance']['closed']['core']
            for led, lo in co['leds'].items():
                c, o = lo['closed'], lo['open']
                print(f"{r['recording']:52s} {cam:9s} {led:4s} {c['found']:3d}/{o['found']:3d}   {fmt(c['unw']['mean_err'])}/{fmt(o['unw']['mean_err'])}"
                      f"   {fmt(c['wtd']['mean_err'])}/{fmt(o['wtd']['mean_err'])}   {fmt(c['core']['mean_err'])}/{fmt(o['core']['mean_err'])}"
                      f"    {fmt(c['core']['jitter'])}/{fmt(o['core']['jitter'])}   {fmt(c['core_used'], '{:8.0%}')}   {fmt(c['area'], '{:4.0f}')}"
                      f"  {fmt(c['clipped'])}   {fmt(c['white'])}")
                row = dict(recording=r['recording'], camera=cam, led=led, frames=co['frames'],
                           red_r_min=r['search']['red']['r_min'], red_b_max=r['search']['red']['b_max'],
                           blue_b_min=r['search']['blue']['b_min'], blue_r_max=r['search']['blue']['r_max'],
                           found_closed=c['found'], found_open=o['found'])
                for k in KINDS:
                    row.update({f'err_{k}_closed': c[k]['mean_err'], f'err_{k}_open': o[k]['mean_err'],
                                f'jit_{k}_closed': c[k]['jitter'], f'jit_{k}_open': o[k]['jitter'],
                                f'offset_{k}': lo['offset_closed_vs_open'][k]})
                row.update(core_used_closed=c['core_used'], core_used_open=o['core_used'], area=c['area'], clipped=c['clipped'], white=c['white'],
                           peak_r=c['peak'][0] if c['peak'] else None, peak_g=c['peak'][1] if c['peak'] else None,
                           peak_b=c['peak'][2] if c['peak'] else None,
                           pairs_right_closed=co['pairs']['closed']['right'], pairs_wrong_closed=co['pairs']['closed']['wrong'],
                           pairs_none_closed=co['pairs']['closed']['none'], pairs_right_open=co['pairs']['open']['right'],
                           pairs_wrong_open=co['pairs']['open']['wrong'], pairs_none_open=co['pairs']['open']['none'],
                           dist_core_frames=dc['frames'], dist_core_px=dc['mean_px'], dist_core_std_px=dc['std_px'],
                           dist_core_cm=dc['mean_cm'], dist_label_px=co['distance']['label_px'], dist_label_cm=co['distance']['label_cm'])
                rows.append(row)
    print('\nred to blue distance, closing on, right pair only, bright core centroids (and your labels); cm at 4.68 m')
    print(f"{'recording':52s} {'camera':9s} frames   mean px   std px   mean cm  |  label px  label cm")
    for r in results:
        if 'error' in r:
            continue
        for cam, co in r['cameras'].items():
            dd = co['distance']; dc = dd['closed']['core']
            print(f"{r['recording']:52s} {cam:9s} {dc['frames']:6d}  {fmt(dc['mean_px'], '{:8.2f}')}  {fmt(dc['std_px'], '{:7.3f}')}  "
                  f"{fmt(dc['mean_cm'], '{:8.3f}')}  |  {dd['label_px']:8.2f}  {dd['label_cm']:8.3f}")
    if rows:
        out = pathlib.Path(args[0]) / 'leds_stereo_summary.csv'
        with open(out, 'w') as fh:
            fh.write(','.join(rows[0]) + '\n')
            for row in rows:
                fh.write(','.join('' if v is None else (f'{v:.6g}' if isinstance(v, float) else str(v)) for v in row.values()) + '\n')
        print(f'\nsaved {out}')


if __name__ == '__main__':
    main()
