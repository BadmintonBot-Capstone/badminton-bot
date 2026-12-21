# leds_stereo.py for single-camera clips without hand labels (primary.raw only).
#   leds_single.py <recording or folder> [...] [--dist 4.0] [--spacing 0.36] [--fx-key M2] [--step 5] [--vertical]
#                  [--size min,max] [--range zmin,zmax]
# --vertical  the pair is stacked vertically in the raw image (camera on its side)
# --range     accept a pair at any distance in zmin..zmax instead of --dist +-15%
# With no labels the thresholds are chosen by consistency: the pair must be steady over the frames, agree with the
# consensus position of all combinations, cover >= COVER of the largest region (too strict a threshold keeps only the
# edge of the disc), then the fewest false regions. Centroids are the colour region's only (no core step).
# Saves <recording>/leds_single.json and leds_single.jpg.
import sys, json, pathlib, numpy as np, cv2
import leds, rec_any, leds_stereo as ls, led_label

STEADY = 8.0
COVER = 0.9
VERTICAL = False
RANGE_PX = None   # (min, max) red to blue spacing in px when --range is given
ZRANGE = None


def pick(R, B, D):
    # leds_stereo.pick_pair, with x and y swapped for a vertical pair (only differences matter, so swapping is enough)
    if VERTICAL:
        R, B = R[:, ::-1], B[:, ::-1]
    if RANGE_PX is None:
        return ls.pick_pair(R, B, D)
    if not len(R) or not len(B):
        return None
    d = B[None, :, :] - R[:, None, :]
    dist, dy = np.hypot(d[..., 0], d[..., 1]), np.abs(d[..., 1])
    ok = (dist >= RANGE_PX[0] * (1 - ls.TOL_D)) & (dist <= RANGE_PX[1] * (1 + ls.TOL_D)) & (dy <= ls.TOL_ROW * dist)
    if not ok.any():
        return None
    cost = np.where(ok, dy / np.maximum(dist, 1e-6), np.inf)
    return np.unravel_index(cost.argmin(), cost.shape)


def args_opt(args, name, default, conv=float):
    if name in args:
        i = args.index(name); v = conv(args[i + 1]); del args[i:i + 2]; return v
    return default


def frame_regions(frame, tr, tb, close=True):
    c, ch, bright = ls.chroma(frame)
    return (leds.regions(c, ls.red_mask(ch, bright, tr), 'red', close),
            leds.regions(c, ls.blue_mask(ch, bright, tb), 'blue', close))


def search(f, D, step):
    idx = list(range(0, len(f), step))
    nr, nb = len(ls.RED_GRID), len(ls.BLUE_GRID)
    pos = np.full((nr, nb, len(idx), 4), np.nan)     # picked pair: red x y, blue x y
    area = np.full((nr, nb, len(idx), 2), np.nan)    # picked pair: red and blue region area
    nreg = np.zeros((nr, nb, len(idx)))
    for k, i in enumerate(idx):
        c, ch, bright = ls.chroma(f[i])
        Rr = [leds.regions(c, ls.red_mask(ch, bright, t), 'red') for t in ls.RED_GRID]
        Br = [leds.regions(c, ls.blue_mask(ch, bright, t), 'blue') for t in ls.BLUE_GRID]
        R, B = [ls.xy(r) for r in Rr], [ls.xy(r) for r in Br]
        for a in range(nr):
            for b in range(nb):
                nreg[a, b, k] = len(R[a]) + len(B[b])
                pp = pick(R[a], B[b], D)
                if pp is not None:
                    pos[a, b, k] = [*R[a][pp[0]], *B[b][pp[1]]]
                    area[a, b, k] = [Rr[a][pp[0]]['area'], Br[b][pp[1]]['area']]
    steady = np.zeros((nr, nb))
    false = np.zeros((nr, nb))
    jit = np.full((nr, nb), np.inf)
    for a in range(nr):
        for b in range(nb):
            p = pos[a, b]
            ok = np.isfinite(p[:, 0])
            if not ok.any():
                false[a, b] = nreg[a, b].mean(); continue
            m = np.nanmedian(p[ok], 0)
            st = ok & (np.hypot(p[:, 0] - m[0], p[:, 1] - m[1]) <= STEADY) & (np.hypot(p[:, 2] - m[2], p[:, 3] - m[3]) <= STEADY)
            steady[a, b] = st.mean()
            false[a, b] = (nreg[a, b] - 2 * ok).mean()
            if st.sum() > 1:
                jit[a, b] = np.hypot(*p[st, :2].std(0)) + np.hypot(*p[st, 2:].std(0))
    best = steady.max()
    top = steady >= best - 1e-9
    with np.errstate(all='ignore'):
        med = np.nanmedian(pos, axis=2)                  # each combination's median pair position
        amed = np.nanmedian(area, axis=2)                # and median picked region areas
    cons = np.median(med[top], 0)                        # consensus pair position
    agree = top & (np.hypot(med[..., 0] - cons[0], med[..., 1] - cons[1]) <= STEADY)                 & (np.hypot(med[..., 2] - cons[2], med[..., 3] - cons[3]) <= STEADY)
    amax = np.nanmax(np.where(agree[..., None], amed, np.nan), axis=(0, 1))
    cover = agree & (amed[..., 0] >= COVER * amax[0]) & (amed[..., 1] >= COVER * amax[1])
    cand = [(false[a, b], jit[a, b], a, b) for a, b in zip(*np.nonzero(cover))]
    _, _, a, b = min(cand)
    tr, tb = ls.RED_GRID[a], ls.BLUE_GRID[b]
    return tr, tb, dict(step=step, frames_searched=len(idx), steady_rate=float(best),
                        combos_steady_everywhere=int((steady >= 1 - 1e-9).sum()), combos=int(steady.size),
                        combos_agree=int(agree.sum()), combos_cover=int(cover.sum()),
                        area_max=dict(red=float(amax[0]), blue=float(amax[1])),
                        area_chosen=dict(red=float(amed[a, b, 0]), blue=float(amed[a, b, 1])),
                        red=dict(r_min=tr[0], b_max=tr[1]), blue=dict(b_min=tb[0], r_max=tb[1]),
                        false_per_frame=float(false[a, b]))


def evaluate(f, D, tr, tb, cm_per_px):
    out = {}
    per_mode = {}
    for mode in ('closed', 'open'):
        rows = []
        for i in range(len(f)):
            R, B = frame_regions(f[i], tr, tb, mode == 'closed')
            pp = pick(ls.xy(R), ls.xy(B), D)
            if pp is None:
                rows.append(None); continue
            rows.append(dict(red=R[pp[0]], blue=B[pp[1]], false=len(R) + len(B) - 2))
        per_mode[mode] = rows
        got = [r for r in rows if r]
        res = dict(frames=len(f), pair=len(got), false_per_frame=float(np.mean([r['false'] for r in got])) if got else None)
        if got:
            m = {led: np.median([(r[led]['x_wtd'], r[led]['y_wtd']) for r in got], 0) for led in ('red', 'blue')}
            steady = [r for r in got if all(np.hypot(r[led]['x_wtd'] - m[led][0], r[led]['y_wtd'] - m[led][1]) <= STEADY
                                            for led in m)]
            res['steady'] = len(steady)
            for led in ('red', 'blue'):
                L = {}
                for kind in ('wtd', 'unw'):
                    p = np.array([(r[led][f'x_{kind}'], r[led][f'y_{kind}']) for r in steady])
                    L[kind] = dict(mean_xy=p.mean(0).tolist(), jitter=float(np.hypot(*p.std(0))),
                                   jitter_x=float(p[:, 0].std()), jitter_y=float(p[:, 1].std()))
                L['wtd_vs_unw'] = float(np.mean([np.hypot(r[led]['x_wtd'] - r[led]['x_unw'], r[led]['y_wtd'] - r[led]['y_unw']) for r in steady]))
                L['area'] = float(np.median([r[led]['area'] for r in steady]))
                L['ring'] = float(np.median([r[led]['ring'] for r in steady]))
                L['clipped'] = float(np.mean([r[led]['clipped'] for r in steady]))
                L['white'] = float(np.mean([r[led]['white'] for r in steady]))
                L['chroma'] = [float(np.median([r[led][k] for r in steady])) for k in 'rgb']
                res[led] = L
            dpx = np.array([np.hypot(r['blue']['x_wtd'] - r['red']['x_wtd'], r['blue']['y_wtd'] - r['red']['y_wtd']) for r in steady])
            res['distance'] = dict(mean_px=float(dpx.mean()), std_px=float(dpx.std()), mean_cm=float(dpx.mean() * cm_per_px))
        out[mode] = res
    # closing on vs off, frames where both picked the steady pair
    off = {led: [] for led in ('red', 'blue')}
    for a, b in zip(per_mode['closed'], per_mode['open']):
        if a and b:
            for led in off:
                off[led].append(np.hypot(a[led]['x_wtd'] - b[led]['x_wtd'], a[led]['y_wtd'] - b[led]['y_wtd']))
    out['closed_vs_open_wtd'] = {led: dict(frames=len(v), mean_px=float(np.mean(v)) if v else None,
                                           max_px=float(np.max(v)) if v else None) for led, v in off.items()}
    return out, per_mode['closed']


def analyse(d, dist, spacing, fx_key, step):
    d = pathlib.Path(d)
    f, m = rec_any.load(d)
    fs = cv2.FileStorage(str(ls.CAL), cv2.FILE_STORAGE_READ)
    fx = fs.getNode(fx_key).mat()[0, 0]
    D = fx * spacing / dist
    global RANGE_PX
    RANGE_PX = (fx * spacing / ZRANGE[1], fx * spacing / ZRANGE[0]) if ZRANGE else None
    tr, tb, s = search(f, D, step)
    ev, rows = evaluate(f, D, tr, tb, dist / fx * 100)
    out = dict(recording=d.name, frames=len(f), fps=m['fps'], fx=float(fx), fx_key=fx_key, dist_m=dist, spacing_m=spacing,
               expected_spacing_px=float(D), vertical=VERTICAL, size=list(leds.SIZE), z_range=ZRANGE,
               spacing_range_px=list(RANGE_PX) if RANGE_PX else None, search=s, **ev)
    for mode in ('closed', 'open'):
        if 'distance' in out[mode]:
            out[mode]['distance']['z_from_spacing_m'] = float(fx * spacing / out[mode]['distance']['mean_px'])
    lab = led_label.load_labels(d)
    for mode in ('closed', 'open'):
        for led in ('red', 'blue'):
            L = lab.get(('primary', led))
            if L and led in out[mode]:
                for kind in ('wtd', 'unw'):
                    mx, my = out[mode][led][kind]['mean_xy']
                    out[mode][led][kind]['label_err'] = float(np.hypot(mx - L[0], my - L[1]))
                    out[mode][led][kind]['label_dxdy'] = [mx - L[0], my - L[1]]
    json.dump(out, open(d / 'leds_single.json', 'w'), indent=1)
    img = rec_any.rec.bgr(f[0])
    r0 = next((r for r in rows if r), None)
    if r0:
        for led, col in (('red', (0, 0, 255)), ('blue', (255, 128, 0))):
            x, y = r0[led]['x_wtd'], r0[led]['y_wtd']
            cv2.circle(img, (int(x), int(y)), 20, col, 2)
            cv2.drawMarker(img, (int(x), int(y)), (255, 255, 255), cv2.MARKER_CROSS, 12, 1)
    cv2.imwrite(str(d / 'leds_single.jpg'), img)
    return out


def main():
    args = sys.argv[1:]
    dist = args_opt(args, '--dist', 4.0)
    spacing = args_opt(args, '--spacing', 0.36)
    fx_key = args_opt(args, '--fx-key', 'M2', str)
    step = args_opt(args, '--step', 5, int)
    global VERTICAL, ZRANGE
    if '--vertical' in args:
        args.remove('--vertical'); VERTICAL = True
    size = args_opt(args, '--size', None, str)
    if size:
        leds.SIZE = list(map(int, size.split(',')))
    zr = args_opt(args, '--range', None, str)
    ZRANGE = tuple(map(float, zr.split(','))) if zr else None
    recs = []
    for a in map(pathlib.Path, args):
        recs += [a] if (a / 'metadata.txt').exists() else sorted(p for p in a.iterdir() if (p / 'metadata.txt').exists())
    for d in recs:
        r = analyse(d, dist, spacing, fx_key, step)
        s = r['search']
        if r['spacing_range_px']:
            print(f"\nsize limits {r['size']} cells; pair spacing accepted {r['spacing_range_px'][0] * (1 - ls.TOL_D):.0f}-"
                  f"{r['spacing_range_px'][1] * (1 + ls.TOL_D):.0f} px ({r['z_range'][0]}-{r['z_range'][1]} m)")
        print(f"\n{r['recording']}: {r['frames']} frames at {r['fps']} fps, expected spacing {r['expected_spacing_px']:.1f} px "
              f"(fx {r['fx']:.0f} {fx_key}, {spacing * 100:.0f} cm at {dist} m)")
        print(f"  thresholds: red r>={s['red']['r_min']} b<={s['red']['b_max']}, blue b>={s['blue']['b_min']} r<={s['blue']['r_max']}; "
              f"steady pair on {s['steady_rate']:.0%} of {s['frames_searched']} searched frames, "
              f"{s['combos_steady_everywhere']}/{s['combos']} combinations steady on all, {s['combos_agree']} on the consensus pair, "
              f"{s['combos_cover']} covering the disc (region areas red {s['area_chosen']['red']:.0f}/{s['area_max']['red']:.0f}, "
              f"blue {s['area_chosen']['blue']:.0f}/{s['area_max']['blue']:.0f} cells chosen/largest), "
              f"{s['false_per_frame']:.1f} false regions per frame")
        for mode in ('closed', 'open'):
            e = r[mode]
            print(f"  closing {'on ' if mode == 'closed' else 'off'}: pair {e['pair']}/{e['frames']}, steady {e.get('steady', 0)}, "
                  f"false regions/frame {e['false_per_frame'] if e['false_per_frame'] is None else round(e['false_per_frame'], 2)}")
            for led in ('red', 'blue'):
                if led not in e: continue
                L = e[led]
                print(f"    {led:4s} at ({L['wtd']['mean_xy'][0]:.1f}, {L['wtd']['mean_xy'][1]:.1f})  jitter wtd {L['wtd']['jitter']:.3f} px "
                      f"unw {L['unw']['jitter']:.3f} px  wtd-unw {L['wtd_vs_unw']:.2f} px  area {L['area']:.0f} cells (ring {L['ring']:.0f})  "
                      f"clipped {L['clipped']:.2f}  white {L['white']:.2f}  rgb chroma {' '.join(f'{v:.2f}' for v in L['chroma'])}")
                if 'label_err' in L['wtd']:
                    print(f"         error to label (raw image dx, dy): wtd {L['wtd']['label_err']:.2f} px ({L['wtd']['label_dxdy'][0]:+.2f}, {L['wtd']['label_dxdy'][1]:+.2f})  "
                          f"unw {L['unw']['label_err']:.2f} px ({L['unw']['label_dxdy'][0]:+.2f}, {L['unw']['label_dxdy'][1]:+.2f})")
            if 'distance' in e:
                dd = e['distance']
                print(f"    red-blue {dd['mean_px']:.2f} px (std {dd['std_px']:.3f}), {dd['mean_cm']:.2f} cm at {dist} m; "
                      f"distance from the {spacing * 100:.0f} cm spacing {dd['z_from_spacing_m']:.2f} m")
        print(f"  closing on vs off, weighted centroid shift: " + ', '.join(
            f"{led} {v['mean_px']:.2f} px mean / {v['max_px']:.2f} max over {v['frames']}" for led, v in r['closed_vs_open_wtd'].items() if v['frames']))


if __name__ == '__main__':
    main()
