# Zoomed close-ups of the red and blue LED on frame 0 of a single-camera clip, to judge the centroids by eye.
#   led_closeup.py <recording> [...] [--rotate cw|ccw|180] [--zoom 12] [--half 24] [--red r_min,b_max] [--blue b_min,r_max]
# Needs labels/leds.csv; centroids and thresholds from leds_single.json. Rows per LED:
#   1  the plain image
#   2  saturated pixels (magenta), label (green +), weighted centroid (yellow x), unweighted centroid (white o)
#   3  mask cells (yellow) and cells added by closing and filling (cyan), with frame 0's centroids
# --rotate is for display only. Saves <recording>/leds_closeup_x<zoom>.png.
import sys, json, pathlib, numpy as np, cv2
import rec_any, led_label, leds, leds_stereo as ls

MARKS = (('wtd', (0, 255, 255), cv2.MARKER_TILTED_CROSS), ('unw', (255, 255, 255), None))


def region_at(mask, L, close=True):
    # the filled region leds.regions would make that lies nearest the label (L in full res); None if none passes the size
    m8 = mask.astype(np.uint8)
    closed = cv2.morphologyEx(m8, cv2.MORPH_CLOSE, leds.K) if close else m8
    cs, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    best = None
    for ct in cs:
        fill = np.zeros(mask.shape, np.uint8)
        cv2.drawContours(fill, [ct], -1, 1, -1)
        if not leds.SIZE[0] <= fill.sum() <= leds.SIZE[1]:
            continue
        yy, xx = np.nonzero(fill)
        dd = np.hypot(2 * xx.mean() + 0.5 - L[0], 2 * yy.mean() + 0.5 - L[1])
        if best is None or dd < best[0]:
            best = (dd, fill.astype(bool))
    return None if best is None or best[0] > 10 else best[1]


def closeup(d, rot=None, zoom=12, half=24, tr=None, tb=None):
    d = pathlib.Path(d)
    f, m = rec_any.load(d)
    lab = led_label.load_labels(d)
    res = json.load(open(d / 'leds_single.json')) if (d / 'leds_single.json').exists() else {}
    img = rec_any.rec.bgr(f[0])
    sr = res.get('search', {})
    tr = tr or ((sr['red']['r_min'], sr['red']['b_max']) if sr else (0.7, 0.1))
    tb = tb or ((sr['blue']['b_min'], sr['blue']['r_max']) if sr else (0.42, 0.2))
    if res.get('size'):
        leds.SIZE = list(res['size'])
    c, ch, bright = ls.chroma(f[0])
    masks = dict(red=ls.red_mask(ch, bright, tr), blue=ls.blue_mask(ch, bright, tb))
    tiles, lines = {}, [f'thresholds: red r>={tr[0]} b<={tr[1]}, blue b>={tb[0]} r<={tb[1]}; size {leds.SIZE} cells']
    for led in ('red', 'blue'):
        if ('primary', led) not in lab:
            continue
        x, y = lab[('primary', led)]
        X, Y = int(round(x)), int(round(y))
        win = img[Y - half:Y + half, X - half:X + half]
        big = cv2.resize(win, None, fx=zoom, fy=zoom, interpolation=cv2.INTER_NEAREST)
        mk = big.copy()
        for yy, xx in zip(*np.nonzero(win[..., 2 if led == 'red' else 0] >= 250)):
            cv2.rectangle(mk, (xx * zoom, yy * zoom), (xx * zoom + zoom - 1, yy * zoom + zoom - 1), (255, 0, 255), 1)

        def at(px, py):   # raw full res position (pixel centres on whole numbers) to the zoomed window
            return int(round((px - X + half + 0.5) * zoom)), int(round((py - Y + half + 0.5) * zoom))
        cv2.drawMarker(mk, at(x, y), (0, 255, 0), cv2.MARKER_CROSS, 3 * zoom, 2)
        e = res.get('closed', {}).get(led)
        txt = f'{led}: label ({x:.1f}, {y:.1f})'
        if e:
            for kind, col, mtype in MARKS:
                px, py = e[kind]['mean_xy']
                if mtype is None:
                    cv2.circle(mk, at(px, py), zoom, col, 2)
                else:
                    cv2.drawMarker(mk, at(px, py), col, mtype, 3 * zoom, 2)
                txt += f'   {kind} ({px:.1f}, {py:.1f}) err {np.hypot(px - x, py - y):.2f} px'
        lines.append(txt)
        # third row: mask cells and the filled region on frame 0
        th = big.copy()
        mask, fill = masks[led], region_at(masks[led], (x, y))
        x0, y0 = X - half, Y - half   # window's top left in full res
        for cy in range(y0 // 2, (Y + half) // 2 + 1):
            for cx in range(x0 // 2, (X + half) // 2 + 1):
                if not (0 <= cy < mask.shape[0] and 0 <= cx < mask.shape[1]):
                    continue
                col = (0, 255, 255) if mask[cy, cx] else ((255, 255, 0) if fill is not None and fill[cy, cx] else None)
                if col:
                    a = ((2 * cx - x0) * zoom, (2 * cy - y0) * zoom)
                    cv2.rectangle(th, (a[0] + 1, a[1] + 1), (a[0] + 2 * zoom - 2, a[1] + 2 * zoom - 2), col, 2)
        cv2.drawMarker(th, at(x, y), (0, 255, 0), cv2.MARKER_CROSS, 3 * zoom, 2)
        if fill is not None:
            yy, xx = np.nonzero(fill)
            v = c[yy, xx].sum(1)
            for kind, col, mtype in MARKS:
                w = v if kind == 'wtd' else np.ones_like(v)
                px, py = 2 * (w * xx).sum() / w.sum() + 0.5, 2 * (w * yy).sum() / w.sum() + 0.5
                if mtype is None:
                    cv2.circle(th, at(px, py), zoom, col, 2)
                else:
                    cv2.drawMarker(th, at(px, py), col, mtype, 3 * zoom, 2)
            lines.append(f'   frame 0: {int(mask[yy, xx].sum())} cells passed, {int(fill.sum() - mask[yy, xx].sum())} added by closing and filling')
        else:
            lines.append('   frame 0: no region near the label at these thresholds and size limits')
        if rot:
            big, mk, th = (cv2.rotate(a, led_label.ROT[rot]) for a in (big, mk, th))
        tiles[led] = (big, mk, led_label.rotation(rot, img.shape[1], img.shape[0])[0]((x, y))[0], th)
    order = sorted(tiles, key=lambda k: tiles[k][2])   # left to right as seen in the (rotated) view
    gap = np.full((tiles[order[0]][0].shape[0], 10, 3), 255, np.uint8)
    top = np.hstack([v for k in order for v in (tiles[k][0], gap)][:-1])
    bot = np.hstack([v for k in order for v in (tiles[k][1], gap)][:-1])
    thr = np.hstack([v for k in order for v in (tiles[k][3], gap)][:-1])
    sep = np.full((10, top.shape[1], 3), 255, np.uint8)
    out = np.vstack([top, sep, bot, sep, thr])
    p = d / f'leds_closeup_x{zoom}.png'
    if not cv2.imwrite(str(p), out):
        raise SystemExit(f'could not write {p}')
    return p, lines


def main():
    args = sys.argv[1:]
    opts = {}
    th = lambda v: tuple(map(float, v.split(',')))
    for name, conv in (('--rotate', str), ('--zoom', int), ('--half', int), ('--red', th), ('--blue', th)):
        if name in args:
            i = args.index(name); opts[name[2:]] = conv(args[i + 1]); del args[i:i + 2]
    for d in args:
        p, lines = closeup(d, opts.get('rotate'), opts.get('zoom', 12), opts.get('half', 24), opts.get('red'), opts.get('blue'))
        print(p)
        for t in lines:
            print('  ' + t)


if __name__ == '__main__':
    main()
