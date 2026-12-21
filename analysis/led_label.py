# Hand labels: click the red and blue LED centres on frame 0 of each recording and camera.
#   led_label.py <recording or folder> [...] [--rotate cw|ccw|180]
# --rotate turns the display only; labels are always saved in raw image coordinates.
# The zoom pane follows the cursor and holds still while the cursor is in it (click there for sub-pixel placement).
#   r b       next click is red / blue (a red click moves on to blue)
#   n enter   next view            p   previous
#   + -       zoom in / out        v   brighten the zoom
#   x         clear this view      q   save and quit
# Saves on every click to <recording>/labels/leds.csv (camera,led,x,y; full-res pixels, centres on whole numbers).
import sys, csv, pathlib, numpy as np, cv2
import rec_any

VIEW_W, VIEW_H, ZOOM, BAR = 960, 800, 600, 70   # the full view fits in VIEW_W x VIEW_H, aspect kept
ROT = {'cw': cv2.ROTATE_90_CLOCKWISE, 'ccw': cv2.ROTATE_90_COUNTERCLOCKWISE, '180': cv2.ROTATE_180}
CAMERAS, LEDS = ('primary', 'secondary'), ('red', 'blue')
MARK = {'red': (0, 0, 255), 'blue': (255, 128, 0)}


def recordings(args, stereo_only=True):
    # folders given whole: only stereo clips unless stereo_only is False (leds_stereo.py needs both cameras)
    out = []
    for a in map(pathlib.Path, args):
        if (a / 'metadata.txt').exists():
            out.append(a)
        else:
            out += sorted(p for p in a.iterdir() if (p / 'metadata.txt').exists() and (not stereo_only or (p / 'secondary.raw').exists()))
    return out


def load_labels(d):
    lab = {}
    p = d / 'labels' / 'leds.csv'
    if p.exists():
        for r in csv.DictReader(open(p)):
            lab[(r['camera'], r['led'])] = (float(r['x']), float(r['y']))
    return lab


def save_labels(d, lab):
    p = d / 'labels' / 'leds.csv'
    p.parent.mkdir(exist_ok=True)
    tmp = p.with_suffix('.tmp')
    with open(tmp, 'w') as f:
        f.write('camera,led,x,y\n')
        for (cam, led), (x, y) in sorted(lab.items()):
            f.write(f'{cam},{led},{x:.2f},{y:.2f}\n')
    tmp.replace(p)


def rotation(rot, Wr, Hr):
    # raw <-> displayed coordinates, pixel centres on whole numbers (as the labels are saved)
    if rot == 'cw':
        return (lambda p: (Hr - 1 - p[1], p[0])), (lambda p: (p[1], Hr - 1 - p[0]))
    if rot == 'ccw':
        return (lambda p: (p[1], Wr - 1 - p[0])), (lambda p: (Wr - 1 - p[1], p[0]))
    if rot == '180':
        return (lambda p: (Wr - 1 - p[0], Hr - 1 - p[1])), (lambda p: (Wr - 1 - p[0], Hr - 1 - p[1]))
    return (lambda p: p), (lambda p: p)


def main():
    args = sys.argv[1:]
    rot = None
    if '--rotate' in args:
        i = args.index('--rotate'); rot = args[i + 1]; del args[i:i + 2]
        if rot not in ROT:
            raise SystemExit('--rotate takes cw, ccw or 180')
    recs = recordings(args, stereo_only=False)
    if not recs:
        raise SystemExit('no preview stereo recordings found')
    views = [(d, cam) for d in recs for cam in CAMERAS if (d / f'{cam}.raw').exists()]
    labels = {d: load_labels(d) for d in recs}
    # start on the first view still missing a label
    s = dict(k=next((k for k, (d, cam) in enumerate(views) if any((cam, l) not in labels[d] for l in LEDS)), 0),
             led='red', crop=32, bright=False, hover=None, in_view=False, origin=None, vw=VIEW_W, vh=VIEW_H)

    def on_mouse(event, x, y, flags, _):
        if event == cv2.EVENT_MOUSEMOVE:
            # the zoom follows the cursor over the full view and holds still while the cursor is in the zoom
            s['in_view'] = x < s['vw'] and y < s['vh']
            if s['in_view']:
                s['hover'] = ((x + 0.5) * W / s['vw'], (y + 0.5) * H / s['vh'])
            return
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        # positions are continuous here (pixel k spans k to k + 1) and saved with half a pixel taken off
        if x < s['vw'] and y < s['vh']:
            pos = ((x + 0.5) * W / s['vw'], (y + 0.5) * H / s['vh'])
        elif VIEW_W <= x < VIEW_W + ZOOM and y < ZOOM and s['origin']:
            ox, oy = s['origin']
            pos = (ox + (x - VIEW_W + 0.5) * s['crop'] / ZOOM, oy + (y + 0.5) * s['crop'] / ZOOM)
        else:
            return
        d, cam = views[s['k']]
        labels[d][(cam, s['led'])] = tuple(map(float, cache['to_raw']((pos[0] - 0.5, pos[1] - 0.5))))
        save_labels(d, labels[d])
        if s['led'] == 'red':
            s['led'] = 'blue'

    win = 'led_label'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, VIEW_W + ZOOM, max(VIEW_H, ZOOM) + BAR)
    cv2.setMouseCallback(win, on_mouse)

    cache = {}
    while True:
        d, cam = views[s['k']]
        if cache.get('key') != (d, cam):
            f, m = rec_any.load(d, cam)
            img = rec_any.rec.bgr(f[0])
            to_disp, to_raw = rotation(rot, img.shape[1], img.shape[0])
            if rot:
                img = cv2.rotate(img, ROT[rot])
            cache.update(key=(d, cam), img=img, boosted=cv2.convertScaleAbs(img, alpha=1.8), to_disp=to_disp, to_raw=to_raw)
        W, H = cache['img'].shape[1], cache['img'].shape[0]
        sc = min(VIEW_W / W, VIEW_H / H)
        s['vw'], s['vh'] = int(W * sc), int(H * sc)
        lab = {k: cache['to_disp'](v) for k, v in labels[d].items()}   # displayed coordinates

        CH = max(VIEW_H, ZOOM)
        canvas = np.zeros((CH + BAR, VIEW_W + ZOOM, 3), np.uint8)
        view = cv2.resize(cache['boosted'], (s['vw'], s['vh']), interpolation=cv2.INTER_AREA)
        sx, sy = s['vw'] / W, s['vh'] / H
        c = s['crop']
        cx, cy = s['hover'] if s['hover'] else next((lab[(cam, l)] for l in LEDS if (cam, l) in lab), (W / 2, H / 2))
        ox, oy = int(np.clip(cx - c / 2, 0, W - c)), int(np.clip(cy - c / 2, 0, H - c))
        s['origin'] = (ox, oy)
        cv2.rectangle(view, (int(ox * sx), int(oy * sy)), (int((ox + c) * sx), int((oy + c) * sy)), (0, 255, 255), 1)
        zoom = cv2.resize((cache['boosted'] if s['bright'] else cache['img'])[oy:oy + c, ox:ox + c], (ZOOM, ZOOM),
                          interpolation=cv2.INTER_NEAREST)
        for led in LEDS:
            if (cam, led) in lab:
                x, y = lab[(cam, led)]
                cv2.circle(view, (int((x + 0.5) * sx), int((y + 0.5) * sy)), 12, MARK[led], 2)
                zx, zy = int((x + 0.5 - ox) * ZOOM / c), int((y + 0.5 - oy) * ZOOM / c)
                if 0 <= zx < ZOOM and 0 <= zy < ZOOM:
                    cv2.drawMarker(zoom, (zx, zy), MARK[led], cv2.MARKER_CROSS, 40, 2)
        if s['in_view'] and s['hover']:
            # where a click on the full view would land
            hx, hy = int((s['hover'][0] - ox) * ZOOM / c), int((s['hover'][1] - oy) * ZOOM / c)
            cv2.drawMarker(zoom, (hx, hy), (255, 0, 255), cv2.MARKER_TILTED_CROSS, 20, 1)
        canvas[:s['vh'], :s['vw']] = view
        canvas[:ZOOM, VIEW_W:] = zoom

        done = sum(all((cm, l) in labels[r] for l in LEDS) for r, cm in views)
        line1 = (f'{s["k"] + 1}/{len(views)}  {d.name}  {cam}   next click: {s["led"].upper()}   '
                 f'set: {" ".join(l for l in LEDS if (cam, l) in lab) or "none"}   views done {done}/{len(views)}')
        line2 = 'click red then blue   r b choose   n/enter next  p previous   + - zoom   v brighten zoom   x clear   q quit'
        cv2.putText(canvas, line1, (10, CH + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        cv2.putText(canvas, line2, (10, CH + 58), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)
        cv2.imshow(win, canvas)

        key = cv2.waitKeyEx(30)
        if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
            break
        if key == -1:
            continue
        k8 = key & 0xFF
        if k8 == ord('q'):
            break
        elif k8 == ord('r'):
            s['led'] = 'red'
        elif k8 == ord('b'):
            s['led'] = 'blue'
        elif k8 in (ord('n'), 13):
            if s['k'] + 1 < len(views):
                s['k'] += 1; s['led'] = 'red'; s['hover'] = None
            else:
                print('last view; q to quit')
        elif k8 == ord('p') and s['k'] > 0:
            s['k'] -= 1; s['led'] = 'red'; s['hover'] = None
        elif k8 in (ord('+'), ord('=')):
            s['crop'] = max(8, int(s['crop'] / 1.5))
        elif k8 in (ord('-'), ord('_')):
            s['crop'] = min(400, int(s['crop'] * 1.5))
        elif k8 == ord('v'):
            s['bright'] = not s['bright']
        elif k8 == ord('x'):
            for led in LEDS:
                labels[d].pop((cam, led), None)
            save_labels(d, labels[d])
            s['led'] = 'red'

    cv2.destroyAllWindows()
    missing = [(r.name, cm) for r, cm in views if any((cm, l) not in labels[r] for l in LEDS)]
    print(f'{len(views) - len(missing)}/{len(views)} views labelled' + (': missing ' + ', '.join(f'{a} {b}' for a, b in missing) if missing else ''))


if __name__ == '__main__':
    main()
