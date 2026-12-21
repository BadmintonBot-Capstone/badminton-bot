# floor points, launch frame and landing point of one stereo flight, clicked in both rectified views
#   flight_label.py <take> [--floor-from <other take>]
#
# both cameras are shown rectified, left on top and right below, each with a zoom beside it that follows the
# cursor over its view (and holds still while the cursor is in the zoom, so a click there lands where aimed).
# a magenta crosshair marks where a click would land, in the zoom and in the view.
# a point is a pair of clicks, one in each camera, in either order; after the first click a green line marks
# its rectified row in the other camera, where the matching click belongs.
#   f            floor mode: each pair is one floor point (any frame; use clear marks on the floor, 4 or more,
#                spread over the area the shuttle lands in and around it)
#   l            landing mode: the pair is the shuttle on this frame, which becomes the impact frame
#                (the first frame it touches the floor)
#   g            this frame is the launch frame (the last frame before the shuttle leaves the hand or racket)
#   u            undo the half finished pair, else the last floor point
#   , .  or arrows    back / forward one frame      [ ]  back / forward 10 frames
#   + -          zoom in / out        q  quit
# every change saves to <take>/labels/flight.yaml. --floor-from copies the floor points of another take when
# this one has none; check they still sit on their marks, which shows the rig did not move between takes.
import sys, pathlib, argparse, numpy as np, cv2
from flight_common import load_take, Rectifier, triangulate, fit_floor, load_labels, save_labels, load_cal, rect, tri

VIEW_W, VIEW_H, ZOOM, BAR = 720, 450, 450, 70
LEFT_KEYS, RIGHT_KEYS = {ord(','), 2424832, 65361}, {ord('.'), 2555904, 65363}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('take')
    ap.add_argument('--floor-from')
    a = ap.parse_args()
    take = pathlib.Path(a.take)
    c = load_cal()
    L, R, ts, W, H = load_take(take)
    n = len(L)
    rectifier = Rectifier(c, W, H)
    lab = load_labels(take)
    lab.setdefault('calibration', 'config/calibration_before_2026-11-25.yaml')
    lab.setdefault('floor', [])
    if not lab['floor'] and a.floor_from:
        lab['floor'] = load_labels(a.floor_from).get('floor', [])
        print(f'copied {len(lab["floor"])} floor points from {a.floor_from}')
        save_labels(take, lab)

    s = dict(i=lab.get('impact_frame', n // 2), mode='floor', pending=None, crop=120,
             hover=[None, None], in_view=[False, False], origin=[(0, 0), (0, 0)])
    sx, sy = VIEW_W / W, VIEW_H / H

    def panel(y):
        return 0 if y < VIEW_H else 1

    def on_mouse(event, x, y, flags, _):
        k = panel(y)
        y0 = y - k * VIEW_H
        if y >= 2 * VIEW_H:
            s['mouse'] = None
            return
        if event == cv2.EVENT_MOUSEMOVE:
            s['in_view'] = [False, False]
            s['mouse'] = (k, x, y0)
            if x < VIEW_W:
                s['in_view'][k] = True
                s['hover'][k] = (x / sx, y0 / sy)
            return
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        if x < VIEW_W:
            pos = (x / sx, y0 / sy)
        elif x < VIEW_W + ZOOM:
            ox, oy = s['origin'][k]
            pos = (ox + (x - VIEW_W) * s['crop'] / ZOOM, oy + y0 * s['crop'] / ZOOM)
        else:
            return
        click(k, pos)

    def click(k, pos):
        p = s['pending']
        if p is None or p[0] == k:
            s['pending'] = (k, pos)
            return
        lx, ly = pos if k == 0 else p[1]
        rx, ry = pos if k == 1 else p[1]
        pt = [round(float(v), 2) for v in (lx, ly, rx, ry)]
        s['pending'] = None
        if lx - rx <= 0:
            print('  the right click is right of the left one (negative disparity), dropped')
            return
        if s['mode'] == 'floor':
            lab['floor'].append(pt)
        else:
            lab['landing'], lab['impact_frame'] = pt, int(s['i'])
        save_labels(take, lab)
        report()

    def report():
        msg = []
        if len(lab['floor']) >= 3:
            nrm, p0, res = fit_floor(triangulate(lab['floor'], c))
            msg.append(f'floor {len(lab["floor"])} pts, rms {1000 * np.sqrt(np.mean(res ** 2)):.0f} mm, '
                       f'camera {1000 * nrm @ -p0:.0f} mm above it')
            if 'landing' in lab:
                X = triangulate(lab['landing'], c)[0]
                msg.append(f'landing {1000 * nrm @ (X - p0):.0f} mm above floor at {X[2]:.2f} m depth')
        s['msg'] = '   '.join(msg)
        if msg:
            print('  ' + s['msg'])

    def draw_pt(view, zoom, k, xy, col, label=None):
        x, y = xy
        cv2.circle(view, (int(x * sx), int(y * sy)), 5, col, 1)
        if label is not None:
            cv2.putText(view, label, (int(x * sx) + 6, int(y * sy) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1)
        ox, oy = s['origin'][k]
        zx, zy = (x - ox) * ZOOM / s['crop'], (y - oy) * ZOOM / s['crop']
        if 0 <= zx < ZOOM and 0 <= zy < ZOOM:
            cv2.drawMarker(zoom, (int(zx), int(zy)), col, cv2.MARKER_CROSS, 24, 1)

    win = f'flight {take.name}'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, VIEW_W + ZOOM, 2 * VIEW_H + BAR)
    cv2.setMouseCallback(win, on_mouse)
    s['msg'] = ''
    report()

    cache = {}
    while True:
        i = s['i']
        if cache.get('i') != i:
            cache.update(i=i, img=[cv2.convertScaleAbs(rectifier.image(F[i], k + 1), alpha=1.8) for k, F in enumerate((L, R))])
        canvas = np.zeros((2 * VIEW_H + BAR, VIEW_W + ZOOM, 3), np.uint8)
        for k in (0, 1):
            img = cache['img'][k]
            view = cv2.resize(img, (VIEW_W, VIEW_H), interpolation=cv2.INTER_AREA)
            cr = s['crop']
            cx, cy = s['hover'][k] or (W / 2, H / 2)
            ox, oy = int(np.clip(cx - cr / 2, 0, W - cr)), int(np.clip(cy - cr / 2, 0, H - cr))
            if s['in_view'][k] or s['hover'][k] is None:
                s['origin'][k] = (ox, oy)
            ox, oy = s['origin'][k]
            zoom = cv2.resize(img[oy:oy + cr, ox:ox + cr], (ZOOM, ZOOM), interpolation=cv2.INTER_NEAREST)
            cv2.rectangle(view, (int(ox * sx), int(oy * sy)), (int((ox + cr) * sx), int((oy + cr) * sy)), (0, 0, 255), 1)
            for j, pt in enumerate(lab['floor']):
                draw_pt(view, zoom, k, pt[2 * k:2 * k + 2], (255, 255, 0), str(j))
            if 'landing' in lab:
                col = (0, 0, 255) if lab.get('impact_frame') == i else (0, 0, 120)
                draw_pt(view, zoom, k, lab['landing'][2 * k:2 * k + 2], col, 'land')
            # the cursor in the zoom as a crosshair with a gap, so the pixel under it stays visible, and where a
            # click would land shown in the other half (zoom when over the view, view when over the zoom)
            m = s.get('mouse')
            if m is not None and m[0] == k:
                if m[1] < VIEW_W:
                    zx, zy = int((m[1] / sx - ox) * ZOOM / cr), int((m[2] / sy - oy) * ZOOM / cr)
                    vx, vy = m[1], m[2]
                elif m[1] < VIEW_W + ZOOM:
                    zx, zy = m[1] - VIEW_W, m[2]
                    vx, vy = int((ox + zx * cr / ZOOM) * sx), int((oy + zy * cr / ZOOM) * sy)
                else:
                    zx = None
                if zx is not None:
                    for (x0, y0_), (x1, y1) in (((0, zy), (zx - 8, zy)), ((zx + 8, zy), (ZOOM, zy)),
                                                ((zx, 0), (zx, zy - 8)), ((zx, zy + 8), (zx, ZOOM))):
                        cv2.line(zoom, (x0, y0_), (x1, y1), (255, 0, 255), 1)
                    cv2.circle(zoom, (zx, zy), 8, (255, 0, 255), 1)
                    cv2.drawMarker(view, (vx, vy), (255, 0, 255), cv2.MARKER_TILTED_CROSS, 12, 1)
            p = s['pending']
            if p is not None:
                if p[0] == k:
                    draw_pt(view, zoom, k, p[1], (0, 255, 0))
                else:
                    # the matching point lies on the same rectified row
                    cv2.line(view, (0, int(p[1][1] * sy)), (VIEW_W, int(p[1][1] * sy)), (0, 255, 0), 1)
                    zy = (p[1][1] - oy) * ZOOM / cr
                    if 0 <= zy < ZOOM:
                        cv2.line(zoom, (0, int(zy)), (ZOOM, int(zy)), (0, 255, 0), 1)
            cv2.putText(view, 'LEFT (primary)' if k == 0 else 'RIGHT (secondary)', (8, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            canvas[k * VIEW_H:(k + 1) * VIEW_H, :VIEW_W] = view
            canvas[k * VIEW_H:(k + 1) * VIEW_H, VIEW_W:] = zoom

        t0 = ts[lab['launch_frame']] if 'launch_frame' in lab else ts[0]
        line1 = (f'frame {i}/{n - 1}  t {ts[i] - t0:+.3f} s   MODE {s["mode"].upper()}   launch {lab.get("launch_frame", "-")}'
                 f'   impact {lab.get("impact_frame", "-")}   {"waiting for the other camera" if s["pending"] else ""}')
        line2 = s['msg'] or 'f floor  l landing  g launch here  u undo  , . [ ] move  + - zoom  q quit'
        cv2.putText(canvas, line1, (10, 2 * VIEW_H + 26), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
        cv2.putText(canvas, line2, (10, 2 * VIEW_H + 56), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        cv2.imshow(win, canvas)

        key = cv2.waitKeyEx(30)
        if key == -1:
            continue
        k8 = key & 0xFF
        if k8 == ord('q'):
            break
        if key in LEFT_KEYS: s['i'] = max(0, i - 1)
        elif key in RIGHT_KEYS: s['i'] = min(n - 1, i + 1)
        elif k8 == ord('['): s['i'] = max(0, i - 10)
        elif k8 == ord(']'): s['i'] = min(n - 1, i + 10)
        elif k8 == ord('f'): s['mode'], s['pending'] = 'floor', None
        elif k8 == ord('l'): s['mode'], s['pending'] = 'landing', None
        elif k8 == ord('g'):
            lab['launch_frame'] = int(i)
            save_labels(take, lab)
        elif k8 == ord('u'):
            if s['pending']:
                s['pending'] = None
            elif lab['floor']:
                lab['floor'].pop()
                save_labels(take, lab)
                report()
        elif k8 in (ord('+'), ord('=')): s['crop'] = max(30, int(s['crop'] / 1.5))
        elif k8 == ord('-'): s['crop'] = min(600, int(s['crop'] * 1.5))
    cv2.destroyAllWindows()
    print(f'saved {take / "labels" / "flight.yaml"}')


if __name__ == '__main__':
    main()
