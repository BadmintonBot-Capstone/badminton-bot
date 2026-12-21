# shared by flight_label.py and flight_eval.py: stereo preview recordings (primary.raw = left camera,
# secondary.raw = right camera, timestamps.csv, metadata.txt), rectification with the 2026-10-02 calibration
# (config/calibration_before_2026-11-25.yaml: the side by side rig these recordings and their labels were made with;
# config/calibration.yaml moved on to the 2026-12-04 calibration of the rotated rig),
# triangulation of rectified pixel pairs, and the floor plane fitted to labelled floor points.
# label points are stored as rectified full resolution pixels: left x, left y, right x, right y.
import csv, pathlib, numpy as np, yaml, cv2

CAL = pathlib.Path(__file__).resolve().parent.parent / 'config' / 'calibration_before_2026-11-25.yaml'
CAMS = ('primary', 'secondary')  # left, right: primary rectifies with M1/P1, checked on the take1 rows


# load_cal, rect and tri are flightfit.py's, copied so this runs without scipy
def load_cal():
    fs = cv2.FileStorage(str(CAL), cv2.FILE_STORAGE_READ)
    c = {k: fs.getNode(k).mat() for k in ('M1', 'D1', 'R1', 'P1', 'M2', 'D2', 'R2', 'P2')}
    c['f'], c['cx'], c['cy'] = c['P1'][0, 0], c['P1'][0, 2], c['P1'][1, 2]
    c['B'] = -c['P2'][0, 3] / c['f']  # m, the calibration is in metres
    c['dcx'] = c['P1'][0, 2] - c['P2'][0, 2]
    return c


def rect(xy, c, i):
    return cv2.undistortPoints(xy.reshape(-1, 1, 2).astype(np.float64), c[f'M{i}'], c[f'D{i}'],
                               R=c[f'R{i}'], P=c[f'P{i}']).reshape(-1, 2)


def tri(obs, c):
    Z = c['f'] * c['B'] / (obs[..., 2] - c['dcx'])
    return np.stack([(obs[..., 0] - c['cx']) * Z / c['f'], (obs[..., 1] - c['cy']) * Z / c['f'], Z], -1)


def load_take(d):
    d = pathlib.Path(d)
    m = {}
    for line in open(d / 'metadata.txt'):
        k, eq, v = line.strip().partition('=')
        if eq:
            m[k] = int(v) if v.lstrip('-').isdigit() else v
    if m.get('pixel_format') != 'BayerRG8' or m.get('secondary_pixel_format') != 'BayerRG8':
        raise SystemExit('only BayerRG8 stereo recordings are supported')
    W, H = m['width'], m['height']
    L, R = (np.memmap(d / f'{c}.raw', np.uint8, mode='r').reshape(-1, H, W) for c in CAMS)
    rows = list(csv.DictReader(open(d / 'timestamps.csv')))
    ts = np.array([int(r['ts_primary']) for r in rows], np.int64) / 1e9
    ids = np.array([int(r['id_primary']) for r in rows])
    if len(rows) != len(L) or len(L) != len(R):
        print(f'warning: {len(rows)} timestamps, {len(L)} left frames, {len(R)} right frames')
    gaps = np.flatnonzero(np.diff(ids) != 1)
    if len(gaps):
        print(f'warning: dropped frames after positions {list(gaps)}')
    return L, R, ts[:len(L)], W, H


class Rectifier:
    def __init__(s, c, W, H):
        s.c = c
        s.maps = [cv2.initUndistortRectifyMap(c[f'M{i}'], c[f'D{i}'], c[f'R{i}'], c[f'P{i}'], (W, H), cv2.CV_16SC2)
                  for i in (1, 2)]

    def image(s, raw, i):
        # rectified colour image of camera i (1 left, 2 right) from its raw bayer frame
        return cv2.remap(cv2.cvtColor(np.ascontiguousarray(raw), cv2.COLOR_BayerBG2BGR), *s.maps[i - 1], cv2.INTER_LINEAR)


def triangulate(pts, c):
    # rectified pixel pairs (n x 4: left x, left y, right x, right y) to points in the left rectified camera frame, m
    pts = np.atleast_2d(np.asarray(pts, float))
    return tri(np.column_stack([pts[:, 0], pts[:, 1], pts[:, 0] - pts[:, 2]]), c)


def fit_floor(X):
    # least squares plane through floor points: unit normal n pointing up (towards the camera) and a point on it.
    # height of p above the floor is n . (p - p0)
    X = np.asarray(X, float)
    p0 = X.mean(0)
    n = np.linalg.svd(X - p0)[2][2]
    if n @ (np.zeros(3) - p0) < 0:
        n = -n
    return n, p0, X @ n - p0 @ n  # residuals, m


def load_labels(d):
    p = pathlib.Path(d) / 'labels' / 'flight.yaml'
    return yaml.safe_load(open(p)) if p.exists() else {}


def save_labels(d, lab):
    p = pathlib.Path(d) / 'labels' / 'flight.yaml'
    p.parent.mkdir(exist_ok=True)
    yaml.safe_dump(lab, open(p, 'w'), sort_keys=False)
