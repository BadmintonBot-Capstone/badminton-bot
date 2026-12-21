# landing prediction error against the head shift: flight_eval.py run once per --head-offset value (or
# --head-gain with --gain), with every other setting as flight_eval.py takes it
#   flight_head_sweep.py <take> [<take> ...] [--values 0 0.01 ...] [--gain] [flight_eval.py settings]
#
# per take and value: the median landing error over the last 0.2 s before impact and over 0.4 to 0.2 s before
# it, and the median signed error along the direction of flight over the last 0.2 s (positive is past the
# labelled landing). a centroid that trails the cork should show up as a negative along error at 0 that a
# shift of the right size brings to 0. writes head_sweep[_gain].png and .csv next to flight_eval.py's plot.
import io, csv, pathlib, contextlib, numpy as np
import flight_eval as fe
from flight_common import load_cal

WINDOWS = {'late': (0, 0.2), 'mid': (0.2, 0.4)}


def stats(preds):
    out = {}
    for name, (lo, hi) in WINDOWS.items():
        v = [p for p in preds if p.get('valid') and lo <= p['to_impact'] < hi]
        out[name] = 100 * np.median([p['err'] for p in v]) if v else np.nan
        if name == 'late':
            out['along'] = 100 * np.median([p['err_along'] for p in v]) if v else np.nan
            out['eta'] = 1000 * np.median([p['eta_err'] for p in v]) if v else np.nan
    return out


def plot(values, res, takes, xlabel, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 10, 'axes.edgecolor': '#52514e', 'xtick.color': '#52514e', 'ytick.color': '#52514e',
                         'axes.spines.top': False, 'axes.spines.right': False})
    fig, ax = plt.subplots(3, 1, figsize=(8, 9), sharex=True)
    fig.patch.set_facecolor('#fcfcfb')
    panels = (('late', 'median landing error,\nlast 0.2 s (cm)'), ('mid', 'median landing error,\n0.4 to 0.2 s before (cm)'),
              ('along', 'median error along flight,\nlast 0.2 s (cm, + is long)'))
    for axis, (key, label) in zip(ax, panels):
        for k, t in enumerate(takes):
            y = [res[(t, v)][key] for v in values]
            axis.plot(values, y, color=fe.COLOURS[k % 3], lw=2, marker='osv'[k % 3], ms=5, label=t.split('_')[-1])
        mean = np.nanmean([[res[(t, v)][key] for v in values] for t in takes], 0)
        axis.plot(values, mean, color='#52514e', lw=2, ls='--', label='mean')
        axis.set_ylabel(label)
        axis.set_facecolor('#fcfcfb')
        axis.grid(True, color='#e4e3df', lw=0.8)
        axis.set_axisbelow(True)
        axis.axvline(0, color='#52514e', lw=1)
    ax[2].axhline(0, color='#52514e', lw=1)
    ax[0].legend(frameon=False, ncol=4, loc='upper center')
    ax[0].set_title('Landing prediction against the centroid shift towards the cork', loc='left')
    ax[2].set_xlabel(xlabel)
    fig.tight_layout()
    fig.savefig(out, dpi=150, facecolor=fig.get_facecolor())
    print(f'wrote {out}')


def main():
    ap = fe.parser()
    ap.add_argument('--values', type=float, nargs='+', default=[round(0.01 * k, 2) for k in range(-4, 11)],
                    help='head offsets in m, or gains in s with --gain')
    ap.add_argument('--gain', action='store_true', help='sweep --head-gain instead of --head-offset')
    a = ap.parse_args()
    a.no_video, a.tag = True, 'sweep'
    c = load_cal()
    key = 'head_gain' if a.gain else 'head_offset'
    res = {}
    for v in a.values:
        setattr(a, key, v)
        for t in a.takes:
            with contextlib.redirect_stdout(io.StringIO()):
                r = fe.run(t, c, a)
            res[(r['take'], v)] = s = stats(r['preds'])
            print(f'{key} {v:+.3f}  {r["take"].split("_")[-1]}: late {s["late"]:5.1f} cm  mid {s["mid"]:5.1f} cm  '
                  f'along {s["along"]:+5.1f} cm  eta {s["eta"]:+4.0f} ms')
    takes = sorted({t for t, _ in res})
    out = pathlib.Path(a.out) if a.out else pathlib.Path(a.takes[0]).resolve().parent / '479_stereo_flight_eval'
    out.mkdir(exist_ok=True)
    name = 'head_sweep_gain' if a.gain else 'head_sweep'
    with open(out / f'{name}.csv', 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['take', key, 'late_err_cm', 'mid_err_cm', 'late_along_cm', 'late_eta_ms'])
        for (t, v), s in sorted(res.items()):
            w.writerow([t, v] + [f'{s[k]:.2f}' for k in ('late', 'mid', 'along', 'eta')])
    scale = 1000 if a.gain else 100
    plot([scale * v for v in a.values], {(t, scale * v): s for (t, v), s in res.items()}, takes,
         'head gain (ms x velocity)' if a.gain else 'head offset along the direction of flight (cm)', out / f'{name}.png')


if __name__ == '__main__':
    main()
