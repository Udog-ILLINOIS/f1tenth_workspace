#!/usr/bin/env python3
"""Merges both sweeps per case, picks the optimal overtake, writes /study/summary.json and PNGs in /study/plots.
Runs in the TUM venv (same Track as the solver, so arc lengths match exactly).

Candidates per case (every one already checked against the opponent's exact timing by its sweep):
  plain  (sweep.py, /study/cases)        tum_segment windows A/B/C, left/right: exact side-by-side handling,
                                         but timing seeded from the raceline (cannot plan to follow first)
  timed  (sweep_timed.py, /study/cases_timed)  window C with behind/ahead time bounds around a zone: can follow
                                         first, but the opponent's line is blocked over the whole zone
Optimal = least time lost to the global raceline. Every candidate ends on the raceline in the raceline's state,
so time lost is comparable across windows.
"""
import glob
import json
import os
import sys

sys.path.insert(0, '/study/scripts')
sys.argv = sys.argv[:1]
import numpy as np  # noqa: E402
import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import sweep_timed as st  # noqa: E402
from planning import segment_geometry as sg  # noqa: E402

TRACK = st.TRACK
STUDY = '/study'
BASE = json.load(open(os.path.join(STUDY, 'baselines.json'))) if os.path.exists(os.path.join(STUDY, 'baselines.json')) else {}
REJOIN_TOL = 0.03          # m: back on the raceline once |n - n_raceline| stays under this
L_TOUCH = 0.50             # centre to centre, bumper to bumper (both cars 0.50 m long)


def load_map():
    meta = {}
    for line in open(os.path.join(TRACK, 'map.yaml')):
        if ':' in line:
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    res = float(meta['resolution'])
    origin = [float(x) for x in meta['origin'].strip('[]').split(',')]
    data = open(os.path.join(TRACK, meta['image']), 'rb').read()
    toks, i = [], 0
    while len(toks) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] != b'\n':
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        toks.append(data[i:j])
        i = j
    w, h = int(toks[1]), int(toks[2])
    return np.frombuffer(data[i + 1:i + 1 + w * h], dtype=np.uint8).reshape(h, w), res, origin


def track_corner_spans(track):
    rl, lap = track.raceline
    ds = np.diff(np.append(rl[:, 0], lap))
    return [(float(rl[i, 0]), float(rl[j, 0])) for i, j in sg.track_corners(rl[:, 4], ds, 0.2)]


def corners_between(spans, lap, s_a, s_b):
    """Corners whose apex region starts after s_a and before s_b (unwrapped raceline metres)."""
    n = 0
    for c0, c1 in spans:
        for k in range(-1, 3):
            if s_a <= c0 + k * lap < s_b:
                n += 1
    return n


def base(w, seed_time):
    """Free-solve baseline for this window (baselines.json); raceline timing only if it is missing."""
    return BASE.get('%d_%d' % (w['i0'], w['points']), seed_time)


def metrics(track, s_nodes, t, n, n_rl, rows, seed_time, s_opp_at, spans, base_time):
    t, n, n_rl, rows = map(np.asarray, (t, n, n_rl, rows))
    dev = np.abs(n - n_rl)
    lead = s_nodes - s_opp_at(t)                        # our centre ahead of theirs, raceline metres
    ok = lead >= L_TOUCH
    k_pass = int(np.argmax(ok)) if ok.any() else None
    off = np.nonzero(dev > REJOIN_TOL)[0]
    k_leave = int(off[0]) if len(off) else 0
    k_rejoin = min(int(off[-1] + 1), len(t) - 1) if len(off) else 0
    alat = rows[:, 5] ** 2 * rows[:, 4]
    s0 = s_nodes[0]
    return {
        'time_lost': float(t[-1] - base_time), 'segment_time': float(t[-1]), 'free_time': float(base_time),
        'raceline_time': float(seed_time),
        'window_m': float(s_nodes[-1] - s0), 'max_offset': float(dev.max()),
        'leave_s': float(s_nodes[k_leave] - s0), 'leave_t': float(t[k_leave]),
        'pass_s': None if k_pass is None else float(s_nodes[k_pass] - s0),
        'pass_t': None if k_pass is None else float(t[k_pass]),
        'rejoin_s': float(s_nodes[k_rejoin] - s0), 'rejoin_t': float(t[k_rejoin]),
        'rejoin_s_abs': float(s_nodes[k_rejoin] % track.lap_rl),
        'corners_to_rejoin': corners_between(spans, track.lap_rl, s0, s_nodes[k_rejoin]),
        'end_lead_m': float(lead[-1] - L_TOUCH),
        'peak_alat': float(np.abs(alat).max()), 'min_v': float(rows[:, 5].min()),
        'min_v_drop': float((np.asarray(rows[:, 5]) - np.asarray(rows[:, 5]).max()).min()),
        '_t': t, '_xy': rows[:, 1:3], '_v': rows[:, 5], '_k_pass': k_pass, '_k_rejoin': k_rejoin,
        '_k_leave': k_leave,
    }


def candidates(track, case_id, s_opp_at, spans):
    out = []
    f = os.path.join(STUDY, 'cases', case_id + '.json')
    if os.path.exists(f):
        c = json.load(open(f))
        seen = set()
        for mode, resp in c['modes'].items():
            if 'error' in resp:
                continue
            w = resp['window']
            s_nodes = track.rl_of_ref((w['i0'] + np.arange(w['points'])) * track.h)
            for side, r in resp['sides'].items():
                if not r['feasible']:
                    continue
                key = (w['points'], side, round(r['segment_time'], 4))
                if key in seen:
                    continue
                seen.add(key)
                m = metrics(track, s_nodes, r['t'], r['n'], resp['n_rl'], r['rows'], resp['seed_time'], s_opp_at,
                            spans, base(w, resp['seed_time']))
                m.update({'method': 'plain', 'window': mode, 'side': side, 'zone': None})
                out.append(m)
    f = os.path.join(STUDY, 'cases_timed', case_id + '.json')
    timed_info = None
    if os.path.exists(f):
        c = json.load(open(f))
        w = c['window']
        s_nodes = track.rl_of_ref((w['i0'] + np.arange(w['points'])) * track.h)
        timed_info = {'tries': len(c['tries']), 'valid': sum(1 for tr in c['tries'] if tr.get('valid')),
                      'short_runs': c.get('short_runs', [])}
        for b in (c.get('best'), c.get('other_side')):
            if b:
                m = metrics(track, s_nodes, b['t'], b['n'], c['n_rl'], b['rows'], c['seed_time'], s_opp_at, spans,
                            base(w, c['seed_time']))
                m.update({'method': 'timed', 'window': 'C', 'side': b['side'], 'zone': [b['z0'], b['z1']]})
                out.append(m)
    out.sort(key=lambda m: m['time_lost'])
    return out, timed_info


def draw_map(ax, mp, track):
    img, res, origin = mp
    h, w = img.shape
    rl, _ = track.raceline
    ax.imshow(img, cmap='gray', vmin=0, vmax=255, interpolation='nearest',
              extent=[origin[0], origin[0] + w * res, origin[1], origin[1] + h * res])
    ax.plot(np.append(rl[:, 1], rl[0, 1]), np.append(rl[:, 2], rl[0, 2]), '-', color='#9a9a9a', lw=1,
            label='global raceline')


def plot_case(path, case, best, other, track, s_opp_at, mp):
    fig, ax = plt.subplots(figsize=(7.5, 6.5))
    draw_map(ax, mp, track)
    if other is not None:
        ax.plot(other['_xy'][:, 0], other['_xy'][:, 1], '--', color='#4a90d9', lw=1.3,
                label='best %s pass: +%.3f s' % (other['side'], other['time_lost']))
    xy = best['_xy']
    sc = ax.scatter(xy[:, 0], xy[:, 1], c=best['_v'], cmap='plasma', s=9, zorder=4)
    ax.plot(xy[:, 0], xy[:, 1], '-', color='k', lw=0.6, zorder=3,
            label='optimal: %s, +%.3f s' % (best['side'], best['time_lost']))
    t_end = best['_t'][-1]
    tt = np.arange(0.0, t_end + 1e-9, 0.25)
    o_xy = np.column_stack(sg.raceline_point(track.raceline, s_opp_at(tt), 0.0))
    us = np.column_stack((np.interp(tt, best['_t'], xy[:, 0]), np.interp(tt, best['_t'], xy[:, 1])))
    for k in range(len(tt)):
        ax.plot([us[k, 0], o_xy[k, 0]], [us[k, 1], o_xy[k, 1]], '-', color='#c8c8c8', lw=0.6, zorder=2)
    ax.plot(o_xy[:, 0], o_xy[:, 1], 's', mfc='none', mec='red', ms=6, zorder=5, label='opponent every 0.25 s')
    ax.plot(us[:, 0], us[:, 1], 'o', mfc='none', mec='#1b9e3a', ms=6, zorder=5, label='us every 0.25 s')
    ax.plot(*xy[0], 'o', color='#1b9e3a', ms=9, zorder=6)
    ax.plot(*o_xy[0], 's', color='red', ms=9, zorder=6)
    if best['_k_pass'] is not None:
        ax.plot(*xy[best['_k_pass']], '*', color='gold', mec='k', ms=15, zorder=7, label='pass complete')
    ax.plot(*xy[best['_k_rejoin']], 'D', color='cyan', mec='k', ms=9, zorder=7, label='back on raceline')
    p = np.vstack((xy, o_xy))
    ax.set_xlim(p[:, 0].min() - 1, p[:, 0].max() + 1)
    ax.set_ylim(p[:, 1].min() - 1, p[:, 1].max() + 1)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    fig.colorbar(sc, ax=ax, shrink=0.7, label='our speed [m/s]')
    ax.set_title('start s = %.1f m, gap %.1f m, opponent at %d%% of raceline speed'
                 % (case['s0'], case['gap'], round(case['scale'] * 100)), fontsize=10)
    ax.legend(loc='best', fontsize=7)
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


def plot_overview(path, track, mp, picks, gap):
    rl, _ = track.raceline
    fig, axs = plt.subplots(1, 3, figsize=(18, 6.2))
    for ax, scale in zip(axs, (0.9, 0.8, 0.7)):
        draw_map(ax, mp, track)
        for case, best in picks:
            if case['scale'] != scale or case['gap'] != gap:
                continue
            x0, y0 = sg.raceline_point(track.raceline, case['s0'], 0.0)
            if best is None:
                ax.plot(x0, y0, 'x', color='k', ms=7, mew=2)
                continue
            xy = best['_xy'][:best['_k_rejoin'] + 1]
            ax.plot(xy[:, 0], xy[:, 1], '-', lw=1.8, color='#1f6feb' if best['side'] == 'left' else '#d6336c')
            ax.plot(x0, y0, 'o', color='k', ms=4)
        ax.set_xlim(rl[:, 1].min() - 1, rl[:, 1].max() + 1)
        ax.set_ylim(rl[:, 2].min() - 1, rl[:, 2].max() + 1)
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_title('opponent at %d%%: start (dot) to rejoin; blue left, pink right, x no pass' % round(scale * 100),
                     fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=80)
    plt.close(fig)


def main():
    pars, track = st.ctx()
    mp = load_map()
    spans = track_corner_spans(track)
    os.makedirs(os.path.join(STUDY, 'plots'), exist_ok=True)
    os.makedirs(os.path.join(STUDY, 'csv', 'paths'), exist_ok=True)
    summary, picks = [], []
    for case_id, s0, gap, sc in st.cases():
        W = st.setup(s0)
        s_opp_at, _ = st.opponent_clock(track, W['s_car_exact'] + gap, sc)
        cands, timed_info = candidates(track, case_id, s_opp_at, spans)
        best = cands[0] if cands else None
        case = {'id': case_id, 's0': s0, 'gap': gap, 'scale': sc}
        picks.append((case, best))
        other = next((c for c in cands if best and c['side'] != best['side']), None)
        if best:
            plot_case(os.path.join(STUDY, 'plots', case_id + '.png'), case, best, other, track, s_opp_at, mp)
            o_xy = np.column_stack(sg.raceline_point(track.raceline, s_opp_at(best['_t']), 0.0))
            np.savetxt(os.path.join(STUDY, 'csv', 'paths', case_id + '.csv'),
                       np.column_stack((best['_t'], best['_xy'], best['_v'], o_xy)), fmt='%.4f', delimiter=',',
                       header='t_s,x_m,y_m,v_mps,opp_x_m,opp_y_m', comments='')
        clean = (lambda a: {k: v for k, v in a.items() if not k.startswith('_')})  # noqa: E731
        summary.append({**case, 'best': clean(best) if best else None, 'candidates': [clean(c) for c in cands],
                        'timed': timed_info})
    for gap in st.GAPS:
        plot_overview(os.path.join(STUDY, 'plots', 'overview_g%.1f.png' % gap), track, mp, picks, gap)
    rl, lap = track.raceline
    out = {'track': 'porto_20261029_1617', 'lap_m': lap, 'corners': spans,
           'raceline_lap_s': float(st.opponent_clock(track, 0.0, 1.0)[1](lap)), 'cases': summary}
    json.dump(out, open(os.path.join(STUDY, 'summary.json'), 'w'), indent=1)
    cols = ['time_lost', 'segment_time', 'free_time', 'raceline_time', 'method', 'window', 'side', 'leave_s',
            'pass_s', 'pass_t', 'rejoin_s', 'rejoin_t', 'corners_to_rejoin', 'max_offset', 'peak_alat', 'min_v',
            'end_lead_m']
    with open(os.path.join(STUDY, 'csv', 'summary.csv'), 'w') as f:
        f.write('case,s0_m,gap_m,opp_scale,pass,' + ','.join(cols) + ',zone_start_m,zone_end_m\n')
        for c in summary:
            b = c['best'] or {}
            z = b.get('zone') or ['', '']
            f.write('%s,%.1f,%.1f,%.1f,%d,' % (c['id'], c['s0'], c['gap'], c['scale'], bool(b)) +
                    ','.join('' if b.get(k) is None else (('%.4f' % b[k]) if isinstance(b[k], float) else str(b[k]))
                             for k in cols) + ',%s,%s\n' % tuple('' if v == '' else '%.2f' % v for v in z))
    for c in summary:
        b = c['best']
        print('%-17s %s' % (c['id'], 'no pass' if not b else
              '%-5s %-5s %-5s +%.3f s pass@%s rejoin@%.1f m (%d corners) off %.2f alat %.1f' %
              (b['method'], b['window'], b['side'], b['time_lost'],
               '-' if b['pass_s'] is None else '%.1f' % b['pass_s'], b['rejoin_s'], b['corners_to_rejoin'],
               b['max_offset'], b['peak_alat'])))


if __name__ == '__main__':
    main()
