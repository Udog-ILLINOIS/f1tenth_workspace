#!/usr/bin/env python3
"""Defence study -> defend_summary.json, csv/defend_summary.csv, plots/def_*.png; and the attack study's passes
grouped into strategies (attack_strategies in defend_summary.json). TUM venv, in the container.

  /opt/tum_venv/bin/python -I defend_analyze.py
"""
import glob
import json
import os
import sys

sys.path.insert(0, '/study/scripts')
import numpy as np  # noqa: E402
import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import sweep_timed as st  # noqa: E402
import analyze as an  # noqa: E402
import defend as dfd  # noqa: E402

STUDY = '/study'
US, ATT, ATT2, INK, MUTED = '#2a78d6', '#eb6834', '#1baf7a', '#1c2321', '#8a9592'
LINE_COLORS = {'rl': '#8a9592', 'in45': '#2a78d6', 'in65': '#1baf7a', 'inx45': '#6250d6', 'wide': '#eb6834'}
LINE_NAMES = {'rl': 'raceline', 'in45': 'inside closed', 'in65': 'inside tight', 'inx45': 'inside through exit',
              'wide': 'wide swing'}
START_NAMES = {'h1_straight': 'Straight into hairpin 1', 'h1_braking': 'Braking for hairpin 1',
               'h2_sweeper': 'Sweeper into hairpin 2', 'h2_braking': 'Braking for hairpin 2'}
# porto features, raceline metres (lap 27.2 m); inside: the side the corner turns to
FEATURES = [('hairpin 2 exit', 0.0, 1.6, 'right'), ('straight', 1.6, 8.0, None), ('hairpin 1', 8.0, 14.5, 'right'),
            ('sweeper', 14.5, 20.3, 'left'), ('hairpin 2', 20.3, 27.21, 'right')]


def feature_at(s, lap):
    s = s % lap
    for name, a, b, inside in FEATURES:
        if a <= s < b or a <= s - lap < b:
            return name, inside
    return 'straight', None


def nodes(track, i0, pts):
    return track.rl_of_ref((i0 + np.arange(pts)) * track.h)


def plot_case(path, d, track, mp):
    fig, ax = plt.subplots(figsize=(7.5, 6.2))
    an.draw_map(ax, mp, track)
    u = np.asarray(d['us']['rows'])
    t_u = np.asarray(d['us']['t']) / d['k']
    ax.plot(u[:, 1], u[:, 2], '-', color=US, lw=2.2, zorder=4,
            label='our line (%s), %s s' % (LINE_NAMES[d['line']], '%+.3f' % d['us']['cost_at_scale']))
    sides = d['att'].get('sides', {})
    best = min(sides.items(), key=lambda kv: kv[1]['time_lost']) if sides else None
    pts = [u[:, 1:3]]
    for side, m in sides.items():
        r = np.asarray(m['rows'])
        is_best = best and side == best[0]
        ax.plot(r[:, 1], r[:, 2], '-' if is_best else '--', color=ATT if is_best else ATT2, lw=2.0 if is_best else 1.4,
                zorder=5, label='attacker %s: +%.3f s, room %.0f cm' % (side, m['time_lost'], 100 * m['min_room']))
        pts.append(r[:, 1:3])
    if best:
        m = best[1]
        r = np.asarray(m['rows'])
        t_a = np.asarray(m['t'])
        tt = np.arange(0.0, min(t_a[-1], t_u[-1]) + 1e-9, 0.25)
        a_xy = np.column_stack([np.interp(tt, t_a, r[:, j]) for j in (1, 2)])
        u_xy = np.column_stack([np.interp(tt, t_u, u[:, j]) for j in (1, 2)])
        for k in range(len(tt)):
            ax.plot([a_xy[k, 0], u_xy[k, 0]], [a_xy[k, 1], u_xy[k, 1]], '-', color='#c8c8c8', lw=0.6, zorder=3)
        ax.plot(u_xy[:, 0], u_xy[:, 1], 'o', mfc='white', mec=US, ms=6, zorder=6, label='both cars every 0.25 s')
        ax.plot(a_xy[:, 0], a_xy[:, 1], 's', mfc='white', mec=ATT, ms=6, zorder=6)
        if m['pass_s'] is not None:
            s_a = np.asarray(m['rows'])[:, 0]
            kp = int(np.argmin(np.abs(s_a - m['pass_s'])))
            ax.plot(r[kp, 1], r[kp, 2], '*', color='#eda100', mec=INK, ms=15, zorder=7, label='attacker ahead')
    else:
        ax.text(0.02, 0.02, 'no route past us at this speed', transform=ax.transAxes, fontsize=9, color=INK)
    ax.plot(u[0, 1], u[0, 2], 'o', color=US, ms=9, zorder=7)
    p = np.vstack(pts)
    ax.set_xlim(p[:, 0].min() - 1, p[:, 0].max() + 1)
    ax.set_ylim(p[:, 1].min() - 1, p[:, 1].max() + 1)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_title('%s: %s; we drive at %d%% of the attacker\'s pace'
                 % (START_NAMES[d['start']], LINE_NAMES[d['line']], round(d['k'] * 100)), fontsize=10)
    ax.legend(loc='best', fontsize=7)
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


def plot_lines(path, ds, track, mp, start):
    """All our defensive lines from one start, on one map."""
    fig, ax = plt.subplots(figsize=(7.5, 6.2))
    an.draw_map(ax, mp, track)
    seen, pts = set(), []
    for d in ds:
        if d['start'] != start or d['line'] in seen or 'us' not in d:
            continue
        seen.add(d['line'])
        u = np.asarray(d['us']['rows'])
        ax.plot(u[:, 1], u[:, 2], '-', color=LINE_COLORS[d['line']], lw=2.0, zorder=4,
                label='%s (%+.3f s at full pace)' % (LINE_NAMES[d['line']], d['us']['cost']))
        pts.append(u[:, 1:3])
    if not pts:
        plt.close(fig)
        return
    p = np.vstack(pts)
    ax.set_xlim(p[:, 0].min() - 1, p[:, 0].max() + 1)
    ax.set_ylim(p[:, 1].min() - 1, p[:, 1].max() + 1)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_title('%s: our candidate lines' % START_NAMES[start], fontsize=10)
    ax.legend(loc='best', fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


def plot_features(path, track, mp, strat):
    """Porto with its four pieces named, the driving direction, and where each attack strategy completes its pass."""
    rl, lap = track.raceline
    fig, ax = plt.subplots(figsize=(10.5, 4.8))
    an.draw_map(ax, mp, track)
    for name, a, b, _ in FEATURES[1:]:
        sm = 0.5 * (a + b)
        x, y = an.sg.raceline_point(track.raceline, sm, 1.25)      # off the line, to the left of travel
        ax.annotate(name, (x, y), fontsize=10, color=INK, ha='center', va='center',
                    bbox=dict(boxstyle='round,pad=0.25', fc='white', ec=MUTED, lw=0.6))
    for s in np.arange(0.0, lap, 4.5):               # driving direction
        p0 = np.array(an.sg.raceline_point(track.raceline, s, 0.0), dtype=float).ravel()
        p1 = np.array(an.sg.raceline_point(track.raceline, s + 0.6, 0.0), dtype=float).ravel()
        ax.annotate('', p1, p0, arrowprops=dict(arrowstyle='-|>', color=MUTED, lw=1.2))
    x0, y0 = an.sg.raceline_point(track.raceline, 0.0, 0.0)
    ax.plot(x0, y0, '|', color=INK, ms=14, mew=2)
    ax.annotate('s = 0', (x0, y0), xytext=(6, 8), textcoords='offset points', fontsize=8, color=INK)
    cols = ['#2a78d6', '#eb6834', '#1baf7a', '#eda100', '#e87ba4', '#008300', '#6250d6', '#e34948']
    for g, c in zip(strat, cols):
        xy = np.array([np.array(an.sg.raceline_point(track.raceline, x['pass_at'], 0.0), dtype=float).ravel()
                       for x in g['cases']])
        ax.plot(xy[:, 0], xy[:, 1], 'o', color=c, mec='white', mew=1.5, ms=9, zorder=6,
                label='%s (%d)' % (g['label'], g['n']))
    ax.set_xlim(rl[:, 1].min() - 1, rl[:, 1].max() + 1)
    ax.set_ylim(rl[:, 2].min() - 1, rl[:, 2].max() + 1)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_title('Porto: where each kind of pass completes (attack study, best pass per situation)', fontsize=10)
    ax.legend(loc='upper left', bbox_to_anchor=(1.01, 1.0), fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


def attack_strategies(track):
    """Group the attack study's best passes by where the pass completes and on which side."""
    d = json.load(open(os.path.join(STUDY, 'summary.json')))
    lap = d['lap_m']
    groups = {}
    for c in d['cases']:
        b = c['best']
        if not b or b['pass_s'] is None:
            continue
        s_pass = c['s0'] + b['pass_s']
        s_leave = c['s0'] + b['leave_s']
        feat, inside = feature_at(s_pass, lap)
        if inside is None:                          # on the straight: name it by the hairpin it leads to
            word = 'inside lane for hairpin 1' if b['side'] == 'right' else 'outside lane for hairpin 1'
            label = 'Along the straight, %s' % word
        else:
            label = '%s of %s' % ('Inside' if b['side'] == inside else 'Outside', feat)
        g = groups.setdefault(label, {'label': label, 'cases': []})
        g['cases'].append({'id': c['id'], 'scale': c['scale'], 'gap': c['gap'], 's0': c['s0'],
                           'time_lost': b['time_lost'], 'pass_at': s_pass % lap, 'leave_at': s_leave % lap,
                           'rejoin_at': b['rejoin_s_abs'], 'method': b['method'], 'side': b['side'],
                           'corners': b['corners_to_rejoin'], 'max_offset': b['max_offset']})
    out = []
    for g in groups.values():
        cs = sorted(g['cases'], key=lambda x: x['time_lost'])
        lost = [x['time_lost'] for x in cs]
        out.append({**g, 'cases': cs, 'n': len(cs), 'median_lost': float(np.median(lost)), 'best_lost': lost[0],
                    'example': cs[0]['id'], 'scales': sorted({x['scale'] for x in cs}, reverse=True),
                    'follows': sum(x['method'] == 'timed' for x in cs),
                    'pass_range': [min(x['pass_at'] for x in cs), max(x['pass_at'] for x in cs)]})
    out.sort(key=lambda g: (-g['n'], g['median_lost']))
    return out


def main():
    pars, track = st.ctx()
    mp = an.load_map()
    os.makedirs(os.path.join(STUDY, 'plots'), exist_ok=True)
    os.makedirs(os.path.join(STUDY, 'csv'), exist_ok=True)
    ds = []
    for f in sorted(glob.glob(os.path.join(STUDY, 'defend', '*.json'))):
        d = json.load(open(f))
        if 'error' in d:
            print(d['id'], 'ERROR', d['error'])
            continue
        ds.append(d)
    rows = []
    for d in ds:
        plot_case(os.path.join(STUDY, 'plots', 'def_%s.png' % d['id']), d, track, mp)
        sides = d['att'].get('sides', {})
        best = min(sides.items(), key=lambda kv: kv[1]['time_lost']) if sides else None
        r = {'id': d['id'], 'start': d['start'], 'line': d['line'], 'scale': d['k'],
             'us_cost': d['us']['cost_at_scale'], 'us_cost_full': d['us']['cost'], 'closed': best is None,
             'tries': len(d['tries']), 'valid': sum(1 for t in d['tries'] if t.get('valid')),
             'free_peak_grip': d['att']['free_peak_grip'], 'sides': {}}
        for side, m in sides.items():
            r['sides'][side] = {q: m[q] for q in ('time_lost', 'min_room', 'min_side_gap', 'min_wall', 'squeeze_m',
                                                  'peak_grip', 'grip_over_95_m', 'pass_s', 'alongside_m', 'z0', 'z1')}
        if best:
            r['best_side'] = best[0]
            r['best'] = r['sides'][best[0]]
            r['grip_rel'] = best[1]['peak_grip'] / d['att']['free_peak_grip']
        rows.append(r)
    for start in START_NAMES:
        plot_lines(os.path.join(STUDY, 'plots', 'def_lines_%s.png' % start), ds, track, mp, start)
    strat = attack_strategies(track)
    plot_features(os.path.join(STUDY, 'plots', 'porto_features.png'), track, mp, strat)
    json.dump({'cases': rows, 'attack_strategies': strat, 'start_names': START_NAMES, 'line_names': LINE_NAMES,
               'starts': {k: v for k, v in dfd.STARTS.items()}},
              open(os.path.join(STUDY, 'defend_summary.json'), 'w'), indent=1)
    with open(os.path.join(STUDY, 'csv', 'defend_summary.csv'), 'w') as f:
        f.write('case,start,line,leader_scale,our_cost_s,closed,attacker_side,attacker_time_lost_s,min_room_m,'
                'min_side_gap_m,min_wall_m,squeeze_m,peak_grip_vs_free,other_side,other_time_lost_s,other_min_room_m\n')
        for r in rows:
            b = r.get('best') or {}
            o = [(s, m) for s, m in r['sides'].items() if s != r.get('best_side')]
            f.write('%s,%s,%s,%.1f,%.4f,%d,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n' % (
                r['id'], r['start'], r['line'], r['scale'], r['us_cost'], r['closed'], r.get('best_side', ''),
                *('' if b.get(q) is None else '%.4f' % b[q] for q in ('time_lost', 'min_room', 'min_side_gap',
                                                                       'min_wall', 'squeeze_m')),
                '' if 'grip_rel' not in r else '%.3f' % r['grip_rel'],
                o[0][0] if o else '', '%.4f' % o[0][1]['time_lost'] if o else '',
                '%.4f' % o[0][1]['min_room'] if o else ''))
    for r in sorted(rows, key=lambda r: (r['start'], r['line'], -r['scale'])):
        b = r.get('best')
        print('%-24s us %+.3f  %s' % (r['id'], r['us_cost'], 'CLOSED' if not b else
              '%-5s +%.3f room %.2f wall %.2f side %s squeeze %.1f grip x%.2f' % (
                  r['best_side'], b['time_lost'], b['min_room'], b['min_wall'],
                  '-' if b['min_side_gap'] is None else '%.2f' % b['min_side_gap'], b['squeeze_m'], r['grip_rel'])))
    print()
    for g in strat:
        print('%-45s n %2d median %+.3f best %+.3f (%s) scales %s pass %.1f-%.1f' % (
            g['label'], g['n'], g['median_lost'], g['best_lost'], g['example'], g['scales'], *g['pass_range']))


if __name__ == '__main__':
    main()
