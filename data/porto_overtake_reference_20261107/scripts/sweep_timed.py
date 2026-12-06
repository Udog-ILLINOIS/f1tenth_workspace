#!/usr/bin/env python3
"""Porto overtaking reference, timed formulation (TUM venv; opt_mintime_timed.py mounted over opt_mintime.py).

  /opt/tum_venv/bin/python -I sweep_timed.py [--jobs N] [--only CASE_ID ...]

The opponent drives the global raceline at SCALE x its speed profile, so where it is at time t is known exactly,
and at any raceline arc length s it is at the raceline's lateral offset. A pass is then fixed by a zone
[z0, z1] (raceline metres from the car) and a side:
  before z0  we reach every point after the opponent's centre is L + m_s ahead of it (we are behind)
  in the zone  the opponent's band (its raceline offset +- clear_n) is cut out of the track on the other side
  after z1   we reach every point before the opponent's centre is within L + m_s behind it (we are ahead)
Each (zone, side) is one minimum-time segment (TUM opt_mintime, same vehicle model as the raceline) from the car
to the C window end (after the second corner), its end pulled onto the raceline's state. Zones are enumerated
on a grid inside the stretches where that side has room; the fastest valid one is the optimal overtake. A solution
is valid when IPOPT converges, the end is on the raceline (tolerances), and at its own timing it never comes
within the margins of the opponent anywhere. Perfect control, localization and prediction.
"""
import argparse
import copy
import json
import os
import sys
import tempfile
import time
from multiprocessing import Pool

sys.path.insert(0, '/root/ws/src/planning')
sys.path.insert(0, '/root/ws/src/planning/planning')
import numpy as np  # noqa: E402
import tum_segment as ts  # noqa: E402
import opt_mintime_traj  # noqa: E402
from planning import segment_geometry as sg  # noqa: E402
from planning.tum_mintime import load_pars  # noqa: E402

TRACK = '/root/ws/tracks/porto_20261029_1617'
INI = '/root/ws/src/planning/config/racecar.ini'
OUT = '/study/cases_timed'
S0 = np.arange(0.0, 27.5, 2.5)
GAPS = (1.0, 2.0)
SCALES = (0.9, 0.8, 0.7)
M_S, M_D = 0.05, 0.05             # margins along / beside the opponent [m]
OPP_L, OPP_W = 0.50, 0.27
ZONE_STEP = 1.0                   # zone ends on this grid [m]
MIN_ZONE = 1.0
MAX_ZONE = 14.0
COARSE = 2.0                      # zone starts on this grid [m], then refined to 0.5 m
TOL = {'n': 0.05, 'xi': 0.05, 'v': 0.2}
IPOPT = {**ts.DEFAULTS['ipopt'], 'ipopt.max_iter': 200}
_CTX = {}


def ctx():
    if not _CTX:
        pars = load_pars(INI)
        _CTX['pars'] = pars
        _CTX['track'] = ts.Track(os.path.join(TRACK, 'centerline.csv'), os.path.join(TRACK, 'raceline.csv'), pars)
    return _CTX['pars'], _CTX['track']


def opponent_clock(track, s_opp0, scale):
    """(s_opp(t), T_opp(s)): its raceline arc length at our time t, and our time when it reaches arc length s."""
    rl_rows, lap = track.raceline
    s_c = np.append(rl_rows[:, 0], lap)
    v_c = np.maximum(np.append(rl_rows[:, 5], rl_rows[0, 5]), 0.1)
    t_c = np.concatenate(([0.0], np.cumsum(2.0 * np.diff(s_c) / (v_c[:-1] + v_c[1:]))))
    t_lap = t_c[-1]

    def t_of_s(s):
        s = np.asarray(s, dtype=float)
        k = np.floor(s / lap)
        return k * t_lap + np.interp(s - k * lap, s_c, t_c)

    def s_of_t(t):
        t = np.asarray(t, dtype=float)
        k = np.floor(t / t_lap)
        return k * lap + np.interp(t - k * t_lap, t_c, s_c)
    t0 = float(t_of_s(s_opp0))
    return (lambda t: s_of_t(t0 + scale * np.asarray(t, dtype=float)),
            lambda s: (t_of_s(s) - t0) / scale)


def setup(s0):
    """Car on the raceline at s0 at its speed; the C window from it. Like tum_segment.plan."""
    pars, track = ctx()
    h = track.h
    rl, lap = track.raceline
    x, y = sg.raceline_point(track.raceline, s0, 0.0)
    s_car, n_car = sg.project_point(track.xy, np.arange(track.m) * h, (float(x), float(y)))
    i0 = int(round(s_car / h)) % track.m
    v0 = float(np.interp(s0 % lap, rl[:, 0], rl[:, 5]))
    yaw = float(np.interp(s0 % lap, rl[:, 0], np.unwrap(rl[:, 3]))) + np.pi / 2
    omega_z = v0 * track.kappa_rl[i0]
    delta0 = float(np.arctan(pars['vehicle_params_mintime']['wheelbase'] * track.kappa_rl[i0]))
    x0 = [v0, 0.0, omega_z, n_car, float(sg.wrap_angle(yaw - track.yaw[i0]))]
    s_car_rl = track.s_rl[i0]
    s_end_rl = sg.window_end(track.raceline, s_car_rl, 'C', kappa_min=0.2, min_straight_m=1.0, smooth_m=1.0,
                             min_turn=np.radians(30.0))
    s_cap_ref, _ = sg.cap_window(0.0, np.inf, track.lap_ref, 60.0, 0.75)
    n_cap = int(s_cap_ref / h) + 1
    length = min(int(np.ceil(track.ref_of_rl(s_end_rl) / h)) - i0 + 1, n_cap)
    i = i0 + np.arange(length)
    idx = i % track.m
    s_nodes = track.rl_of_ref(i * h)
    seed = np.column_stack((track.v_rl, np.zeros(track.m), track.v_rl * track.kappa_rl, track.n_rl,
                            track.xi_rl))[idx]
    seed_time = float(sg.segment_time(h, seed[:, 3], seed[:, 4], seed[:, 0], track.kappa[idx])[-1])
    return {'idx': idx, 's_nodes': s_nodes, 'seed': seed, 'x0': x0, 'delta0': delta0, 'seed_time': seed_time,
            'i0': i0, 's_car_exact': float(track.rl_of_ref(s_car))}


def zone_guess(W, rel, t_rl, t_lo, n_opp, zone, side, clear_n, w_r, w_l, width_opt):
    """Initial guess consistent with the timing: follow the opponent (arrive no earlier than the behind bound) up
    to the zone, then raceline pace; beside the opponent's band in the zone, raceline offset elsewhere (1.5 m
    ramps)."""
    seed = W['seed'].copy()
    z0 = rel[zone][0] if zone.any() else rel[-1]
    pre = rel < z0
    t_des = t_rl.copy()
    t_des[pre] = np.maximum.accumulate(np.maximum(t_rl[pre], t_lo[pre] + 0.02))
    k0 = int(np.argmax(~pre)) if (~pre).any() else len(rel) - 1
    t_des[~pre] = t_des[k0 - 1] + (t_rl[~pre] - t_rl[k0 - 1]) if k0 > 0 else t_rl[~pre]
    dt_rl, dt_des = np.diff(t_rl), np.maximum(np.diff(t_des), 1e-3)
    v = seed[:, 0].copy()
    v[1:] = np.clip(seed[1:, 0] * dt_rl / dt_des, 0.5, None)
    v = np.convolve(np.pad(v, 5, mode='edge'), np.ones(11) / 11, 'valid')
    v[0] = W['x0'][0]
    target = np.where(side == 'left', n_opp + clear_n + 0.03, n_opp - clear_n - 0.03)
    lo, hi = -w_r + width_opt / 2, w_l - width_opt / 2
    target = np.clip(target, lo, hi)
    # weight 1 in the zone, ramps to 0 over 1.5 m on both sides
    dz = np.where(zone, 0.0, np.minimum(np.abs(rel - rel[zone][0]), np.abs(rel - rel[zone][-1])) if zone.any() else 9)
    wgt = np.clip(1 - dz / 1.5, 0, 1)
    seed[:, 3] = (1 - wgt) * seed[:, 3] + wgt * target
    seed[:, 3] = np.clip(seed[:, 3], lo, hi)
    seed[0, 3] = W['x0'][3]
    seed[:, 2] = seed[:, 2] / np.maximum(W['seed'][:, 0], 0.1) * v
    seed[:, 0] = v
    return seed


def solve_timed(W, w_r, w_l, tb, work, guess=None):
    pars, track = ctx()
    p = copy.deepcopy(pars)
    p['optim_opts']['segment'] = {
        'kappa': track.kappa[W['idx']], 'x0': W['x0'], 'delta0': W['delta0'], 'x_guess': W['seed'] if guess is None else guess,
        'x_end': W['seed'][-1].copy(), 'w_end': ts.DEFAULTS['end_weights'], 'time_bounds': tb,
        'ipopt': {'ipopt.print_level': 0, 'print_time': 0, 'ipopt.sb': 'yes', **IPOPT}}
    reftrack = np.column_stack((track.xy[W['idx']], w_r, w_l))
    return opt_mintime_traj.src.opt_mintime.opt_mintime(
        reftrack=reftrack, coeffs_x=None, coeffs_y=None, normvectors=track.normvec[W['idx']], pars=p,
        tpamap_path=None, tpadata_path=None, export_path=work, print_debug=False, plot_debug=False)


def runs(mask):
    out, k = [], 0
    while k < len(mask):
        if mask[k]:
            j = k
            while j < len(mask) and mask[j]:
                j += 1
            out.append((k, j - 1))
            k = j
        else:
            k += 1
    return out


def run(case):
    cid, s0, gap, sc = case
    path = os.path.join(OUT, cid + '.json')
    if os.path.exists(path):
        return cid, 'cached'
    pars, track = ctx()
    veh, width_opt = pars['veh_params'], pars['optim_opts']['width_opt']
    W = setup(s0)
    idx, s_nodes = W['idx'], W['s_nodes']
    L = (OPP_L + veh['length']) / 2 + M_S                  # centre to centre along the line, with margin
    clear_n = OPP_W / 2 + M_D + veh['width'] / 2
    s_opp_at, T_opp = opponent_clock(track, W['s_car_exact'] + gap, sc)
    t_lo_all = T_opp(s_nodes + L)                          # behind: opponent passed s + L before we reach s
    t_hi_all = T_opp(s_nodes - L)                          # ahead: we reach s before it reaches s - L
    n_opp = track.n_rl[idx]
    rel = s_nodes - s_nodes[0]
    sd = W['seed']
    t_rl_nodes = sg.segment_time(track.h, sd[:, 3], sd[:, 4], sd[:, 0], track.kappa[idx])
    t_start = time.time()
    out = {'id': cid, 's0': s0, 'gap': gap, 'scale': sc, 'window': {'i0': W['i0'], 'points': len(idx),
           'length_m': float(rel[-1]), 's_start_rl': float(s_nodes[0])}, 'seed_time': W['seed_time'],
           'n_rl': n_opp.tolist(), 'tries': [], 'best': None}
    best = None
    tried = {}

    def try_zone(side, z0, z1, work):
        key = (side, round(z0, 2), round(z1, 2))
        if key in tried:
            return tried[key]
        zone = (rel >= z0) & (rel <= z1)
        tb = np.column_stack((np.where(rel < z0, t_lo_all, -1e3), np.where(rel > z1, t_hi_all, 1e3)))
        wr_z, wl_z = sg.block_widths(track.w_right[idx], track.w_left[idx], zone, n_opp, clear_n - width_opt / 2, side)
        if (wr_z + wl_z - width_opt < -1e-9).any():
            tried[key] = None
            return None
        g = zone_guess(W, rel, t_rl_nodes, t_lo_all, n_opp, zone, side, clear_n, wr_z, wl_z, width_opt)
        res = solve_timed(W, wr_z, wl_z, tb, work, None if os.environ.get('GUESS') != 'zone' else g)
        tr = {'side': side, 'z0': float(z0), 'z1': float(z1), 'success': bool(res['success']),
              'status': res['status'], 'iter': int(res['iterations']), 'solve_time': float(res['solve_time'])}
        if res['success']:
            x, t = res['x'], res['t']
            x_end = W['seed'][-1]
            resid = {'n': float(x[-1, 3] - x_end[3]), 'xi': float(sg.wrap_angle(x[-1, 4] - x_end[4])),
                     'v': float(x[-1, 0] - x_end[0])}
            near = np.abs(s_nodes - s_opp_at(t)) < L - 1e-3
            near[0] = False
            sep = np.abs(x[:, 3] - track.n_at(track.ref_of_rl(s_opp_at(t))))
            clash = near & (sep < clear_n - 1e-3)
            tr.update({'time': float(t[-1]), 'time_lost': float(t[-1] - W['seed_time']), 'resid': resid,
                       'clash_points': int(clash.sum()),
                       'ahead_gap': float(s_nodes[-1] - s_opp_at(t[-1]) - (OPP_L + veh['length']) / 2)})
            tr['valid'] = (not clash.any()) and all(abs(resid[k]) <= TOL[k] for k in TOL)
            if tr['valid']:
                tr['_sol'] = (res, x, t)
        out['tries'].append({k: v for k, v in tr.items() if k != '_sol'})
        if os.environ.get('VERBOSE'):
            print('  %s %s z %.1f-%.1f %s %d it %.1f s %s' % (cid, side, z0, z1, tr['status'], tr['iter'],
                  tr['solve_time'], '' if 'time' not in tr else 'lost %+.3f valid %s' % (tr['time_lost'], tr['valid'])),
                  flush=True)
        tried[key] = tr
        return tr

    # the zone has to be at least about 2 L / (1 - scale) long: we cover it while the opponent covers it less 2 L
    z_min = 0.85 * 2 * L / (1 - sc)
    with tempfile.TemporaryDirectory() as work:
        for side in ('left', 'right'):
            full = np.ones(len(idx), dtype=bool)
            w_r, w_l = sg.block_widths(track.w_right[idx], track.w_left[idx], full, n_opp,
                                       clear_n - width_opt / 2, side)
            room = (w_r + w_l - width_opt) >= 0
            for a, b in runs(room):
                ra, rb = rel[a], rel[b]
                if rb - ra < z_min:
                    out.setdefault('short_runs', []).append([side, float(ra), float(rb)])
                    continue
                for z0 in np.arange(ra, rb - z_min + 1e-9, COARSE):
                    for ln in (z_min, z_min + 2.0, z_min + 4.0):
                        if z0 + ln <= rb + 1e-9 and ln <= MAX_ZONE:
                            try_zone(side, z0, z0 + ln, work)
                    if rb - z0 <= MAX_ZONE:
                        for z1 in (rb, rb - 0.2, rb - 0.4):        # to the end of the room (clearance ~0 there)
                            if z1 - z0 >= z_min:
                                try_zone(side, z0, z1, work)
                for z0 in (ra + 0.2,):                            # just inside the start of the room
                    for z1 in (rb, rb - 0.2, rb - 0.4):
                        if z1 - z0 >= z_min and z1 - z0 <= MAX_ZONE:
                            try_zone(side, z0, z1, work)
        # refine around the best valid zone of each side
        for side in ('left', 'right'):
            cands = [tr for tr in tried.values() if tr and tr.get('valid') and tr['side'] == side]
            for _ in range(2):
                if not cands:
                    break
                b = min(cands, key=lambda tr: tr['time'])
                for dz0, dz1 in ((-1, 0), (1, 0), (0, -1), (0, 1), (-0.5, 0), (0.5, 0), (0, -0.5), (0, 0.5)):
                    z0, z1 = b['z0'] + dz0, b['z1'] + dz1
                    if z0 >= 0 and z1 - z0 >= MIN_ZONE and z1 <= rel[-1]:
                        try_zone(side, z0, z1, work)
                cands = [tr for tr in tried.values() if tr and tr.get('valid') and tr['side'] == side]
    valid = [tr for tr in tried.values() if tr and tr.get('valid')]
    if valid:
        b = min(valid, key=lambda tr: tr['time'])
        res, x, t = b['_sol']
        best = {k: v for k, v in b.items() if k != '_sol'}
        best.update({'rows': ts.rows_of(track, idx, res).tolist(), 't': t.tolist(), 'n': x[:, 3].tolist()})
        # the best of the other side too, for comparison
        other = [tr for tr in valid if tr['side'] != b['side']]
        if other:
            o = min(other, key=lambda tr: tr['time'])
            res, x, t = o['_sol']
            out['other_side'] = {**{k: v for k, v in o.items() if k != '_sol'},
                                 'rows': ts.rows_of(track, idx, res).tolist(), 't': t.tolist(), 'n': x[:, 3].tolist()}
    out['best'] = best
    out['wall_s'] = time.time() - t_start
    with open(path, 'w') as f:
        json.dump(out, f)
    nv = sum(1 for tr in out['tries'] if tr.get('valid'))
    return cid, '%d tries, %d valid, %s, %.0f s' % (
        len(out['tries']), nv, 'no pass' if best is None else '%s +%.3f s zone %.0f-%.0f m' % (
            best['side'], best['time_lost'], best['z0'], best['z1']), out['wall_s'])


def cases():
    for s0 in S0:
        for gap in GAPS:
            for sc in SCALES:
                yield 's%04.1f_g%.1f_k%.1f' % (s0, gap, sc), float(s0), gap, sc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--only', nargs='*')
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    todo = [c for c in cases() if not a.only or c[0] in a.only]
    print('%d cases' % len(todo), flush=True)
    with Pool(a.jobs) as p:
        for i, (cid, msg) in enumerate(p.imap_unordered(run, todo), 1):
            print('[%d/%d] %s %s' % (i, len(todo), cid, msg), flush=True)


if __name__ == '__main__':
    main()
