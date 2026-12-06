#!/usr/bin/env python3
"""Porto defence study: we lead, and pick a line that leaves the car behind us only a tight route past, or none.

  /opt/tum_venv/bin/python -I defend.py [--jobs N] [--only CASE_ID ...]

No reactions are modelled. We drive a fixed line (the raceline, or a line that holds the inside of the next
hairpin, swings wide on its exit, or both); our car then occupies known space at known times. The attacker,
GAP m behind on the raceline, gets the best minimum-time route past that it has (the timed zone search of
sweep_timed.py with the roles swapped: our car is the moving obstacle), and that route is scored for how tight
it is: does it exist, how much room it leaves, how much grip it needs, how much time it loses.

Speeds: as in the attack study, the attacker is the full car (TUM model, raceline speed at its start) and the
leading car drives its line at SCALE = 0.9 / 0.8 / 0.7 of that line's own timing, so the attacker is 11 / 25 / 43 %
faster. (Scaling the attacker's grip instead does not work on porto: the hairpins are limited by steering lock,
not grip, so 1.56 x grip made it only 6.7 % faster.) A car a few percent faster cannot pass within the window at
all: from 1 m behind it must gain ~1.55 m, which at +5 % takes ~31 m of track.

Lines (d: our centre's largest distance from the wall on the covered side; the attacker needs >= 0.57 m there:
its 0.25 m wall margin + 0.32 m clearance to our centre):
  rl          the global raceline
  in45/65     inside of the hairpin held to its apex (d 0.45 closed, 0.65 tight), from up to 6 m before
              it, from 4 m after our start at the earliest, with a 3 m ramp in (no instant line changes)
  inx45       inside closed through the exit too, to apex + 3 m (against the switchback)
  wide        the wide swing: outside held on the approach to 2.5 m before the apex, then free (late apex); only
              from the long-approach starts (from the braking starts there is no room to set it up)
Outputs /study/defend/<case>.json.
"""
import argparse
import copy
import json
import os
import sys
import tempfile
import time
from multiprocessing import Pool

sys.path.insert(0, '/study/scripts')
import numpy as np  # noqa: E402
import sweep_timed as st  # noqa: E402
if os.environ.get('MAX_ITER'):              # re-runs of cases that hit the cap
    st.IPOPT['ipopt.max_iter'] = int(os.environ['MAX_ITER'])
import tum_segment as ts  # noqa: E402
import opt_mintime_traj  # noqa: E402
from planning import segment_geometry as sg  # noqa: E402

OUT = '/study/defend'
GAP = 1.0                                   # centre to centre: 0.5 m bumper to bumper
KS = (0.9, 0.8, 0.7)                        # the leading car's speed, x its line's timing
# our start on the raceline, and the hairpin apex we defend (raceline metres)
STARTS = {'h1_straight': (2.0, 12.0), 'h1_braking': (7.0, 12.0), 'h2_sweeper': (14.5, 24.3), 'h2_braking': (20.0, 24.3)}
LINES = {'rl': [], 'in45': [('in', 0.45)], 'in65': [('in', 0.65)], 'inx45': [('inx', 0.45)],
         'wide': [('wide', 0.45)]}
RAMP, RAMP_RATE = 3.0, 0.3                   # m, m of d per m
L = (st.OPP_L + 0.50) / 2 + st.M_S
CLEAR_N = st.OPP_W / 2 + st.M_D + 0.27 / 2
MIN_ZONE, MAX_ZONE, INSET = 1.5, 14.0, 0.2
WALL = 0.135                                 # half car width: wall clearance = bound distance - this
_PARS = {}


def pars_k(k):
    if k not in _PARS:
        p, _ = st.ctx()
        p = copy.deepcopy(p)
        p['optim_opts']['mue'] *= k ** 2
        p['vehicle_params_mintime']['power_max'] *= k ** 3
        p['vehicle_params_mintime']['f_drive_max'] *= k ** 2
        p['vehicle_params_mintime']['f_brake_max'] *= k ** 2
        p['veh_params']['v_max'] *= k
        _PARS[k] = p
    return _PARS[k]


def window(s0, k):
    """sweep_timed.setup at s0 with speeds (start state, seed, end state) scaled by k."""
    W = st.setup(s0)
    W = {**W, 'seed': W['seed'].copy(), 'x0': list(W['x0'])}
    W['seed'][:, 0] *= k
    W['seed'][:, 2] *= k
    W['x0'][0] *= k
    W['x0'][2] *= k
    return W


def solve(W, w_r, w_l, k, work, tb=None):
    _, track = st.ctx()
    p = copy.deepcopy(pars_k(k))
    n = len(W['idx'])
    if tb is None:
        tb = np.column_stack((np.full(n, -1e3), np.full(n, 1e3)))
    p['optim_opts']['segment'] = {
        'kappa': track.kappa[W['idx']], 'x0': W['x0'], 'delta0': W['delta0'], 'x_guess': W['seed'],
        'x_end': W['seed'][-1].copy(), 'w_end': ts.DEFAULTS['end_weights'], 'time_bounds': tb,
        'ipopt': {'ipopt.print_level': 0, 'print_time': 0, 'ipopt.sb': 'yes', **st.IPOPT}}
    reftrack = np.column_stack((track.xy[W['idx']], w_r, w_l))
    return opt_mintime_traj.src.opt_mintime.opt_mintime(
        reftrack=reftrack, coeffs_x=None, coeffs_y=None, normvectors=track.normvec[W['idx']], pars=p,
        tpamap_path=None, tpadata_path=None, export_path=work, print_debug=False, plot_debug=False)


def inside_sign(track, s_apex):
    """-1 if the hairpin's inside is on the right (n < 0), +1 if on the left."""
    i = int(round(track.ref_of_rl(s_apex) / track.h)) % track.m
    return -1 if track.kappa_rl[i] < 0 else 1


def line_widths(track, idx, rel, s_start, s_apex, spec, width_opt):
    """Track bounds for one of our defensive lines (bound terms: TUM keeps our centre width_opt / 2 inside)."""
    w_r, w_l = track.w_right[idx].astype(float).copy(), track.w_left[idx].astype(float).copy()
    sgn = inside_sign(track, s_apex)
    a_rel = (s_apex - s_start) % track.lap_rl     # s_start is unwrapped (may be a lap on)
    z_in = max(4.0, a_rel - 6.0)
    for what, d in spec:
        z1 = {'in': a_rel, 'inx': a_rel + 3.0, 'wide': a_rel - 2.5}[what]
        cover = -sgn if what == 'wide' else sgn
        # d along the zone, with a ramp in: d + RAMP_RATE * (z_in - rel) before z_in
        d_eff = np.where(rel < z_in, d + RAMP_RATE * (z_in - rel), d)
        m = (rel >= max(1.0, z_in - RAMP)) & (rel <= z1)
        d = d_eff
        # centre within d of the covered wall: right wall at n = -w_r, left wall at n = +w_l
        if cover < 0:                        # n <= -w_r + d  ->  w_l' - width_opt/2 = -w_r + d
            w_l = np.where(m, np.minimum(w_l, -w_r + d + width_opt / 2), w_l)
        else:                                # n >= w_l - d   ->  -w_r' + width_opt/2 = w_l - d
            w_r = np.where(m, np.minimum(w_r, -w_l + d + width_opt / 2), w_r)
    return w_r, w_l


class Clock:
    """Our car along the raceline metres: solved segment, then the raceline beyond its end (at speed 1)."""

    def __init__(self, track, s_nodes, t, n, scale=1.0):
        rl, lap = track.raceline
        s_tail = s_nodes[-1] + np.linspace(0, 30, 301)[1:]
        _, T_rl = st.opponent_clock(track, s_nodes[-1], 1.0)
        t_tail = t[-1] + T_rl(s_tail) - T_rl(s_nodes[-1])
        n_tail = track.n_at(track.ref_of_rl(s_tail))
        self.s = np.concatenate((s_nodes, s_tail))
        self.t = np.concatenate((t, t_tail)) / scale
        self.n = np.concatenate((n, n_tail))

    def T(self, s):                          # time we reach s
        return np.interp(s, self.s, self.t, left=-1e3, right=1e3)

    def s_at(self, t):
        return np.interp(t, self.t, self.s)

    def n_at_s(self, s):
        return np.interp(s, self.s, self.n)

    def band(self, s):
        """Lowest / highest n we have within +-L of s (where we can be while the attacker is at s)."""
        lo, hi = [], []
        for si in np.atleast_1d(s):
            nn = self.n_at_s(np.linspace(si - L, si + L, 11))
            lo.append(nn.min())
            hi.append(nn.max())
        return np.array(lo), np.array(hi)


def runs(mask):
    return st.runs(mask)


def tightness(track, W, x, t, rows, us, k, base_time):
    """How hard the attacker's route is."""
    idx, s_nodes = W['idx'], W['s_nodes']
    n = x[:, 3]
    v = rows[:, 5]
    kap = rows[:, 4]
    ax = rows[:, 6]
    ay = v ** 2 * kap
    g_use = np.hypot(ax, ay) / (pars_k(k)['optim_opts']['mue'] * 9.81)
    wall = np.minimum(track.w_left[idx] - n, n + track.w_right[idx]) - WALL
    s_us = us.s_at(t)
    along = np.abs(s_nodes - s_us) < L
    side_gap = np.abs(n - us.n_at_s(s_us)) - 0.27
    gap_along = np.where(along, side_gap, np.inf)
    room = np.minimum(wall, gap_along)
    squeeze = (gap_along < st.M_D + 0.05) | (wall < 0.115 + 0.05)     # within 5 cm of the closest allowed
    ds = np.diff(s_nodes, prepend=s_nodes[0])
    lead = s_nodes - s_us
    k_pass = int(np.argmax(lead >= 0.50)) if (lead >= 0.50).any() else None
    return {
        'time_lost': float(t[-1] - base_time), 'time': float(t[-1]),
        'min_side_gap': float(gap_along.min()) if along.any() else None,
        'min_wall': float(wall.min()), 'min_room': float(room.min()),
        'squeeze_m': float(ds[squeeze].sum()),
        'peak_grip': float(g_use.max()), 'grip_over_95_m': float(ds[g_use > 0.95].sum()),
        'pass_s': None if k_pass is None else float(s_nodes[k_pass] - s_nodes[0]),
        'alongside_m': float(ds[along].sum()),
    }


def run(case):
    cid, start, line, k = case                     # k: the leading car's speed scale
    path = os.path.join(OUT, cid + '.json')
    if os.path.exists(path):
        return cid, 'cached'
    t0 = time.time()
    pars, track = st.ctx()
    width_opt = pars['optim_opts']['width_opt']
    s_lead, s_apex = STARTS[start]
    out = {'id': cid, 'start': start, 'line': line, 'k': k, 's_lead': s_lead, 's_apex': s_apex, 'gap': GAP,
           'tries': []}
    with tempfile.TemporaryDirectory() as work:
        # our line
        Wd = window(s_lead, 1.0)
        rel_d = Wd['s_nodes'] - Wd['s_nodes'][0]
        w_r, w_l = line_widths(track, Wd['idx'], rel_d, Wd['s_nodes'][0], s_apex, LINES[line], width_opt)
        rd = solve(Wd, w_r, w_l, 1.0, work)
        rf = solve(Wd, track.w_right[Wd['idx']], track.w_left[Wd['idx']], 1.0, work)
        if not (rd['success'] and rf['success']):
            out['error'] = 'our line: %s / free: %s' % (rd['status'], rf['status'])
            json.dump(out, open(path, 'w'))
            return cid, out['error']
        us = Clock(track, Wd['s_nodes'], rd['t'], rd['x'][:, 3], k)
        out['us'] = {'time': float(rd['t'][-1]), 'free_time': float(rf['t'][-1]),
                     'cost': float(rd['t'][-1] - rf['t'][-1]), 'cost_at_scale': float((rd['t'][-1] - rf['t'][-1]) / k), 'i0': int(Wd['i0']), 'points': len(Wd['idx']),
                     't': rd['t'].tolist(), 'n': rd['x'][:, 3].tolist(),
                     'rows': ts.rows_of(track, Wd['idx'], rd).tolist()}
        # the attacker
        Wa = window(Wd['s_car_exact'] - GAP, 1.0)
        idx, s_nodes = Wa['idx'], Wa['s_nodes']
        rel = s_nodes - s_nodes[0]
        out['gap_actual'] = float(Wd['s_car_exact'] - Wa['s_car_exact'])
        ra = solve(Wa, track.w_right[idx], track.w_left[idx], 1.0, work)
        if not ra['success']:
            out['error'] = 'attacker free: %s' % ra['status']
            json.dump(out, open(path, 'w'))
            return cid, out['error']
        base_time = float(ra['t'][-1])
        rows_f = ts.rows_of(track, idx, ra)
        mu_g = pars['optim_opts']['mue'] * 9.81
        out['att'] = {'free_time': base_time, 'i0': int(Wa['i0']), 'points': len(idx),
                      'free_peak_grip': float((np.hypot(rows_f[:, 6], rows_f[:, 5] ** 2 * rows_f[:, 4]) / mu_g).max()),
                      'free_t': ra['t'].tolist(), 'free_n': ra['x'][:, 3].tolist()}
        t_lo_all = us.T(s_nodes + L)
        t_hi_all = us.T(s_nodes - L)
        n_lo, n_hi = us.band(s_nodes)
        tried = {}

        def side_widths(side, mask):
            n_ref = n_hi if side == 'left' else n_lo
            return sg.block_widths(track.w_right[idx], track.w_left[idx], mask, n_ref, CLEAR_N - width_opt / 2, side)

        def try_zone(side, z0, z1):
            key = (side, round(z0, 2), round(z1, 2))
            if key in tried:
                return tried[key]
            zone = (rel >= z0) & (rel <= z1)
            wr_z, wl_z = side_widths(side, zone)
            if (wr_z + wl_z - width_opt < -1e-9).any():
                tried[key] = None
                return None
            tb = np.column_stack((np.where(rel < z0, t_lo_all, -1e3), np.where(rel > z1, t_hi_all, 1e3)))
            res = solve(Wa, wr_z, wl_z, 1.0, work, tb)
            tr = {'side': side, 'z0': float(z0), 'z1': float(z1), 'status': res['status'],
                  'iter': int(res['iterations'])}
            if res['success']:
                x, t = res['x'], res['t']
                x_end = Wa['seed'][-1]
                resid = {'n': float(x[-1, 3] - x_end[3]), 'xi': float(sg.wrap_angle(x[-1, 4] - x_end[4])),
                         'v': float(x[-1, 0] - x_end[0])}
                s_us = us.s_at(t)
                near = np.abs(s_nodes - s_us) < L - 1e-3
                near[0] = False
                clash = near & (np.abs(x[:, 3] - us.n_at_s(s_us)) < CLEAR_N - 1e-3)
                ahead = s_nodes[-1] - s_us[-1] - 0.50
                tr.update({'time': float(t[-1]), 'resid': resid, 'clash': int(clash.sum()), 'ahead': float(ahead)})
                tr['valid'] = (not clash.any()) and ahead > 0 and all(abs(resid[q]) <= st.TOL[q] for q in st.TOL)
                if tr['valid']:
                    tr['_sol'] = (res, x, t)
            out['tries'].append({q: v for q, v in tr.items() if q != '_sol'})
            if os.environ.get('VERBOSE'):
                print('  %s %s %.1f-%.1f %s %s' % (cid, side, z0, z1, tr['status'],
                      '' if 'time' not in tr else '%.3f valid %s' % (tr['time'] - base_time, tr['valid'])), flush=True)
            tried[key] = tr
            return tr

        out['runs'] = []
        z_min = 0.7 * 2 * L / (1 - k)                # side by side for about 2 L / (1 - scale), less some slack
        if True:
            for side in ('left', 'right'):
                full = np.ones(len(idx), dtype=bool)
                wr_f, wl_f = side_widths(side, full)
                room = (wr_f + wl_f - width_opt) >= 0
                for a, b in runs(room):
                    ra_, rb_ = rel[a], rel[b]
                    out['runs'].append([side, float(ra_), float(rb_)])
                    if rb_ - ra_ < z_min + 2 * INSET:
                        continue
                    z0s = [ra_ + INSET] + [z for z in (ra_ + 2.0, ra_ + 4.0, ra_ + 6.0) if z < rb_ - z_min]
                    z1s = [rb_ - INSET] + [z for z in (rb_ - 2.0, rb_ - 4.0, rb_ - 6.0) if z > ra_ + z_min]
                    for z0 in z0s:
                        for z1 in z1s:
                            if z_min <= z1 - z0 <= MAX_ZONE:
                                try_zone(side, z0, z1)
                    if rb_ - ra_ > MAX_ZONE:                    # long room: slide a window along it
                        for z0 in np.arange(ra_ + INSET, rb_ - 4.0, 2.0):
                            for ln in (z_min, z_min + 3.0, z_min + 6.0):
                                if z0 + ln <= rb_ - INSET:
                                    try_zone(side, z0, z0 + ln)
            for side in ('left', 'right'):
                for _ in range(2):
                    cands = [tr for tr in tried.values() if tr and tr.get('valid') and tr['side'] == side]
                    if not cands:
                        break
                    b = min(cands, key=lambda tr: tr['time'])
                    for dz0, dz1 in ((-1, 0), (1, 0), (0, -1), (0, 1), (-0.5, 0), (0.5, 0), (0, -0.5), (0, 0.5)):
                        z0, z1 = b['z0'] + dz0, b['z1'] + dz1
                        if z0 >= 0 and MIN_ZONE <= z1 - z0 and z1 <= rel[-1]:
                            try_zone(side, z0, z1)
        out['att']['sides'] = {}
        for side in ('left', 'right'):
            cands = [tr for tr in tried.values() if tr and tr.get('valid') and tr['side'] == side]
            if not cands:
                continue
            b = min(cands, key=lambda tr: tr['time'])
            res, x, t = b['_sol']
            rows = ts.rows_of(track, idx, res)
            m = tightness(track, Wa, x, t, rows, us, 1.0, base_time)
            m.update({'z0': b['z0'], 'z1': b['z1'], 't': t.tolist(), 'n': x[:, 3].tolist(), 'rows': rows.tolist()})
            out['att']['sides'][side] = m
    out['wall_s'] = time.time() - t0
    with open(path, 'w') as f:
        json.dump(out, f)
    sides = out['att']['sides']
    return cid, 'us %+.3f s; %s; %d tries, %.0f s' % (
        out['us']['cost'], ', '.join('%s %+.3f room %.2f grip %.2f' % (s, m['time_lost'], m['min_room'], m['peak_grip'])
                                     for s, m in sides.items()) or 'no pass', len(out['tries']), out['wall_s'])


def cases():
    for start in STARTS:
        for line in LINES:
            if line == 'wide' and start.endswith('braking'):
                continue
            for k in KS:
                yield '%s_%s_k%.1f' % (start, line, k), start, line, k


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--jobs', type=int, default=3)
    ap.add_argument('--only', nargs='*')
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    todo = [c for c in cases() if not a.only or c[0] in a.only]
    # longest first: the attacker searches, then the cheap ones
    todo.sort(key=lambda c: c[3])                 # slowest leader first: those searches have the most room
    print('%d cases' % len(todo), flush=True)
    with Pool(a.jobs) as p:
        for i, (cid, msg) in enumerate(p.imap_unordered(run, todo), 1):
            print('[%d/%d] %s %s' % (i, len(todo), cid, msg), flush=True)


if __name__ == '__main__':
    main()
