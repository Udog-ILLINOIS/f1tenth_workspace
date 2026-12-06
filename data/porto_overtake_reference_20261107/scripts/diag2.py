import sys, os, json, tempfile, numpy as np
sys.argv=['x']; sys.path.insert(0,'/study/scripts')
import sweep_timed as st
from planning import segment_geometry as sg
pars, track = st.ctx()
c = json.load(open('/study/cases/s05.0_g1.0_k0.8.json'))
resp = c['modes']['B']; r = resp['sides']['left']
w = resp['window']; i = w['i0'] + np.arange(w['points']); s_nodes = track.rl_of_ref(i * track.h)
W = st.setup(5.0)
print('windows: untimed B', w['points'], 'timed C', len(W['idx']), 'same start', w['i0'] == W['i0'])
L = 0.55
s_opp_at, T_opp = st.opponent_clock(track, W['s_car_exact'] + 1.0, 0.8)
t = np.array(r['t']); lead = s_nodes - s_opp_at(t); rel = s_nodes - s_nodes[0]
al = np.abs(lead) < L
print('alongside rel %.2f-%.2f m, ends lead %.2f' % (rel[al][0], rel[al][-1], lead[-1]))
# timed problem over the same B window length, zone = alongside +-0.3
idx = W['idx'][:w['points']]
W2 = dict(W, idx=idx, seed=W['seed'][:w['points']])
s2 = s_nodes; n_opp = track.n_rl[idx]
z0, z1 = rel[al][0] - 0.01, rel[al][-1] + 0.01
zone = (rel >= z0) & (rel <= z1)
tb = np.column_stack((np.where(rel < z0, T_opp(s2 + L), -1e3), np.where(rel > z1, T_opp(s2 - L), 1e3)))
viol_lo = (t < tb[:, 0] - 1e-6).sum(); viol_hi = (t > tb[:, 1] + 1e-6).sum()
print('untimed solution violates lo at', viol_lo, 'hi at', viol_hi, 'points')
wr, wl = sg.block_widths(track.w_right[idx], track.w_left[idx], zone, n_opp, 0.27/2+0.05+pars['veh_params']['width']/2 - 0.25, 'left')
guess = np.column_stack((np.array(r['rows'])[:, 5], np.zeros(len(t)), np.zeros(len(t)), np.array(r['n']), W2['seed'][:, 4]))
work = tempfile.mkdtemp()
for name, g in (('guess = untimed solution', guess), ('guess = raceline', None)):
    res = st.solve_timed(W2, wr, wl, tb, work, g)
    print(name, res['status'], res['iterations'], round(res['solve_time'], 1), round(res['t'][-1], 3) if res['success'] else '', 'untimed', round(t[-1], 3))
