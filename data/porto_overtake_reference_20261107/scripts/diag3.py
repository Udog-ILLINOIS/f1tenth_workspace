import sys, tempfile, numpy as np
sys.argv=['x']; sys.path.insert(0,'/study/scripts')
import sweep_timed as st
from planning import segment_geometry as sg
pars, track = st.ctx()
veh, wo = pars['veh_params'], pars['optim_opts']['width_opt']
print('veh length/width', veh['length'], veh['width'], 'width_opt', wo)
W = st.setup(5.0); idx = W['idx']; s_nodes = W['s_nodes']; rel = s_nodes - s_nodes[0]
L = (0.5 + veh['length'])/2 + 0.05; clear_n = 0.135 + 0.05 + veh['width']/2
s_opp_at, T_opp = st.opponent_clock(track, W['s_car_exact'] + 1.0, 0.8)
n_opp = track.n_rl[idx]
full = np.ones(len(idx), bool)
wr, wl = sg.block_widths(track.w_right[idx], track.w_left[idx], full, n_opp, clear_n - wo/2, 'left')
room = wr + wl - wo
for z in np.arange(1.5, 10.1, 0.5): print('rel %.1f room %.3f' % (z, np.interp(z, rel, room)))
work = tempfile.mkdtemp()
for z0, z1 in ((2.0, 9.2), (2.0, 9.4), (2.0, 9.6)):
    zone = (rel >= z0) & (rel <= z1)
    tb = np.column_stack((np.where(rel < z0, T_opp(s_nodes + L), -1e3), np.where(rel > z1, T_opp(s_nodes - L), 1e3)))
    wr_z, wl_z = sg.block_widths(track.w_right[idx], track.w_left[idx], zone, n_opp, clear_n - wo/2, 'left')
    r = st.solve_timed(W, wr_z, wl_z, tb, work)
    print(z0, z1, r['status'], r['iterations'], round(r['solve_time'], 1), round(r['t'][-1], 3) if r['success'] else '')
