import sys, tempfile, time
sys.path.insert(0, '/study/scripts')
import numpy as np
import defend as dfd, sweep_timed as st
from planning import segment_geometry as sg
st.IPOPT['ipopt.max_iter'] = int(sys.argv[1])
pars, track = st.ctx(); wo = pars['optim_opts']['width_opt']
k = 1.25
with tempfile.TemporaryDirectory() as work:
    Wd = dfd.window(2.0, 1.0)
    rf = dfd.solve(Wd, track.w_right[Wd['idx']], track.w_left[Wd['idx']], 1.0, work)
    us = dfd.Clock(track, Wd['s_nodes'], rf['t'], rf['x'][:, 3])
    Wa = dfd.window(Wd['s_car_exact'] - 1.0, k)
    idx, s_nodes = Wa['idx'], Wa['s_nodes']; rel = s_nodes - s_nodes[0]
    print('starts', Wd['s_nodes'][0], s_nodes[0], 'v0', Wd['x0'][0], Wa['x0'][0])
    ra = dfd.solve(Wa, track.w_right[idx], track.w_left[idx], k, work)
    print('att free', ra['status'], ra['t'][-1], 'us free', rf['t'][-1])
    # where is the free attacker relative to us (no constraint)
    s_us = us.s_at(ra['t']); print('lead (free) every 10:', np.round((s_nodes - s_us)[::10], 2))
    lo, hi = us.band(s_nodes)
    for side, z0, z1 in (('right', 0.2, 7.1), ('right', 2.0, 9.0), ('left', 6.6, 12.6)):
        zone = (rel >= z0) & (rel <= z1)
        nref = hi if side == 'left' else lo
        wr, wl = sg.block_widths(track.w_right[idx], track.w_left[idx], zone, nref, dfd.CLEAR_N - wo / 2, side)
        tlo, thi = us.T(s_nodes + dfd.L), us.T(s_nodes - dfd.L)
        tb = np.column_stack((np.where(rel < z0, tlo, -1e3), np.where(rel > z1, thi, 1e3)))
        t0 = time.time(); r = dfd.solve(Wa, wr, wl, k, work, tb)
        print(side, z0, z1, r['status'], r['iterations'], '%.0f s' % (time.time() - t0), r['t'][-1] if r['success'] else '')
        print('   min room', np.round((wr + wl - wo).min(), 3))
