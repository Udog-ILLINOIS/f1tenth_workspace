import sys, os, json, tempfile, numpy as np
sys.argv=['x']; sys.path.insert(0,'/study/scripts')
import sweep_timed as st
from planning import segment_geometry as sg
pars, track = st.ctx()
W = st.setup(5.0)
idx = W['idx']; n = len(idx)
work = tempfile.mkdtemp()
free = np.column_stack((np.full(n, -1e3), np.full(n, 1e3)))
r = st.solve_timed(W, track.w_right[idx], track.w_left[idx], free, work)
print('inactive bounds:', r['status'], r['iterations'], round(r['solve_time'],1), 't', round(r['t'][-1],3) if r['success'] else '')
# lower bound only at mid point: t_k >= t_free_k + 0.1 for k in middle
if r['success']:
    t = r['t']; tb = free.copy(); tb[n//3, 0] = t[n//3] + 0.1
    r2 = st.solve_timed(W, track.w_right[idx], track.w_left[idx], tb, work)
    print('one lo bound +0.1 s:', r2['status'], r2['iterations'], round(r2['solve_time'],1), round(r2['t'][n//3]-t[n//3],3) if r2['success'] else '')
    tb = free.copy(); tb[n//3:, 0] = t[n//3:] + 0.1
    r3 = st.solve_timed(W, track.w_right[idx], track.w_left[idx], tb, work)
    print('lo bounds from third:', r3['status'], r3['iterations'], round(r3['solve_time'],1))
