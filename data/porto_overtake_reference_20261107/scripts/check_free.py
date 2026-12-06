"""Sanity: timed solver with no opponent (free widths, open time bounds) vs raceline seed time, window C."""
import sys, tempfile
sys.argv = ['x']
sys.path.insert(0, '/study/scripts')
import numpy as np
import sweep_timed as st
pars, track = st.ctx()
for s0 in (17.5, 0.0, 10.0):
    W = st.setup(s0)
    idx = W['idx']
    tb = np.column_stack((np.full(len(idx), -1e3), np.full(len(idx), 1e3)))
    with tempfile.TemporaryDirectory() as work:
        res = st.solve_timed(W, track.w_right[idx], track.w_left[idx], tb, work)
    t = res.get('t')
    tt = float(np.asarray(t)[-1]) if t is not None else res.get('time')
    print('s0 %.1f seed %.3f free %s status %s' % (s0, W['seed_time'], tt, res['status']), flush=True)
