import sys, tempfile
sys.path.insert(0, '/study/scripts')
import numpy as np
import defend as dfd, sweep_timed as st
pars, track = st.ctx()
wo = pars['optim_opts']['width_opt']
Wd = dfd.window(2.0, 1.0)
rel = Wd['s_nodes'] - Wd['s_nodes'][0]
print('sign', dfd.inside_sign(track, 12.0), 'rel end', rel[-1], 's0', Wd['s_nodes'][0])
w_r, w_l = dfd.line_widths(track, Wd['idx'], rel, Wd['s_nodes'][0], 12.0, dfd.LINES['in45'], wo)
idx = Wd['idx']
for i in range(0, len(idx), 8):
    print('%5.1f wr %.2f wl %.2f -> wr %.2f wl %.2f n_rl %+.2f' % (rel[i], track.w_right[idx][i], track.w_left[idx][i], w_r[i], w_l[i], track.n_rl[idx][i]))
with tempfile.TemporaryDirectory() as w:
    r = dfd.solve(Wd, w_r, w_l, 1.0, w)
    print(r['status'], r['t'][-1]); n = r['x'][:, 3]
    print(np.round(n[::8], 2))
