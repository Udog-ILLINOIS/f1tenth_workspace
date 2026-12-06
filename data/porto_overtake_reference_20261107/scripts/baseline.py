#!/usr/bin/env python3
"""Free (no opponent) minimum-time baseline for every window used by the sweeps.

The segment solver's own discretisation and end weights make its unconstrained time differ from the raceline's
timing over the same window (up to ~0.18 s), so time lost is measured against this baseline: the same solver,
same start, same end state, full track width, no time bounds. Output /study/baselines.json {"i0_points": time}.
"""
import glob, json, os, sys, tempfile
from multiprocessing import Pool
sys.argv = sys.argv[:1]
sys.path.insert(0, '/study/scripts')
import numpy as np
import sweep_timed as st
import tum_segment as ts

OUT = '/study/baselines.json'


def windows():
    w = {}
    for f in glob.glob('/study/cases/*.json'):
        c = json.load(open(f))
        for m in c['modes'].values():
            if 'window' in m:
                w[(c['s0'], m['window']['i0'], m['window']['points'])] = 1
    for f in glob.glob('/study/cases_timed/*.json'):
        c = json.load(open(f))
        w[(c['s0'], c['window']['i0'], c['window']['points'])] = 1
    return sorted(w)


def solve(key):
    s0, i0, pts = key
    pars, track = st.ctx()
    W = st.setup(s0)
    assert W['i0'] == i0, (s0, W['i0'], i0)
    idx = (i0 + np.arange(pts)) % track.m
    seed = np.column_stack((track.v_rl, np.zeros(track.m), track.v_rl * track.kappa_rl, track.n_rl, track.xi_rl))[idx]
    W = {**W, 'idx': idx, 'seed': seed}
    tb = np.column_stack((np.full(pts, -1e3), np.full(pts, 1e3)))
    with tempfile.TemporaryDirectory() as work:
        res = st.solve_timed(W, track.w_right[idx], track.w_left[idx], tb, work)
    t = float(np.asarray(res['t'])[-1]) if res['success'] else None
    return '%d_%d' % (i0, pts), t, res['status'], s0


if __name__ == '__main__':
    ws = windows()
    print(len(ws), 'windows', flush=True)
    out = json.load(open(OUT)) if os.path.exists(OUT) else {}
    todo = [k for k in ws if '%d_%d' % (k[1], k[2]) not in out]
    with Pool(3) as p:
        for k, t, status, s0 in p.imap_unordered(solve, todo):
            print(s0, k, t, status, flush=True)
            if t is not None:
                out[k] = t
                json.dump(out, open(OUT, 'w'), indent=1)
