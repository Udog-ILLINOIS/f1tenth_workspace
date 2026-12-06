#!/usr/bin/env python3
"""Porto overtaking reference sweep (offline, TUM venv, inside the sigrobotics_f1tenth:integrate image).

  /opt/tum_venv/bin/python -I sweep.py [--jobs N] [--only CASE_ID ...]

For every case: our car on the global raceline at s0, at the raceline's speed; the opponent GAP m (centre to
centre) ahead on the raceline, driving the raceline's speed profile at SCALE x its speed. Each of the windows
A (first corner), B (second corner), C (after the second corner) is solved as a minimum-time segment with the
opponent cut out, left and right (tum_segment.plan). One JSON per case in /study/cases.
Perfect control and localization: the segment is the path, nothing else.
"""
import argparse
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

TRACK = '/root/ws/tracks/porto_20261029_1617'
INI = '/root/ws/src/planning/config/racecar.ini'
OUT = '/study/cases'
S0 = np.arange(0.0, 27.5, 2.5)          # 11 start points around the 27.5 m lap
GAPS = (1.0, 2.0)                        # centre to centre: 0.5 m / 1.5 m between bumpers
SCALES = (0.9, 0.8, 0.7)
MODES = ('A', 'B', 'C')
# perfect control, localization and prediction: no margin growth over time, 5 cm along and beside the opponent
MARGINS = {'m_s0': 0.05, 'k_s': 0.0, 'm_d': 0.05}


def start_state(rl, s):
    s = s % rl[-1, 0]
    x, y = np.interp(s, rl[:, 0], rl[:, 1]), np.interp(s, rl[:, 0], rl[:, 2])
    psi = np.interp(s, rl[:, 0], np.unwrap(rl[:, 3]))
    return {'x': float(x), 'y': float(y), 'yaw': float(psi + np.pi / 2), 'v': float(np.interp(s, rl[:, 0], rl[:, 5]))}


def cases():
    for s0 in S0:
        for gap in GAPS:
            for sc in SCALES:
                yield 's%04.1f_g%.1f_k%.1f' % (s0, gap, sc), float(s0), gap, sc


def run(case):
    cid, s0, gap, sc = case
    path = os.path.join(OUT, cid + '.json')
    if os.path.exists(path):
        return cid, 'cached'
    rl = np.loadtxt(os.path.join(TRACK, 'raceline.csv'), comments='#', delimiter=';')
    out = {'id': cid, 's0': s0, 'gap': gap, 'scale': sc, 'modes': {}}
    t0 = time.time()
    for mode in MODES:
        req = {'centerline': os.path.join(TRACK, 'centerline.csv'), 'raceline': os.path.join(TRACK, 'raceline.csv'),
               'ini': INI, 'margins': MARGINS, 'start': start_state(rl, s0), 'window': {'mode': mode},
               'opponent': {'s': (s0 + gap) % rl[-1, 0], 'gap': gap, 'd': 0.0, 'v': 0.0, 'profile_scale': sc,
                            'length': 0.50, 'width': 0.27}}
        with tempfile.TemporaryDirectory() as work:
            try:
                resp = ts.plan(req, work)
            except Exception as e:  # noqa: BLE001 - one bad window must not lose the case
                out['modes'][mode] = {'error': repr(e)}
                continue
        _, track = next(iter(ts.TRACKS.values()))
        w = resp['window']
        idx = (w['i0'] + np.arange(w['points'])) % track.m
        resp['n_rl'] = track.n_rl[idx].tolist()           # raceline offset at each segment point
        resp['v_rl'] = track.v_rl[idx].tolist()
        resp['xy_ref'] = track.xy[idx].tolist()
        resp['nl_ref'] = track.nl[idx].tolist()
        out['modes'][mode] = resp
    out['wall_s'] = time.time() - t0
    with open(path, 'w') as f:
        json.dump(out, f)
    return cid, '%.0f s' % out['wall_s']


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
