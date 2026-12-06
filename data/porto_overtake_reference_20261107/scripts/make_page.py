#!/usr/bin/env python3
"""summary.json -> page/index.html (+ page/plots/*.png copied). Host Python, standard library only."""
import html
import json
import os
import shutil

STUDY = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PAGE = os.path.join(STUDY, 'page')

d = json.load(open(os.path.join(STUDY, 'summary.json')))
cases = d['cases']
os.makedirs(os.path.join(PAGE, 'plots'), exist_ok=True)
for f in os.listdir(os.path.join(STUDY, 'plots')):
    shutil.copy(os.path.join(STUDY, 'plots', f), os.path.join(PAGE, 'plots', f))

starts = sorted({c['s0'] for c in cases})
cols = [(g, k) for k in (0.9, 0.8, 0.7) for g in (1.0, 2.0)]
by = {(c['s0'], c['gap'], c['scale']): c for c in cases}


def f3(x):
    return '%+.3f' % x if abs(x) >= 0.0005 else '0.000'


# per-speed stats
stats = []
for k in (0.9, 0.8, 0.7):
    cs = [c for c in cases if c['scale'] == k]
    ok = [c for c in cs if c['best']]
    lost = sorted(c['best']['time_lost'] for c in ok)
    stats.append({'k': k, 'n': len(cs), 'ok': len(ok),
                  'median': lost[len(lost) // 2] if lost else None,
                  'min': lost[0] if lost else None, 'max': lost[-1] if lost else None,
                  'left': sum(c['best']['side'] == 'left' for c in ok),
                  'timed': sum(c['best']['method'] == 'timed' for c in ok),
                  'rejoin': sorted(c['best']['rejoin_s'] for c in ok),
                  'corners': sorted(c['best']['corners_to_rejoin'] for c in ok)})
ok_all = [c for c in cases if c['best']]
n_timed = sum(c['best']['method'] == 'timed' for c in ok_all)
n_plain_only = sum(1 for c in ok_all if all(x['method'] == 'plain' for x in c['candidates']))
n_timed_only = sum(1 for c in ok_all if all(x['method'] == 'timed' for x in c['candidates']))
corners_hist = {}
for c in ok_all:
    corners_hist[c['best']['corners_to_rejoin']] = corners_hist.get(c['best']['corners_to_rejoin'], 0) + 1

rows = []
for s0 in starts:
    cells = []
    for g, k in cols:
        c = by[(s0, g, k)]
        b = c['best']
        if b is None:
            cells.append('<td><button class="cell none" data-id="%s" type="button" aria-label="%s: no pass">'
                         '<span class="v">no pass</span></button></td>' % (c['id'], c['id']))
        else:
            sev = 'g0' if b['time_lost'] < 0.05 else 'g1' if b['time_lost'] < 0.15 else 'g2'
            cells.append('<td><button class="cell %s" data-id="%s" type="button"><span class="v">%s s</span>'
                         '<span class="m">%s · %s</span></button></td>'
                         % (sev, c['id'], f3(b['time_lost']), b['side'], 'follows' if b['method'] == 'timed' else
                            'direct'))
    rows.append('<tr><th scope="row">%.1f m</th>%s</tr>' % (s0, ''.join(cells)))

detail = {}
for c in cases:
    b = c['best']
    detail[c['id']] = {
        'title': 'Start %.1f m · gap %.1f m · opponent at %d%%' % (c['s0'], c['gap'], round(c['scale'] * 100)),
        'img': ('plots/%s.png' % c['id']) if b else None,
        'best': b, 'n': len(c['candidates']),
        'cands': [{k: x[k] for k in ('method', 'window', 'side', 'time_lost', 'zone')} for x in c['candidates'][:6]],
    }

stat_rows = ''.join(
    '<tr><td>%d%%</td><td>%d / %d</td><td>%s</td><td>%s</td><td>%s</td><td>%s</td></tr>' % (
        round(s['k'] * 100), s['ok'], s['n'],
        '—' if s['median'] is None else '%s s' % f3(s['median']),
        '—' if s['min'] is None else '%s to %s s' % (f3(s['min']), f3(s['max'])),
        '—' if not s['ok'] else '%d left · %d right' % (s['left'], s['ok'] - s['left']),
        '—' if not s['rejoin'] else '%.1f m (median)' % s['rejoin'][len(s['rejoin']) // 2])
    for s in stats)

page = '''<title>Porto Overtake Reference</title>
<meta name="claude:viewport-fit-sides" content="cover">
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Barlow+Condensed:wght@500;600;700&family=Source+Serif+4:opsz,wght@8..60,400;8..60,600&family=JetBrains+Mono:wght@400;500&display=swap">
<style>
/* Layout: a single engineering-report column; the case matrix is the instrument, the detail panel sits beside it on wide screens */
:root {
  --bg: #f5f6f4; --surface: #ffffff; --ink: #1c2321; --muted: #5d6a66; --rule: #d5dbd8;
  --accent: #0f6b5c;
  --g0: #d7efe2; --g0-ink: #145a37; --g1: #f3ecd2; --g1-ink: #6b5410; --g2: #f6dcd6; --g2-ink: #7c2a1c;
  --none: #eceeed; --none-ink: #8a9592;
  --display: "Barlow Condensed", "Arial Narrow", system-ui, sans-serif;
  --body: "Source Serif 4", Georgia, serif;
  --mono: "JetBrains Mono", ui-monospace, Menlo, monospace;
}
@media (prefers-color-scheme: dark) { :root:not([data-theme="light"]) {
  --bg: #121715; --surface: #1a201e; --ink: #e3e9e6; --muted: #98a6a1; --rule: #2e3835; --accent: #5cc7b2;
  --g0: #17392a; --g0-ink: #8fe0b4; --g1: #3a3218; --g1-ink: #e8cf7d; --g2: #42221c; --g2-ink: #f2a596;
  --none: #1f2624; --none-ink: #6f7d78; color-scheme: dark } }
:root[data-theme="dark"] {
  --bg: #121715; --surface: #1a201e; --ink: #e3e9e6; --muted: #98a6a1; --rule: #2e3835; --accent: #5cc7b2;
  --g0: #17392a; --g0-ink: #8fe0b4; --g1: #3a3218; --g1-ink: #e8cf7d; --g2: #42221c; --g2-ink: #f2a596;
  --none: #1f2624; --none-ink: #6f7d78; color-scheme: dark }
body { background: var(--bg); color: var(--ink); font: 16px/1.55 var(--body); }
.wrap { max-width: 1180px; margin: 0 auto; padding-block: 32px 64px;
  padding-left: max(16px, env(safe-area-inset-left, 0px)); padding-right: max(16px, env(safe-area-inset-right, 0px));
  display: grid; gap: 36px; }
h1, h2, h3 { font-family: var(--display); font-weight: 600; letter-spacing: .01em; text-wrap: balance; margin: 0; }
h1 { font-size: clamp(2.1rem, 5vw, 3rem); line-height: 1.05; }
h2 { font-size: 1.55rem; }
h3 { font-size: 1.15rem; }
p { margin: 0; max-width: 68ch; }
.eyebrow { font: 500 .78rem/1 var(--mono); letter-spacing: .08em; text-transform: uppercase; color: var(--accent); }
header { display: grid; gap: 12px; }
.lede { color: var(--muted); font-size: 1.05rem; }
section { display: grid; gap: 14px; min-width: 0; }
.findings { display: grid; gap: 10px; padding: 0; margin: 0; list-style: none; max-width: 78ch; }
.findings li { padding-left: 18px; position: relative; }
.findings li::before { content: ""; position: absolute; left: 0; top: .7em; width: 8px; height: 2px; background: var(--accent); }
.mono, td, .cell { font-family: var(--mono); font-variant-numeric: tabular-nums; }
.scroll { overflow-x: auto; }
table { border-collapse: collapse; font-size: .82rem; }
.stats th, .stats td { text-align: left; padding: 6px 14px 6px 0; border-bottom: 1px solid var(--rule); white-space: nowrap; }
.stats th { font: 600 .9rem var(--display); letter-spacing: .03em; color: var(--muted); }
.lab { display: grid; grid-template-columns: minmax(0, 1fr) minmax(0, 1.05fr); gap: 24px; align-items: start; }
@media (max-width: 900px) { .lab { grid-template-columns: minmax(0, 1fr); } }
.matrix th { font: 600 .85rem var(--display); color: var(--muted); padding: 4px 6px; text-align: center; white-space: nowrap; }
.matrix tbody th { text-align: right; padding-right: 10px; font-family: var(--mono); font-weight: 400; }
.matrix td { padding: 2px; }
.cell { display: grid; gap: 1px; width: 100%; min-width: 74px; border: 1px solid transparent; border-radius: 4px;
  padding: 5px 6px; cursor: pointer; text-align: center; font-size: .78rem; color: var(--ink); background: var(--none); }
.cell .m { font-size: .68rem; opacity: .8; }
.cell.g0 { background: var(--g0); color: var(--g0-ink); }
.cell.g1 { background: var(--g1); color: var(--g1-ink); }
.cell.g2 { background: var(--g2); color: var(--g2-ink); }
.cell.none { color: var(--none-ink); }
.cell:hover { border-color: var(--muted); }
.cell:focus-visible { outline: 2px solid var(--accent); outline-offset: 1px; }
.cell[aria-pressed="true"] { border-color: var(--ink); box-shadow: inset 0 0 0 1px var(--ink); }
.legend { display: flex; flex-wrap: wrap; gap: 8px 16px; font: .78rem var(--mono); color: var(--muted); }
.legend span { display: inline-flex; align-items: center; gap: 6px; }
.sw { width: 14px; height: 14px; border-radius: 3px; display: inline-block; }
.panel { background: var(--surface); border: 1px solid var(--rule); border-radius: 6px; padding: 16px; display: grid; gap: 12px; min-width: 0; }
.panel img { width: 100%; border-radius: 4px; background: #fff; }
.kv { display: grid; grid-template-columns: repeat(auto-fill, minmax(150px, 1fr)); gap: 8px 16px; margin: 0; }
.kv div { display: grid; gap: 2px; }
.kv dt { font: .72rem var(--mono); letter-spacing: .05em; text-transform: uppercase; color: var(--muted); }
.kv dd { margin: 0; font: 500 .95rem var(--mono); font-variant-numeric: tabular-nums; }
.cands td, .cands th { padding: 3px 12px 3px 0; text-align: left; border-bottom: 1px solid var(--rule); white-space: nowrap; }
.cands th { font: 600 .82rem var(--display); color: var(--muted); }
figure { margin: 0; display: grid; gap: 8px; }
figure img { width: 100%; border: 1px solid var(--rule); border-radius: 6px; background: #fff; }
figcaption { font-size: .88rem; color: var(--muted); max-width: 80ch; }
.notes { display: grid; gap: 10px; max-width: 80ch; font-size: .95rem; }
.notes p { max-width: none; }
code { font: .85em var(--mono); background: var(--none); padding: 1px 4px; border-radius: 3px; }
</style>
<div class="wrap">
<header>
  <div class="eyebrow">Offline study · porto_20261029_1617 · 2026-11-07</div>
  <h1>Porto overtake reference</h1>
  <p class="lede">The fastest way to pass an opponent that drives the global raceline more slowly, and to return to that raceline, computed with the TUM minimum-time vehicle model for __NCASES__ starting situations. Control, localization and the prediction of the opponent are perfect. Nothing here was driven in AutoDRIVE.</p>
</header>

<section>
  <h2>What the numbers say</h2>
  <ul class="findings">
__FINDINGS__
  </ul>
</section>

<section>
  <h2>By opponent speed</h2>
  <div class="scroll"><table class="stats">
    <thead><tr><th>Opponent speed</th><th>Cases with a pass</th><th>Median time lost</th><th>Range</th><th>Side</th><th>Back on raceline after</th></tr></thead>
    <tbody>__STATS__</tbody>
  </table></div>
  <p class="lede" style="font-size:.92rem">Time lost is against the same solver with no opponent over the same stretch, from the same start to the same end state. Against the raceline's own timing it would be off by up to 0.18 s, because of discretisation. Distances are raceline metres from our starting point.</p>
</section>

<section>
  <h2>Every case</h2>
  <div class="legend">
    <span><i class="sw" style="background:var(--g0)"></i>under 0.05 s lost</span>
    <span><i class="sw" style="background:var(--g1)"></i>0.05 to 0.15 s</span>
    <span><i class="sw" style="background:var(--g2)"></i>over 0.15 s</span>
    <span><i class="sw" style="background:var(--none)"></i>no pass within two corners</span>
    <span>direct = passes at once · follows = holds back first</span>
  </div>
  <div class="lab">
    <div class="scroll">
      <table class="matrix">
        <thead>
          <tr><th rowspan="2">Start</th><th colspan="2">Opponent 90%</th><th colspan="2">Opponent 80%</th><th colspan="2">Opponent 70%</th></tr>
          <tr><th>gap 1.0 m</th><th>gap 2.0 m</th><th>gap 1.0 m</th><th>gap 2.0 m</th><th>gap 1.0 m</th><th>gap 2.0 m</th></tr>
        </thead>
        <tbody>__ROWS__</tbody>
      </table>
    </div>
    <div class="panel" id="panel" aria-live="polite">
      <h3 id="p-title"></h3>
      <img id="p-img" alt="">
      <p id="p-none" class="lede" hidden>No valid pass within two corners: on porto there is no stretch where the car fits beside the opponent for long enough at this speed difference.</p>
      <dl class="kv" id="p-kv"></dl>
      <div class="scroll"><table class="cands" id="p-cands"></table></div>
    </div>
  </div>
</section>

<section>
  <h2>Where the passes happen</h2>
  <figure>
    <img src="plots/overview_g1.0.png" alt="Porto map, three panels for opponent speeds 90, 80 and 70 percent, each showing the optimal pass from every start point at a 1.0 m gap">
    <figcaption>Gap 1.0 m. Each line runs from a start point (dot) to the point where the car is back on the raceline. Blue passes on the left, pink on the right, and a cross marks a start with no pass.</figcaption>
  </figure>
  <figure>
    <img src="plots/overview_g2.0.png" alt="Same map at a 2.0 m gap">
    <figcaption>Gap 2.0 m, same encoding.</figcaption>
  </figure>
</section>

<section class="notes">
  <h2>How it was computed</h2>
  <p><b>Track and vehicle.</b> Porto as mapped on 2026-10-29, lap __LAP__ m, global raceline a clean TUM minimum-time line (__LAPS__ s). Every pass uses the same vehicle model, tyre limits and track width margin as that raceline (<code>racecar.ini</code>). Both cars are 0.50 m by 0.27 m.</p>
  <p><b>Situations.</b> We start on the raceline at its speed at 11 points around the lap, every 2.5 m. The opponent starts 1.0 m or 2.0 m ahead (centre to centre, so 0.5 m or 1.5 m between bumpers) and drives the raceline with its speed profile scaled to 90, 80 or 70 percent. If both cars had the same speed, a pass would be impossible, because the raceline is already the fastest line.</p>
  <p><b>Passing rule.</b> The cars may come within 5 cm of each other along the track and 5 cm sideways, and these margins do not grow over time. A pass is valid when the path never comes closer than that at the opponent's exact position at each moment, finishes ahead of the opponent, and ends on the raceline at the raceline's speed and heading. The path ends at the latest after the second corner from the start (window C), so the car has up to two corners to get back on the line.</p>
  <p><b>Two solvers, best of both.</b> <i>Direct</i>: the existing <code>tum_segment</code> planner on windows A, B and C, which places the opponent where it will be when we reach it but assumes we keep raceline timing. <i>Follows</i>: a version with timing constraints (behind the opponent before a pass zone, ahead after it, beside it within the zone), searched over zone start, zone end and side. The follows version can choose to hold back and pass later, but it keeps us beside the opponent's line for the whole zone, so it is slightly conservative. Each case takes the fastest valid result from either solver. Time lost for every window is measured against a free solve of the same window (no opponent, full width), which converged for all 22 windows.</p>
  <p><b>Not covered.</b> An opponent that defends, reacts or leaves the raceline; prediction or tracking error; passes that need more than two corners. These results are a reference for the shape and cost of a good pass, not something the car can drive as is: pure pursuit and MCL add the errors this study leaves out.</p>
  <p class="mono" style="font-size:.8rem;color:var(--muted)">Files: data/porto_overtake_reference_20261107/ (scripts/, cases/, cases_timed/, baselines.json, summary.json, csv/summary.csv, csv/paths/*.csv, plots/)</p>
</section>
</div>
<script>
const D = __DETAIL__;
const fmt = (x, d = 3) => (x >= 0 ? '+' : '') + x.toFixed(d);
function show(id) {
  const c = D[id]; if (!c) return;
  document.querySelectorAll('.cell').forEach(b => b.setAttribute('aria-pressed', b.dataset.id === id ? 'true' : 'false'));
  document.getElementById('p-title').textContent = c.title;
  const img = document.getElementById('p-img'), none = document.getElementById('p-none');
  const kv = document.getElementById('p-kv'), ct = document.getElementById('p-cands');
  if (!c.best) { img.hidden = true; none.hidden = false; kv.innerHTML = ''; ct.innerHTML = ''; return; }
  img.hidden = false; none.hidden = true; img.src = c.img; img.alt = 'Optimal pass for ' + c.title;
  const b = c.best;
  const items = [
    ['Time lost', fmt(b.time_lost) + ' s'], ['Side', b.side],
    ['Solver', b.method === 'timed' ? 'follows, zone ' + b.zone[0].toFixed(1) + '–' + b.zone[1].toFixed(1) + ' m' : 'direct, window ' + b.window],
    ['Leaves raceline', b.leave_s.toFixed(1) + ' m'], ['Pass complete', b.pass_s == null ? '—' : b.pass_s.toFixed(1) + ' m, ' + b.pass_t.toFixed(2) + ' s'],
    ['Back on raceline', b.rejoin_s.toFixed(1) + ' m, ' + b.rejoin_t.toFixed(2) + ' s'],
    ['Corners to rejoin', String(b.corners_to_rejoin)], ['Max off raceline', b.max_offset.toFixed(2) + ' m'],
    ['Peak lateral accel', b.peak_alat.toFixed(1) + ' m/s²'], ['Lead at end', b.end_lead_m.toFixed(2) + ' m'],
  ];
  kv.innerHTML = items.map(([k, v]) => '<div><dt>' + k + '</dt><dd>' + v + '</dd></div>').join('');
  ct.innerHTML = '<thead><tr><th>Valid option</th><th>Side</th><th>Time lost</th></tr></thead><tbody>' +
    c.cands.map(x => '<tr><td>' + (x.method === 'timed' ? 'follows ' + x.zone[0].toFixed(1) + '–' + x.zone[1].toFixed(1) + ' m' : 'direct ' + x.window) +
      '</td><td>' + x.side + '</td><td>' + fmt(x.time_lost) + ' s</td></tr>').join('') + '</tbody>';
}
document.querySelectorAll('.cell').forEach(b => b.addEventListener('click', () => show(b.dataset.id)));
show(__FIRST__);
</script>
'''

s08 = stats[1]
s07 = stats[2]
s09 = stats[0]
p09 = sorted((c for c in cases if c['scale'] == 0.9 and c['best']), key=lambda c: c['best']['time_lost'])
findings = [
    'At 90%% of raceline speed only %d of %d situations have a pass, all from the %s m start: the car follows '
    'through the corner and passes on the stretch after it, %s s at a 2 m gap and %s s at 1 m. Side by side has to '
    'last roughly 1.1 m / (1 − 0.9) ≈ 11 m of track, and nowhere else on porto is there room beside the raceline for '
    'that long.' % (len(p09), s09['n'], '/'.join(sorted({'%.1f' % c['s0'] for c in p09})),
                    f3(p09[0]['best']['time_lost']) if p09 else '—', f3(p09[-1]['best']['time_lost']) if p09 else '—'),
    'At 80%%, %d of %d situations have a pass; at 70%%, %d of %d. The median pass costs %s s at 80%% and %s s at 70%% '
    '(lap %.2f s). The cheapest passes cost nothing measurable: they happen where the raceline already leaves '
    'room beside the opponent.' % (s08['ok'], s08['n'], s07['ok'], s07['n'],
                                   f3(s08['median']) if s08['median'] is not None else '—',
                                   f3(s07['median']) if s07['median'] is not None else '—', d['raceline_lap_s']),
    'Where the car rejoins: %s.' % ', '.join('%d case%s within %d corner%s' % (v, '' if v == 1 else 's', k, '' if k == 1 else 's')
                                          for k, v in sorted(corners_hist.items())),
    '%d of %d passes come from the follows solver, which holds back behind the opponent and passes later; '
    '%d situations only have a pass because of it.' % (n_timed, len(ok_all), n_timed_only),
    'Every number is an upper bound found by search, not a proven optimum. A few cases get more expensive as the '
    'opponent gets slower (start 17.5 m, gap 1 m: +0.234, +0.530, +0.911 s at 90, 80, 70%%). That comes from the '
    'search and the conservative follows zone, not from the physics.',
]
page = (page.replace('__FINDINGS__', '\n'.join('    <li>%s</li>' % html.escape(f, quote=False) for f in findings))
        .replace('__STATS__', stat_rows).replace('__ROWS__', '\n'.join(rows))
        .replace('__NCASES__', str(len(cases))).replace('__LAP__', '%.1f' % d['lap_m'])
        .replace('__LAPS__', '%.2f' % d['raceline_lap_s'])
        .replace('__DETAIL__', json.dumps(detail)).replace('__FIRST__', json.dumps(
            next((c['id'] for c in cases if c['best'] and c['scale'] == 0.8), cases[0]['id']))))
open(os.path.join(PAGE, 'index.html'), 'w').write(page)
print('wrote', os.path.join(PAGE, 'index.html'), len(page), 'bytes;', len(ok_all), 'passes')
print('stats', [(s['k'], s['ok'], s['median'], s['left'], s['timed']) for s in stats], 'corners', corners_hist,
      'timed-only', n_timed_only, 'plain-only', n_plain_only)
