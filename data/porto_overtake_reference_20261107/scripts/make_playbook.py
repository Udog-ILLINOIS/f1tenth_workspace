#!/usr/bin/env python3
"""summary.json + defend_summary.json -> page_playbook/index.html (+ plots). Host Python, standard library only."""
import html
import json
import os
import shutil

STUDY = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PAGE = os.path.join(STUDY, 'page_playbook')
REFERENCE_URL = 'https://claude.ai/artifact/PqEJQS3Gi17qgT6PUeBDaF'

att = json.load(open(os.path.join(STUDY, 'summary.json')))
dfs = json.load(open(os.path.join(STUDY, 'defend_summary.json')))
strat, dcases = dfs['attack_strategies'], dfs['cases']
SN, LN = dfs['start_names'], dfs['line_names']
LINE_ORDER = ['rl', 'in65', 'in45', 'inx45', 'wide']
SCALES = (0.9, 0.8, 0.7)
os.makedirs(os.path.join(PAGE, 'plots'), exist_ok=True)


def cp(name):
    shutil.copy(os.path.join(STUDY, 'plots', name), os.path.join(PAGE, 'plots', name))
    return 'plots/' + name


def f3(x):
    return '%+.3f' % x if abs(x) >= 0.0005 else '0.000'


def closed_note(cid):
    tr = json.load(open(os.path.join(STUDY, 'defend', cid + '.json')))['tries']
    if not tr:
        return 'closed', 'no room alongside', 'No stretch of track long enough to get alongside us'
    n_inf = sum(t['status'].startswith('Infeasible') for t in tr)
    return 'no pass', '%d zones tried' % len(tr), ('None of %d zones gave a pass (%d proven infeasible, %d did not converge '
                                                   'in 500 iterations)' % (len(tr), n_inf, len(tr) - n_inf))


def esc(x):
    return html.escape(x, quote=False)


cp('porto_features.png')
ATTACK_TEXT = {
    'Inside of hairpin 1': 'Sit behind on the straight, pull to the right (inside) late and be alongside at the '
                           'braking point. The raceline swings left before hairpin 1, so the inside is open there.',
    'Along the straight, inside lane for hairpin 1': 'Pass on the straight itself, in the right-hand lane. It needs a '
                           'big speed advantage, because the straight is short and the leader is near top speed.',
    'Outside of hairpin 1': 'Go around the outside of hairpin 1 and complete the pass on its exit. It takes a long '
                            'way round, so it only works when the car ahead is much slower.',
    'Outside of hairpin 2': 'Around the outside of hairpin 2 on the left, completing in the second half of the '
                            'corner or on its exit. Only at 70 %.',
    'Inside of sweeper': 'Under the car ahead at the start of the sweeper (left, the sweeper\'s inside), straight '
                         'out of hairpin 1.',
    'Outside of sweeper': 'Round the outside of the sweeper (right), which is also the inside line for hairpin 2.',
}
cards = []
n_att = sum(g['n'] for g in strat)
for g in strat:
    ex = 'plots/%s.png' % g['example']
    shutil.copy(os.path.join(STUDY, ex), os.path.join(PAGE, ex))
    cards.append('''<article class="card">
  <h3>%s</h3>
  <p>%s</p>
  <dl class="kv">
    <div><dt>Best pass in</dt><dd>%d of %d</dd></div>
    <div><dt>Car ahead at</dt><dd>%s</dd></div>
    <div><dt>Time lost</dt><dd>%s s median</dd></div>
    <div><dt>Cheapest</dt><dd>%s s</dd></div>
    <div><dt>Pass done at</dt><dd>%.1f–%.1f m</dd></div>
    <div><dt>Holds back first</dt><dd>%d of %d</dd></div>
  </dl>
  <figure><img src="%s" alt="Example: %s" loading="lazy"><figcaption>Cheapest example: %s</figcaption></figure>
</article>''' % (esc(g['label']), esc(ATTACK_TEXT.get(g['label'], '')), g['n'], n_att,
                 ', '.join('%d%%' % round(k * 100) for k in g['scales']), f3(g['median_lost']), f3(g['best_lost']),
                 g['pass_range'][0], g['pass_range'][1], g['follows'], g['n'], ex, esc(g['label']), g['example']))

# defence matrices
by = {(c['start'], c['line'], c['scale']): c for c in dcases}
detail = {}
tables = []
for start in SN:
    rows = []
    for line in LINE_ORDER:
        cs = [by.get((start, line, k)) for k in SCALES]
        if not any(cs):
            continue
        full = next(c['us_cost_full'] for c in cs if c)
        cells = []
        for k, c in zip(SCALES, cs):
            if c is None:
                cells.append('<td><span class="cell none"><span class="v">not run</span></span></td>')
                continue
            cp('def_%s.png' % c['id'])
            if c['closed']:
                v, m, c['closed_note'] = closed_note(c['id'])
                cls = 'g0'
            else:
                b = c['best']
                tight = b['min_room'] < 0.10 or b['time_lost'] >= 0.30
                cls = 'g1' if tight else 'g2'
                v = '%s s' % f3(b['time_lost'])
                m = '%s · %.0f cm' % (c['best_side'], 100 * b['min_room'])
            cells.append('<td><button class="cell %s" data-id="%s" type="button"><span class="v">%s</span>'
                         '<span class="m">%s</span></button></td>' % (cls, c['id'], v, m))
            detail[c['id']] = {
                'title': '%s · %s · car behind %d%% faster' % (SN[start], LN[line], round((1 / k - 1) * 100)),
                'img': 'plots/def_%s.png' % c['id'], 'c': c}
        rows.append('<tr><th scope="row">%s<span class="sub">%s s</span></th>%s</tr>'
                    % (esc(LN[line]), f3(full), ''.join(cells)))
    if not rows:
        continue
    cp('def_lines_%s.png' % start)
    tables.append('''<div class="start">
  <h3>%s</h3>
  <div class="startgrid">
    <div class="scroll"><table class="matrix">
      <thead><tr><th>Our line<span class="sub">our cost</span></th><th>+11%%</th><th>+25%%</th><th>+43%%</th></tr></thead>
      <tbody>%s</tbody>
    </table></div>
    <figure><img src="plots/def_lines_%s.png" alt="Our candidate lines from this start" loading="lazy"></figure>
  </div>
</div>''' % (esc(SN[start]), '\n'.join(rows), start))

PLAYBOOK = json.load(open(os.path.join(STUDY, 'playbook.json'))) if os.path.exists(
    os.path.join(STUDY, 'playbook.json')) else {'attack': [], 'defend': [], 'notes': []}


def items(xs):
    return '\n'.join('<li><b>%s</b> %s</li>' % (esc(h), esc(t)) for h, t in xs)


first = next((c['id'] for c in dcases if c['start'] == 'h1_straight' and c['line'] == 'in45' and c['scale'] == 0.8),
             next(iter(detail)) if detail else None)
page = open(os.path.join(STUDY, 'scripts', 'playbook_template.html')).read()
page = (page.replace('__ATTACK_ITEMS__', items(PLAYBOOK['attack'])).replace('__DEFEND_ITEMS__', items(PLAYBOOK['defend']))
        .replace('__NOTES_ITEMS__', items(PLAYBOOK['notes']))
        .replace('__CARDS__', '\n'.join(cards)).replace('__TABLES__', '\n'.join(tables))
        .replace('__DETAIL__', json.dumps(detail)).replace('__FIRST__', json.dumps(first))
        .replace('__REF__', REFERENCE_URL).replace('__NATT__', str(n_att)).replace('__NDEF__', str(len(dcases))))
open(os.path.join(PAGE, 'index.html'), 'w').write(page)
print('wrote', os.path.join(PAGE, 'index.html'), len(page), 'bytes;', len(detail), 'defence cases')
