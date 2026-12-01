"""Generate CLEAR-MOT fixtures with motmetrics 1.2.0 (the version the ICINCO evaluation used).

    python gen_mot_cases.py > ../test/data/motmetrics_cases.txt
"""
import json, math, sys
import numpy as np
import motmetrics as mm

METRICS = ['num_frames', 'num_switches', 'num_misses', 'num_false_positives', 'num_unique_objects',
           'mostly_tracked', 'num_fragmentations', 'num_matches', 'num_objects', 'motp', 'mota']

def clean(x):
    if isinstance(x, (float, np.floating)):
        return None if math.isnan(x) else float(x)
    return int(x)

def run(frames):
    acc = mm.MOTAccumulator(auto_id=True)
    for f in frames:
        d = np.array([[np.nan if v is None else v for v in row] for row in f['dists']], dtype=float)
        acc.update(f['oids'], f['hids'], d.reshape(len(f['oids']), len(f['hids'])))
    ev = acc.events
    ev = ev[~ev.Type.isin(['RAW', 'ASCEND', 'TRANSFER', 'MIGRATE'])]
    events = [[r.Type, clean(r.OId) if not (isinstance(r.OId, float) and math.isnan(r.OId)) else None,
               clean(r.HId) if not (isinstance(r.HId, float) and math.isnan(r.HId)) else None, clean(r.D)]
              for (_, r) in ev.iterrows()]
    return acc, events

rng = np.random.default_rng(7)
cases = []
# Example from the motmetrics README.
readme = [
    {'oids': [1, 2], 'hids': [1, 2, 3], 'dists': [[0.1, None, 0.3], [0.5, 0.2, 0.3]]},
    {'oids': [1, 2], 'hids': [1], 'dists': [[0.2], [0.4]]},
    {'oids': [1, 2], 'hids': [1, 3], 'dists': [[0.6, 0.2], [0.1, 0.6]]},
    {'oids': [], 'hids': [], 'dists': []},
    {'oids': [2], 'hids': [], 'dists': [[]]},
]
cases.append({'name': 'readme', 'frames': readme})
for k in range(30):
    frames = []
    n_obj, n_hyp = rng.integers(1, 5), rng.integers(1, 7)
    for _ in range(int(rng.integers(5, 80))):
        oids = [int(o) for o in range(n_obj) if rng.random() < 0.75]
        hids = [int(100 + h) for h in range(n_hyp) if rng.random() < 0.5]
        dists = [[None if rng.random() < 0.15 else float(np.round(rng.random() * 3, 6)) for _ in hids] for _ in oids]
        frames.append({'oids': oids, 'hids': hids, 'dists': dists})
    cases.append({'name': f'random_{k}', 'frames': frames})

accs = []
for c in cases:
    acc, c['events'] = run(c['frames'])
    accs.append(acc)
mh = mm.metrics.create()
summary = mh.compute_many(accs, metrics=METRICS, names=[c['name'] for c in cases], generate_overall=True)
for c in cases:
    c['metrics'] = {m: clean(summary.loc[c['name'], m]) for m in METRICS}
overall = {m: clean(summary.loc['OVERALL', m]) for m in METRICS}

def fid(x): return '-' if x is None else str(int(x))
def fnum(x): return 'nan' if x is None else repr(x)
def kv(m): return ' '.join(f"{k}={fnum(v) if isinstance(v, float) or v is None else v}" for k, v in m.items())

out = [f"# CLEAR-MOT reference cases generated with motmetrics {mm.__version__} (see scripts/gen_mot_cases.py)"]
for c in cases:
    out.append(f"case {c['name']}")
    for f in c['frames']:
        out += ['frame', 'o ' + ' '.join(map(str, f['oids'])), 'h ' + ' '.join(map(str, f['hids']))]
        out += ['d ' + ' '.join(fnum(v) for v in row) for row in f['dists']]
    out += [f"event {e[0]} {fid(e[1])} {fid(e[2])} {fnum(e[3])}" for e in c['events']]
    out.append('metrics ' + kv(c['metrics']))
out.append('overall ' + kv(overall))
sys.stdout.write('\n'.join(out) + '\n')
