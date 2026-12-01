"""Compare mot_eval --legacy (CSV) with calc_mot.py's printed tables, value by value."""
import csv, math, pathlib, sys

out = pathlib.Path(sys.argv[1])
cols = ['num_frames', 'num_switches', 'num_misses', 'num_false_positives', 'num_unique_objects',
        'mostly_tracked', 'num_fragmentations', 'motp', 'mota']
total = bad = rows = 0
worst = 0.0
for ref_file in sorted(out.glob('ref/mot_*.txt')):
    m = ref_file.stem[4:]
    ref = {p[0]: p[1:] for p in (l.split() for l in ref_file.read_text().splitlines()[1:]) if len(p) == 10}
    ours = {r['trial']: r for r in csv.DictReader(open(out / 'port' / f'mot_{m}.csv'))}
    assert set(ref) == set(ours), (m, set(ref) ^ set(ours))
    for name, vals in ref.items():
        rows += 1
        diffs = []
        for c, v in zip(cols, vals):
            total += 1
            a, b = float(v), float(ours[name][c])
            d = 0.0 if math.isnan(a) and math.isnan(b) else abs(a - b)
            # The reference prints 10 decimals.
            ok = d < 1e-9 if c in ('motp', 'mota') else a == b
            if c in ('motp', 'mota') and ok:
                worst = max(worst, d)
            if not ok:
                diffs.append(f'{c}: original {v}, port {ours[name][c]}')
        if diffs:
            bad += 1
            print('DIFF', m, name, '; '.join(diffs))
print(f'tracking: {rows} rows, {total} values compared; differing rows: {bad}; '
      f'largest MOTP/MOTA difference {worst:.1e} (reference printed with 10 decimals)')
sys.exit(1 if bad else 0)
