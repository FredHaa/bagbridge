"""Compare proxemics_eval --legacy output with calc_dist.py's, number by number."""
import pathlib, re, sys

out = pathlib.Path(sys.argv[1])
num = re.compile(r'-?\d+\.\d+(?:e[-+]\d+)?|-?\d+|nan')
total = bad = 0
worst = 0.0

def summary(path):
    text = path.read_text().split('\n')
    return text[next(i for i, l in enumerate(text) if l.startswith('(')):]

for ref_file in sorted(out.glob('ref/dist_*.txt')):
    a, b = summary(ref_file), summary(out / 'port' / ref_file.name)
    assert len(a) == len(b), ref_file.name
    for la, lb in zip(a, b):
        assert num.sub('#', la) == num.sub('#', lb), (ref_file.name, la, lb)
        for x, y in zip(num.findall(la), num.findall(lb)):
            total += 1
            if '.' not in x:
                bad += x != y
            else:
                rel = abs(float(x) - float(y)) / max(abs(float(x)), 1e-300)
                worst = max(worst, rel)
                bad += rel > 1e-12
print(f'proxemics: {total} numbers compared, {bad} mismatches, largest relative difference {worst:.1e}')
sys.exit(1 if bad else 0)
