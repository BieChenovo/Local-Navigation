"""Export compact offline inputs. Running the simulation only needs cases.json."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
URBAN = HERE.parent / 'stairs-benchmark/urban/assets'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def mesh_profile(meta, assets=URBAN):
    """Intersect horizontal OBJ faces with y=0, clipping to the two launch points."""
    path = assets / meta['obj']
    if digest(path) != meta['sha256']:
        raise ValueError('asset digest changed: ' + path.name)
    x0, _, bottom = meta['up'][0]['surface_xyz']
    x1, _, top = meta['down'][0]['surface_xyz']
    vertices, intervals = [], []
    for line in path.read_text().splitlines():
        row = line.split()
        if line.startswith('v '):
            vertices.append(tuple(map(float, row[1:])))
        elif line.startswith('f '):
            face = [vertices[int(i.split('/')[0]) - 1] for i in row[1:]]
            if len({v[2] for v in face}) != 1:
                continue
            xs = []
            for (x, y, z), (u, v, _) in zip(face, face[1:] + face[:1]):
                if y == 0:
                    xs.append(x)
                if v * y < 0:
                    xs.append(x - (u - x) * y / (v - y))
            if xs and max(xs) > x0 and min(xs) < x1:
                intervals.append((max(min(xs), x0), min(max(xs), x1), z))
    cuts = sorted({x for a, b, _ in intervals for x in (a, b)})
    steps, ground = [], bottom
    for a, b in zip(cuts, cuts[1:]):
        if b - a < 1e-8:
            continue
        z = max(h for left, right, h in intervals if left <= (a+b)/2 <= right)
        if abs(z - ground) > 1e-7:
            steps.append([round(a-x0, 8), round(z, 8)])
        ground = z
    if abs(ground - top) > 1e-6 or len(steps) != meta['flights'][0]:
        raise ValueError('unexpected floor profile for ' + meta['id'])
    return dict(length=round(x1-x0, 8), steps=steps, title=meta['title'], obj=path.name,
                sha256=meta['sha256'], x_origin=x0)


def extract(archive, assets):
    records = {}
    for r in csv.DictReader((archive / 'summary.csv').read_text().splitlines()):
        tag = r['case'] + ('_rev' if int(r['reverse']) else '_fwd')
        path = archive / (tag + '.txt')
        lines = [s.split() for s in path.read_text().splitlines()]
        record = dict(success=lines[0][1] == '1', sha256=digest(path))
        if record['success']:
            record['knots'] = next(list(map(float, s[1:])) for s in lines if s[0] == 'knots')
            record['poles'] = [list(map(float, s[1:])) for s in lines if s[0] == 'Q']
            record['hits'] = int(r['hits'])
        records[tag] = record
    stairs = {}
    for key, pts in json.loads((archive / 'profiles.json').read_text())['surfaces'].items():
        stairs[key] = dict(length=pts[-1][0], steps=[b for a, b in zip(pts, pts[1:]) if a[0] == b[0]],
                           ramp=0.3 if key == 'ramp' else 0)
    meshes = {r['id']: mesh_profile(r, assets) for r in json.loads((assets / 'catalog.json').read_text())
              if r['id'] in ('S01', 'S02', 'I01', 'I02', 'I03')}
    data = dict(scan=records, profiles=stairs, urban=meshes,
                sources=json.loads((archive / 'source.json').read_text()))
    (HERE / 'cases.json').write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--archive', type=Path, required=True, help='stair-study/results directory')
    parser.add_argument('--assets', type=Path, default=URBAN)
    options = parser.parse_args()
    extract(options.archive, options.assets)
