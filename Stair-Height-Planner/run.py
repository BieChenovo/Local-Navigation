"""Run a paired, deterministic Z-only experiment without ROS, SDKs or a GPU."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
OUT = HERE / 'runtime'
BINARY = OUT / 'simulate'
CONFIG = dict(degrees=30., clearance=.16, step=.20, smooth=.25, band=.08)
NAMES = dict(flat='平地', ramp='连续斜坡', early='短入口六级梯', center='对称六级梯',
             late='长入口六级梯', split='分段楼梯', uneven='前三级较高', hump='先上后下',
             tall='单级 30 cm')
LEVEL = .40
REACH = .43
HALF_WINDOW = .30


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build():
    OUT.mkdir(parents=True, exist_ok=True)
    search = [Path(os.getenv('EIGEN_INCLUDE', '/usr/include/eigen3')),
              *[Path(p) / 'cmeel.prefix/include/eigen3' for p in sys.path if p],
              Path('/opt/homebrew/include/eigen3'), Path('/usr/local/include/eigen3')]
    eigen = next((p for p in search if (p / 'Eigen/Eigen').is_file()), None)
    if not eigen:
        raise SystemExit('Set EIGEN_INCLUDE to the directory containing Eigen/Eigen')
    compiler = os.getenv('CXX') or shutil.which('c++')
    if not compiler:
        raise SystemExit('A C++14 compiler is required')
    args = [compiler, '-std=c++14', '-O2', '-Wall', '-Wextra', '-isystem', str(eigen),
            str(HERE / 'simulate.cpp'), '-o', str(BINARY)]
    subprocess.run(args, check=True)


def synthetic(g, reverse, flat=None):
    """No archived SCAN solution for this geometry. Explicit linear-Z control."""
    length, end = g['length'], ground(g, g['length'])
    if flat:
        xy = [(x, y) for x, y, _ in flat['poles']]
        knots = flat['knots']
    else:
        # Equal-length interior control edges with rest on the two platforms.
        n = math.ceil(length / .19) + 5
        dt = (length / (n-5)) / .48
        xy = [(length * min(1, max(0, (i-2)/(n-5))), 0.) for i in range(n)]
        if reverse:
            xy.reverse()
        knots = [(i-3)*dt for i in range(n+4)]
    return dict(poles=[[x, y, LEVEL + end*x/length] for x, y in xy], knots=knots)


def experiments(data):
    for key, record in data['scan'].items():
        name, direction = key.split('_')
        g = data['profiles'][name]
        if record['success']:
            yield key, 'scan', g, record
        else:
            flat = data['scan']['flat_' + direction]
            yield key, 'isolated', g, synthetic(g, direction == 'rev', flat)
    for name, g in data['urban'].items():
        for d in ('fwd', 'rev'):
            yield name+'_'+d, 'urban', g, synthetic(g, d == 'rev')
    g = dict(steps=[[1., .15], [1.3, .30], [1.75, .60], [2.2, .75], [2.5, .9]], length=3.)
    for d in ('fwd', 'rev'):
        yield 'tall_'+d, 'control', g, synthetic(g, d == 'rev')


def ground(g, x):
    if g.get('ramp'):
        return max(0., min(x, g['length'])) * g['ramp']
    return next((z for edge, z in reversed(g['steps']) if x >= edge), 0.)


def truth(g, x, cfg):
    # Independent cross-check by integrating constant terrain pieces.
    if g.get('ramp'):
        target = ground(g, x)
    else:
        left, right = x - HALF_WINDOW, x + HALF_WINDOW
        cuts = [left] + [a for a, _ in g['steps'] if left < a < right] + [right]
        target = sum((b-a)*ground(g, (a+b)/2) for a, b in zip(cuts, cuts[1:])) / (2*HALF_WINDOW)
    high = max([ground(g, x-REACH), ground(g, x+REACH)] +
               [h for a, h in g['steps'] if x-REACH <= a <= x+REACH])
    return target+LEVEL, high+cfg['clearance']


def occupancy(g):
    """Reconstruct the stair-study 5 cm grid on extruded surfaces.

    The centreline experiment has no lateral terrain variation. Project the
    inflation disk (i*i+j*j<25) to x offsets -4..4, with z offsets -2..2.
    Corridor walls for the archived profiles are included separately.
    """
    raw = set()
    for i in range(-80, math.ceil(40*(g['length']+2))):
        x = (i+.5)/40
        raw.add((math.floor(20*x), math.floor(20*round(ground(g,x), 5))))
    prev = 0.
    for x, z in g['steps']:
        low, high = sorted((z, prev))
        for i in range(int((high-low)*40+1e-8)+1):
            raw.add((math.floor(x*20), math.floor(round(low+i/40, 5)*20)))
        prev = z
    return {(i+a, k+c) for i, k in raw for a in range(-4,5) for c in range(-2,3)}


def sample(g, poles, knots, cfg):
    args = [len(poles), g['length'], g.get('ramp', 0), len(g['steps']),
            *[cfg[k] for k in CONFIG], *sum(g['steps'], []), *sum(poles, []), *knots]
    lines = subprocess.check_output([str(BINARY)], text=True,
                                    input=' '.join(map(str, args)), timeout=15).splitlines()
    status, at, excess, sweeps = lines[0].split()
    z = list(map(float, lines[1].split()))
    points = [tuple(map(float, line.split())) for line in lines[2:]]
    if len(points) != 2001 or (status == 'ok' and len(z) != len(poles)):
        raise RuntimeError('invalid simulation output')
    return dict(status=status, x=float(at), excess=float(excess), sweeps=int(sweeps)), z, points


def analyze(g, points, cfg, candidate):
    grid = occupancy(g)
    errors, raw, margins, angles, accs, speeds, planars = [], [], [], [], [], [], []
    trace, hits, yaw = [], 0, 0.
    for row in points:
        t, x, y, vx, vy = row[:5]
        z, vz, acc = row[8:] if candidate else row[5:8]
        planar = math.hypot(vx, vy)
        if planar > 1e-5:
            yaw = math.atan2(vy, vx)
        hit = False
        for delta in (-.18, .18):
            ix = math.floor((x+delta*math.cos(yaw))*20)
            iy = math.floor((y+delta*math.sin(yaw))*20)
            if (ix, math.floor(z*20)) in grid:
                hit = True
            if 'obj' not in g and min(abs(iy+16),abs(iy-16))<5:
                hit = True
        hits += int(hit)
        target, lower = truth(g, x, cfg)
        errors.append(z-target)
        margins.append(z-lower)
        raw.append(z-ground(g,x))
        angles.append(math.degrees(math.atan2(abs(vz),planar)) if max(planar,abs(vz))>1e-8 else 0.)
        accs.append(acc)
        planars.append(planar)
        speeds.append(math.hypot(planar,vz))
        trace.append([t,x,y,z,target,lower,angles[-1],int(hit)])
    # Weight error by horizontal distance so a long dwell cannot dilute it.
    ds = [math.hypot(a[1]-b[1], a[2]-b[2]) for a,b in zip(points,points[1:])]
    def rms(values):
        return math.sqrt(sum((a*a+b*b)*d/2 for a,b,d in zip(values,values[1:],ds))/sum(ds))
    metrics = dict(rmse=rms(errors), raw_rmse=rms([z-LEVEL for z in raw]),
                   peak=max(map(abs,errors)), gap_min=min(raw), gap_max=max(raw),
                   margin=min(margins), hits=hits, angle=max(angles), vxy=max(planars),
                   speed=max(speeds), accel=max(accs))
    limits = dict(peak=cfg['band'], angle=cfg['degrees'], vxy=.9, speed=1.9, accel=1.5, hits=0)
    flags = [k for k,bound in limits.items() if metrics[k] > bound+1e-5]
    if cfg['clearance'] > 0 and metrics['margin'] < -1e-6:
        flags.append('clearance')
    if max((abs(h-prev) for (_,h),(_,prev) in zip(g['steps'],[[0,0]]+g['steps'])),default=0)>cfg['step']+1e-8:
        flags.append('step')
    metrics['flags'] = flags
    return metrics, trace


def evaluate(key, group, g, case, cfg):
    result, z, points = sample(g, case['poles'], case['knots'], cfg)
    base, trace = analyze(g, points, cfg, False)
    if group == 'scan' and base['hits'] != case['hits']:
        raise AssertionError((key, 'baseline grid mismatch', base['hits'], case['hits']))
    alt = None
    # Ablation: remove only the front/rear constraint during optimization.
    # Score both solutions with the SAME full clearance and collision checks.
    control, relaxed_z, relaxed_points = sample(
        g, case['poles'], case['knots'], dict(cfg, clearance=0.))
    relaxed = None
    if control['status'] == 'ok':
        relaxed, unguarded = analyze(g, relaxed_points, cfg, True)
        if relaxed['flags']:
            control['status'] = 'recheck'
    if result['status'] == 'ok':
        alt, trial = analyze(g, points, cfg, True)
        if alt['flags']:
            result['status'] = 'recheck'
        for a,b in zip(trace,trial):
            a.extend([b[3], b[6], b[7]])
    else:
        for a in trace:
            a.extend([None]*3)
    if relaxed:
        for a,b in zip(trace,unguarded):
            a.extend([b[3], b[6], b[7]])
    else:
        for a in trace:
            a.extend([None]*3)
    return dict(id=key, title=g.get('title') or NAMES[key.split('_')[0]], group=group,
                terrain=g, solve=result, baseline=base, candidate=alt, time=points[-1][0],
                relaxed=relaxed, control=control,
                trace=[[round(v,6) if v is not None else None for v in row] for row in trace[::4]],
                poles=case['poles'], knots=case['knots'], z=z, relaxed_z=relaxed_z)


def save(data, cfg, results, out):
    out.mkdir(parents=True,exist_ok=True)
    version = {f:sha(HERE/f) for f in ('cases.json','time_spline.h','height_qp.h','simulate.cpp','run.py')}
    bundle = dict(config=cfg, cases=results, archive_sources=data['sources'], version=version)
    (out/'trajectories.json').write_text(json.dumps(bundle, ensure_ascii=False,allow_nan=False))
    rows = []
    for r in results:
        row = dict(id=r['id'], group=r['group'], **r['solve'], duration=r['time'])
        row['relaxed_status'] = r['control']['status']
        for side in ('baseline','candidate','relaxed'):
            row.update({side+'_'+k:v for k,v in (r[side] or {}).items()})
        rows.append(row)
    with (out/'metrics.csv').open('w',newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        writer.writerows(rows)
    template = HERE/'report.html'
    if template.exists():
        mini = {**bundle,'cases':[{k:v for k,v in r.items() if k not in ('poles','knots','z','relaxed_z')} for r in results]}
        payload=json.dumps(mini,ensure_ascii=False,allow_nan=False,separators=(',',':')).replace('</','<\\/')
        (out/'index.html').write_text(template.read_text().replace('/*SIMULATION_DATA*/null',payload))
    return bundle


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sweep', action='store_true', help='also compare five smoothness weights')
    for k, v in CONFIG.items():
        parser.add_argument('--'+k, type=float, default=v)
    args = parser.parse_args()
    cfg = {k:getattr(args,k) for k in CONFIG}
    if not all(math.isfinite(v) and v>=0 for v in cfg.values()) or not 0<cfg['degrees']<90:
        parser.error('invalid settings')
    build()
    data = json.loads((HERE/'cases.json').read_text())
    results = [evaluate(*args,cfg) for args in experiments(data)]
    out = OUT if cfg==CONFIG else OUT/'custom'
    save(data,cfg,results,out)
    if args.sweep:
        # Development set sensitivity, not a held-out generalization estimate.
        with (out/'smoothness.csv').open('w',newline='') as f:
            table = csv.writer(f)
            table.writerow(['id','weight','status','rmse_m','raw_rmse_m','peak_z_m',
                            'peak_angle_deg','peak_accel_m_s2','occupied_samples'])
            for key,_,g,case in experiments(data):
                for w in (.01,.05,.1,.25,.65):
                    options = dict(cfg,smooth=w)
                    state,z,points = sample(g,case['poles'],case['knots'],options)
                    if not z:
                        table.writerow([key,w,state['status']]+[None]*6)
                        continue
                    m,_ = analyze(g,points,options,True)
                    table.writerow([key,w,'recheck' if m['flags'] else 'ok',m['rmse'],m['raw_rmse'],
                                    max(p[8] for p in points),m['angle'],m['accel'],m['hits']])
    print('case           group       ref RMSE cm    min margin cm    voxel samples   outcome')
    for r in results:
        a,b=r['baseline'],r['candidate']
        def pair(key, scale):
            return f"{a[key]*scale:5.1f} / " + (f"{b[key]*scale:5.1f}" if b else '    -')
        print(f"{r['id']:14} {r['group']:10}",pair('rmse',100),'   ',pair('margin',100),
              '    ',pair('hits',1),'   ',r['solve']['status'],b['flags'] if b else '')
    print(out)


if __name__ == '__main__':
    main()
