"""Export scene-frame reference splines and compare recorded Isaac Lab root poses."""
import argparse
from bisect import bisect_right
import csv
import json
import math
from pathlib import Path

from fixtures import URBAN, digest, mesh_profile
from run import CONFIG, OUT, analyze, build, sample, synthetic

SCENES = ('S01', 'S02', 'I01', 'I02', 'I03', 'straight_stairs_001')
DT = .02


def scene_profile(scene, benchmark):
    if scene not in SCENES:
        raise ValueError("only straight flights with a single surface are supported")
    if scene == 'straight_stairs_001':
        cfg = json.loads((benchmark / 'scenes' / (scene+'.json')).read_text())
        half = (cfg['rises']-1)*cfg['tread']/2
        top = cfg['rises']*cfg['rise']
        folder = benchmark / 'assets'
        obj = scene+'.obj'
        meta = dict(obj=obj, sha256=digest(folder/obj), title=scene, width=cfg['width'],
                    flights=[cfg['rises']], up=[dict(surface_xyz=[-half-1.2,0,0],yaw_deg=0)],
                    down=[dict(surface_xyz=[half+1.2,0,top],yaw_deg=180)])
    else:
        folder = benchmark/'urban/assets'
        catalog = json.loads((folder/'catalog.json').read_text())
        meta = next(row for row in catalog if row['id']==scene)
        if digest(folder/meta['usd']) != meta['usd_sha256']:
            raise ValueError('USD checksum mismatch')
    profile = mesh_profile(meta, folder)
    for way, sign in [('up',1),('down',-1)]:
        (x,y,z) = meta[way][0]['surface_xyz']
        if abs(y)>1e-7 or sign*x>=0 or abs(math.cos(math.radians(meta[way][0]['yaw_deg']))-sign)>1e-7:
            raise ValueError('not an axis-aligned middle flight')
    return profile, meta


def export_plan(scene, direction, terrain, meta):
    """Keep global mesh coordinates and use the same XY and timing for both Z references."""
    down = direction == 'down'
    case = synthetic(terrain,down)
    knots = case['knots']
    state,z,rows = sample(terrain,case['poles'],knots,CONFIG)
    result = dict(version=1,scene=scene,direction=direction,frame='asset_local_z_up_m',
                  yaw_deg=meta[direction][0]['yaw_deg'],width=meta['width'],
                  start_surface=meta[direction][0]['surface_xyz'],
                  end_surface=meta['up' if down else 'down'][0]['surface_xyz'],
                  obj=meta['obj'],obj_sha256=meta['sha256'],usd=meta.get('usd'),
                  usd_sha256=meta.get('usd_sha256'),config=CONFIG,solve=state)
    if state['status']!='ok':
        if state['status'] in ('step','grade','envelope'):
            state['x'] += terrain['x_origin']
        return result
    metrics,_ = analyze(terrain,rows,CONFIG,True)
    result['metrics'] = metrics
    if metrics['flags']:
        state['status']='recheck'
        return result
    result.update(degree=3, knots=knots, duration=rows[-1][0],
                  poles=[[p[0]+terrain['x_origin'],p[1],h] for p,h in zip(case['poles'],z)],
                  linear_z=[p[2] for p in case['poles']])
    return result


def reference(plan, t):
    """Evaluate the uniform cubic reference at time t. No GPU or ROS required."""
    if plan['solve']['status']!='ok':
        raise ValueError('no approved reference for this case')
    if not math.isfinite(t):
        raise ValueError('invalid reference time')
    q, knots = plan['poles'],plan['knots']
    dt=knots[4]-knots[3]
    s=min(plan['duration'],max(0.,t))/dt
    i=min(len(q)-4,math.floor(s))
    u=min(1.,s-i)
    w=((1-u)**3,4-6*u*u+3*u**3,1+3*u+3*u*u-3*u**3,u**3)
    v=(-3*(1-u)**2,-12*u+9*u*u,3+6*u-9*u*u,3*u*u)
    def value(col,weights):
        return sum(q[i+j][col]*a for j,a in enumerate(weights))/6
    return dict(time=t,x=value(0,w),y=value(1,w),z=value(2,w),yaw_deg=plan['yaw_deg'],
                vx_world=value(0,v)/dt,vy_world=value(1,v)/dt,
                z_linear=sum(plan['linear_z'][i+j]*a for j,a in enumerate(w))/6)


def save_plan(plan, path):
    # A rejection must never leave a previous CSV advertised as valid.
    path.mkdir(parents=True,exist_ok=False)
    (path/'plan.json').write_text(json.dumps(plan,indent=2,allow_nan=False)+'\n')
    if plan['solve']['status']=='ok':
        with (path/'reference.csv').open('x',newline='') as stream:
            table=csv.DictWriter(stream,fieldnames=list(reference(plan,0)))
            table.writeheader()
            for tick in range(math.ceil(plan['duration']/DT)):
                if tick*DT<plan['duration']-1e-10:
                    table.writerow(reference(plan,tick*DT))
            table.writerow(reference(plan,plan['duration']))


def load_poses(path):
    if path.suffix=='.npz':
        import numpy as np
        with np.load(path,allow_pickle=False) as data:
            t,xyz=data['time'],data['xyz']
            if t.ndim!=1 or xyz.shape!=(len(t),3):
                raise ValueError("expected time[N], xyz[N,3]")
            return [(float(s),*map(float,pos)) for s,pos in zip(t,xyz)]
    with path.open(newline='') as stream:
        return [tuple(float(row[k]) for k in ('time','x','y','z')) for row in csv.DictReader(stream)]


def compare(plan, poses):
    """Compare both height predictions at the measured X, independent of gait speed."""
    if plan['solve']['status']!='ok':
        raise ValueError('this plan was rejected')
    if len(poses)<2 or any(not all(map(math.isfinite,p)) for p in poses):
        raise ValueError('expected at least two finite poses')
    if any(b[0]<=a[0] for a,b in zip(poses,poses[1:])):
        raise ValueError('pose time must increase')
    sign = 1 if plan['direction']=='up' else -1
    start,goal = plan['start_surface'][0], plan['end_surface'][0]
    length=sign*(goal-start)
    if abs(poses[0][1]-start)>.25 or abs(poses[0][2])>.25:
        raise ValueError('initial XY differs from the scene spawn, check direction and environment origin')
    grid = [reference(plan,plan['duration']*i/2000) for i in range(2001)]
    xs = [sign*(p['x']-start) for p in grid]
    if any(b<=a for a,b in zip(xs,xs[1:])):
        raise ValueError('this comparison requires monotone X')
    errors=[]
    for _,x,y,z in poses:
        s=sign*(x-start)
        if not -1e-7<=s<=length+1e-7 or abs(y)>plan['width']/2:
            continue
        j=min(len(xs)-1,max(1,bisect_right(xs,s)))
        f=(s-xs[j-1])/(xs[j]-xs[j-1])
        errors.append((s,*[z-((1-f)*grid[j-1][k]+f*grid[j][k]) for k in ('z','z_linear')]))
    if len(errors)<2:
        raise ValueError('insufficient poses within the flight')
    weights=[abs(a[0]-b[0]) for a,b in zip(errors,errors[1:])]
    if sum(weights)<1e-4:
        raise ValueError('no longitudinal progress')
    def rms(col):
        e=sum(ds*(a[col]**2+b[col]**2)/2 for a,b,ds in zip(errors,errors[1:],weights))
        return math.sqrt(e/sum(weights))
    return dict(scene=plan['scene'],direction=plan['direction'],poses=len(poses),
                used=len(errors),skipped=len(poses)-len(errors),
                longitudinal_coverage=(max(p[0] for p in errors)-min(p[0] for p in errors))/length,
                max_abs_y_m=max(abs(p[2]) for p in poses),z_rmse_m=rms(1),linear_z_rmse_m=rms(2))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    sub=p.add_subparsers(required=True,dest='action')
    make=sub.add_parser('export')
    make.add_argument('--scene',choices=SCENES,required=True)
    make.add_argument('--direction',choices=['up','down','both'],default='both')
    make.add_argument('--benchmark',type=Path,default=URBAN.parents[1])
    make.add_argument('--out',type=Path,help='new output directory, never overwritten')
    read=sub.add_parser('compare')
    read.add_argument('--plan',type=Path,required=True)
    read.add_argument('--poses',type=Path,required=True)
    args=p.parse_args()
    if args.action=='compare':
        result=compare(json.loads(args.plan.read_text()),load_poses(args.poses))
        print(json.dumps(result,indent=2,allow_nan=False))
        return
    dest=args.out or OUT/'isaac'/args.scene
    if dest.exists():
        p.error('output exists, choose a new --out directory')
    terrain,meta=scene_profile(args.scene,args.benchmark)
    build()
    ok=True
    for way in (['up','down'] if args.direction=='both' else [args.direction]):
        plan=export_plan(args.scene,way,terrain,meta)
        save_plan(plan,dest/way)
        print(dest/way,plan['solve']['status'])
        ok &= plan['solve']['status']=='ok'
    if not ok:
        raise SystemExit(2)


if __name__=='__main__':
    main()
