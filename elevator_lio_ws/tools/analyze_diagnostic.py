#!/usr/bin/env python3
"""Read a saved Go2 diagnostic recording; never starts ROS or robot clients.

Analyze the archived November 6 run with elevator_lio_ws/.venv/bin/python. Derived files stay in runtime.
"""
from pathlib import Path
import hashlib
import json
import os

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

ROOT = Path(__file__).resolve().parents[1]
BAG = ROOT / 'runtime/bags/lio_diagnostic_2026-11-06-04-21-49.bag'
SESSION = ROOT / 'runtime/previous-lio/sessions/2026-11-06_04-22-42'
OUT = ROOT / 'runtime/analysis/lio_diagnostic'
OUT.mkdir(parents=True, exist_ok=True)
os.environ.setdefault('MPLCONFIGDIR', str(OUT / '.matplotlib'))


def stats(a):
    a = np.asarray(a)
    return dict(zip(['min', 'median', 'p95', 'p99', 'max'],
                    map(float, np.percentile(a, [0, 50, 95, 99, 100]))))


def vec(v):
    return [v.x, v.y, v.z]


def quat(q):
    return [q.x, q.y, q.z, q.w]


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def point_array(msg):
    kinds = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}
    endian = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({'names': [f.name for f in msg.fields],
                      'formats': [endian + kinds[f.datatype] for f in msg.fields],
                      'offsets': [f.offset for f in msg.fields],
                      'itemsize': msg.point_step})
    assert msg.height == 1, 'Expected unorganized recording'
    return np.frombuffer(msg.data, dtype=dtype, count=msg.width)


def extract():
    cache = OUT / 'extracted.npz'
    if cache.exists():
        return dict(np.load(cache))
    from rosbags.highlevel import AnyReader
    arrays = {key: [] for key in ('imu', 'aligned', 'odom', 'body', 'lidar', 'cloud', 'effect', 'reject')}
    snapshot_times = [60, 100, 108, 110, 114, 118, 122, 126, 130, 134, 138, 142, 148, 156]
    saved = set()
    with AnyReader([BAG]) as reader:
        origin = reader.start_time * 1e-9
        names = {'/go2/imu': 'imu', '/go2/imu_lio': 'aligned',
                 '/LIO/odom_imu': 'odom', '/LIO/odom_vehicle': 'body',
                 '/lidar_points': 'lidar', '/LIO/clouds_lidar': 'cloud',
                 '/LIO/clouds_lidar/effect': 'effect', '/LIO/clouds_lidar/reject': 'reject'}
        connections = [c for c in reader.connections if c.topic in names]
        for c, received, raw in reader.messages(connections=connections):
            msg = reader.deserialize(raw, c.msgtype)
            key = names[c.topic]
            t = stamp(msg)
            row = [t, received * 1e-9]
            if key in ('imu', 'aligned'):
                row += vec(msg.linear_acceleration) + vec(msg.angular_velocity) + quat(msg.orientation)
            elif key in ('odom', 'body'):
                row += vec(msg.pose.pose.position) + quat(msg.pose.pose.orientation)
            else:
                row += [msg.width * msg.height]
                if key == 'lidar':
                    points = point_array(msg)
                    times = points['timestamp']
                    row += [float(times[0]), float(times[-1]), int(np.sum(np.diff(times) < 0)),
                            int(np.sum(~np.isfinite(points['x']) | ~np.isfinite(points['y']) | ~np.isfinite(points['z'])))]
                    for target in snapshot_times:
                        if target not in saved and t - origin >= target:
                            xyz = np.column_stack([points[a] for a in ('x', 'y', 'z')])
                            np.savez_compressed(OUT / f'raw_scan_{target}.npz', xyz=xyz,
                                                point_time=times, time=t, record_time=received * 1e-9)
                            saved.add(target)
            arrays[key].append(row)
    data = {k: np.asarray(v) for k, v in arrays.items()}
    data['origin'] = np.asarray(origin)
    np.savez_compressed(cache, **data)
    return data


def run():
    data = extract()
    origin = float(data['origin'])
    post = np.genfromtxt(SESSION / 'state/post_state.csv', delimiter=',', names=True)
    pre = np.genfromtxt(SESSION / 'state/pre_state.csv', delimiter=',', names=True)
    processed = np.genfromtxt(SESSION / 'sensor/raw_imu.csv', delimiter=',', names=True)
    get = lambda rows, names: np.column_stack([rows[n] for n in names.split()])
    p = get(post, 'x y z')
    pre_p = get(pre, 'x y z')
    q = Rotation.from_quat(get(post, 'qx qy qz qw'))
    pre_q = Rotation.from_quat(get(pre, 'qx qy qz qw'))
    t = post['time']
    rel = t - origin
    assert np.all(np.diff(pre['time']) > 0)
    ri = np.searchsorted(pre['time'], t)
    assert ri.min() > 0 and ri.max() < len(pre)
    li = ri - 1
    frac = (t - pre['time'][li]) / (pre['time'][ri] - pre['time'][li])
    interp = lambda arr: arr[li] * (1-frac[:, None]) + arr[ri] * frac[:, None]
    prior_p = interp(pre_p)
    prior_v = interp(get(pre, 'vx vy vz'))
    prior_q = Slerp(pre['time'] - t[0], pre_q)(t - t[0])
    delta_p = p - prior_p
    delta_v = get(post, 'vx vy vz') - prior_v
    delta_rot = (prior_q.inv() * q).magnitude() * 180 / np.pi
    imu = data['imu']
    valid_t = (t >= imu[0, 0]) & (t <= imu[-1, 0])
    assert np.all(valid_t)
    sdk = Slerp(imu[:, 0] - t[0], Rotation.from_quat(imu[:, 8:12]))(t - t[0])
    align = q[0] * sdk[0].inv()
    sdk_aligned = align * sdk
    orientation_difference = (sdk_aligned.inv() * q).magnitude() * 180 / np.pi
    yaw = np.unwrap(q.as_euler('xyz')[:, 2]) * 180 / np.pi
    sdk_yaw = np.unwrap(sdk_aligned.as_euler('xyz')[:, 2]) * 180 / np.pi
    effect, reject = data['effect'], data['reject']
    assert np.allclose(effect[:, 0] - t, 0, atol=1e-6)
    assert np.allclose(reject[:, 0] - t, 0, atol=1e-6)
    ratio = effect[:, 2] / (effect[:, 2] + reject[:, 2])
    # CSV and output topic values must represent the same posterior states.
    assert np.max(np.abs(data['odom'][:, 0] - t)) < 1e-6
    assert np.max(np.abs(data['odom'][:, 2:5] - p)) < 1e-8
    # Verify processed IMU rows match original aligned samples.
    aligned = data['aligned']
    ii = np.searchsorted(aligned[:, 0], processed['time'])
    ii = np.clip(ii, 1, len(aligned)-1)
    ii -= (np.abs(aligned[ii-1, 0] - processed['time']) < np.abs(aligned[ii, 0] - processed['time']))
    six = get(processed, 'ax ay az gyrox gyroy gyroz')
    processed_max_error = float(np.max(np.abs(six - aligned[ii, 2:8])))
    jump = np.linalg.norm(np.diff(p, axis=0), axis=1)
    pos_correction = np.linalg.norm(delta_p, axis=1)
    windows = {}
    for label, a, b in [('initial_static', 60, 104), ('motion', 104, 143), ('final_static', 145, 158)]:
        k = (rel >= a) & (rel <= b)
        im = (imu[:, 0]-origin >= a) & (imu[:, 0]-origin <= b)
        windows[label] = {
            'bag_time_s': [a, b], 'samples': int(k.sum()),
            'xy_span_from_window_start_m': float(np.max(np.linalg.norm(p[k, :2]-p[k][0, :2], axis=1))),
            'position_update_m': stats(pos_correction[k]), 'rotation_update_deg': stats(delta_rot[k]),
            'match_fraction': stats(ratio[k]), 'effective_points': stats(effect[k, 2]),
            'odom_record_age_s': stats((data['odom'][:, 1]-t)[k]),
            'accel_bias_norm_m_s2': stats(np.linalg.norm(get(post, 'ba_x ba_y ba_z')[k], axis=1)),
            'sdk_lio_orientation_difference_deg': stats(orientation_difference[k]),
            'raw_accel_norm_m_s2': stats(np.linalg.norm(imu[im, 2:5], axis=1)),
            'raw_gyro_norm_rad_s': stats(np.linalg.norm(imu[im, 5:8], axis=1)),
        }
    indices = np.argsort(pos_correction)[-12:][::-1]
    summary = {
        'scope': 'Offline Mac reads; no ROS nodes, robot access, playback or motion.',
        'bag': str(BAG), 'bag_start_epoch': origin,
        'pre_post_pairing': 'Linear position/velocity and quaternion slerp of bracketing high-rate pre_state samples at posterior header time; approximate reconstruction, not new direct per-frame instrumentation.',
        'bracketing_dt_s': stats(pre['time'][ri]-pre['time'][li]),
        'bracketing_boundary_ba_change_max': float(np.max(np.linalg.norm(get(pre, 'ba_x ba_y ba_z')[ri]-get(pre, 'ba_x ba_y ba_z')[li], axis=1))),
        'processed_imu_payload_max_difference': processed_max_error,
        'processed_imu_time_match_error_s': stats(np.abs(aligned[ii, 0]-processed['time'])),
        'record_age_s': {key: stats(v[:, 1]-v[:, 0]) for key,v in data.items() if key != 'origin'},
        'raw_lidar_bad_xyz_points': int(data['lidar'][:, 6].sum()),
        'raw_lidar_point_time_backsteps': int(data['lidar'][:, 5].sum()),
        'raw_lidar_duration_s': stats(data['lidar'][:, 4]-data['lidar'][:, 3]),
        'final_net_imu_xy_m': float(np.linalg.norm(p[-1, :2]-p[0, :2])),
        'final_net_body_xy_m': float(np.linalg.norm(data['body'][-1, 2:4]-data['body'][0, 2:4])),
        'largest_interframe_translation_m': float(jump.max()),
        'largest_interframe_translation_at_bag_s': float(rel[np.argmax(jump)+1]),
        'segments': windows,
        'largest_position_updates': [dict(bag_s=float(rel[i]), update_xyz_m=delta_p[i].tolist(),
             norm_m=float(pos_correction[i]), rotation_deg=float(delta_rot[i]),
             match_fraction=float(ratio[i]), effective_points=int(effect[i, 2]),
             odom_age_s=float(data['odom'][i, 1]-t[i]),
             prior_xyz=prior_p[i].tolist(), posterior_xyz=p[i].tolist()) for i in indices],
        'limits': ['No external position truth or exact measured distance supplied.',
                   'Firmware orientation is an additional comparator, not independent ground truth.',
                   'Effective-point fraction is the final exported match classification, not geometric observability or residual.'],
    }
    (OUT / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2)+'\n')
    table = np.column_stack([rel, p, prior_p, delta_p, delta_rot, ratio, effect[:, 2],
                             data['odom'][:, 1]-t, yaw, sdk_yaw, orientation_difference,
                             get(post, 'ba_x ba_y ba_z'), get(post, 'vx vy vz')])
    np.savetxt(OUT / 'frame_analysis.csv', table, delimiter=',', comments='',
               header='bag_s,x,y,z,prior_x,prior_y,prior_z,update_x,update_y,update_z,update_rotation_deg,match_fraction,effective_points,odom_record_age_s,lio_yaw_deg,firmware_yaw_aligned_deg,attitude_difference_deg,ba_x,ba_y,ba_z,vx,vy,vz')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(3, 2, figsize=(14, 12), constrained_layout=True)
    fig.suptitle('Go2 manual diagnostic | saved recording | timestamps relative to bag start')
    sc=ax[0,0].scatter(p[:,0],p[:,1],c=rel,s=7,cmap='viridis')
    ax[0,0].plot(p[0,0],p[0,1],'k*',ms=12,label='Start')
    ax[0,0].plot(p[-1,0],p[-1,1],'rx',ms=10,label='End')
    ax[0,0].set(xlabel='world X (m)',ylabel='world Y (m)',title='LIO trajectory (not ground truth)')
    ax[0,0].axis('equal');ax[0,0].legend();fig.colorbar(sc,ax=ax[0,0],label='bag time (s)')
    for n,i in zip('xyz',range(3)):ax[0,1].plot(rel,p[:,i],label=n)
    ax[0,1].set(title='LIO position',ylabel='m');ax[0,1].legend()
    ax[1,0].plot(rel,pos_correction,label='Position correction')
    ax[1,0].set(title='Approximate pre/post LiDAR-update correction',ylabel='m');ax[1,0].legend()
    ax[1,1].plot(rel,ratio*100)
    ax[1,1].set(title='Exported effective point fraction',ylabel='% accepted')
    ax[2,0].plot(rel,yaw,label='LIO')
    ax[2,0].plot(rel,sdk_yaw,label='Firmware IMU orientation (initially aligned)',alpha=.8)
    ax[2,0].set(title='Heading comparison',ylabel='degrees');ax[2,0].legend()
    ax[2,1].plot(data['lidar'][:,0]-origin,(data['lidar'][:,1]-data['lidar'][:,0])*1000,label='LiDAR (scan-start stamp)')
    ax[2,1].plot(rel,(data['odom'][:,1]-t)*1000,label='LIO (scan-end stamp)')
    ax[2,1].set(title='Message age at bag recorder',ylabel='ms',ylim=(0,300));ax[2,1].legend()
    for a in ax.flat:
        a.grid(alpha=.25)
        if a is not ax[0,0]:a.set_xlabel('Time from bag start (s)')
    fig.savefig(OUT / 'overview.png',dpi=155)
    plt.close(fig)
    print('Wrote', OUT / 'summary.json')


def register_snapshots():
    """Independent point-to-point ICP check, not a replacement LIO estimator.

    Retains raw scans; no LIO maps or deskew used. Static scan pairs are the
    strongest evidence. Dynamic scans have up to 0.1 s internal distortion.
    """
    from scipy.spatial import cKDTree
    data = extract()
    imu = data['imu']
    odom = data['odom']
    import sys
    reference_number = int(sys.argv[sys.argv.index('--reference')+1]) if '--reference' in sys.argv else 100
    ref = np.load(OUT / f'raw_scan_{reference_number}.npz')
    tref = float(ref['time'])
    Ril = Rotation.from_matrix([[.021430,-.999750,-.006150],
                               [.999710,.021440,-.011010],
                               [.011140,-.005910,.999920]])
    til = np.array([.221808,.046105,.102486])
    sdk_interp = Slerp(imu[:,0]-tref,Rotation.from_quat(imu[:,8:12]))
    lio_interp = Slerp(odom[:,0]-tref,Rotation.from_quat(odom[:,5:9]))
    def position(t):
        return np.array([np.interp(t,odom[:,0],odom[:,i]) for i in (2,3,4)])
    def voxel(x, size):
        xyz=np.asarray(x)
        r=np.linalg.norm(xyz,axis=1)
        xyz=xyz[np.isfinite(xyz).all(axis=1)&(r>1)&(r<12)]
        _, ii=np.unique(np.floor(xyz/size).astype(np.int64),axis=0,return_index=True)
        return xyz[ii]
    def fit(source, target, R, tr):
        # einsum avoids Accelerate/BLAS floating-status warnings on this Mac;
        # finite/range assertions keep a real invalid fit from being hidden.
        apply = lambda x,r: np.einsum('ij,kj->ki',r,x)
        for size, gate in [(.35,1.2),(.18,.6),(.10,.30)]:
            src=voxel(source,size);dst=voxel(target,size);tree=cKDTree(dst)
            for _ in range(45):
                transformed=apply(src,R)+tr
                assert np.isfinite(transformed).all()
                dist,idx=tree.query(transformed)
                mask=dist<min(gate,float(np.quantile(dist,.80)))
                a,b=transformed[mask],dst[idx[mask]]
                if len(a)<30:break
                ca,cb=a.mean(axis=0),b.mean(axis=0)
                u,_,vt=np.linalg.svd(np.einsum('ki,kj->ij',a-ca,b-cb))
                corr=vt.T@u.T
                if np.linalg.det(corr)<0:
                    vt[-1]*=-1;corr=vt.T@u.T
                offset=cb-corr@ca
                R=corr@R;tr=corr@tr+offset
                if np.linalg.norm(offset)<1e-5 and Rotation.from_matrix(corr).magnitude()<1e-5:break
        src=voxel(source,.1);dst=voxel(target,.1)
        transformed=apply(src,R)+tr
        assert np.isfinite(transformed).all() and np.linalg.norm(R.T@R-np.eye(3))<1e-6
        distances=cKDTree(dst).query(transformed)[0]
        reverse=cKDTree(transformed).query(dst)[0]
        return R,tr,{'median_nn_m':float(np.median(distances)),
                     'p80_nn_m':float(np.quantile(distances,.8)),
                     'source_within_15cm':float(np.mean(distances<.15)),
                     'target_within_15cm':float(np.mean(reverse<.15))}
    ref_sdk=sdk_interp(0)*Ril
    ref_lio=lio_interp(0)*Ril
    pref=position(tref)+lio_interp(0).apply(til)
    results=[]
    for path in sorted(OUT.glob('raw_scan_*.npz'),key=lambda p:int(p.stem.split('_')[-1])):
        source=np.load(path);ts=float(source['time'])
        Rseed=(ref_sdk.inv()*(sdk_interp(ts-tref)*Ril)).as_matrix()
        relative_lio=ref_lio.inv()*(lio_interp(ts-tref)*Ril)
        trans_lio=ref_lio.inv().apply(position(ts)+lio_interp(ts-tref).apply(til)-pref)
        trials=[]
        for label, seed_r, seed_t in [('firmware_rotation_zero_translation',Rseed,np.zeros(3)),
                                       ('lio_pose',relative_lio.as_matrix(),trans_lio)]:
            R,tr,score=fit(source['xyz'],ref['xyz'],seed_r.copy(),seed_t.copy())
            # Express fitted translation in original LIO world axes for comparison.
            delta_world=ref_lio.apply(tr)+lio_interp(0).apply(til)-(ref_lio*Rotation.from_matrix(R)*Ril.inv()).apply(til)
            trials.append({'initialization':label,'translation_in_reference_lidar_m':tr.tolist(),
                           'estimated_imu_translation_world_m':delta_world.tolist(),
                           'rotation_matrix':R.tolist(),
                           'rotation_difference_from_firmware_deg':float((Rotation.from_matrix(R).inv()*Rotation.from_matrix(Rseed)).magnitude()*180/np.pi),
                           'rotation_difference_from_lio_deg':float((Rotation.from_matrix(R).inv()*relative_lio).magnitude()*180/np.pi),
                           **score})
        results.append({'scan':path.name,'bag_s':ts-float(data['origin']),
                        'lio_imu_displacement_world_m':(position(ts)-position(tref)).tolist(),
                        'trials':trials})
        print(path.name, 'LIO',np.round(position(ts)-position(tref),3),
              'ICP',[(np.round(x['estimated_imu_translation_world_m'],3).tolist(),round(x['median_nn_m'],3)) for x in trials],flush=True)
    filename = 'scan_registration.json' if reference_number == 100 else f'scan_registration_ref{reference_number}.json'
    (OUT/filename).write_text(json.dumps({'reference':str(OUT/f'raw_scan_{reference_number}.npz'),
        'method':'Trimmed multiscale point-to-point ICP on raw scans, 1-12m range; two seeds (firmware rotation/zero translation and LIO pose); no LIO map and no deskew.',
        'limitations':'Registration is another estimator, not measured ground truth. Dynamic raw scans can be distorted; local minima and scene changes remain possible. Static snapshots with agreeing seeds are stronger evidence.',
        'results':results},ensure_ascii=False,indent=2)+'\n')


def diagnose_motion():
    """Cross-check gyro integration, static scan alignment and gravity leakage."""
    data=extract(); origin=float(data['origin']); im=data['imu']; od=data['odom']
    t=im[:,0]-origin
    static=(t[1:]>=90)&(t[1:]<=100)
    dt=np.diff(t)
    bias=np.average(((im[:-1,5:8]+im[1:,5:8])*.5)[static],axis=0,weights=dt[static])
    a,b=np.searchsorted(t,[103,145])
    r=Rotation.from_quat(im[a,8:12]);quaternions=[r.as_quat()]
    for i in range(a+1,b):
        r=r*Rotation.from_rotvec(((im[i-1,5:8]+im[i,5:8])*.5-bias)*(t[i]-t[i-1]))
        quaternions.append(r.as_quat())
    raw=Rotation.from_quat(quaternions);sdk_raw=Rotation.from_quat(im[a:b,8:12])
    gyro_difference=(sdk_raw.inv()*raw).magnitude()*180/np.pi
    np.savez_compressed(OUT/'gyro_only.npz',time=im[a:b,0],quaternion=raw.as_quat(),
                        firmware=sdk_raw.as_quat(),difference_deg=gyro_difference,bias=bias)
    lio=Rotation.from_quat(od[:,5:9])
    sdk=Slerp(t,Rotation.from_quat(im[:,8:12]))(od[:,0]-origin)
    sdk=(lio[0]*sdk[0].inv())*sdk
    f=np.genfromtxt(OUT/'frame_analysis.csv',delimiter=',',names=True)
    ba=np.column_stack([f[n] for n in ['ba_x','ba_y','ba_z']])
    acc=np.column_stack([np.interp(od[:,0],im[:,0],im[:,i]) for i in [2,3,4]])
    gravity=np.array([0,0,-9.382620601])
    lio_acc=lio.apply(acc-ba)+gravity
    sdk_acc=sdk.apply(acc)+gravity
    lio_rpy=lio.as_euler('xyz',degrees=True);sdk_rpy=sdk.as_euler('xyz',degrees=True)
    st=(od[:,0]-origin>=116)&(od[:,0]-origin<=122)
    direct=json.loads((OUT/'scan_registration_ref118.json').read_text())
    pair=next(x for x in direct['results'] if x['scan']=='raw_scan_122.npz')
    reg=json.loads((OUT/'scan_registration.json').read_text())
    ref100_at122=next(x for x in reg['results'] if x['scan']=='raw_scan_122.npz')
    motion={
        'device':'Go2-EDU_1',
        'method':'Offline analysis of original saved bag and recorded CSV; production sources unchanged.',
        'stationary_pair_bag_s':[float(np.load(OUT/'raw_scan_118.npz')['time'])-origin,pair['bag_s']],
        'stationary_pair_lio_translation_m':pair['lio_imu_displacement_world_m'],
        'stationary_pair_lio_distance_m':float(np.linalg.norm(pair['lio_imu_displacement_world_m'])),
        'stationary_pair_icp_distance_m':float(np.linalg.norm(pair['trials'][0]['estimated_imu_translation_world_m'])),
        'stationary_pair_icp_median_point_distance_m':pair['trials'][0]['median_nn_m'],
        'stationary_pair_icp_seed_disagreement_m':float(np.linalg.norm(np.array(pair['trials'][0]['estimated_imu_translation_world_m'])-pair['trials'][1]['estimated_imu_translation_world_m'])),
        'start_to_post_turn_lio_displacement_m':ref100_at122['lio_imu_displacement_world_m'],
        'start_to_post_turn_icp_displacement_m':ref100_at122['trials'][0]['estimated_imu_translation_world_m'],
        'gyro_only_fixed_bias_rad_s':bias.tolist(),
        'gyro_only_endpoints_deg':{str(v):float(gyro_difference[np.argmin(abs(t[a:b]-v))]) for v in [108,110,114,118,122,130,134,142]},
        'static_116_122s':{
            'lio_mean_roll_pitch_minus_firmware_deg':np.mean(lio_rpy[st,:2]-sdk_rpy[st,:2],axis=0).tolist(),
            'lio_model_mean_world_accel_m_s2':np.mean(lio_acc[st],axis=0).tolist(),
            'firmware_orientation_raw_accel_gravity_removed_mean_m_s2':np.mean(sdk_acc[st],axis=0).tolist(),
            'lio_velocity_first_m_s':[float(f[n][st][0]) for n in ['vx','vy','vz']],
            'lio_velocity_last_m_s':[float(f[n][st][-1]) for n in ['vx','vy','vz']],
            'approximate_cumulative_lidar_position_correction_m':[float(f[n][st].sum()) for n in ['update_x','update_y','update_z']],
        },
        'conclusions':[
            'Static raw scan pair (118 to 122 seconds) has sub-centimeter registration motion while LIO moves about 0.23 m; this is evidence of estimator drift independent of assumed return-to-start accuracy.',
            'LIO attitude after turns differs from firmware orientation and independent raw-scan registration; gyro-only integration is closer to firmware than fused LIO at sampled settled endpoints.',
            'LIO tilt/bias/velocity state during a quiet interval produces spurious world-frame horizontal acceleration. LiDAR corrections oppose the drift but do not remove it.',
            'This recording has no 1-second LIO record-age backlog; it does not reproduce prior full navigation-stack latency conditions.',
        ],
        'not_established':[
            'Specific root cause among time/extrinsic calibration, deskew/matching geometry and estimator update/covariance implementation.',
            'Ground-truth total return error: exact physical start/end locations are unknown; do not label the 1.67m LIO endpoint difference as true return error.',
            'ICP is a numerical comparison, not external ground truth; scan 130 seconds has inconsistent convergence across seeds and is excluded from strong conclusions.',
            'Direct per-iteration covariance, residual and exact match normals were not recorded. Approximate pre/post pairing is from high-rate states.',
        ],
        'next_offline_comparison':[
            'Replay preserved inputs in a ROS1/Linux environment without any planner/controller/SDK, including initialization and identical sensor timestamps.',
            'Instrument exact per-frame pre/post p,q,v,bias,covariance and matching residual/observability before changing tuning.',
            'Compare current pose6/full21 update on the same bag, then test temporal alignment/deskew separately; change one variable at a time.',
        ],
    }
    paths=['src/Elebator-LIO/src/main.cpp','src/Elebator-LIO/src/estimator/IMUProcess.cpp',
           'src/Elebator-LIO/src/estimator/ESEKF.cpp','src/Elebator-LIO/src/node/LidarPipeline.cpp',
           'src/Elebator-LIO/src/support/TopicReceive.cpp']
    # This recording was produced by the retired workspace.
    archived = ROOT.parent / '.sync/replaced-lio/Elevator-LIO'
    motion['local_source_sha256'] = {p: hashlib.sha256((archived / p).read_bytes()).hexdigest() for p in paths}
    motion['local_source_sha256']['tools/analyze_diagnostic.py'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    (OUT/'motion_diagnosis.json').write_text(json.dumps(motion,ensure_ascii=False,indent=2)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(2,2,figsize=(12,8),constrained_layout=True)
    fig.suptitle('Evidence of LIO drift after turning | offline bag analysis')
    ax[0,0].plot(f['bag_s'],f['x'],label='LIO X')
    for sample in [100,108,110,118,122]:
        row=next(x for x in reg['results'] if x['scan']==f'raw_scan_{sample}.npz')
        ax[0,0].plot(row['bag_s'],row['trials'][0]['estimated_imu_translation_world_m'][0]+float(np.interp(100.0466,f['bag_s'],f['x'])),
                     'o',color='#e08014',label='Raw-scan alignment X' if sample==100 else None)
    ax[0,0].set(xlim=(99,123),ylim=(-1.85,.35),ylabel='world X (m)',title='After turns: LIO drifts away from scan alignment')
    ax[0,0].legend()
    t118=motion['stationary_pair_bag_s'][0]
    xyz=np.column_stack([f[n] for n in 'xyz'])
    start=np.array([np.interp(t118,f['bag_s'],f[n]) for n in 'xyz'])
    mask=(f['bag_s']>=t118)&(f['bag_s']<=pair['bag_s']+.05)
    ax[0,1].plot(np.r_[t118,f['bag_s'][mask]],np.r_[0,np.linalg.norm(xyz[mask]-start,axis=1)*100],label='LIO displacement')
    ax[0,1].plot([t118,pair['bag_s']],[0,motion['stationary_pair_icp_distance_m']*100],'o--',label='Direct raw-scan alignment')
    ax[0,1].set(ylabel='Distance from 118 s pose (cm)',title='Almost unchanged raw scans; LIO moves 23 cm')
    ax[0,1].legend()
    ax[1,0].plot(f['bag_s'],lio_rpy[:,1],label='LIO pitch')
    ax[1,0].plot(f['bag_s'],sdk_rpy[:,1],label='Firmware pitch (initially aligned)')
    ax[1,0].set(xlim=(100,143),ylabel='Pitch (degrees)',title='Persistent tilt disagreement after turning');ax[1,0].legend()
    ax[1,1].plot(f['bag_s'][st],lio_acc[st,0],label='Using LIO attitude and bias')
    ax[1,1].plot(f['bag_s'][st],sdk_acc[st,0],label='Using firmware attitude, raw accel')
    ax[1,1].axhline(0,color='gray',lw=.8)
    ax[1,1].set(ylabel='World X acceleration (m/s²)',title='Gravity compensation predicts motion in quiet interval')
    ax[1,1].legend(fontsize=8)
    for a in ax.flat:a.set_xlabel('Time from bag start (s)');a.grid(alpha=.25)
    fig.savefig(OUT/'drift_evidence.png',dpi=160);plt.close(fig)
    print(json.dumps({k:motion[k] for k in ['stationary_pair_lio_distance_m','stationary_pair_icp_distance_m','stationary_pair_icp_median_point_distance_m','stationary_pair_icp_seed_disagreement_m','static_116_122s']},indent=2))


def review_timing():
    """Separate acquisition, recorder arrival, held pose age and yaw response.

    Recorder timestamps are on the robot, not Foxglove receive/render times.
    Firmware orientation is a comparator, not independent motion ground truth.
    """
    data = extract()
    origin = float(data['origin'])
    lidar, odom, body, imu = (data[k] for k in ('lidar', 'odom', 'body', 'imu'))
    stable = lidar[:, 1] - origin >= 5
    indices = np.abs(odom[:, 0, None] - lidar[None, :, 4]).argmin(axis=1)
    stamp_error = np.abs(odom[:, 0] - lidar[indices, 4])
    assert np.all(stamp_error < 1e-6), 'LIO timestamps must match scan ends'
    assert np.all(np.diff(odom[:, 1]) > 0)
    # Sample wall time every millisecond, excluding times outside LIO publication.
    ticks = np.arange(0, odom[-1, 1] - odom[0, 1], .001) + odom[0, 1]
    latest = np.searchsorted(odom[:, 1], ticks, side='right') - 1
    held_age = ticks - odom[latest, 0]
    ms = lambda a: stats(np.asarray(a) * 1000)
    metrics = {
        'lidar_start_to_record_all_ms': ms(lidar[:, 1] - lidar[:, 0]),
        'lidar_end_to_record_all_ms': ms(lidar[:, 1] - lidar[:, 4]),
        'lidar_start_to_record_after_5s_ms': ms(lidar[stable, 1] - lidar[stable, 0]),
        'lidar_end_to_record_after_5s_ms': ms(lidar[stable, 1] - lidar[stable, 4]),
        'lio_imu_stamp_to_record_ms': ms(odom[:, 1] - odom[:, 0]),
        'lio_vehicle_stamp_to_record_ms': ms(body[:, 1] - body[:, 0]),
        'same_scan_lidar_record_to_lio_record_ms': ms(odom[:, 1] - lidar[indices, 1]),
        'lio_record_interarrival_ms': ms(np.diff(odom[:, 1])),
        'latest_available_odom_age_ms': ms(held_age),
    }
    it, ot = imu[:, 0] - origin, odom[:, 0] - origin
    iy = np.unwrap(Rotation.from_quat(imu[:, 8:12]).as_euler('xyz')[:, 2])
    oy = np.unwrap(Rotation.from_quat(odom[:, 5:9]).as_euler('xyz')[:, 2])

    def normalized(t, y, before, after):
        low = np.median(y[(t >= before[0]) & (t <= before[1])])
        high = np.median(y[(t >= after[0]) & (t <= after[1])])
        assert abs(high - low) > .1, 'Expected a substantial turn'
        return (y - low) / (high - low)

    def crossing(t, received, y, bounds, fraction):
        hits = np.flatnonzero((t >= bounds[0]) & (t <= bounds[1]) & (y >= fraction))
        assert len(hits) and hits[0] > 0
        j = hits[0]
        alpha = (fraction - y[j - 1]) / (y[j] - y[j - 1])
        assert 0 <= alpha <= 1
        return [float(values[j - 1] + alpha * (values[j] - values[j - 1]))
                for values in (t, received - origin)]

    windows = [((103, 104), (108, 110), (104, 108)),
               ((110, 111.5), (116, 119), (111.5, 116)),
               ((130, 131.5), (133.8, 134.5), (131.5, 134.5))]
    crossings = []
    for turn, (before, after, bounds) in enumerate(windows, 1):
        ni, no = normalized(it, iy, before, after), normalized(ot, oy, before, after)
        for fraction in (.1, .5, .9):
            ci = crossing(it, imu[:, 1], ni, bounds, fraction)
            co = crossing(ot, odom[:, 1], no, bounds, fraction)
            crossings.append({'turn': turn, 'fraction': fraction,
                              'imu_header_and_record_bag_s': ci,
                              'lio_header_and_record_bag_s': co,
                              'header_difference_ms': (co[0] - ci[0]) * 1000,
                              'record_difference_ms': (co[1] - ci[1]) * 1000})
    preview = ROOT.parent / 'SCAN-Planner/src/planner/plan_manage/scripts/foxglove_preview.py'
    report = {
        'device': 'Go2-EDU_1', 'analysis_location': 'Mac, offline files only',
        'bag': str(BAG), 'bag_sha256': 'a4786955250c640f1ed18100d403bc86644d8e5a7444b512fbd187689714d3a3',
        'origin': origin, 'lidar_frames': len(lidar), 'lio_frames': len(odom),
        'lio_to_raw_end_max_stamp_error_s': float(stamp_error.max()),
        'metrics': metrics, 'yaw_response_crossings': crossings,
        'yaw_windows_before_after_search_bag_s': windows,
        'method': [
            'Raw header is scan start; LIO header matches raw last-point time on all 1048 frames.',
            'Arrival means rosbag recorder timestamp on the robot, including recorder scheduling.',
            'Held age uses latest recorder-received pose on a 1 ms grid between first/last LIO arrivals.',
            'Yaw crossings use normalized pre/post plateau medians and linear interpolation; comparison removes angle amplitude/offset differences, not timing differences.',
        ],
        'foxglove_source_check': {
            'file': str(preview), 'sha256': hashlib.sha256(preview.read_bytes()).hexdigest(),
            'cloud_preview_hz': 1, 'throttles_odom_or_tf': False,
            'scope': 'Current local navigation preview source; diagnostic bag contains no Foxglove client receive/render telemetry.',
        },
        'limitations': [
            'Firmware attitude is not external ground truth; crossing precision is limited by 10 Hz LIO and timestamp calibration.',
            'No Mac/Tailscale/WebSocket/render timing was recorded; cannot measure total displayed-pose delay.',
            'This diagnostic run excludes navigation/controller load and does not disprove earlier delay under that load.',
            'Yaw response timing does not establish translation accuracy or translate drift into a fixed time offset.',
            'Finite/continuous raw data and static scan repeatability do not prove absolute range, extrinsic or clock calibration accuracy.',
        ],
    }
    (OUT / 'timing_review.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 1, figsize=(11, 7), constrained_layout=True)
    fig.suptitle('Recorded timing: on-robot arrival, not Foxglove display latency')
    movement = (ticks - origin >= 100) & (ticks - origin <= 143)
    ax[0].plot(ticks[movement] - origin, held_age[movement] * 1000,
               color='#a0aab4', linewidth=.6, label='Latest held LIO pose age')
    ax[0].plot(odom[:, 1] - origin, (odom[:, 1] - odom[:, 0]) * 1000, color='#1769aa',
               linewidth=1, label='LIO pose age on arrival')
    ax[0].plot(lidar[:, 1] - origin, (lidar[:, 1] - lidar[:, 4]) * 1000,
               color='#e08014', linewidth=1, label='Raw scan end to arrival')
    ax[0].set(xlim=(100, 143), ylim=(0, 450), ylabel='Milliseconds',
              title='Turns and travel: no sustained multi-second LIO backlog in this bag')
    ax[0].legend(fontsize=9)
    before, after, _ = windows[0]
    ni, no = normalized(it, iy, before, after), normalized(ot, oy, before, after)
    ax[1].plot(imu[:, 1] - origin, ni, color='#e08014', label='Firmware yaw, recorder time')
    ax[1].plot(odom[:, 1] - origin, no, color='#1769aa', marker='.',
               label='LIO yaw, recorder time')
    ax[1].set(xlim=(105, 107.2), ylim=(-.05, 1.05), ylabel='Normalized turn progress',
              title='Example turn: 50% crossing arrives about 65 ms later in LIO')
    ax[1].legend(fontsize=9)
    for axis in ax:
        axis.set_xlabel('Time from bag start (s)')
        axis.grid(alpha=.25)
    fig.savefig(OUT / 'timing_review.png', dpi=150)
    plt.close(fig)
    print(json.dumps(metrics, indent=2))


if __name__ == '__main__':
    import sys
    if '--register' in sys.argv:
        register_snapshots()
    elif '--diagnose' in sys.argv:
        diagnose_motion()
    elif '--timing' in sys.argv:
        review_timing()
    else:
        run()
