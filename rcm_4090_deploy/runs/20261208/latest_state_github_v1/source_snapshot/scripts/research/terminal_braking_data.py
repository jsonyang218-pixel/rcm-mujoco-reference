"""E-only offline privileged labels; replay gates precede all neural training."""
from __future__ import annotations

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import sys
import time
import traceback

from scripts.research.terminal_braking_common import (
    ROOT, V5, OLD, KEYS, RUNTIME, read, save, sha, record, load_module, resources)

os.environ.update(RUNTIME)
import numpy as np

UNIT = np.array([np.pi / 180, np.pi / 180, .001])

def specs():
    """Six whole histories, split by target; no artificial velocity substitutions."""
    result = []
    for target in ('E40', 'E42'):
        for mode, offset, prefix in (('approaching', -100., .03),
                                     ('receding_brake', -45., -.012),
                                     ('stationary', -30., 0.)):
            result.append(dict(id=f'{target}_{mode}', target=target, family=f'{target}_{mode}',
                initial_C_offset_m=offset * 1e-6, initial_AB_offset_rad=[.005*np.pi/180, -.005*np.pi/180],
                prefix_actions_deg_deg_mm=[[0., 0., prefix]] * 2, teacher_steps=240,
                role='training_only' if target == 'E40' else 'new_data_target_validation_only',
                split='train' if target == 'E40' else 'validation',
                offline_brake_prefix_C_mm=[-.006, -.003] if mode=='receding_brake' else []))
    return result

def disable_rendering():
    import mujoco
    class NoRenderer:
        def __init__(self, *args, **kwargs):
            pass
        def enable_depth_rendering(self):
            pass
        def enable_segmentation_rendering(self):
            pass
        def close(self):
            pass
        def render(self, *args, **kwargs):
            raise RuntimeError('CPU motor replay never renders or creates sensor training data')
    mujoco.Renderer = NoRenderer

def teacher_module():
    sys.path[:0] = [str(V5), str(OLD), str(ROOT)]
    # These modules contain privileged geometry; only this offline generator imports them.
    return load_module('_terminal_offline_teacher', V5 / 'surface_teacher_offline.py')

def target_task(spec):
    assert spec['target'] in ('E40', 'E42')
    targets = read(V5 / 'experiment_card.json')['targets']
    return next(x['task'] for x in targets if x['task']['id'] == spec['target'])

def setup(scene, spec):
    task = target_task(spec)
    world = np.asarray(task['target_world_mm'])
    scene.set_target_world(world)
    q = scene.target_task(validate=True).copy()
    q[:2] += spec['initial_AB_offset_rad']
    q[2] += spec['initial_C_offset_m']
    scene.set_task(q)
    scene.enable_motor_execution()
    scene.reset_motor_time(0.)
    geom = scene.model.geom('eye_reference').id
    eye = dict(center_mm=scene.data.geom_xpos[geom] * 1000.,
               rotation=scene.data.geom_xmat[geom].reshape(3, 3),
               radii_mm=scene.model.geom_size[geom] * 1000.)
    return world, eye

def execute_trace(scene, raw):
    """Read-only interception of the actual motor preview, including prefixes."""
    cls = scene.motor_execution.backend.__class__
    original = cls.step
    points = []
    def capture(backend, dt, now_s=None):
        feedback = original(backend, dt, now_s)
        points.append(np.asarray(scene.robot_to_world(backend.tip_mm())).copy())
        return feedback
    cls.step = capture
    try:
        motion = scene.motor_execution.preview(scene.current_task() + np.asarray(raw) * UNIT, .05)
        assert len(points) == 25
        scene.apply_prepared_motor(motion)
    finally:
        cls.step = original
    np.testing.assert_allclose(points[-1], scene.site_mm('needle_tip'), atol=1e-8, rtol=0)
    return np.stack(points), motion.record

def metrics(points, pre, post, states, eye, world):
    points, pre, post, states = map(np.asarray, (points, pre, post, states))
    u = ((points - eye['center_mm']) @ eye['rotation']) / eye['radii_mm']
    u0 = ((pre[0] - eye['center_mm']) @ eye['rotation']) / eye['radii_mm']
    outside = (np.linalg.norm(u, axis=2) > 1.) & (u[:, :, 2] >= .9)
    initial_outside = bool(np.linalg.norm(u0) > 1. and u0[2] >= .9)
    error = np.linalg.norm(post - world, axis=1) * 1000
    steps = np.linalg.norm(post - pre, axis=1) * 1000
    c_steps = np.diff(states[:, 2])[-200:]
    signs = np.sign(c_steps)
    position = bool(len(error) >= 200 and np.max(error[-200:]) <= 20.)
    result = dict(cycles=len(error), inner2ms_samples=int(outside.size), initial_outside=initial_outside,
        outside_samples=int(outside.sum()), last200_max_error_um=float(error[-200:].max()),
        last200_mean_step_um=float(steps[-200:].mean()), last200_max_step_um=float(steps[-200:].max()),
        X_Z_peak_to_peak_um=(np.ptp(post[-200:], axis=0)[[0, 2]] * 1000).tolist(),
        C_actual_reversals=int(np.count_nonzero(signs[1:] * signs[:-1] < 0)),
        position_hold200_pass=position, physical_contact_established=False,
        physical_no_membrane_penetration_established=False,
        qualification='Offline teacher; 2ms point-tip ellipsoid proxy only, 8um interior goal is not physical contact.')
    result['accepted'] = bool(position and not initial_outside and not outside.any() and
        result['last200_max_step_um'] <= .35 and max(result['X_Z_peak_to_peak_um']) <= .35 and
        result['C_actual_reversals'] == 0)
    return result

def collect(out, spec, render=False):
    from rcm.scene_v9 import RCMSceneV9
    teacher = teacher_module()
    folder = Path(out) / spec['id']
    folder.mkdir(parents=True, exist_ok=False)
    scene = sensor = None
    try:
        scene = RCMSceneV9()
        world, eye = setup(scene, spec)
        save(folder / 'spec.json', dict(spec=spec, task=target_task(spec), eye=eye,
            driver=scene.motor_execution.driver_identity, sensor_data=render))
        if render:
            from lerobot_training.eval_policy import StrictRGBDSensor, visual_servo_settings
            from scripts.research.homog_replay_common import QUALITY
            settings = visual_servo_settings(scene)
            settings.update(perception_backend='strict_rgbd', rgbd_render_quality=QUALITY.copy())
            sensor = StrictRGBDSensor(scene, settings)
        obs, rows, paths = [], [], []
        previous = np.zeros(3)
        def observe():
            row = dict(index=len(obs), time_s=float(scene.motor_execution.time_s),
                state_deg_deg_mm=scene.current_task() / UNIT, previous_accepted_deg_deg_mm=previous.copy(),
                encoder_ABCE=list(scene.motor_execution.backend.robot),
                needle_site_world_mm=scene.site_mm('needle_tip').copy())
            if sensor is not None:
                sensor.observation_time_s = row['time_s']
                measured = sensor.observe()
                delta = measured.get('oct_navigation_depth', {}).get('delta_xyz_m')
                if delta is None or len(delta) != 3 or not np.isfinite(delta).all():
                    raise ValueError('invalid measured OCT; no truth replacement')
                row['signed_OCT_mm'] = [*(np.asarray(delta) * 1000.), 1.]
                p = folder / 'sensors' / f'{len(obs):04d}.npz'
                p.parent.mkdir(exist_ok=True)
                np.savez_compressed(p, rgb=np.asarray(measured['rgb'], dtype=np.uint8),
                                    signed_OCT_mm=np.asarray(row['signed_OCT_mm'], dtype=np.float32))
                row.update(sensor_path=str(p.resolve()), sensor_sha256=sha(p))
            obs.append(row)
            with (folder/'observations_live.jsonl').open('a') as stream:
                stream.write(json.dumps(row,default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v))+'\n')
                stream.flush()
        observe()
        for i in range(2 + spec['teacher_steps']):
            diagnostic = None
            if i < 2:
                raw = spec['prefix_actions_deg_deg_mm'][i]
            elif i-2 < len(spec.get('offline_brake_prefix_C_mm', [])):
                # Actual offline motor commands establish a short deceleration
                # sequence before correction. No synthetic histories, no runtime override.
                raw = [0., 0., spec['offline_brake_prefix_C_mm'][i-2]]
            else:
                diagnostic = teacher.choose(scene, world, eye, margin_um=8.)
                raw = diagnostic['action_deg_deg_mm']
                assert diagnostic['preview_feasible'], 'offline teacher has no feasible proxy-safe action'
            path, motor = execute_trace(scene, raw)
            if diagnostic is not None:
                np.testing.assert_allclose(path, diagnostic['preview_tip_world_mm'], rtol=0, atol=1e-8)
                assert motor['actual_after_robot_ABCE'] == diagnostic['predicted_motor_record']['actual_after_robot_ABCE']
            rows.append(dict(pre_observation=i, post_observation=i+1,
                phase='prefix' if i < 2 else 'offline_teacher', accepted_deg_deg_mm=np.asarray(raw),
                raw_deg_deg_mm=np.asarray(raw), motor_record=motor,
                label_source='privileged_preview_teacher' if diagnostic is not None else
                    'offline_executed_braking_schedule' if i>=2 else 'offline_entry_prefix'))
            with (folder/'actions_live.jsonl').open('a') as stream:
                stream.write(json.dumps(rows[-1],default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v))+'\n')
                stream.flush()
            paths.append(path)
            previous = np.asarray(raw).copy()
            observe()
        save(folder / 'observations.json', obs)
        save(folder / 'actions.json', rows)
        np.savez_compressed(folder / 'substeps.npz', tip_world_mm=np.stack(paths))
        report = replay(folder)
        save(folder/'generation_summary.json',dict(status='completed',actions=len(rows),observations=len(obs),
            sensor_data=render,teacher_only=True,network_calls=0))
        save(folder / 'replay_acceptance.json', report)
        record(out, 'offline_teacher_replay', dict(id=spec['id'], result=report, folder=folder))
        return report
    except BaseException as error:
        save(folder/f'failure_{time.time_ns()}.json',dict(error=repr(error),traceback=traceback.format_exc(),
            partial_observation_file=str(folder/'observations_live.jsonl'),
            partial_action_file=str(folder/'actions_live.jsonl')))
        raise
    finally:
        if sensor is not None:
            sensor.close()
        if scene is not None:
            scene.close()

def replay(folder):
    """Fresh scene; uses only recorded requests, never the label teacher."""
    from rcm.scene_v9 import RCMSceneV9
    receipt = read(folder / 'spec.json')
    spec = receipt['spec']
    rows, obs = read(folder / 'actions.json'), read(folder / 'observations.json')
    with np.load(folder / 'substeps.npz') as data:
        reference = data['tip_world_mm'].copy()
    assert len(rows) == spec['teacher_steps'] + 2 and len(obs) == len(rows) + 1
    scene = RCMSceneV9()
    try:
        world, eye = setup(scene, spec)
        replayed = []
        for i, row in enumerate(rows):
            assert row['pre_observation'] == i and row['post_observation'] == i + 1
            np.testing.assert_allclose(scene.site_mm('needle_tip'), obs[i]['needle_site_world_mm'], atol=1e-8, rtol=0)
            np.testing.assert_allclose(row['raw_deg_deg_mm'], row['accepted_deg_deg_mm'], atol=0, rtol=0)
            path, motor = execute_trace(scene, row['accepted_deg_deg_mm'])
            assert motor['driver']['variant'] == 'g10'
            assert motor['actual_before_robot_ABCE'] == row['motor_record']['actual_before_robot_ABCE']
            assert motor['actual_after_robot_ABCE'] == row['motor_record']['actual_after_robot_ABCE'] == obs[i+1]['encoder_ABCE']
            np.testing.assert_allclose(path, reference[i], atol=1e-8, rtol=0)
            np.testing.assert_allclose(path[-1], obs[i+1]['needle_site_world_mm'], atol=1e-8, rtol=0)
            np.testing.assert_allclose(obs[i+1]['previous_accepted_deg_deg_mm'], row['accepted_deg_deg_mm'], atol=0, rtol=0)
            if i:
                assert abs(obs[i+1]['time_s'] - obs[i]['time_s'] - .05) < 1e-12
            replayed.append(path)
        report = metrics(replayed, [o['needle_site_world_mm'] for o in obs[:-1]],
            [o['needle_site_world_mm'] for o in obs[1:]], [o['state_deg_deg_mm'] for o in obs], eye, world)
        report.update(exact_native_motor_replay=True, encoder_settled=bool(scene.motor_execution.settled()),
            spec=spec, input_hashes={n:sha(folder/n) for n in ('spec.json','actions.json','observations.json','substeps.npz')})
        return report
    finally:
        scene.close()

def build(out):
    import torch
    out = Path(out)
    columns = {k:[] for k in (*KEYS, 'action')}
    metadata = []
    for spec in specs():
        folder = out / 'collection' / spec['id']
        acceptance = read(folder / 'replay_acceptance.json')
        assert acceptance['accepted'] and acceptance['exact_native_motor_replay']
        for name, digest in acceptance['input_hashes'].items():
            assert sha(folder/name) == digest
        obs, actions = read(folder/'observations.json'), read(folder/'actions.json')
        assert read(folder/'spec.json')['sensor_data'], 'CPU traces cannot be used as sensor training data'
        for j in range(2, len(actions)-15):
            past, cur = obs[j-1], obs[j]
            for row in (past, cur):
                assert sha(row['sensor_path']) == row['sensor_sha256']
            state = torch.tensor([past['state_deg_deg_mm'], cur['state_deg_deg_mm']], dtype=torch.float32)
            oct4 = torch.tensor([past['signed_OCT_mm'], cur['signed_OCT_mm']], dtype=torch.float32)
            assert bool((oct4[:,3] > .5).all())
            velocity = (state[-1] - state[-2]) / .05
            previous = torch.tensor(cur['previous_accepted_deg_deg_mm'], dtype=torch.float32)
            assert torch.equal(previous, torch.tensor(actions[j-1]['accepted_deg_deg_mm'], dtype=torch.float32))
            distance = float(torch.linalg.vector_norm(oct4[-1,:3]) * 1000)
            if distance > 150.:
                continue
            radial = float((torch.linalg.vector_norm(oct4[-1,:3]) - torch.linalg.vector_norm(oct4[0,:3])) / .05)
            kind = 'settled' if float(velocity.abs().max()) < 1e-5 else ('approaching' if radial < 0 else 'receding')
            values = [torch.zeros(2,1), state, oct4, velocity, previous,
                torch.tensor([a['accepted_deg_deg_mm'] for a in actions[j:j+16]], dtype=torch.float32)]
            assert all(a['phase']=='offline_teacher' for a in actions[j:j+16])
            for k, v in zip(columns, values):
                columns[k].append(v)
            metadata.append(dict(target=spec['target'], trajectory=spec['id'], family=spec['family'],
                split=spec['split'], input_class=kind, pre_observation=j, horizon_end=j+16,
                velocity=velocity.tolist(), previous_action=previous.tolist(), distance_um=distance,
                image_paths=[past['sensor_path'], cur['sensor_path']],
                image_representation='constant visual tokens installed by unchanged relative network; real sensor files retained'))
    train = [i for i,m in enumerate(metadata) if m['split']=='train']
    val = [i for i,m in enumerate(metadata) if m['split']=='validation']
    for field in ('target','trajectory','family'):
        assert {metadata[i][field] for i in train}.isdisjoint({metadata[i][field] for i in val})
    coverage = {s:dict(Counter(m['input_class'] for m in metadata if m['split']==s)) for s in ('train','validation')}
    assert all(set(v)=={'approaching','receding','settled'} and min(v.values()) >= 2 for v in coverage.values()), coverage
    torch.save(dict(windows={k:torch.stack(v) for k,v in columns.items()}, train_ids=train, validation_ids=val), out/'terminal_windows.pt')
    manifest = dict(windows=metadata, coverage=coverage, train_targets=['E40'], validation_targets=['E42'],
        target_and_trajectory_disjoint=True, no_G_fitting=True,
        historical_warm_start_has_seen_both_targets=True, dataset_sha256=sha(out/'terminal_windows.pt'))
    save(out/'terminal_manifest.json', manifest)
    record(out, 'terminal_windows_built', dict(coverage=coverage, train=len(train), validation=len(val), dataset_sha256=manifest['dataset_sha256']))
    return manifest

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('stage', choices=['cpu-pilot','collect','build'])
    parser.add_argument('--output-dir', required=True, type=Path)
    parser.add_argument('--case', choices=[s['id'] for s in specs()])
    args = parser.parse_args()
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    try:
        if args.stage == 'build':
            build(out)
            return
        snapshot = resources()
        save(out/f'resources_{args.stage}_{time.time_ns()}.json', snapshot)
        record(out, 'resource_preflight', dict(stage=args.stage, admitted=snapshot['admitted'],
            cuda=snapshot['torch_cuda_available'], reproduction_clear=snapshot['reproduction_clear']))
        if args.stage == 'collect':
            assert snapshot['admitted'], 'GPU/reproduction admission denied; no collection or training'
        else:
            assert snapshot['reproduction_clear'], 'reproduction has priority; CPU pilot deferred'
            disable_rendering()
        os.nice(10)
        selected = [s for s in specs() if not args.case or s['id']==args.case]
        reports = []
        for spec in selected:
            report = collect(out / ('cpu_pilot' if args.stage=='cpu-pilot' else 'collection'), spec, render=args.stage=='collect')
            reports.append(report)
            assert report['accepted'], f'teacher replay gate failed: {spec["id"]}; dependent work stopped'
        save(out/f'{args.stage}_{args.case or "all"}_result.json', dict(status='passed', cases=reports))
        record(out, args.stage+'_completed', dict(cases=len(reports), status='passed', neural_training=False))
    except BaseException as error:
        failure = dict(status='failed', stage=args.stage, error=repr(error), traceback=traceback.format_exc())
        save(out/f'failure_{args.stage}_{time.time_ns()}.json', failure)
        record(out, 'failed', failure)
        raise

if __name__ == '__main__':
    main()
