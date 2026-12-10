"""One fixed run per start; callers must pass the independent single-run gate."""
from hold_io import *
import os
import numpy as np
from scene import ShortApexScene
from gate import RetinaGate
from measured_execution import FineExecution, UNIT
from load_contact_hold import load

def run_case(case_id):
    p = verify()
    assert read(OUT/'preflight.json')['status'] == 'passed'
    assert case_id != 'E41_upper_r3_s1', 'Reuse only; no new run authorized'
    assert read(OUT/'reuse_audit.json')['success'] is True
    case = next(c for c in p['cases'] if c['id'] == case_id)
    folder = OUT/'evaluation'/case_id
    folder.mkdir(parents=True, exist_ok=False)
    (folder/'sensors').mkdir()
    save(folder/'RUN_CLAIM.json', dict(pid=os.getpid(), protocol_sha256=sha(OUT/'PROTOCOL.json')), exclusive=True)
    policy = load()
    mods, old = modules()
    _, _, source, _, _ = old.inputs()
    records = [__import__('json').loads(x) for x in (Path(case['folder'])/'observations.jsonl').read_text().splitlines()]
    past, current = records[case['index']-1:case['index']+1]
    for r in (past, current):
        assert sha(r['snapshot_path']) == r['snapshot_sha256']
        assert sha(r['sensor_path']) == r['sensor_sha256']
    s = ShortApexScene(50)
    sensor = None
    native_count = 0
    k = -1
    try:
        s.enable_motor_execution()
        mods.data_v5.restore_state(s, mods.data_v5.load_snapshot(current))
        s.set_target_world(p['goal_world_mm'])
        gate = RetinaGate(s, p)
        assert gate.expected == read(OUT/'preflight.json')['integration']['mesh_fingerprint']
        gate.enforce()
        e = FineExecution(s, software_only=True)
        sensor = old.sensor_for(s)
        policy.reset_buffer(seed=434341)
        def observe(index, timestamp):
            before = sensor.sequence
            sensor.observation_time_s = timestamp
            obs = sensor.observe()
            assert sensor.sequence == before+1 and sensor.last_oct_frame.timestamp_s == timestamp
            assert not obs['simulator_ids_used_for_control'] and not obs['hidden_geometry_render_used_for_control']
            nav = obs.get('oct_navigation_depth')
            if nav:
                assert nav['definition'] == 'target_minus_tip' and nav['unit'] == 'm'
                octv = np.r_[np.array(nav['delta_xyz_m'])*1000, 1.].astype(np.float32)
            else:
                octv = np.zeros(4, np.float32)
            rgb, depth = np.asarray(obs['rgb']), np.asarray(obs['depth'])
            state = s.current_task()/UNIT
            path = folder/'sensors'/f'{index:04d}.npz'
            with path.open('xb') as stream:
                np.savez_compressed(stream, rgb=rgb, depth_m=depth, oct_mm=octv,
                                    state_deg_deg_mm=state, timestamp_s=timestamp, native=e.native)
                stream.flush()
                os.fsync(stream.fileno())
            append(folder/'observations.jsonl', dict(index=index, timestamp_s=timestamp, path=str(path),
                   sha256=sha(path), geometry=obs['geometry'], oct_mm=octv, state_deg_deg_mm=state,
                   native=e.native, source=obs.get('oct_depth_source'), evaluation_not_training=True))
            return rgb, state, octv
        rgb, state, octv = observe(-1, .05)
        policy.record_applied_action(np.array(past['previous_accepted_deg_deg_mm']))
        assert not np.any(policy.get_action(rgb, state, octv))
        policy.record_applied_action(np.array(current['previous_accepted_deg_deg_mm']))
        save(folder/'initial.json', dict(metrics=gate.measure(), native=e.native, target_native=e.target,
             source_current=current, source_past=past, mesh_certificate=gate.certificate,
             protocol_sha256=sha(OUT/'PROTOCOL.json'), software_only=True))
        surface = old.Surface(dict(source, world_mm=p['goal_world_mm']))
        entered = False
        previous_native = e.native.copy()
        def measure():
            nonlocal native_count, entered, previous_native
            m = gate.measure()
            original_gap = float(surface.gaps(np.array([s.site_mm('needle_tip')]))[0])
            actual_velocity = (e.native-previous_native)/.002
            previous_native = e.native.copy()
            row = dict(index=native_count, cycle=k, time_s=e.time, native=e.native,
                       target_native=e.target, native_velocity_deg_deg_mm_per_s=e.last_velocity,
                       requested_native_velocity_deg_deg_mm_per_s=e.last_requested_velocity,
                       realized_native_velocity_deg_deg_mm_per_s=actual_velocity,
                       world_mm=s.site_mm('needle_tip'), wrapper_raw=raw,
                       original_nominal_gap_um=original_gap, **m)
            append(folder/'native.jsonl', row)
            native_count += 1
            gate.enforce(m)
            if original_gap < -2:
                raise ValueError('Original 2 um nominal gate exceeded')
            if entered and m['point_to_tip_reference_um'] > 12.5:
                raise ValueError('Original 12.5 um reentry gate exceeded')
            entered |= m['point_to_tip_reference_um'] <= 12.5
            return m
        for k in range(80):
            rgb, state, octv = observe(k, .1+k*.05)
            raw = np.asarray(policy.get_action(rgb, state, octv))
            append(folder/'commands.jsonl', dict(k=k, time_s=e.time, decision=policy.last,
                   action=raw, endpoint_source='motorfeedback plus learned local action; median plus one explicit C advance'))
            gate.enforce()
            record, _ = e.step(raw, measure)
            policy.record_applied_action(raw)
            append(folder/'cycles.jsonl', dict(k=k, motor=record, post_tip_mm=s.site_mm('needle_tip'),
                                              post_metrics=gate.measure()))
            if (k+1) % 20 == 0:
                stage('running', f'{case_id}: {k+1}/80 cycles, {native_count} native samples')
                print(f'{case_id} cycles={k+1} phase={policy.last["phase"]}', flush=True)
        result = dict(status='completed', case=case_id, cycles=80, substeps=native_count, final_metrics=gate.measure())
        save(folder/'outcome.json', result)
        log('contact_hold_run_'+case_id, result)
        return folder
    except BaseException as error:
        result = dict(status='failed', case=case_id, error=repr(error), attempted_cycle=k, substeps=native_count)
        save(folder/'outcome.json', result)
        log('contact_hold_run_'+case_id, result, 'failed')
        stage('run_failed', repr(error))
        raise
    finally:
        if sensor:
            sensor.close()
        s.close()

if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--case', required=True)
    args = parser.parse_args()
    run_case(args.case)
