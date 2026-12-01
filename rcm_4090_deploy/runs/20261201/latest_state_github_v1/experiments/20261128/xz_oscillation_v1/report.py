"""Generate the final diagnosis and verification receipt from saved artifacts."""
import os,json,csv
from pathlib import Path
import numpy as np
from common import OUT,ROOT,read,save,sha,record,now
os.environ['MPLCONFIGDIR']=str(OUT/'mpl');os.environ['MPLBACKEND']='Agg'
import matplotlib.pyplot as plt
allrows=read(OUT/'all_metrics.json');near=[r for r in allrows if r['group']=='near'];full=[r for r in allrows if r['group']=='full'];audit=read(OUT/'coordinate_audit.json');training=read(OUT/'trained/training_result.json');card=read(OUT/'experiment_card.json')
selected=card['protocol']['jobs'];fig,axes=plt.subplots(6,3,figsize=(16,17),constrained_layout=True)
for j,job in enumerate(selected):
 a=np.load(OUT/'near'/job/'timeseries.npz');t=a['time_s'];e=a['error_xyz_um'];r=next(x for x in near if x['job']==job)
 axes[j,0].plot(t,a['distance_um'],lw=1);axes[j,0].axhline(20,color='r',ls='--',lw=.7);axes[j,0].set_title(job+' distance');axes[j,0].set_ylabel('µm');axes[j,0].set_ylim(0,55)
 axes[j,1].plot(t,e[:,0],label='X',lw=.7);axes[j,1].plot(t,e[:,2],label='Z',lw=.7);axes[j,1].axhline(0,color='gray',lw=.5);axes[j,1].set_title('Signed world tip − target');axes[j,1].legend(loc='upper right');axes[j,1].set_ylabel('µm')
 axes[j,2].plot(t,a['accepted'][:,2]*1000,label='C accepted',lw=.7);axes[j,2].plot(t,a['actual_task_delta'][:,2]*1000,label='C actual delta',lw=.7);axes[j,2].set_title('Insertion commands and motion');axes[j,2].set_ylabel('µm');axes[j,2].legend(loc='upper right')
 for ax in axes[j]:ax.set_xlabel('seconds after matched fork');ax.axvline(2,color='gray',ls=':',lw=.6);ax.grid(alpha=.2)
fig.suptitle('Original checkpoint: fixed G00/G06/G07 × both seeds; full 240-cycle traces',fontsize=16)
fig.savefig(OUT/'representative_diagnostics.png',dpi=140);plt.close(fig)
fig,axes=plt.subplots(2,1,figsize=(12,7),constrained_layout=True)
for r in full:
 a=np.load(OUT/'full'/r['job']/'timeseries.npz');axes[0].plot(a['time_s'],a['distance_um'],lw=.7,label=r['job']);axes[1].plot(a['time_s'][-200:],a['distance_um'][-200:],lw=.7)
for ax in axes:ax.set_yscale('log');ax.axhline(20,color='black',ls='--');ax.set_ylabel('3D target distance (µm)');ax.set_xlabel('simulation time (s)');ax.grid(alpha=.2)
axes[0].set_title('All 20 original full paths (1600 cycles); no target selection');axes[1].set_title('Final 200 cycles: G02 seed 2 remains >200 µm')
fig.savefig(OUT/'full_path_distances.png',dpi=140);plt.close(fig)
# Audit the actual source of the available video, not just the G-target traces.
video_root=ROOT/'runs/20261127/ppt_closed_loop_video_v2';video=[]
for rel in ['standard/E08','near/below_receding']:
 p=ROOT/'runs/20261127/dit_quantization_recovery_v3/candidate2'/rel/'cycles.jsonl';rr=[json.loads(x) for x in p.read_text().splitlines()];e=np.array([(np.array(r['post']['needle_site_world_mm'])-np.array(r['post']['target_world_mm']))*1000 for r in rr])
 video.append(dict(source=str(p),sha256=sha(p),last200_xyz_range_um=np.ptp(e[-200:],0).tolist(),last200_crossings=[int(np.sum(np.sign(e[-199:,i])*np.sign(e[-200:-1,i])<0)) for i in range(3)]))
save(OUT/'video_audit.json',dict(renderer=str(video_root/'render_replay.py'),renderer_sha256=sha(video_root/'render_replay.py'),xz_scale_pixels_per_um=4,final_E08_speed=.5,source_traces=video,limitation='Available v2 video source inspected; no assumption that every video viewed by user is this file'))
# Exact baseline inputs and checksums remain unchanged.
fingerprints=read(OUT/'input_fingerprints.json');verified={p:sha(p)==h for p,h in fingerprints.items()};assert all(verified.values())
compile_files={}
for p in OUT.glob('*.py'):
 compile(p.read_text(),str(p),'exec');compile_files[p.name]=sha(p)
receipts=[json.loads(x) for x in (OUT/'test_log_receipts.jsonl').read_text().splitlines()]
for event in receipts:
 entries=[]
 for rec in event['receipts']:
  with Path(rec['path']).open('rb') as f:f.seek(rec['offset']);entry=f.read(rec['bytes'])
  assert len(entry)==rec['bytes'] and entry.startswith(b'\n- ') and entry.endswith(b'\n')
  entries.append(entry)
 assert all(v==entries[0] for v in entries)
residual_max=max(max(r['sensor_residual_optical'][1]['max_abs_xyz_um']) for r in audit['records'] if r['group']=='near')
initial_out=[r['job'] for r in near if r['initial_outside']]
summary=dict(time=now(),status='complete_negative_candidate_stopped_at_offline_gate',diagnosis_episodes=dict(near=20,full_path=20),original_checkpoint_sha256=card['init_sha256'],candidate_checkpoint_sha256=training['checkpoint_sha256'],training_updates=600,training_seconds=training['seconds'],candidate_offline_gate_passed=False,new_closed_loop_episodes=0,paired_candidate_rollouts='not run: preregistered offline gate failed; no arrival or settling improvement claim',baseline_near=dict(last200_20um_success=20,stationary_last200=sum(r['phases']['last200']['zero_step_fraction']==1 for r in near),surface_pass=sum(r['outside_fraction']==0 for r in near),initial_outside=initial_out,max_camera_aligned_sensor_residual_um=residual_max),baseline_full=dict(last200_20um_success=sum(r['last200_max_um']<=20 for r in full),stationary_last200=sum(r['phases']['last200']['zero_step_fraction']==1 for r in full)),inputs_preserved=verified,source_files=compile_files,prior_log_events_readback_verified=len(receipts),no_deployment=True,parent_acceptance_pending=False,decision='Retain original checkpoint; candidate rejected; no second training run or expanded campaign')
save(OUT/'summary.json',summary)
lines=['# X/Z oscillation diagnosis — bounded negative candidate','',
'**Outcome:** real, policy-commanded near-field oscillation is confirmed. The original checkpoint is preserved. One 600-update trained velocity-input ablation failed its offline recovery gate; no candidate closed-loop runs or deployment occurred. Reaching and settling have **not** both been improved.','',
'## Evidence','',
'- Audited all 20 matched near-field traces (240 × 50 ms) and all 20 original full paths (1600 × 50 ms). Near starts are 35.92–49.48 µm away; all enter and remain within 20 µm by cycle 13. Final-200 maxima are 8.18–17.53 µm. Only 1/20 near traces is stationary throughout the last 200; this stationary run still ends 8.18 µm away. Full-path G02 seed 2 ends 217.02 µm away; its constructed near-field fork is a separate initialization, not a successful full-path arrival.',
'- Last-200 A/B encoders are completely stationary in 17/20 near runs; C commands continue reversing. In G06 seed 1, X and Z are perfectly anticorrelated, C command versus actual C displacement correlation is 0.99982, and C requests span −20.61 to +17.72 µm. This is primarily one insertion-axis motion projected into X/Z, not evidence of two independent unstable actuators.',
'- G00 seed 1 has **zero target crossings** in X and Z yet reverses movement on every adjacent final-200 tick (199 reversals). Its signed X stays −10.40 to −3.73 µm; Z stays +0.32 to +6.81 µm. Its near-zero trends (+0.0145/−0.0141 µm/s) and 10 Hz peak indicate persistent oscillation around an offset. G06 seed 1 retains the same 8.24/14.47 µm ranges in each successive 100-tick half; it is not just approach overshoot.',
'- Requested = clipped = accepted for all 4,800 near ticks: configured limits (0.28980°, 0.14434°, 0.042712 mm) and safety scaling do not cause the reversals. Protocol targets are separately quantized; the G10 quanta are 0.015° A, 0.0075° B and approximately 1.175 µm C. These explain dead zones and can sustain small cycles, but large learned C requests exceed a single quantum. The first-order position motor has τ=40 ms and 25 × 2 ms substeps; moving-case median displacement/request ratios are about 0.69–0.74.',
'- Recorded velocity is the same per-tick state difference used in training/inference (double-precision mismatch <1e−12 in the traces; inference casts float32). Wall inference exceeds 50 ms on 14.17% of near ticks, max 335.5 ms, but this simulator advances only explicit 50 ms ticks; wall overruns do not inject simulated delay. Real-time hardware timing remains untested.',
'- The available v2 video shows different E08/E41 source episodes, magnifies X/Z at 4 pixels/µm, and slows E08’s final 10 simulated seconds to 20 video seconds. It emphasizes real recorded movement; it does not explain it away. `video_audit.json` identifies those exact traces.','',
'## Coordinates and surface','',
f'- Recomputed every target-minus-tip relationship with the correct sign and camera rotation: plotted XYZ is world-frame **tip minus target**, while OCT is optical-frame **target minus tip**. Last-200 near-field sensor residuals are at most {residual_max:.3f} µm per coordinate, far below the oscillations. Robot-to-world target reconstruction is exact to the audit tolerance. There is no demonstrated target/coordinate bug.',
'- Target radial offsets from the eye ellipsoid range from −0.050 to +0.0071 µm. Some nominal targets are therefore fractionally outside this illustrative proxy; a strict zero-crossing surface result is sensitive to that placement. It cannot account for multi-micron X/Z motion. The proxy is not measured retina.',
'- Initially outside: **G02 seed 2 and G09 seed 1**, retained as a separate stratum. Across all 20, only G07 seed 1 has no post-tick proxy violation; aggregate outside fraction is 38.875%. No initially-outside case was removed or repositioned.','',
'## Fixed representative subset (original checkpoint)','',
'Both seeds were retained for user-specified G00/G06/G07; all six starts are initially inside. Ranges and crossings below cover all final 200 samples, including the endpoint.','',
'| Job | End / last200 max µm | X / Z range µm | X / Z crossings | Mean / max step µm | Outside % |',
'|---|---:|---:|---:|---:|---:|']
for job in selected:
 r=next(x for x in near if x['job']==job);m=r['phases']['last200'];lines.append(f"| {job} | {r['endpoint_um']:.2f} / {r['last200_max_um']:.2f} | {m['xyz_range_um'][0]:.2f} / {m['xyz_range_um'][2]:.2f} | {m['xyz_crossings'][0]} / {m['xyz_crossings'][2]} | {m['step_um']['mean']:.2f} / {m['step_um']['max']:.2f} | {r['outside_fraction']*100:.2f} |")
lines+=['','## Hypotheses, candidate and stopping decision','',
'The evidence supports excessive history-dependent learned C commands interacting with quantization as a mechanism. It does **not** uniquely identify a faulty weight, loss term, or training-data gap. Fixed-noise sampling (seed 434341 every action) excludes fresh diffusion noise as the necessary cause. Velocity, prior action and OCT history are correlated; offline feature ablations are counterfactual inputs, not causal closed-loop acceptance tests. The 20 fixed probe samples per episode can alias periodic motion; their magnitudes are sensitivity evidence only.',
'',
'Tested the smallest trained input ablation: mask velocity inside the conditioner during both training and inference, retain current/previous measured optical OCT and previous accepted action. The original near model already masks RGB and absolute state. No truth input, geometry handoff, command smoothing, hold threshold, or output gain was added. Original six DiT blocks, four RF steps, action scales, loss, and E40/E42 labels were retained. Fine-tuned the exact original checkpoint for 600 updates, batch 12, AdamW 1e−5, seed 20261128, in 24.14 s on CUDA. No G-target data entered training.',
'',
'Branch-disjoint holdout for this fine-tune has 524 windows; the warm start previously saw these branches, so it is not blind validation. Frozen gate: each pool normalized first-action MSE ≤1.5× original +0.01.','',
'| Holdout pool | Original MSE | Candidate MSE | Gate |','|---|---:|---:|---|']
for pool,b in training['validation_before'].items():
 a=training['validation_after'][pool];lines.append(f"| {pool} (n={b['n']}) | {b['mse']:.4f} | {a['mse']:.4f} | {'pass' if a['mse']<=1.5*b['mse']+.01 else 'FAIL'} |")
lines+=['',
'**Rejected:** recovery and stationary-recovery prediction regressed substantially. Lower C hold error alone does not establish reach-and-settle. The planned exact-original/candidate six-start closed-loop comparison was blocked by this gate; candidate target-distance, endpoint, surface and settling metrics are unavailable, not zero. This result does not prove velocity is inherently necessary or that longer training would fail. It does rule out accepting this bounded candidate. No retries, tuning on G targets, or full campaign followed.',
'',
'Alternative explanations still open: insufficient moving-near-target coverage, temporal-feature shortcuts, finite-budget fitting error, and quantized limit cycles. Sensor noise and tiny target-proxy placement differences can affect the smallest residuals; neither matches the large commanded cycles. A defensible next change needs training-only evidence that preserves executable recovery while learning stable terminal actions; none is accepted here.',
'',
'## Artifacts','',
'- `per_episode.csv`, `all_metrics.json`, `near/*/metrics.json`, `full/*/metrics.json`: all 40 episodes, signed ranges/trends/crossings/reversals, action/velocity/command quantization/latency metrics.',
'- `near/*/timeseries.npz`, `full/*/timeseries.npz`: target distance versus time, signed XYZ, position, velocity, action, accepted command and encoder traces.',
'- `representative_diagnostics.png`, `full_path_distances.png`: time-series plots with fixed, disclosed scopes.',
'- `coordinate_audit.json`, `video_audit.json`, `policy_probe.json`: independent frame/surface/video and offline policy sensitivity evidence.',
'- `experiment_card.json`, `training_split.json`, `trained/checkpoint.pth`, `trained/training_curve.jsonl`, `trained/training_result.json`: frozen budget/split and rejected candidate (requires `candidate_policy.install`; never a baseline replacement).',
'- `input_fingerprints.json`, `summary.json`, `task_status.json`, `TEST_LOG.md`, `test_log_receipts.jsonl`: provenance and exact append/readback verification. `batch_pair.py`/`run_episode.py`/`finalize.py` are unexecuted paired-evaluation scaffolding; no new closed-loop results exist.',
'']
(OUT/'report.md').write_text('\n'.join(lines))
record('final_diagnosis_verification',dict(status=summary['status'],original_inputs_preserved=all(verified.values()),syntax_checked=len(compile_files),prior_log_events_exact_readback=len(receipts),training_updates=600,new_closed_loop_episodes=0,report=str(OUT/'report.md'),summary=str(OUT/'summary.json')))
save(OUT/'task_status.json',dict(time=now(),status=summary['status'],completed=['40_trace_diagnosis','coordinates_surface_video_audit','offline_policy_sensitivity','600_update_candidate_training_validation','provenance_readback'],blocked_by_gate=['six_paired_closed_loop_comparisons'],candidate_accepted=False,baseline_preserved=True,report=str(OUT/'report.md')))
print(json.dumps(summary,indent=2))
