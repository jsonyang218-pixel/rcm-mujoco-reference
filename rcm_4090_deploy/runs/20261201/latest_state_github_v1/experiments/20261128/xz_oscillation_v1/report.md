# X/Z oscillation diagnosis — bounded negative candidate

**Outcome:** real, policy-commanded near-field oscillation is confirmed. The original checkpoint is preserved. One 600-update trained velocity-input ablation failed its offline recovery gate; no candidate closed-loop runs or deployment occurred. Reaching and settling have **not** both been improved.

## Evidence

- Audited all 20 matched near-field traces (240 × 50 ms) and all 20 original full paths (1600 × 50 ms). Near starts are 35.92–49.48 µm away; all enter and remain within 20 µm by cycle 13. Final-200 maxima are 8.18–17.53 µm. Only 1/20 near traces is stationary throughout the last 200; this stationary run still ends 8.18 µm away. Full-path G02 seed 2 ends 217.02 µm away; its constructed near-field fork is a separate initialization, not a successful full-path arrival.
- Last-200 A/B encoders are completely stationary in 17/20 near runs; C commands continue reversing. In G06 seed 1, X and Z are perfectly anticorrelated, C command versus actual C displacement correlation is 0.99982, and C requests span −20.61 to +17.72 µm. This is primarily one insertion-axis motion projected into X/Z, not evidence of two independent unstable actuators.
- G00 seed 1 has **zero target crossings** in X and Z yet reverses movement on every adjacent final-200 tick (199 reversals). Its signed X stays −10.40 to −3.73 µm; Z stays +0.32 to +6.81 µm. Its near-zero trends (+0.0145/−0.0141 µm/s) and 10 Hz peak indicate persistent oscillation around an offset. G06 seed 1 retains the same 8.24/14.47 µm ranges in each successive 100-tick half; it is not just approach overshoot.
- Requested = clipped = accepted for all 4,800 near ticks: configured limits (0.28980°, 0.14434°, 0.042712 mm) and safety scaling do not cause the reversals. Protocol targets are separately quantized; the G10 quanta are 0.015° A, 0.0075° B and approximately 1.175 µm C. These explain dead zones and can sustain small cycles, but large learned C requests exceed a single quantum. The first-order position motor has τ=40 ms and 25 × 2 ms substeps; moving-case median displacement/request ratios are about 0.69–0.74.
- Recorded velocity is the same per-tick state difference used in training/inference (double-precision mismatch <1e−12 in the traces; inference casts float32). Wall inference exceeds 50 ms on 14.17% of near ticks, max 335.5 ms, but this simulator advances only explicit 50 ms ticks; wall overruns do not inject simulated delay. Real-time hardware timing remains untested.
- The available v2 video shows different E08/E41 source episodes, magnifies X/Z at 4 pixels/µm, and slows E08’s final 10 simulated seconds to 20 video seconds. It emphasizes real recorded movement; it does not explain it away. `video_audit.json` identifies those exact traces.

## Coordinates and surface

- Recomputed every target-minus-tip relationship with the correct sign and camera rotation: plotted XYZ is world-frame **tip minus target**, while OCT is optical-frame **target minus tip**. Last-200 near-field sensor residuals are at most 0.112 µm per coordinate, far below the oscillations. Robot-to-world target reconstruction is exact to the audit tolerance. There is no demonstrated target/coordinate bug.
- Target radial offsets from the eye ellipsoid range from −0.050 to +0.0071 µm. Some nominal targets are therefore fractionally outside this illustrative proxy; a strict zero-crossing surface result is sensitive to that placement. It cannot account for multi-micron X/Z motion. The proxy is not measured retina.
- Initially outside: **G02 seed 2 and G09 seed 1**, retained as a separate stratum. Across all 20, only G07 seed 1 has no post-tick proxy violation; aggregate outside fraction is 38.875%. No initially-outside case was removed or repositioned.

## Fixed representative subset (original checkpoint)

Both seeds were retained for user-specified G00/G06/G07; all six starts are initially inside. Ranges and crossings below cover all final 200 samples, including the endpoint.

| Job | End / last200 max µm | X / Z range µm | X / Z crossings | Mean / max step µm | Outside % |
|---|---:|---:|---:|---:|---:|
| G00_s1926112701 | 5.83 / 12.97 | 6.67 / 6.49 | 0 / 0 | 6.76 / 8.95 | 2.92 |
| G00_s1926112702 | 3.62 / 13.34 | 20.05 / 17.01 | 71 / 51 | 4.41 / 13.85 | 65.83 |
| G06_s1926112701 | 4.93 / 11.05 | 8.24 / 14.47 | 109 / 73 | 6.12 / 14.85 | 40.00 |
| G06_s1926112702 | 8.17 / 8.20 | 0.96 / 1.69 | 0 / 0 | 1.96 / 1.96 | 45.42 |
| G07_s1926112701 | 8.28 / 13.11 | 4.03 / 5.72 | 0 / 0 | 4.94 / 7.00 | 0.00 |
| G07_s1926112702 | 4.74 / 14.22 | 8.19 / 11.62 | 2 / 4 | 1.51 / 11.85 | 7.08 |

## Hypotheses, candidate and stopping decision

The evidence supports excessive history-dependent learned C commands interacting with quantization as a mechanism. It does **not** uniquely identify a faulty weight, loss term, or training-data gap. Fixed-noise sampling (seed 434341 every action) excludes fresh diffusion noise as the necessary cause. Velocity, prior action and OCT history are correlated; offline feature ablations are counterfactual inputs, not causal closed-loop acceptance tests. The 20 fixed probe samples per episode can alias periodic motion; their magnitudes are sensitivity evidence only.

Tested the smallest trained input ablation: mask velocity inside the conditioner during both training and inference, retain current/previous measured optical OCT and previous accepted action. The original near model already masks RGB and absolute state. No truth input, geometry handoff, command smoothing, hold threshold, or output gain was added. Original six DiT blocks, four RF steps, action scales, loss, and E40/E42 labels were retained. Fine-tuned the exact original checkpoint for 600 updates, batch 12, AdamW 1e−5, seed 20261128, in 24.14 s on CUDA. No G-target data entered training.

Branch-disjoint holdout for this fine-tune has 524 windows; the warm start previously saw these branches, so it is not blind validation. Frozen gate: each pool normalized first-action MSE ≤1.5× original +0.01.

| Holdout pool | Original MSE | Candidate MSE | Gate |
|---|---:|---:|---|
| recovery (n=19) | 3.5215 | 22.0328 | FAIL |
| stalled_recovery (n=4) | 0.3649 | 1.2002 | FAIL |
| new_hold (n=422) | 0.1087 | 0.1919 | FAIL |
| retention (n=83) | 0.1497 | 0.1931 | pass |

**Rejected:** recovery and stationary-recovery prediction regressed substantially. Lower C hold error alone does not establish reach-and-settle. The planned exact-original/candidate six-start closed-loop comparison was blocked by this gate; candidate target-distance, endpoint, surface and settling metrics are unavailable, not zero. This result does not prove velocity is inherently necessary or that longer training would fail. It does rule out accepting this bounded candidate. No retries, tuning on G targets, or full campaign followed.

Alternative explanations still open: insufficient moving-near-target coverage, temporal-feature shortcuts, finite-budget fitting error, and quantized limit cycles. Sensor noise and tiny target-proxy placement differences can affect the smallest residuals; neither matches the large commanded cycles. A defensible next change needs training-only evidence that preserves executable recovery while learning stable terminal actions; none is accepted here.

## Artifacts

- `per_episode.csv`, `all_metrics.json`, `near/*/metrics.json`, `full/*/metrics.json`: all 40 episodes, signed ranges/trends/crossings/reversals, action/velocity/command quantization/latency metrics.
- `near/*/timeseries.npz`, `full/*/timeseries.npz`: target distance versus time, signed XYZ, position, velocity, action, accepted command and encoder traces.
- `representative_diagnostics.png`, `full_path_distances.png`: time-series plots with fixed, disclosed scopes.
- `coordinate_audit.json`, `video_audit.json`, `policy_probe.json`: independent frame/surface/video and offline policy sensitivity evidence.
- `experiment_card.json`, `training_split.json`, `trained/checkpoint.pth`, `trained/training_curve.jsonl`, `trained/training_result.json`: frozen budget/split and rejected candidate (requires `candidate_policy.install`; never a baseline replacement).
- `input_fingerprints.json`, `summary.json`, `task_status.json`, `TEST_LOG.md`, `test_log_receipts.jsonl`: provenance and exact append/readback verification. `batch_pair.py`/`run_episode.py`/`finalize.py` are unexecuted paired-evaluation scaffolding; no new closed-loop results exist.
