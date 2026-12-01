# Geometry Interface Audit - 2026-11-27

Scope: read-only audit of the frozen `paper_baselines_v1` geometry interface and completed G00/G01 seed-1926112701 traces. No saved episode, checkpoint, configuration, or runtime source was changed.

## Interface findings

- `evaluate.py` calls the existing `VisualServoController.geometry_action_from_observation` with current encoder task state converted from `[deg, deg, mm]` to `[rad, rad, m]`, and measured motor velocity in task SI. The controller returns one-cycle `[deg, deg, mm]` increments.
- The controller uses the existing navigation limits `[4, 2, 0.6]` in `[deg/s, deg/s, mm/s]`, acceleration limits `[10, 5, 1.5]` in corresponding per-second units, `dt=0.05 s`, and the existing `geometry_gain_per_s=3`. It computes a Jacobian correction, applies braking and acceleration bounds, then emits `(candidate-q)/unit`.
- The evaluator's shared action cap, safety-scale loop, motor preparation, accepted-action recording, and G10 backend are used unchanged. In the audited G00/G01 seed-1926112701 traces, raw and accepted actions are exactly equal; minimum safety scale is 1.0 and there are no safety-scaled cycles. The G10 motor receives requested rad/rad/m increments and records executed encoder/task motion. No interface/unit or driver mismatch was found.
- The original `scripts.applications.run_visual_servo` uses the same geometry action computation, settings and nominal forward/Jacobian path. The paper baseline exposes the stateless observation-to-command function and supplies actual prior velocity; it does not replace its controller law.

## Fixed-budget interpretation

1600 cycles at 0.05 s provide 80 simulated seconds. The configured C speed ceiling alone permits at most 48 mm of one-direction travel in that budget, so it does not make arrival mathematically impossible. The observed accepted C command averages `0.011961 mm/cycle` (`0.2392 mm/s` signed mean; `0.01198 mm/cycle` over cycles 201-1600), below the `0.03 mm/cycle` speed ceiling. These traces steadily reduce error but do not establish that the controller can meet the 20 um endpoint criterion within this fixed horizon.

| Trace | Initial error | Cycle 200 | Cycle 400 | Cycle 800 | Cycle 1200 | Cycle 1600 |
|---|---:|---:|---:|---:|---:|---:|
| G00 seed 1926112701 | 19.577 mm | 17.904 mm | 16.220 mm | 12.924 mm | 9.634 mm | 6.343 mm |
| G01 seed 1926112701 | 19.666 mm | 17.953 mm | 16.308 mm | 13.017 mm | 9.727 mm | 6.437 mm |

The 201-400, 401-800, 801-1200 and 1201-1600 bins each accumulate about 2.395, 4.790, 4.790 and 4.790 mm of accepted C increments respectively; the last three bins have essentially identical per-cycle command magnitude. Thus these endpoints are not an interface rejection or a stall at the default velocity ceiling. This is an auxiliary diagnosis of existing traces, not a replacement evaluation or a retuned result. Remaining geometry jobs continue under the original frozen plan.

## Learned-baseline adapter provenance

The frozen training config uses the same 5,941 selected windows and same-tick accepted-action labels for both methods. DP keeps its official image-policy encoder/UNet, epsilon DDPM objective and sampler, horizon 16, two observations, 100 train/inference diffusion steps; Flow keeps the official FlowPolicy consistency-flow objective/sampler, horizon 4, two observations and one inference step. Both train on `[RGB, lowdim]`, where lowdim is the same OCT/state-velocity/previous-accepted-action interface; Flow's point-cloud encoder is replaced by the DP RGB+lowdim encoder and unused point-cloud bookkeeping is removed. Because these labels start at the current tick rather than the native extra past-action slot, runtime selects `action_pred[0]` with no label shift. These are documented observation-interface adaptations; objectives and samplers remain official. Training is a matched 3600-update short-budget comparison, not a claim of matched native horizon/token exposure or full native training.
