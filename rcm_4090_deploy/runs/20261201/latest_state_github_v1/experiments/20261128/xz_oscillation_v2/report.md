# X/Z oscillation v2 — executed teacher and training-label audit

**Outcome:** completed the training-only audit and all 24 matched, genuine 240-cycle teacher executions (5,760 teacher ticks plus 48 prefix ticks). No policy was trained or deployed. The complete matched-label proposal failed its prespecified settling gate; the original checkpoint and rejected velocity mask are unchanged. Reach-and-settle learning has **not** been demonstrated improved.

## Decision and scope

The existing data contains executable recovery, deceleration and stationary behavior, but it is not uniformly valid settling supervision. It also does not establish that removing legacy retention is the right policy-side change. The initial apparent “legacy oscillation” correlation was corrected after checking trajectory lengths. A blanket legacy-data removal would therefore be speculative. The v2 conditional fit was not launched. This is a label-proposal decision made before any candidate existed, not rejection of a trained candidate by a post-hoc metric.

Before new executions, `experiment_card.json` fixed: same signed error within 1 µm (0.25 µm sign deadband), actual approaching/retreating/stationary entry, all final-200 errors ≤5 µm, final-200 maximum displacement ≤0.35 µm and at least three final stationary encoder ticks. These are requirements for this complete matched-label proposal; they do not imply that every rejected trajectory or every existing label is unusable. Surface proxy results were explicitly descriptive, not a gate.

Result: matching 8/8 families; reach 24/24; settle 22/24; fully stationary final 200 22/24. Maximum matched optical-error gap is 0.000000 µm. Failed settling runs: E40_C+50_stationary, E42_C+50_stationary.

The conditional candidate had a 600-update, batch-12, AdamW 1e−5 budget matching v1, original weights/scales/loss, and unchanged velocity/history inputs and inference. It would use the exact six G00/G06/G07 seeds 1926112701 and 1926112702, 240 actual cycles, paired original reruns. Finite training and inference-integrity checks were its offline gates; MSE was diagnostic only. No candidate metrics exist: endpoint, approach, last-200 error, oscillation and surface results for a learned v2 candidate are **unavailable**, not zero. The six frozen G starts were not executed because the preceding label condition failed.

## Existing labels: what was verified

- All 5,941 training windows across 130 source branches were checked against recorded executed actions. All 16 future labels, prior actions, state pairs and float32 finite-difference velocity tensors match exactly. Actual motor velocity agrees with double-precision state differences. These checks do not show a time-alignment or corrupted-label bug.
- Only E40/E42 supply these windows. V3 provides 4,508 quantized-teacher windows; 1,433 are retained older axial windows. Recorded incoming-motion names agree with actual motion at branch entry for all 130 branches. The useful coverage question is motion at each supervised sample, not the branch name.
- Within 20 µm, retained older windows contain 920 stationary, 256 approaching and 23 slow/tangential samples, but **zero retreating samples** under the declared actual radial-speed threshold. Newer windows contain 3,636 stationary, 370 approaching, 103 retreating and 262 slow/tangential samples. These are correlated overlapping windows, not independent trials.
- Newer near-target retreating samples span only about 0.17–3.26 µm true error. Existing three-way spatial matches thus establish fine terminal coverage, not broad velocity-conditioned braking at 15–50 µm. `existing_matched_pairs.json`, `existing_matched_triples.json`, `matched_existing_support.json` and `matched_existing_examples.json` retain the matches, indices and executed outcomes.
- A concrete E40 match has essentially the same signed OCT vector near (−2.85, +0.18, +0.33) µm with radial incoming speeds about 0, −74 and +13 µm/s. All three teacher labels are zero; their next actual displacement magnitudes are about 0, 0.74 and 0.31 µm. The first approaches a stationary offset, the second continues toward the target, and the third changes direction. Thus “zero label” is not equivalent to “no executed motion.” These are spatially matched observations, not an isolated causal manipulation of velocity; session anchors and sub-encoder states differ.

## Correction to the initial apparent correlation

The first coarse comparison found only 4/38 legacy branches stationary over a nominal last-40 window versus 90/92 newer branches. It was **not evidence that the legacy teacher oscillates by 6 µm at the endpoint**. Ten legacy trajectories last only 32 teacher ticks, so that window covered approach (and the first audit included two prefix ticks for those short branches). The 6.565 µm maximum belongs to approach. `existing_branch_refined.json` corrects the teacher-only slice, records actual tail length and final-10 motion, and preserves the earlier artifacts and correction log.

In fact, 34/38 legacy branches finish with ≥3 stationary encoder ticks, versus 90/92 newer branches. Stationary legacy endpoint residuals range from 0.109 to 12.375 µm. The demonstrated issues are missing retained retreat coverage and offset/dead-zone behavior, not a proven blanket invalidity of legacy labels. The two original newer axial +50 branches do have persistent approximately 0.846 µm teacher cycles; their terminal records, rather than tail-window correlations, establish this.

## Matched teacher executions and feasibility

The unchanged quantized teacher and original collector ran on both training targets, signed axial offsets ±15 and ±50 µm, with approaching, retreating and stationary histories. Two real prefix ticks establish measured motion; setup compensation keeps the signed errors matched. All eight triplets have bit-identical current encoder pose and signed OCT error at teacher entry, with actual radial velocities approximately −47.94, +47.94 and 0 µm/s. Their first teacher ABC labels are also bit-identical within each triplet, while first executed displacements differ with motor anchor phase and residual state (`quantization_phase_evidence.json`). There are no in-flight resets, forced holds or early success stops. Every teacher action is applied through G10 quantization and 25 × 2 ms motor substeps, with real observed post-state and sensor records. Teacher geometry is permitted only in this training diagnostic; no learned inference path was changed.

Each row reports cycles 41–240, including the final endpoint. X/Z reversal counts are reversals of actual displacement, not target crossings. The full XYZ ranges, crossings, net and total displacement, raw/accepted commands and motor counts are in the CSV/JSON/NPZ files.

| Training start | Enter / stay ≤20 cycle | End / last200 max µm | X / Z range µm | X / Z reversals | Mean / max step µm | Last stationary ticks | Outside proxy % |
|---|---:|---:|---:|---:|---:|---:|---:|
| E40_C-15_approaching | 1 / 1 | 0.124 / 0.124 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 233 | 98.33 |
| E40_C-15_receding | 1 / 1 | 0.510 / 0.510 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 233 | 99.17 |
| E40_C-15_stationary | 1 / 1 | 0.300 / 0.300 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 233 | 98.75 |
| E40_C-50_approaching | 2 / 2 | 0.329 / 0.329 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 232 | 98.33 |
| E40_C-50_receding | 2 / 2 | 0.439 / 0.439 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 232 | 0.00 |
| E40_C-50_stationary | 2 / 2 | 0.541 / 0.541 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 232 | 98.33 |
| E40_C+15_approaching | 1 / 1 | 0.120 / 0.120 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 233 | 1.67 |
| E40_C+15_receding | 1 / 1 | 0.500 / 0.500 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 233 | 0.83 |
| E40_C+15_stationary | 1 / 1 | 0.290 / 0.290 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 233 | 1.25 |
| E40_C+50_approaching | 2 / 2 | 0.334 / 0.334 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 232 | 1.67 |
| E40_C+50_receding | 2 / 2 | 0.434 / 0.434 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 232 | 100.00 |
| E40_C+50_stationary | 2 / 2 | 0.587 / 0.649 | 0.423 / 0.732 | 80 / 80 | 0.338 / 0.846 | 0 | 80.42 |
| E42_C-15_approaching | 1 / 1 | 0.275 / 0.275 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 233 | 98.33 |
| E42_C-15_receding | 1 / 1 | 0.561 / 0.561 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 233 | 99.17 |
| E42_C-15_stationary | 1 / 1 | 0.384 / 0.384 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 233 | 98.75 |
| E42_C-50_approaching | 2 / 2 | 0.407 / 0.407 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 232 | 98.33 |
| E42_C-50_receding | 2 / 2 | 0.510 / 0.510 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 232 | 0.00 |
| E42_C-50_stationary | 2 / 2 | 0.589 / 0.589 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 232 | 98.33 |
| E42_C+15_approaching | 1 / 1 | 0.276 / 0.276 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 233 | 2.08 |
| E42_C+15_receding | 1 / 1 | 0.564 / 0.564 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 233 | 0.83 |
| E42_C+15_stationary | 1 / 1 | 0.386 / 0.386 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 233 | 1.25 |
| E42_C+50_approaching | 2 / 2 | 0.409 / 0.409 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 232 | 1.67 |
| E42_C+50_receding | 2 / 2 | 0.507 / 0.507 | 0.000 / 0.000 | 0 / 0 | 0.000 / 0.000 | 232 | 100.00 |
| E42_C+50_stationary | 2 / 2 | 0.418 / 0.591 | 0.563 / 0.622 | 79 / 79 | 0.338 / 0.846 | 0 | 21.67 |

All 24 reach a final-200 maximum error ≤0.649 µm, but 2 fail the frozen settling requirement. The failing trajectories are small sustained cycles, not a failure to reach the neighborhood. Each repeats exactly every five ticks (4 Hz) in XYZ, action and displacement over the final 200 ticks, travels 67.6875 µm in total, and has zero net displacement. Their mean step is 0.33844 µm despite a maximum step of 0.84609 µm; the full time history matters. Conversely, the 22 wholly stationary final-200 trajectories directly demonstrate attainable fixed behavior under this motor and command grid. Strict endpoint ≤0.35 µm plus three stationary ticks succeeds in 8/24. Practical fixed residuals and strict target accuracy must be kept separate.

Across all real trajectories there are 386 moving samples within 5 µm and 386 whose next executed speed is lower. These correlated transition counts demonstrate actual simulated deceleration, not merely small action labels. They are not sufficient settling evidence: the failed cycles repeatedly decelerate and then accelerate again from a small incoming speed below the 1 µm/s moving threshold. Full first-16 matched segments and all 240 transitions are saved in `teacher_segment_evidence.json` and each branch’s `executed_segments.json`.

**Motor/teacher interpretation:** `MotorBackend.step` is a first-order position relaxation with quantization; recorded velocity is a retrospective state difference. It does not propagate an inertial velocity state. The teacher chooses a quantized endpoint by geometric residual and replaces the original teacher’s acceleration-limited action. Its endpoint score is not the actual next-50-ms error. At an identical observation/pose, the contract probe produces bit-identical teacher actions for insertion velocities −0.3, 0 and +0.3 mm/s. Changing only recorded velocity likewise leaves an uncommitted motor preview unchanged. These are explicitly counterfactual interface tests, separate from the 5,760 executed teacher ticks. They explain why a velocity-independent teacher action can decelerate this plant; they do not justify masking the policy’s measured velocity/history, and they do not validate physical inertial braking.

Session anchor phase and sub-encoder native state remain relevant. Fresh matched histories have different motor anchors despite exactly equal observed current state and error; their first labels are identical but executed outcomes differ. Observational differences later in a trajectory cannot be attributed uniquely to velocity. The successful stationary cases prove feasibility for their starts. This audit does not prove the failed cycle starts have no stationary feasible solution, nor that all lateral configurations can attain ≤0.35 µm. An execution-aware teacher repair or a prespecified validated subset would need its own evidence before fitting; neither has been silently substituted here.

## Surface, separation and uncertainty

Surface scoring is the same illustrative eye ellipsoid proxy, not measured retina. 12/24 teacher starts are already outside its posterior proxy; they remain in the result set. Aggregate post-tick outside fraction is 54.13%. Target radial offsets span -0.000000 to 0.000000 µm. Submicron endpoint placement and proxy crossing must not be conflated with large policy oscillations. No surface result changed the label or candidate gates.

No G/E41 observations or labels entered the audit or any fit. Training targets are separated from the frozen G target positions by at least 687.406 µm. Only G target coordinates were read for split-integrity verification. No optimizer ran. The v1 holdout shared three motion families across its train/holdout branches and was already seen by the warm start; it is not blind validation. New motion triplets are grouped into eight indivisible families. There is no claim of an independent held-out learned-policy score from these training-side diagnostic runs.

Observed teacher outcomes narrow the supervision problem but do not identify the cause of the original policy’s much larger X/Z oscillations. Data weighting, model fitting and temporal shortcuts remain unresolved. The submicron teacher cycles differ in scale from the original policy cycles. No causal claim about a specific weight or loss term follows from a matched observational correlation.

## Artifacts and verification

- `experiment_card.json`: criteria, exact conditional budget, six G starts and inference restrictions frozen before new teacher execution.
- `existing_*`, `matched_existing_*`, `nominal_vs_actual_entry.json`: all old labels, executed branches, spatial matches, support counts and explicit interpretation correction.
- `data/*/observations.jsonl`, `actions.jsonl`, `rgb/`, `teacher_trajectory.json`, `executed_segments.json`, `timeseries.npz`: all 24 complete real teacher runs and sensors.
- `teacher_metrics.csv/json`, `teacher_matching.json`, `teacher_summary.json`, `teacher_segment_evidence.json`, `quantization_phase_evidence.json`: every outcome and gate; surface scores are separate per branch.
- `teacher_approach_all.png`, `teacher_settling_all.png`: all eight matched families, including failed cycles; scales and windows disclosed.
- `contract_probe.json`: no-commit counterfactual teacher/motor API check, not training data.
- `verification.json`, fingerprint manifests, `TEST_LOG.md`, `test_log_receipts.jsonl`, `log_readback_verification.json`: independent final-200/post-endpoint reconstruction, 240-cycle continuity, actual G10 execution, target separation, immutable baseline/mask/source hashes, syntax checks and exact log readbacks. The initial legacy-schema reader failure and corrected tail interpretation are retained.

Baseline SHA-256: `dae7252fe5ee1af6a35d39974b395b674f9b6607175b8e6d984d5331812cd843`. The rejected v1 velocity mask was fingerprinted only and never loaded as a policy. There is no v2 candidate checkpoint, no modified inference code and no G closed-loop improvement claim.
