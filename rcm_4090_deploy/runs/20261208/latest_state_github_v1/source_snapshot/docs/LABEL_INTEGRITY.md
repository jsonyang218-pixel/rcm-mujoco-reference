# Terminal precision label compatibility

New terminal precision training must use the supported entry:

```bash
.venv/bin/python -B -m scripts.research.train_terminal_policy_guarded \
  --plan /absolute/path/to/pinned_plan.json \
  --output-dir /absolute/path/to/new_run/preflight --preflight-only
```

This command loads only CPU data and writes `label_admission.json`; rejection
returns exit 2. It cannot create a model or optimizer. The same mandatory call
to `lerobot_training.label_integrity.enforce` runs before `--train` can import
the internal training engine. An admitted preflight is not a training
authorization. Tests and future authorized training still follow the GNOME
terminal and resource policies. This engineering repair does not consume a
training run or establish improved control error.

## Supported scope

Only `terminal-joint-replay/v1` is supported. It preserves the 666 experiment's
a4 initialization, FP32, AdamW1e-5, seed2026120103, 1200 updates, batch12,
original eight-bin sampling, zero4 and legacy_AB4. The engine is a successor of
the frozen `precision_joint_learning_replay/train_policy.py`; its losses,
sampling, validation scoring and checkpoint selection are unchanged. It
consumes the CPU objects returned by admission instead of opening hidden
legacy paths. G evaluation/deployment are not part of this entry.

| Use | Source | Split | Supervised action steps | Axes |
|---|---|---|---|---|
| first | main | train | 0 | ABC |
| sequence / RF | main | train | 0–15 | ABC |
| zero4 | main, entire action sequence zero only | train | 0 | ABC |
| legacy_AB4 | replay | train | 0 | AB |
| new validation | main | validation | 0 | ABC |
| legacy validation | replay | validation | 0 | ABC |

The complete registry is `label_integrity.USES`. Missing or extra losses,
auxiliary sources, modified scopes or unknown plan options are rejected. A new
auxiliary target requires a reviewed adapter and regression; adding an
unregistered tensor to the plan cannot bypass the gate. The old deadzone-margin
loss, reserved sampling, local OCT and symlog recipes are **not supported** by
this entry. None is silently enabled or approximated.

Frozen `runs/.../train_policy.py` and their original launchers remain archival
and can bypass the gate. They were not edited, so historical source SHAs stay
valid. New tasks must use the guarded entry under project `AGENTS.md`. This
does not claim coverage of unrelated historical or general-purpose trainers.
The internal engine also requires an admission-bound plan; direct use is not a
supported entry.

## Immutable manifest and plan

The plan has schema `terminal-training-plan/v1`, recipe, exact `input_contract`,
exact `uses`, two registered `sources` (`main`, `replay`), `implementation`,
`purpose`, and (for execution) `initial_checkpoint`/`initial_sha256`. Unknown
options are rejected. Each source reference is `{path, sha256}` pointing to an
immutable manifest. The implementation map pins the guard, public entry,
engine and actual model preprocessing/loading code; drift requires review and
a newly pinned plan.

Each source manifest has:

- `schema: terminal-label-manifest/v1`, `purpose`, `verification`.
- `semantics`: content SHA maps for `teacher`, `rules`, `execution` and
  `parameter_evidence`; explicit frozen `parameters`; exact `observation`
  and `action` definitions from `INPUT`/`ACTION`.
- `version`: SHA256 of canonical JSON `semantics`. A version name or just a
  teacher filename/SHA is insufficient. The evidence must identify rule
  dependencies, all effective teacher parameters and execution/quantization
  implementation. These are reviewed provenance assertions, not an automatic
  proof of physical correctness or a signature authority.
- `dataset`: absolute tensor path and SHA, plus `metadata: embedded` or an
  external metadata path/SHA. Only the current `windows`, `train_ids`,
  `validation_ids` format and known six tensor keys are supported.
- `mapping_sha256`: canonical per-row row/id/target/original folder/index/
  snapshot-SHA/split mapping. `split_sha256` pins the actual train/validation
  index arrays. Both are recomputed against the loaded data.
- `supervision`: all uses belonging to this source, with exact split,
  action steps, axes and selector.

The execution content map must include the current G10 identities returned by
`execution_identity()`: MotorExecution, MotorBackend, driver_loader, the pinned
source manifest and vendor G10 kinematics. All their SHAs are checked, in
addition to any declared execution dependencies. The runtime identity also
pins `eval_policy.py`; changing the actual loader cannot silently reuse a plan.

`verification: unverified`, absent provenance, stale semantic digest, any
source/data/metadata/code SHA mismatch, unknown preprocessing, mismatched
semantic versions or unregistered supervision reject admission. Existing
historical tensors did not carry this complete manifest: the new sidecars in
the regression artifacts explicitly mark them **unverified**. They do not
retroactively certify or rewrite those labels. Complete provenance must be
established from preserved evidence before a future real manifest can be
marked verified. A fixture marked verified is only an engineering fixture;
`--train` rejects nonphysical purposes.

## Exact effective inputs and target comparisons

The adapter supports only float32 H2/RF4/execute1 with image constant tokens,
absolute state masked to zero, no local OCT/symlog, zero observation means and
the installed scales. The model-visible condition key includes both history
frames of OCT, validity, velocity and previous action. Invalid OCT xyz is
zeroed, validity is thresholded at .5, OCT divides by [.05,.05,.05,1], velocity
by .1 and previous by .005. A single motion vector is broadcast across H2 as
in the actual model. Signed zero is canonicalized. Image/state values cannot
make otherwise identical conditions look different. Hidden motor phase and
true target geometry are not inserted into the key or runtime inputs.

For equal effective inputs the guard compares every shared supervised
axis/step, including duplicates within the same source/version. Comparison is
exact in the original float32 target values; there is no adjustable conflict
tolerance. AB-only training replay can differ on unsupervised C. Validation
uses ABC, so its C differences are still relevant. The report includes source,
semantic version, row/sample IDs, supervised overlap and action differences.
Train/validation index overlap, E41 training labels, equal effective inputs
across splits, or shared original provenance across splits are rejected.
Main sampling pools must be nonempty and stay inside the train split.

The gate does not resolve conflicts by majority vote, selecting successful
windows, removing old guards or overwriting data. Label compatibility is one
prerequisite; all original physical, old67, checkpoint, budget and closed-loop
acceptance requirements remain independent.

## Verification evidence

Current engineering tests and frozen-source reconciliation are recorded under
`runs/20261202/terminal_stability_repair/label_integrity/`. The real joint/V7
combination is sent through the public training entry with `--train`; it must
return exit 2 before importing the engine, initializing CUDA/model or creating
an optimizer. Positive fixtures exercise admission only, never actual
training. See the phase report for final commands, counts and coverage limits.


## Explicit consistent-target fixed-final adapter

terminal-consistent-fixed-final/v1 requires exactly the selection object with
mode=fixed-final, step=1200, diagnostic_steps=[600,900], fallback=false and
early_stop=false. The sole predeclared checkpoint is1200;600/900 remain
diagnostics even when their scores are better or1200 fails. E41 scores only
admit/reject this fixed checkpoint. The same per-group/per-axis formulas compare
new physically consistent main/replay validation labels against a4. Original
old-label scores remain a separate compatibility report. Gradient, sampling,
architecture, initialization and physical gates remain unchanged. All provenance,
effective-input conflicts and registered-source checks are mandatory. The legacy
recipe accepts no selection override. Unknown selection fails before model or
optimizer import. This adapter does not certify data or authorize training.


The audited terminal-consistent-steady-fixed-final/v1 recipe changes only zero4 target exposure: current certified main training rows with all16xABC zero,1535 draws/991 updates,seed2026120105 and frozen cadence. It preserves main/replay/RF RNG streams and all original physical/admission gates. Use only the guarded entry; unknown steady overrides must fail closed.

The steady_supervision plan field pins source/split/whole-sequence-zero eligibility,axes/steps,weight4,seed,pool identity and schedule path/SHA. The admitted receipt binds the schedule object; historical labels are never runtime supervision and provide only a frozen occurrence-count audit.

The audited terminal-consistent-steady-oct20-fixed-final/v1 adapter changes only OCT XYZ std from0.05 to0.02mm. It requires pinned normalization JSON, derived manifests preserving exact raw datasets/teacher/splits, fixed1200, and checkpoint normalization_contract. Inference must use scripts.research.terminal_oct_runtime.load with the same plan;50um checkpoints/configurations reject. Use the public guarded entry with preflight first. No automatic deployment or extra trial is authorized.

The terminal-consistent-steady-oct10-fixed-final/v1 adapter is an independent10um OCT XYZ scale with pinned configuration, certified raw-label-preserving derived manifests, fixed1200 final and checkpoint normalization_contract. Inference uses scripts.research.terminal_oct10_runtime.load with the same pinned plan;20/50um checkpoint identities reject. The legacy20/50 scales stay explicit, never inferred from weights (normalization buffers are nonpersistent). Only one additional training run is authorized in precision_oct10.

User adopted20um as the default research baseline. The authoritative pointer is configs/research/terminal_precision_active.json, fixed checkpoint1200 SHA0071e6f0c3ca5055a9bac1bf26d44f48f90fcc00e8a5b33ac6ce2b9e4cdd7160. Follow-up terminal precision work uses this baseline unless the user explicitly requests another scale. Load through scripts.research.terminal_active_policy.load(), which verifies the active manifest, pinned config/plan/checkpoint and the20um runtime. Do not select the latest file or silently substitute the rejected10um model. Existing validation covers3 fixed E41 starts, not full14/70/G. No new training or physical deployment is implied by baseline adoption.
