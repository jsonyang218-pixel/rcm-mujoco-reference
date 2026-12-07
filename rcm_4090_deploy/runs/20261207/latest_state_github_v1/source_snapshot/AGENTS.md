# Terminal precision label integrity

For future terminal-stability/precision training in this project, use only
`python -B -m scripts.research.train_terminal_policy_guarded` with a pinned
training plan and label manifests. Start with `--preflight-only`. The entry
enforces label admission before policy import, model/CUDA setup or optimizer
creation. An admitted preflight does not authorize training.

The supported recipe is `terminal-joint-replay/v1` (the frozen 666 training
recipe). Main, AB replay, sequence/RF, derived zero supervision and validation
sources must all be registered. Unverified provenance or conflicting targets
must stop the task; do not overwrite labels, filter conflicts, change semantic
versions by hand, relax gates, or fall back to an archived entry.

`runs/20261202/terminal_stability_repair/**/train_policy.py` and old launchers
are frozen archival code. They can bypass the new guard and must not be used
for new precision training. `scripts.research.terminal_policy_recipe` is an
internal engine, not a supported direct entry. Other historical/general-purpose
trainers are outside this guard's coverage; do not claim project-wide coverage.

See `docs/LABEL_INTEGRITY.md` for the exact supported input/loss contract,
manifest evidence requirements, commands and coverage limits. Unknown recipe
options or new auxiliary sources require extending and testing the adapter
before training. Keep all existing physical/validation gates and run budgets.

The separately audited terminal-consistent-fixed-final/v1 adapter requires
the exact fixed1200 selection contract in docs/LABEL_INTEGRITY.md. It never
falls back to600/900 and retains every label and physical admission requirement.


The audited terminal-consistent-steady-fixed-final/v1 recipe changes only zero4 target exposure: current certified main training rows with all16xABC zero,1535 draws/991 updates,seed2026120105 and frozen cadence. It preserves main/replay/RF RNG streams and all original physical/admission gates. Use only the guarded entry; unknown steady overrides must fail closed.

The audited terminal-consistent-steady-oct20-fixed-final/v1 adapter changes only OCT XYZ std from0.05 to0.02mm. It requires pinned normalization JSON, derived manifests preserving exact raw datasets/teacher/splits, fixed1200, and checkpoint normalization_contract. Inference must use scripts.research.terminal_oct_runtime.load with the same plan;50um checkpoints/configurations reject. Use the public guarded entry with preflight first. No automatic deployment or extra trial is authorized.

The terminal-consistent-steady-oct10-fixed-final/v1 adapter is an independent10um OCT XYZ scale with pinned configuration, certified raw-label-preserving derived manifests, fixed1200 final and checkpoint normalization_contract. Inference uses scripts.research.terminal_oct10_runtime.load with the same pinned plan;20/50um checkpoint identities reject. The legacy20/50 scales stay explicit, never inferred from weights (normalization buffers are nonpersistent). Only one additional training run is authorized in precision_oct10.

User adopted20um as the default research baseline. The authoritative pointer is configs/research/terminal_precision_active.json, fixed checkpoint1200 SHA0071e6f0c3ca5055a9bac1bf26d44f48f90fcc00e8a5b33ac6ce2b9e4cdd7160. Follow-up terminal precision work uses this baseline unless the user explicitly requests another scale. Load through scripts.research.terminal_active_policy.load(), which verifies the active manifest, pinned config/plan/checkpoint and the20um runtime. Do not select the latest file or silently substitute the rejected10um model. Existing validation covers3 fixed E41 starts, not full14/70/G. No new training or physical deployment is implied by baseline adoption.

Latest adopted20um validation: runs/20261202/terminal_stability_repair/precision_oct20/validation14_20261203/RESULTS.md. All14 fixed E41 starts stopped with zero tailABC movement/reversals and no outside samples. Full precision gates13/14: E41_upper_r3_s1 rawC0.485815um exceeds0.45um margin, despite actual stopping. This is not full70/G qualification or deployment admission. Active config/checkpoint unchanged; no training/data recollection in this validation.
