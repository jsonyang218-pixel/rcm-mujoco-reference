# RCM dual-DiT evaluation snapshot (2026-12-10)

Software-only MuJoCo evaluation; no physical or clinical validation. Normal motion uses far DiT then near OCT DiT, without ContactHold, geometric action takeover, or runtime truth input. Original simulator abort gates remain active. The 100 um route switches after two consecutive qualifying OCT frames without resetting the motor or observations.

| Evaluation | Verified result |
|---|---|
| Fixed near-start checks | 4/4 passed the 0.35 um hold criterion. |
| Frozen near-start regression | 8/8 passed; worst final two-second error 0.230 um. |
| Earlier six-goal spatial near-start pilot | 11/12 passed; five goals passed both starts. J06 oblique hit the original outward-retina abort. |
| 0.2 mm approaches, 15 um handoff | 0/2 reached handoff. |
| Standard start, 15 um handoff | J01 started at 19.546886 mm; 36.915670 um endpoint, never handed off. |
| Standard start, 100 um handoff | Same J01; 0.133592 um endpoint and exact simulated actuator stillness for final 28.124 s. Full 1,600 cycles (80 s); no original protection aborts. First 1,007 far OCT observations/actions match control. |
| Full-route four new goals | 4/4 handoffs, 3/4 strict passes, one original protection abort. [Final outcomes](final_generalization/README.md). |

The near checkpoint is available through Git LFS. The far checkpoint upload is pending and its pointer is deliberately not included here. FILES.json records the original and published hashes and the pending checkpoint identity. Numeric traces are gzip-compressed. Original rendered frames, caches, runtime environments, personal notes and credentials are excluded.

experiment/ contains evaluator and trainer sources, test manifests, and completed audit summaries. runtime_reference/ contains selected inherited source and protocols. This is a result and source snapshot, not a turnkey runtime: historical scripts use pinned full simulation assets, contracts and their original environment. Paths to the execution checkout are normalized to /workspace/rcm_4090_deploy; guards and weights are unchanged.
