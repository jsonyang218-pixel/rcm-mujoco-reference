# Full-route four-target pilot: final outcomes

Same-eye MuJoCo spatial development pilot. The two DiT checkpoints were frozen. All targets started about 20 mm away; handoff required two consecutive valid OCT samples at or below 100 um. No ContactHold or runtime geometry takeover. Original protection was unchanged. Completion required the full 80 s simulated run; strict success also required exact simulated actuator stillness and sampled 3D tip-reference error below 0.35 um throughout the final 2 s.

| Case | Start (mm) | First near cycle (0-based) | Terminal 3D error (um) | Continuous still hold to end (s) | Disposition |
|---|---:|---:|---:|---:|---|
| K01_S0 | 19.617 | 1023 | 0.127063 | 27.354 | Strict pass |
| K02_S0 | 19.595 | 1001 | 0.078287 | 28.314 | Strict pass |
| K03_S0 | 19.873 | 1035 | N/A | N/A | Protection abort at cycle 1045 |
| K04_S0 | 19.586 | 917 | 0.110474 | 32.514 | Strict pass |

**4/4 handoffs; 3/4 strict passes; one protection abort; zero missed handoffs.** K03 triggered the 1 um outward-retina-proxy bound on its 11th near command. It did not produce a planned endpoint; its last recorded tip-reference error is not comparable to the three completed endpoints. Three completed runs each contain 40,000 native samples. Audit independently checked near switching, consecutive OCT readings, accepted motor state continuity, terminal error and stillness. This does not establish robust safety across targets, cross-eye generalization, or real-hardware accuracy.

See [machine-readable results](./summary.json) for the pinned identities and exact metrics. Earlier in-progress records in this snapshot are preserved as timestamped provenance.
