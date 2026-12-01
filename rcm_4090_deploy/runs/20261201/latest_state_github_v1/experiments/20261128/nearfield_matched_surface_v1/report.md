# Near-field matched surface evaluation

Development test, not blind: G00-G09 were already used for scheme analysis.

| Method | Complete / 20 | Target success | Surface pass | Joint success | Initial outside |
|---|---:|---:|---:|---:|---:|
| dit | 19/20 | 2/20 | 2/20 | 1/20 | 1 |
| diffusion_policy | 0/20 | 0/20 | 0/20 | 0/20 | 0 |
| flow_policy | 0/20 | 0/20 | 0/20 | 0/20 | 0 |

Target success requires all final 200 post-action XYZ errors <=20 um, including the final cycle. Joint success additionally requires all 240 50 ms post-action tip points to remain inside the eye_reference posterior ellipsoid proxy. The 25 G10 inner 2 ms samples are reported separately.

| Target | Seed | Method | Cycles | Last200 max um | Surface outside | Inner 2ms outside | Joint | Path |
|---|---:|---|---:|---:|---:|---:|---|---|
| G00 | 1926112701 | dit | 240 | 60.48684351583329 | 213 | 5324 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G00_s1926112701 |
| G00 | 1926112701 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G00_s1926112701 |
| G00 | 1926112701 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G00_s1926112701 |
| G00 | 1926112702 | dit | 240 | 67.37546249528681 | 238 | 5927 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G00_s1926112702 |
| G00 | 1926112702 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G00_s1926112702 |
| G00 | 1926112702 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G00_s1926112702 |
| G01 | 1926112701 | dit | 240 | 127.35287074214985 | 239 | 5957 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G01_s1926112701 |
| G01 | 1926112701 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G01_s1926112701 |
| G01 | 1926112701 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G01_s1926112701 |
| G01 | 1926112702 | dit | 240 | 30.610373365012762 | 232 | 5799 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G01_s1926112702 |
| G01 | 1926112702 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G01_s1926112702 |
| G01 | 1926112702 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G01_s1926112702 |
| G02 | 1926112701 | dit | 240 | 37.96526355203257 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G02_s1926112701 |
| G02 | 1926112701 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G02_s1926112701 |
| G02 | 1926112701 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G02_s1926112701 |
| G02 | 1926112702 | dit | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G02_s1926112702 |
| G02 | 1926112702 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G02_s1926112702 |
| G02 | 1926112702 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G02_s1926112702 |
| G03 | 1926112701 | dit | 240 | 140.08970056274492 | 239 | 5962 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G03_s1926112701 |
| G03 | 1926112701 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G03_s1926112701 |
| G03 | 1926112701 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G03_s1926112701 |
| G03 | 1926112702 | dit | 240 | 58.39342253657054 | 236 | 5885 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G03_s1926112702 |
| G03 | 1926112702 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G03_s1926112702 |
| G03 | 1926112702 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G03_s1926112702 |
| G04 | 1926112701 | dit | 240 | 180.91072830191794 | 239 | 5962 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G04_s1926112701 |
| G04 | 1926112701 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G04_s1926112701 |
| G04 | 1926112701 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G04_s1926112701 |
| G04 | 1926112702 | dit | 240 | 48.929286242868436 | 240 | 5993 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G04_s1926112702 |
| G04 | 1926112702 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G04_s1926112702 |
| G04 | 1926112702 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G04_s1926112702 |
| G05 | 1926112701 | dit | 240 | 174.53088462218307 | 239 | 5968 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G05_s1926112701 |
| G05 | 1926112701 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G05_s1926112701 |
| G05 | 1926112701 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G05_s1926112701 |
| G05 | 1926112702 | dit | 240 | 145.28775022153644 | 239 | 5972 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G05_s1926112702 |
| G05 | 1926112702 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G05_s1926112702 |
| G05 | 1926112702 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G05_s1926112702 |
| G06 | 1926112701 | dit | 240 | 179.75024206916615 | 239 | 5975 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G06_s1926112701 |
| G06 | 1926112701 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G06_s1926112701 |
| G06 | 1926112701 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G06_s1926112701 |
| G06 | 1926112702 | dit | 240 | 67.26984170742097 | 236 | 5891 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G06_s1926112702 |
| G06 | 1926112702 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G06_s1926112702 |
| G06 | 1926112702 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G06_s1926112702 |
| G07 | 1926112701 | dit | 240 | 9.42179472160138 | 0 | 0 | True | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G07_s1926112701 |
| G07 | 1926112701 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G07_s1926112701 |
| G07 | 1926112701 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G07_s1926112701 |
| G07 | 1926112702 | dit | 240 | 44.229090430332064 | 234 | 5850 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G07_s1926112702 |
| G07 | 1926112702 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G07_s1926112702 |
| G07 | 1926112702 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G07_s1926112702 |
| G08 | 1926112701 | dit | 240 | 29.68825826321627 | 234 | 5829 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G08_s1926112701 |
| G08 | 1926112701 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G08_s1926112701 |
| G08 | 1926112701 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G08_s1926112701 |
| G08 | 1926112702 | dit | 240 | 96.82078357076294 | 236 | 5898 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G08_s1926112702 |
| G08 | 1926112702 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G08_s1926112702 |
| G08 | 1926112702 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G08_s1926112702 |
| G09 | 1926112701 | dit | 240 | 11.143739747017028 | 8 | 206 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G09_s1926112701 |
| G09 | 1926112701 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G09_s1926112701 |
| G09 | 1926112701 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G09_s1926112701 |
| G09 | 1926112702 | dit | 240 | 56.80121121848651 | 221 | 5539 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/dit/tasks/G09_s1926112702 |
| G09 | 1926112702 | diffusion_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/diffusion_policy/tasks/G09_s1926112702 |
| G09 | 1926112702 | flow_policy | 0 | None | None | None | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v1/flow_policy/tasks/G09_s1926112702 |

The surface is an illustrative `eye_reference` ellipsoid posterior proxy, not measured retina. It does not model shaft/tissue collision and is not a clinical-safety result.

All three methods share task data preparation but do not share identical pretraining: near DiT has an existing warm-start dependency; DP/Flow are scratch-trained with official paper cores. This is an explicit fairness limitation.

G02 seed2 never reached the near field in its recorded far trajectory. It remains in the denominator; its <=50 um observation was constructed from the same real G10 two-action prefix used by the existing E41 near-state set, with construction details in the frozen plan and fork receipt.
