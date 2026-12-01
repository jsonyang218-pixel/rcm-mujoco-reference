# Near-field matched surface evaluation

Development test, not blind: G00-G09 were already used for scheme analysis.

| Method | Complete / 20 | Target success | Surface pass | Joint success | Initial outside |
|---|---:|---:|---:|---:|---:|
| dit | 20/20 | 20/20 | 1/20 | 1/20 | 2 |
| diffusion_policy | 20/20 | 0/20 | 18/20 | 0/20 | 2 |
| flow_policy | 20/20 | 0/20 | 2/20 | 0/20 | 2 |

Target success requires all final 200 post-action XYZ errors <=20 um, including the final cycle. Joint success additionally requires all 240 50 ms post-action tip points to remain inside the eye_reference posterior ellipsoid proxy. The 25 G10 inner 2 ms samples are reported separately.

| Target | Seed | Method | Cycles | Last200 max um | Surface outside | Inner 2ms outside | Joint | Path |
|---|---:|---|---:|---:|---:|---:|---|---|
| G00 | 1926112701 | dit | 240 | 12.973550826836766 | 7 | 165 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G00_s1926112701 |
| G00 | 1926112701 | diffusion_policy | 240 | 33.522676170419295 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G00_s1926112701 |
| G00 | 1926112701 | flow_policy | 240 | 75.30455642161638 | 12 | 284 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G00_s1926112701 |
| G00 | 1926112702 | dit | 240 | 13.341266347740968 | 158 | 3820 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G00_s1926112702 |
| G00 | 1926112702 | diffusion_policy | 240 | 27.459763658591978 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G00_s1926112702 |
| G00 | 1926112702 | flow_policy | 240 | 92.95606506985536 | 72 | 1792 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G00_s1926112702 |
| G01 | 1926112701 | dit | 240 | 17.526915293758957 | 9 | 234 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G01_s1926112701 |
| G01 | 1926112701 | diffusion_policy | 240 | 31.43210186396646 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G01_s1926112701 |
| G01 | 1926112701 | flow_policy | 240 | 66.92714669000864 | 1 | 10 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G01_s1926112701 |
| G01 | 1926112702 | dit | 240 | 8.182000474633508 | 216 | 5393 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G01_s1926112702 |
| G01 | 1926112702 | diffusion_policy | 240 | 31.488633482425172 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G01_s1926112702 |
| G01 | 1926112702 | flow_policy | 240 | 83.95614634574169 | 80 | 1985 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G01_s1926112702 |
| G02 | 1926112701 | dit | 240 | 14.531382593569342 | 13 | 291 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G02_s1926112701 |
| G02 | 1926112701 | diffusion_policy | 240 | 33.989938369088115 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G02_s1926112701 |
| G02 | 1926112701 | flow_policy | 240 | 72.39402048633147 | 14 | 344 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G02_s1926112701 |
| G02 | 1926112702 | dit | 240 | 16.46749126824291 | 39 | 1000 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G02_s1926112702 |
| G02 | 1926112702 | diffusion_policy | 240 | 44.02537836424912 | 240 | 6000 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G02_s1926112702 |
| G02 | 1926112702 | flow_policy | 240 | 94.60343058757459 | 239 | 5994 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G02_s1926112702 |
| G03 | 1926112701 | dit | 240 | 15.971055376320969 | 204 | 5738 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G03_s1926112701 |
| G03 | 1926112701 | diffusion_policy | 240 | 29.14100336600599 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G03_s1926112701 |
| G03 | 1926112701 | flow_policy | 240 | 68.98098830642466 | 6 | 179 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G03_s1926112701 |
| G03 | 1926112702 | dit | 240 | 11.824379020824018 | 105 | 2204 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G03_s1926112702 |
| G03 | 1926112702 | diffusion_policy | 240 | 32.14028001236043 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G03_s1926112702 |
| G03 | 1926112702 | flow_policy | 240 | 98.38336362268332 | 103 | 2574 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G03_s1926112702 |
| G04 | 1926112701 | dit | 240 | 17.424758011336372 | 179 | 5032 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G04_s1926112701 |
| G04 | 1926112701 | diffusion_policy | 240 | 36.96393346825816 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G04_s1926112701 |
| G04 | 1926112701 | flow_policy | 240 | 67.22528531788817 | 13 | 339 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G04_s1926112701 |
| G04 | 1926112702 | dit | 240 | 14.136014440963034 | 116 | 3262 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G04_s1926112702 |
| G04 | 1926112702 | diffusion_policy | 240 | 37.896866868149274 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G04_s1926112702 |
| G04 | 1926112702 | flow_policy | 240 | 77.21889775802845 | 128 | 3207 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G04_s1926112702 |
| G05 | 1926112701 | dit | 240 | 16.585696843831027 | 175 | 4855 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G05_s1926112701 |
| G05 | 1926112701 | diffusion_policy | 240 | 31.667455786044012 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G05_s1926112701 |
| G05 | 1926112701 | flow_policy | 240 | 68.95042654112231 | 10 | 219 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G05_s1926112701 |
| G05 | 1926112702 | dit | 240 | 16.585696843831027 | 173 | 4842 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G05_s1926112702 |
| G05 | 1926112702 | diffusion_policy | 240 | 33.25813927220067 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G05_s1926112702 |
| G05 | 1926112702 | flow_policy | 240 | 98.98583339817361 | 118 | 2942 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G05_s1926112702 |
| G06 | 1926112701 | dit | 240 | 11.047308717153683 | 96 | 2694 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G06_s1926112701 |
| G06 | 1926112701 | diffusion_policy | 240 | 39.5966507500306 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G06_s1926112701 |
| G06 | 1926112701 | flow_policy | 240 | 71.029830393568 | 11 | 262 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G06_s1926112701 |
| G06 | 1926112702 | dit | 240 | 8.201155714749675 | 109 | 5260 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G06_s1926112702 |
| G06 | 1926112702 | diffusion_policy | 240 | 33.45131909843504 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G06_s1926112702 |
| G06 | 1926112702 | flow_policy | 240 | 89.95222105179673 | 110 | 2745 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G06_s1926112702 |
| G07 | 1926112701 | dit | 240 | 13.109580268957165 | 0 | 0 | True | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G07_s1926112701 |
| G07 | 1926112701 | diffusion_policy | 240 | 34.44782134086628 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G07_s1926112701 |
| G07 | 1926112701 | flow_policy | 240 | 79.07288917246997 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G07_s1926112701 |
| G07 | 1926112702 | dit | 240 | 14.21660254776934 | 17 | 358 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G07_s1926112702 |
| G07 | 1926112702 | diffusion_policy | 240 | 28.696097205269787 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G07_s1926112702 |
| G07 | 1926112702 | flow_policy | 240 | 83.8097370697269 | 99 | 2444 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G07_s1926112702 |
| G08 | 1926112701 | dit | 240 | 8.347955031806885 | 107 | 4309 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G08_s1926112701 |
| G08 | 1926112701 | diffusion_policy | 240 | 37.12454001834707 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G08_s1926112701 |
| G08 | 1926112701 | flow_policy | 240 | 80.94655650828393 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G08_s1926112701 |
| G08 | 1926112702 | dit | 240 | 8.347955031806885 | 107 | 4309 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G08_s1926112702 |
| G08 | 1926112702 | diffusion_policy | 240 | 28.288703992372717 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G08_s1926112702 |
| G08 | 1926112702 | flow_policy | 240 | 87.13568759550472 | 105 | 2593 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G08_s1926112702 |
| G09 | 1926112701 | dit | 240 | 12.042287243205118 | 22 | 431 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G09_s1926112701 |
| G09 | 1926112701 | diffusion_policy | 240 | 45.7824514894885 | 240 | 6000 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G09_s1926112701 |
| G09 | 1926112701 | flow_policy | 240 | 79.19455293393708 | 186 | 4650 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G09_s1926112701 |
| G09 | 1926112702 | dit | 240 | 10.93137504718052 | 14 | 364 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/dit/tasks/G09_s1926112702 |
| G09 | 1926112702 | diffusion_policy | 240 | 26.633282564587876 | 0 | 0 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/diffusion_policy/tasks/G09_s1926112702 |
| G09 | 1926112702 | flow_policy | 240 | 89.18144499560587 | 70 | 1742 | False | /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261128/nearfield_matched_surface_v2/flow_policy/tasks/G09_s1926112702 |

The surface is an illustrative `eye_reference` ellipsoid posterior proxy, not measured retina. It does not model shaft/tissue collision and is not a clinical-safety result.

All three methods share task data preparation but do not share identical pretraining: near DiT has an existing warm-start dependency; DP/Flow are scratch-trained with official paper cores. This is an explicit fairness limitation.

G02 seed2 never reached the near field in its recorded far trajectory. It remains in the denominator; its <=50 um observation was constructed from the same real G10 two-action prefix used by the existing E41 near-state set, with construction details in the frozen plan and fork receipt.
