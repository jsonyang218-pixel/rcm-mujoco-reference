"""Prepare full-start evaluation from frozen generalization plan, with new near model."""
import json,shutil
from common import OUT,ROOT,read,save,sha,record
base=ROOT/'runs/20261127/dit_v3_generalization_v1';dest=OUT/'full_start';dest.mkdir(exist_ok=False)
plan=read(base/'frozen_plan.json');save(dest/'frozen_plan.json',plan)
card=read(base/'experiment_card.json');near=OUT/'trained_original_data/checkpoint.pth';old=ROOT/'runs/20261127/dit_quantization_recovery_v3/candidate2/checkpoint.pth'
for key,item in card['fingerprints'].items():
 if item['path']==str(old):item.update(path=str(near),sha256=sha(near))
card.update(name='xz_v5_original_data_full_start',plan_sha256=sha(dest/'frozen_plan.json'),qualification='Development targets previously examined; unchanged far policy, continued-trained near DiT; no geometric controller.')
save(dest/'experiment_card.json',card)
s=(base/'evaluate.py').read_text();s=s.replace("NEAR=OLD/'candidate2/checkpoint.pth'", "NEAR=OUT.parent/'trained_original_data/checkpoint.pth'");(dest/'evaluate.py').write_text(s)
record('full_start_plan_prepared',{'jobs':len(plan['jobs']),'near_checkpoint':str(near),'near_sha256':sha(near),'same_targets_as_previous':True})
