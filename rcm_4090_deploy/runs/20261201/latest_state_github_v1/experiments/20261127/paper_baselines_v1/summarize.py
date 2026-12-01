"""Read-only cross-method aggregation. Never imported by model selection/training."""
from common import *
import numpy as np
from evaluate import score
METHODS=['dual_DiT_existing','raw_v5','geometry','diffusion_policy','flow_policy']
def main():
 plan=read(OUT/'frozen_plan.json');results={};far=[]
 for method in METHODS:
  base=ROOT/'runs/20261127/dit_v3_generalization_v1' if method=='dual_DiT_existing' else OUT/method
  rows=[]
  for job in plan['jobs']:
   folder=base/'tasks'/job['id'];p=folder/'summary.json';cycle=folder/'cycles.jsonl'
   summary=read(p) if p.exists() else {};traj=[json.loads(s) for s in cycle.read_text().splitlines()] if cycle.exists() else []
   metrics=score(traj,1600);status=summary.get('status','failed_or_incomplete' if list(folder.glob('failure_*.json')) else 'pending')
   if status=='completed' and metrics['completed_cycles']!=1600:status='failed_or_incomplete'
   rows.append(dict(job=job['id'],target=job['target_id'],seed=job['seed'],status=status,metrics=metrics,source=str(folder)))
   if method=='raw_v5' and traj:
    old=ROOT/'runs/20261127/dit_v3_generalization_v1/tasks'/job['id']/'cycles.jsonl';other=[json.loads(s) for s in old.read_text().splitlines()];compared=0;first=None;max_delta=0.
    for a,b in zip(traj,other):
     if b['model_source']!='original_v5_DiT_RF' and b['cycle']!=1:break
     d=float(np.max(np.abs(np.asarray(a['post']['needle_site_world_mm'])-np.asarray(b['post']['needle_site_world_mm']))));max_delta=max(max_delta,d);compared+=1
     if first is None and d!=0:first=a['cycle']
    far.append(dict(job=job['id'],compared_old_far_cycles=compared,first_nonidentical_postXYZ_cycle=first,max_abs_postXYZ_difference_mm=max_delta,interpretation='paired scene and seed; model internal RNG or numeric implementation can still differ; no assertion of bit-identical far-field paths'))
  results[method]=dict(expected=20,complete=sum(r['status']=='completed' for r in rows),failed_or_incomplete=sum(r['status']=='failed_or_incomplete' for r in rows),pending=sum(r['status']=='pending' for r in rows),strict20um_pass=sum(r['status']=='completed' and r['metrics']['strict20um_pass'] for r in rows),endpoint_le20um=sum(r['status']=='completed' and r['metrics']['endpoint_le20um'] for r in rows),ten_second_hold=sum(r['status']=='completed' and r['metrics']['ten_second_hold'] for r in rows),per_episode=rows,per_target={t['id']:[r for r in rows if r['target']==t['id']] for t in plan['targets']})
 summary=dict(time=now(),methods=results,far_path_comparison=far,qualification='10 spatial targets, two paired seeds per target are not independent spatial samples; G is now interface/development comparison only, never checkpoint selection or future final blind test; all failures remain denominator20',simulation_only=True,completed_round=all(v['complete']==20 for v in results.values()),remaining_requirements=['method-native execution settings beyond common K1/exec1','strict controlled ablations','future independently frozen unseen targets before formal evaluation'])
 save(OUT/'summary.json',summary);save(OUT/'far_path_comparison.json',far)
 lines=['# 第一批论文方法适配对照','',summary['qualification'],'','|方法|已完成/20|异常/未完成|待执行|末200≤20µm通过/20|10秒保持/20|','|---|---:|---:|---:|---:|---:|']
 for name,v in results.items():lines.append(f'|{name}|{v["complete"]}|{v["failed_or_incomplete"]}|{v["pending"]}|{v["strict20um_pass"]}|{v["ten_second_hold"]}|')
 lines+=['','每episode、每目标×两种子指标详见 summary.json；逐周期独立post XYZ、实际速度、位移与动作在各tasks目录。','', '训练选择固定最终步，不读取此报告或G轨迹。两种子不是20个独立空间样本。','', 'DP/Flow采用官方损失和采样核心，Flow点云接口替换为RGB/OCT/运动条件；从零初始化，不能将其短预算近场数据训练与既有预训练双DiT称为完全公平。方法原生多步执行、严格消融与未来独立目标尚需另轮验证。']
 (OUT/'report.md').write_text('\n'.join(lines)+'\n');record('baseline_summary_updated',{m:{k:v for k,v in s.items() if k not in ['per_episode','per_target']} for m,s in results.items()})
if __name__=='__main__':main()
