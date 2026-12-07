"""Report all completed14 cases, including scientific failures without promotion."""
from evidence import ROOT,OUT,save,log,sha
from pathlib import Path
import json,csv
import numpy as np


def main():
    plan=json.loads((OUT/'training_plan.json').read_text())
    specs=json.loads(Path(plan['evaluation']['plan']['path']).read_text())['cases']
    records=[]
    for spec in specs:
        path=OUT/'closed_loop/E41_probes'/spec['id']/'surface_result.json'
        if path.exists():records.append(json.loads(path.read_text()))
        else:records.append(dict(id=spec['id'],status='engineering_failed_or_not_run'))
    complete=[r for r in records if 'terminal_xyz_abs_um' in r]
    result=dict(status='passed' if len(complete)==14 and all(r['status']=='passed' for r in records) else 'failed_or_incomplete',
        planned=14,completed=len(complete),passed=sum(r['status']=='passed' for r in records),
        normalization_um=20,training=json.loads((OUT/'training_result.json').read_text()),results=records,
        generalization_evaluated=False,baseline_adopted=False)
    if complete:
        errors=np.asarray([r['terminal_xyz_abs_um'] for r in complete])
        result.update(mean_terminal_absolute_xyz_um=errors.mean(0),worst_terminal_absolute_xyz_um=errors.max(0),
            mean_terminal_3d_um=float(np.mean([r['terminal_3d_error_um'] for r in complete])),
            worst_terminal_3d_um=max(r['terminal_3d_error_um'] for r in complete),
            max_penetration_um=max(r['maximum_penetration_um'] for r in complete),
            all_tail_zero=all(all(v==0 for v in r['ABC_tail_moving_cycles']) for r in complete))
    frozen=json.loads((ROOT/'runs/20261204/terminal_surface_implementation/frozen_identity.json').read_text())
    changed=[p for p,h in frozen.items() if sha(p)!=h]
    result['original_files_verified']=len(frozen);result['original_files_changed']=changed
    result['current_model_pointer_unchanged']=not changed
    save('evaluation14_summary.json',result);log('surface_model_validation14',result)
    lines=['# 新表面教师训练及14点MuJoCo闭环验证','','模型结构不变，OCT归一化20 μm，目标为原始表面点；训练只使用新教师/新执行规则重建的标签。验证读取StrictRGBDSensor渲染的RGBD/OCT，不用解析几何真值替代OCT输入。','',
        f"已完成{len(complete)}/14例，物理条件通过{result['passed']}/14。泛化尚未执行，原采用模型未替换。",'',
        '| 起点 | 状态 | X绝对误差 μm | Y绝对误差 μm | Z绝对误差 μm | 三维误差 μm | 最大穿入 μm | ABC尾段运动周期 |',
        '|---|---|---:|---:|---:|---:|---:|---|']
    csv_rows=[]
    for r in records:
        if 'terminal_xyz_abs_um' not in r:
            lines.append('| '+r['id']+' | '+r['status']+' | — | — | — | — | — | — |');continue
        x,y,z=r['terminal_xyz_abs_um'];lines.append(f"| {r['id']} | {r['status']} | {x:.3f} | {y:.3f} | {z:.3f} | {r['terminal_3d_error_um']:.3f} | {r['maximum_penetration_um']:.3f} | {r['ABC_tail_moving_cycles']} |")
        csv_rows.append(dict(id=r['id'],status=r['status'],X_abs_um=x,Y_abs_um=y,Z_abs_um=z,error_3d_um=r['terminal_3d_error_um'],max_penetration_um=r['maximum_penetration_um']))
    if csv_rows:
        with (OUT/'xyz_errors14.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(csv_rows[0]));w.writeheader();w.writerows(csv_rows)
    lines.extend(['','速度门槛延期，未验证防穿刺或接触力安全。原rawC0.45 μm裕量与outside计数留作旧任务诊断；本任务按穿入≤2 μm、真实误差≤12.5 μm、尾200周期三轴零运动及全程C反转≤4评判。','',
        '训练OCT派生观测是保留原始观测偏差的仿真值；14点推理使用MuJoCo中原RGBD/OCT渲染流程。E41未用于本轮新监督训练；固定14点是已知回归集，不是未看过的最终研究测试集，也不是硬件实验。'])
    (OUT/'RESULTS.md').write_text('\n'.join(lines)+'\n')


if __name__=='__main__':main()
