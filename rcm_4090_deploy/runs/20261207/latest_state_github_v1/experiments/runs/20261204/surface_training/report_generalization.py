import json
import numpy as np
from pathlib import Path
from evidence import OUT,save,log


def main():
    plan=json.loads((OUT/'generalization_plan.json').read_text());rows=[]
    for spec in plan['cases']:
        path=OUT/'generalization/G_probes'/spec['id']/'surface_result.json'
        rows.append(json.loads(path.read_text()) if path.exists() else dict(id=spec['id'],status='engineering_failed_or_not_run'))
    completed=[r for r in rows if 'terminal_xyz_abs_um' in r]
    status='passed' if len(completed)==9 and all(r['status']=='passed' for r in rows) else 'physical_gate_failed' if len(completed)==9 else 'engineering_failed_or_incomplete'
    summary=dict(status=status,
        planned=9,completed=len(completed),passed=sum(r['status']=='passed' for r in rows),results=rows,
        scope=plan['scope'],training_G_targets=0,checkpoint_selection_on_G=False)
    if completed:
        errors=np.array([r['terminal_xyz_abs_um'] for r in completed])
        summary.update(mean_terminal_absolute_xyz_um=errors.mean(0),worst_terminal_absolute_xyz_um=errors.max(0),
            mean_terminal_3d_um=float(np.mean([r['terminal_3d_error_um'] for r in completed])),
            worst_terminal_3d_um=max(r['terminal_3d_error_um'] for r in completed),
            maximum_penetration_um=max(r['maximum_penetration_um'] for r in completed))
    save('generalization_summary.json',summary);log('surface_geometric_generalization_complete',summary)
    text=['# 固定模型的9例位置泛化','','G00/G04/G06各3个预先指定初态。使用同一1200步最终模型与20 μm配置，不新增训练。输入来自MuJoCo渲染的RGBD/OCT。G是历史开发位置，本轮新监督未使用G；不作为从未查看的盲测或硬件实验。','',
        f"完成{len(completed)}/9，全部物理条件通过{summary['passed']}/9。",'',
        '| 起点 | 状态 | X绝对误差 μm | Y绝对误差 μm | Z绝对误差 μm | 三维误差 μm | 最大穿入 μm | ABC尾段运动周期 |',
        '|---|---|---:|---:|---:|---:|---:|---|']
    for r in rows:
        if 'terminal_xyz_abs_um' not in r:text.append('| '+r['id']+' | '+r['status']+' | — | — | — | — | — | — |');continue
        x,y,z=r['terminal_xyz_abs_um']
        text.append(f"| {r['id']} | {r['status']} | {x:.3f} | {y:.3f} | {z:.3f} | {r['terminal_3d_error_um']:.3f} | {r['maximum_penetration_um']:.3f} | {r['ABC_tail_moving_cycles']} |")
    text.extend(['','每例240周期/6000子步；误差≤12.5 μm、穿入≤2 μm、尾200周期三轴及XYZ子步零运动、末3周期目标到位、全程C反转≤4。速度门槛延期，未验证防穿刺。'])
    diagnostic=OUT/'G06_COUNTERFACTUAL_DIAGNOSIS.json'
    if diagnostic.exists():
        d=json.loads(diagnostic.read_text())
        text.extend(['','G06起点0未通过停稳：C编码器形成严格5周期限环，末200周期均在运动，C方向反转159次。它的三维误差3.575 μm仍然不能代替停稳条件。', '',
            '相同完整状态下，原电机继续执行全零指令可停稳至3.689 μm，新教师可停稳至3.324 μm；这些是只读对照诊断，没有替代模型的失败结果，也没有微调权重。网络在这一位置/格点相位反复改写相邻C手柄目标11和12，现有证据指向策略的泛化停稳问题，不证明需要增加注意力头。', '',
            '本轮没有新旧标签或20/50 μm配置混用证据。下一轮应先补足执行相位、未完成目标和微速条件的停稳监督，并在未参与这次诊断的新位置保留独立检查；不应拿放宽震荡门槛使本例通过。'])
    (OUT/'GENERALIZATION_RESULTS.md').write_text('\n'.join(text)+'\n')


if __name__=='__main__':main()
