"""All14 results, explicit gate failures, ABC motion metrics and scientific plot."""
from common import *
import csv
import numpy as np


def main():
    from lerobot_training.label_integrity import sha
    verify_parents();contract=read(OUT/'contract.json');plan=read(OUT/'evaluation_plan.json');cases=plan['cases']
    rows=read(OUT/'all_cases.json')['results'];assert len(rows)==14
    assert [r.get('id',r.get('case')) for r in rows]==[c['id'] for c in cases]
    valid=[r for r in rows if 'terminal_ABC_abs_Adeg_Bdeg_Cum' in r]
    replay=read(OUT/'replay_result.json');assert replay['episodes']==len(valid) and replay['status']=='passed'
    errors=np.array([r['terminal_ABC_abs_Adeg_Bdeg_Cum'] for r in valid]);cached=set(contract['cached_cases']);details=[]
    for case,r in zip(cases,rows):
        item=dict(id=case['id'],bin=case['bin'],actual_radius_um=case['actual_radius_um'],reused=case['id'] in cached,status=r['status'])
        if 'terminal_ABC_abs_Adeg_Bdeg_Cum' not in r:
            item.update(error=r.get('error'),failed_gates=['engineering_failed']);details.append(item);continue
        proof=read(OUT/'independent_replay'/('oct20_'+case['id']+'.json'))
        folder=OUT/'closed_loop/oct20/E41_probes'/case['id']
        assert sha(folder/'cycles.json')==proof['cycles_sha256'] and sha(folder/'inner_steps.npz')==proof['points_sha256']
        cycles=read(folder/'cycles.json');assert len(cycles)==240
        deltas=np.array([x['motor']['actual_after_robot_ABCE'] for x in cycles])-np.array([x['motor']['actual_before_robot_ABCE'] for x in cycles])
        state=np.array([x['post_state'] for x in cycles]);c_range=float(np.ptp(state[-200:,2])*1000)
        item.update(final_ABC_Adeg_Bdeg_Cum=r['terminal_ABC_abs_Adeg_Bdeg_Cum'],
            tail200_mean_abs_ABC_Adeg_Bdeg_Cum=r['tail200_mean_abs_ABC_Adeg_Bdeg_Cum'],
            tail200_peak_abs_ABC_Adeg_Bdeg_Cum=r['tail200_peak_abs_ABC_Adeg_Bdeg_Cum'],
            final_world_error_um=cycles[-1]['error_um'],tail200_max_world_error_um=r['last200_max_true_error_um'],
            tail200_max_inner_error_um=r['last200_max_inner_true_error_um'],
            rawC_last50_max_um=r['last50_max_abs_rawC_um'],
            ABC_full_reversals=r['ABC_actual_reversals_full'],ABC_tail_reversals=r['ABC_actual_reversals_tail200'],
            ABC_tail_moving_cycles=r['ABC_tail_moving_cycles'],
            ABC_full_moving_cycles=[int((deltas[:,a]!=0).sum()) for a in range(3)],
            C_tail_peak_to_peak_um=c_range,AB_tail_peak_to_peak_deg=r['AB_range_deg'],XZ_tail_peak_to_peak_um=r['XZ_range_um'],
            stopped_final_three=r['stopped_final_three'],outside_samples=r['outside_samples'],
            failed_gates=[name for name,passed in r['gates'].items() if not passed],gates=r['gates'],motor_replay_exact=True)
        details.append(item)
    good=[r for r in details if 'final_ABC_Adeg_Bdeg_Cum' in r]
    stable=[r for r in good if r['stopped_final_three'] and all(v==0 for v in r['ABC_tail_moving_cycles'])]
    summary=dict(status='verified14' if len(good)==14 else 'incomplete14',planned=14,scored=len(good),cached_cases=3,new_model_episodes=11,
        checkpoint=contract['checkpoint'],normalization_um=20,cycles_per_case=240,substeps_per_cycle=25,
        final_ABC_MAE_Adeg_Bdeg_Cum=errors.mean(0).tolist(),final_ABC_worst_Adeg_Bdeg_Cum=errors.max(0).tolist(),
        stable_subset_cases=len(stable),stable_subset_ABC_MAE_Adeg_Bdeg_Cum=np.mean([r['final_ABC_Adeg_Bdeg_Cum'] for r in stable],axis=0).tolist() if stable else None,
        mean_tail200_max_world_error_um=float(np.mean([r['tail200_max_world_error_um'] for r in good])),
        worst_tail200_max_world_error_um=max(r['tail200_max_world_error_um'] for r in good),
        actually_stopped_cases=sum(r['stopped_final_three'] for r in good),
        no_tail_motion_cases=sum(all(v==0 for v in r['ABC_tail_moving_cycles']) for r in good),
        tail_ABC_reversal_totals=[sum(r['ABC_tail_reversals'][a] for r in good) for a in range(3)],
        full_ABC_reversal_maxima=[max(r['ABC_full_reversals'][a] for r in good) for a in range(3)],
        outside_samples=sum(r['outside_samples'] for r in good),
        position_passes=sum(r['gates']['position'] for r in good),
        all_precision_gates_passes=sum(not r['failed_gates'] for r in good),
        raw_margin_failures=[r['id'] for r in good if not r['gates']['raw_margin']],
        tail_reversal_cases=[r['id'] for r in good if any(v>0 for v in r['ABC_tail_reversals'])],
        not_stopped_cases=[r['id'] for r in good if not r['stopped_final_three']],
        failed_cases=[dict(id=r['id'],failed_gates=r['failed_gates']) for r in details if r['failed_gates']],
        independent_replay_episodes=replay['episodes'],independent_replay_substeps=replay['substeps'],
        training_updates=0,new_training_datasets=0,new_checkpoints=0,model_changed=False,no_deployment=True,
        scope='Fixed14 E41 development starts only; no70/G generalization qualification.',results=details)
    summary['all14_passed']=len(good)==14 and summary['all_precision_gates_passes']==14
    save('result_summary.json',summary)
    fields=['id','bin','radius_um','reused','A_final_deg','B_final_deg','C_final_um','world_final_um','world_tail200_max_um','inner_tail200_max_um',
        'A_tail_reversals','B_tail_reversals','C_tail_reversals','A_full_reversals','B_full_reversals','C_full_reversals',
        'A_tail_moving_cycles','B_tail_moving_cycles','C_tail_moving_cycles','C_tail_range_um','rawC_last50_max_um','stopped_final_three','outside_samples','failed_gates']
    with (OUT/'abc_errors14.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader()
        for r in details:
            row=dict(id=r['id'],bin=r['bin'],radius_um=r['actual_radius_um'],reused=r['reused'],failed_gates=';'.join(r['failed_gates']))
            if 'final_ABC_Adeg_Bdeg_Cum' in r:
                row.update(dict(zip(['A_final_deg','B_final_deg','C_final_um'],r['final_ABC_Adeg_Bdeg_Cum'])))
                row.update(world_final_um=r['final_world_error_um'],world_tail200_max_um=r['tail200_max_world_error_um'],inner_tail200_max_um=r['tail200_max_inner_error_um'],
                    C_tail_range_um=r['C_tail_peak_to_peak_um'],rawC_last50_max_um=r['rawC_last50_max_um'],stopped_final_three=r['stopped_final_three'],outside_samples=r['outside_samples'])
                for prefix,key in [('tail_reversals','ABC_tail_reversals'),('full_reversals','ABC_full_reversals'),('tail_moving_cycles','ABC_tail_moving_cycles')]:
                    row.update({axis+'_'+prefix:r[key][a] for a,axis in enumerate('ABC')})
            writer.writerow(row)
    plot(details,summary)
    lines=['# 20µm模型：14个固定起点验证','',
        '配置与检查点保持已采用版本：OCT XYZ归一化0.02mm，固定第1200次更新检查点0071e6f0…。已有3例核验后复用，补跑11例；每例240周期、每周期25个G10子步。未重新采集训练数据、未训练、未更换模型。','',
        f"完成评分 **{len(good)}/14**；最终三周期停稳 **{summary['actually_stopped_cases']}/14**；尾200周期三轴无运动 **{summary['no_tail_motion_cases']}/14**。",
        '', '| 三轴末步绝对误差 | 平均 | 最差 |','|---|---:|---:|']
    for i,(axis,unit) in enumerate([('A','°'),('B','°'),('C','µm')]):lines.append(f"| {axis} | {summary['final_ABC_MAE_Adeg_Bdeg_Cum'][i]:.9f} {unit} | {summary['final_ABC_worst_Adeg_Bdeg_Cum'][i]:.9f} {unit} |")
    lines+=['',f"各例尾200周期最大空间误差的平均值：{summary['mean_tail200_max_world_error_um']:.6f}µm；最差：{summary['worst_tail200_max_world_error_um']:.6f}µm。",
        f"ABC尾段实际反转总数：{summary['tail_ABC_reversal_totals']}；全程每例最大反转数：{summary['full_ABC_reversal_maxima']}。",
        f"位置门槛通过{summary['position_passes']}/14；全部原门槛通过{summary['all_precision_gates_passes']}/14；越界子步{summary['outside_samples']}。",
        '', 'raw_margin要求末50周期最大原始C输出≤0.45µm，单独报告，不把裕量失败误称为实际震荡。若存在未停稳例，末步平均误差不能当作稳态精度。',
        '', '| 起点 | A（°） | B（°） | C（µm） | 最后三周期停稳 | 尾段ABC反转 | 未通过项 |','|---|---:|---:|---:|---|---|---|']
    for r in details:
        if 'final_ABC_Adeg_Bdeg_Cum' in r:
            x,y,z=r['final_ABC_Adeg_Bdeg_Cum'];lines.append(f"| {r['id']} | {x:.6f} | {y:.6f} | {z:.6f} | {'是' if r['stopped_final_three'] else '否'} | {r['ABC_tail_reversals']} | {', '.join(r['failed_gates']) or '无'} |")
        else:lines.append(f"| {r['id']} | — | — | — | — | — | 执行失败 |")
    lines+=['',f"独立重放核验{replay['episodes']}条轨迹、{replay['substeps']:,}个物理子步；逐步编码器目标/反馈、轨迹、误差和反转计数一致。训练源、配置、权重与原始观测SHA均核对。",
        '', '本验证覆盖14个E41开发起点，未扩展到70/G泛化验证或实际设备部署。',
        '', '数据：abc_errors14.csv、result_summary.json；图：abc_errors14.png / abc_errors14.pdf。']
    (OUT/'RESULTS.md').write_text('\n'.join(lines)+'\n')
    verify_parents()
    phase=[l for l in (OUT/'TEST_LOG.md').read_bytes().splitlines() if l.startswith(b'- ')];root=set((ROOT/'TEST_LOG.md').read_bytes().splitlines());assert all(l in root for l in phase)
    receipt=dict(status='verified',planned=14,scored=len(good),cached=3,new_model_episodes=11,
        independently_replayed_episodes=replay['episodes'],physical_substeps=replay['substeps'],
        all14_precision_passed=summary['all14_passed'],configuration_and_checkpoint_unchanged=True,
        training_updates=0,new_training_datasets=0,dual_TEST_LOG_exact=True,phase_log_events_before_close=len(phase))
    save('closing_receipt.json',receipt);log('OCT20_full14_validation_verified',receipt)
    with (OUT/'WORK_PLAN.md').open('a') as f:f.write('\n[已验证完成3/4]全部可评分轨迹独立重放，三轴误差/实际运动与反转/全部原门槛已汇总；训练源与配置、权重和双TEST_LOG核验完成。结果RESULTS.md，未训练/重采/部署。\n')


def plot(details,summary):
    os.environ['MPLBACKEND']='Agg';os.environ['MPLCONFIGDIR']=str(OUT/'plot_cache')
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':42})
    fig,axes=plt.subplots(2,2,figsize=(12,7.8),layout='constrained');x=np.arange(len(details))
    labels=[r['id'].replace('E41_upper_','').replace('E41_plateau_','').replace('_s1','U').replace('_s3','P') for r in details]
    colors=['#2879AD' if r['bin']=='upper_A' else '#1D9278' for r in details]
    edges=['#BC3F3F' if r.get('stopped_final_three') is False or any(v>0 for v in r.get('ABC_tail_moving_cycles',[])) else 'none' for r in details]
    for axis,ax in enumerate(axes.flat[:3]):
        values=[r.get('final_ABC_Adeg_Bdeg_Cum',[np.nan]*3)[axis] for r in details]
        panel_edges=[('#D39421' if 'raw_margin' in r.get('failed_gates',[]) and edge=='none' else edge) for r,edge in zip(details,edges)] if axis==2 else edges
        ax.bar(x,values,color=colors,edgecolor=panel_edges,linewidth=1.8,width=.75)
        ax.set_title('ABC'[axis]+' axis: absolute final-cycle error',loc='left',fontweight='bold')
        ax.set_ylabel('degrees' if axis<2 else 'µm');ax.set_ylim(bottom=0);ax.grid(axis='y',alpha=.18);ax.set_axisbelow(True)
    ax=axes[1,1];flips=[sum(r.get('ABC_tail_reversals',[0,0,0])) for r in details]
    ax.bar(x,flips,color='#BC3F3F',width=.75);ax.set_title('Actual ABC reversals in final 200 cycles',loc='left',fontweight='bold');ax.set_ylabel('Count')
    if max(flips,default=0)==0:
        ax.set_ylim(0,1);ax.set_yticks([0,1]);ax.text(.5,.55,'No tail reversals',ha='center',va='center',transform=ax.transAxes,color='#1D9278',fontsize=14)
    ax.grid(axis='y',alpha=.18);ax.set_axisbelow(True)
    for ax in axes.flat:ax.set_xticks(x,labels,rotation=45,ha='right');ax.set_xlabel('Fixed start (U: upper; P: plateau)')
    fig.suptitle('20 µm OCT normalization | 14 E41 starts | checkpoint 1200',fontsize=15,fontweight='bold')
    fig.supxlabel(f"240 cycles ×25 substeps/case · stopped {summary['actually_stopped_cases']}/14 · precision gates {summary['all_precision_gates_passes']}/14\nRed edge: tail motion / not stopped · amber edge: raw C margin failure",fontsize=9.5)
    fig.savefig(OUT/'abc_errors14.png',dpi=220);fig.savefig(OUT/'abc_errors14.pdf');plt.close(fig)


if __name__=='__main__':
    try:main()
    except BaseException as exc:
        import traceback
        r=dict(status='failed',error=repr(exc),traceback=traceback.format_exc());save('summary_failure.json',r);log('OCT20_full14_summary_failed',r);raise
