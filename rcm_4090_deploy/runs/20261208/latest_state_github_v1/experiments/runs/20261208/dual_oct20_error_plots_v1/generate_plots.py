"""Plot the completed dual-policy evaluation without inference or simulation."""
import argparse
import csv
from datetime import datetime
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-dir', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    src, out = args.source_dir.resolve(), args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    assert not (out / 'summary.json').exists(), 'Use a fresh output directory'
    sources = {}

    def read(path):
        data = path.read_bytes()
        sources[str(path)] = hashlib.sha256(data).hexdigest()
        return json.loads(data)

    summary = read(src / 'summary.json')
    audit = read(src / 'completion_audit.json')
    card = read(src / 'experiment_card.json')
    assert summary['status'] == 'completed' and summary['completed_targets'] == 20
    runs = []
    for record in sorted(summary['episodes'], key=lambda r: r['episode_index']):
        index = record['episode_index']
        folder = src / ('screen10' if index < 10 else 'remaining10') / 'tasks' / ('surface_' + record['id'])
        result, cycles = read(folder / 'result.json'), read(folder / 'cycles.json')
        assert result == record and len(cycles) == record['steps'] == 1600
        assert [r['tick'] for r in cycles] == list(range(1, 1601))
        time = np.array([r['motor']['end_time_s'] for r in cycles])
        pre_time = np.array([r['motor']['start_time_s'] for r in cycles])
        np.testing.assert_allclose(time, np.arange(1, 1601) * .05, atol=1e-8, rtol=0)
        xyz = (np.array([r['post_tip'] for r in cycles]) - record['target_world_mm']) * 1000
        state = np.array([r['post_state'] for r in cycles])
        goal = np.array(record['target_task_si']) * [180 / np.pi, 180 / np.pi, 1000]
        abc = (state - goal) * [1, 1, 1000]
        with np.load(folder / 'trace.npz') as data:
            np.testing.assert_allclose(xyz, data['xyz_error_um'], atol=1e-9, rtol=0)
            np.testing.assert_allclose(state, data['state_deg_deg_mm'], atol=1e-12, rtol=0)
            np.testing.assert_allclose(time, data['time_s'], atol=1e-8, rtol=0)
        sources[str(folder / 'trace.npz')] = hashlib.sha256((folder / 'trace.npz').read_bytes()).hexdigest()
        np.testing.assert_allclose(xyz[-1], record['terminal_xyz_signed_um'], atol=1e-8, rtol=0)
        np.testing.assert_allclose(np.abs(abc[-1]), record['terminal_ABC_abs_Adeg_Bdeg_Cum'], atol=1e-8, rtol=0)
        np.testing.assert_allclose(np.linalg.norm(xyz, axis=1), [r['error_um'] for r in cycles], atol=1e-8, rtol=0)
        assert np.isfinite(xyz).all() and np.isfinite(abc).all()
        switch = record['switch_receipt']['action_cycle'] - 1
        assert all(r['route'] == ('far' if i < switch else 'near') for i, r in enumerate(cycles))
        assert not record['switch_receipt']['history_reset'] and not record['switch_receipt']['physical_state_reset']
        changes = np.array([np.subtract(r['motor']['actual_after_robot_ABCE'], r['motor']['actual_before_robot_ABCE'])[:3] for r in cycles])
        np.testing.assert_array_equal((changes[-200:] != 0).sum(axis=0), record['ABC_tail_moving_cycles'])

        def reversals(values):
            signs = np.sign(values); signs = signs[signs != 0]
            return int(np.count_nonzero(np.diff(signs)))

        counts = [reversals(changes[:, 2]), reversals(changes[:switch, 2]), reversals(changes[switch:, 2])]
        runs.append(dict(record=record, time=time, xyz=xyz, abc=abc, cycles=cycles, switch=switch,
                         switch_time=pre_time[switch], reversals=counts))
    assert len(runs) == 20 and sum(r['record']['surface_success'] for r in runs) == 14
    np.testing.assert_allclose(np.mean([np.linalg.norm(r['xyz'][-1]) for r in runs]), summary['final_mean_um'], atol=1e-9)
    assert audit['tail200_ABC_zero'] == 20
    font = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    font_manager.fontManager.addfont(str(font))
    plt.rcParams.update({'font.family': font_manager.FontProperties(fname=str(font)).get_name(),
                         'font.size': 10, 'axes.unicode_minus': False, 'pdf.fonttype': 42,
                         'axes.spines.top': False, 'axes.spines.right': False})
    palette = plt.get_cmap('tab20')(np.arange(20))
    axes_colors = ['#2979A6', '#D48032', '#339777']
    figures = []

    def save(fig, name, footer, bottom=.075, top=.91):
        fig.text(.02, .018, footer, fontsize=9, color='#4B5966')
        fig.tight_layout(rect=(0, bottom, 1, top))
        for extension in ('png', 'pdf'):
            fig.savefig(out / f'{name}.{extension}', dpi=170, facecolor='white')
        plt.close(fig)
        figures.append(name)

    x = np.arange(20)
    labels = [r['record']['id'] for r in runs]
    fig, axes = plt.subplots(3, 1, figsize=(15, 12), sharex=True)
    fig.suptitle('双模型20目标误差总览｜原远距离模型 + 12月4日表面模型', fontsize=19, weight='bold')
    fig.text(.5, .945, '平均终点误差 3.170 µm  ·  最大 4.872 µm  ·  尾200步全部停稳 20/20  ·  全条件通过 14/20', ha='center')
    for i, axis in enumerate('XYZ'):
        axes[0].bar(x + (i - 1) * .25, [abs(r['xyz'][-1, i]) for r in runs], .24, color=axes_colors[i], label=axis)
    axes[0].set_ylabel('终点分轴绝对误差 (µm)'); axes[0].legend(ncol=3)
    values = [np.linalg.norm(r['xyz'][-1]) for r in runs]
    axes[1].bar(x, values, color=['#427C9D' if r['record']['surface_success'] else '#C46B42' for r in runs])
    for i, value in enumerate(values): axes[1].text(i, value + .09, f'{value:.2f}', ha='center', fontsize=9)
    axes[1].axhline(.35, color='#A64555', ls=':', label='原严格精度阈值 0.35 µm')
    axes[1].set_ylim(0, 5.8); axes[1].set_ylabel('终点三维误差 (µm)'); axes[1].legend()
    far = np.array([r['reversals'][1] for r in runs]); near = np.array([r['reversals'][2] for r in runs])
    boundary = np.array([r['reversals'][0] for r in runs]) - far - near
    axes[2].bar(x, far, color='#7C9CB1', label='远距离段')
    axes[2].bar(x, near, bottom=far, color='#319D78', label='近目标段')
    axes[2].bar(x, boundary, bottom=far + near, color='#D89D52', label='跨段方向改变')
    axes[2].axhline(4, color='#A64555', ls='--', label='全程C反转上限 4次')
    axes[2].set_ylabel('C轴实际运动反转次数'); axes[2].legend(ncol=4)
    axes[2].set_xticks(x, labels)
    for ax in axes: ax.grid(axis='y', alpha=.18); ax.set_axisbelow(True)
    save(fig, 'error_overview_20', '橙色误差柱：仅全程C反转门槛未通过；不代表末段仍在振荡。20例终点均小于12.5µm，最大几何穿入0.986µm。')

    fig, axes = plt.subplots(4, 5, figsize=(18, 12), sharex=True, sharey=True)
    fig.suptitle('20目标完整收敛曲线｜虚线标出100 µm观测触发的模型切换', fontsize=18, weight='bold')
    for run, ax in zip(runs, axes.flat):
        error = np.linalg.norm(run['xyz'], axis=1)
        ax.semilogy(run['time'], error, color='#427C9D', lw=1.3)
        ax.axvline(run['switch_time'], color='#8E5DA3', ls='--', lw=1)
        ax.axhline(12.5, color='#369677', ls=':', lw=.9)
        ax.axhline(.35, color='#B75058', ls=':', lw=.9)
        ax.set_title(f"{run['record']['id']} · 终点 {error[-1]:.2f} µm")
        ax.grid(alpha=.18); ax.set_ylim(.2, 40000); ax.set_xlim(0, 80)
    for ax in axes[-1]: ax.set_xlabel('仿真时间 (s)')
    for ax in axes[:, 0]: ax.set_ylabel('三维误差 (µm，对数轴)')
    save(fig, 'convergence_20', '蓝线：逐周期实际针尖到目标的距离；紫虚线：切换指令时刻；绿点线12.5µm、红点线0.35µm。无平滑、无插值。')

    for kind, names, units in [('xyz', 'XYZ', ['µm'] * 3), ('abc', 'ABC', ['°', '°', 'µm'])]:
        fig, axes = plt.subplots(3, 2, figsize=(16, 11))
        fig.suptitle(('XYZ针尖位置误差' if kind == 'xyz' else 'ABC固定目标状态误差') + '｜完整过程与切换后的近目标段', fontsize=18, weight='bold')
        handles = []
        for row, (axis, unit) in enumerate(zip(names, units)):
            for i, run in enumerate(runs):
                line, = axes[row, 0].plot(run['time'], run[kind][:, row], color=palette[i], lw=1.0, label=run['record']['id'])
                switch = run['switch']
                axes[row, 0].plot(run['time'][switch], run[kind][switch, row], marker='o', ms=3, color=palette[i])
                axes[row, 1].plot(run['time'][switch:] - run['switch_time'], run[kind][switch:, row], color=palette[i], lw=1.0)
                if row == 0: handles.append(line)
            for col in range(2):
                ax = axes[row, col];ax.axhline(0, color='#555', lw=.7);ax.grid(alpha=.17)
                ax.set_ylabel(f'{axis}有符号误差 ({unit})')
                if row == 0: ax.set_title('完整过程；圆点为首个近目标周期终点' if col == 0 else '各例按模型切换时刻对齐')
                if row == 2: ax.set_xlabel('仿真时间 (s)' if col == 0 else '切换后时间 (s)')
            axes[row, 0].set_xlim(0, 80)
        fig.legend(handles, labels, loc='lower center', bbox_to_anchor=(.5, .046), ncol=10, fontsize=9)
        definition = 'XYZ = 实际针尖世界坐标 − 目标世界坐标，单位µm。' if kind == 'xyz' else 'ABC = 实际关节状态 − 固定目标关节状态；A/B为角度，C为µm。不是逐周期电机跟踪误差。'
        save(fig, f'{kind}_error_timeseries_20', definition + ' 同色表示同一目标，未修改原始采样。', bottom=.12)

    fig, axes = plt.subplots(3, 2, figsize=(16, 11), sharex=True)
    fig.suptitle('最后200周期误差｜20目标均已停止运动', fontsize=18, weight='bold')
    handles = []
    for row in range(3):
        for i, run in enumerate(runs):
            line, = axes[row, 0].plot(run['time'][-200:], run['xyz'][-200:, row], color=palette[i], lw=1.1)
            axes[row, 1].plot(run['time'][-200:], run['abc'][-200:, row], color=palette[i], lw=1.1)
            if row == 0: handles.append(line)
        for col in range(2):
            ax=axes[row,col];ax.axhline(0,color='#555',lw=.7);ax.grid(alpha=.18)
            ax.set_ylabel(f"{'XYZ'[row] if col == 0 else 'ABC'[row]}有符号误差 ({'°' if col == 1 and row < 2 else 'µm'})")
            if row == 0: ax.set_title('XYZ针尖位置误差' if col == 0 else 'ABC固定目标状态误差')
            if row == 2: ax.set_xlabel('仿真时间 (s)')
    fig.legend(handles, labels, loc='lower center', bbox_to_anchor=(.5, .046), ncol=10, fontsize=9)
    save(fig, 'terminal_xyz_abc_20', '70.05–80.00秒的全部原始样本；水平线表示真实停稳后的残余偏差，并非无误差。无平滑或平均。', bottom=.12)

    with (out / 'error_samples_20.csv').open('w', newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['case','cycle','post_time_s','route','switch_time_s','x_error_um','y_error_um','z_error_um','error_3d_um','a_error_deg','b_error_deg','c_error_um'])
        for run in runs:
            for i, cycle in enumerate(run['cycles']):
                writer.writerow([run['record']['id'],i+1,run['time'][i],cycle['route'],run['switch_time'],*run['xyz'][i],np.linalg.norm(run['xyz'][i]),*run['abc'][i]])
    for path,digest in sources.items():assert hashlib.sha256(Path(path).read_bytes()).hexdigest()==digest
    report=dict(status='passed',time=datetime.now().astimezone().isoformat(),source_dir=str(src),cases=20,samples=32000,
                far_model_sha256=summary['far_model_sha256'],near_model_sha256=summary['model_sha256'],
                figures=figures,source_hashes=sources,checks=['20 ordered targets and1600 cycles each','world XYZ recomputed and NPZ matched','ABC units and endpoint matched','switch timing and one-way routing verified','tail200 encoder movement matched','all source hashes unchanged'],
                compute='CPU NumPy/Matplotlib; existing32000 samples only',new_inference_steps=0,new_simulation_steps=0,
                final_mean_um=summary['final_mean_um'],surface_success=14,strict_0p35um_success=0)
    (out/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    (out/'README.md').write_text('''# 双模型20目标误差图

数据来自2026-12-08完成的dual_oct20_dev20_v1；原远距离模型6cc389…，近目标模型为12月4日97d2dff…。
共20个开发目标×1600周期，50ms/周期。有效OCT距离≤100µm触发单向切换，保留历史与电机状态。

- error_overview_20：终点XYZ绝对误差、三维误差和按阶段分解的C反转。
- convergence_20：逐目标完整收敛曲线，对数纵轴，标出切换和精度阈值。
- xyz_error_timeseries_20：XYZ有符号误差，完整过程和切换后对齐。
- abc_error_timeseries_20：ABC相对固定目标状态的误差；A/B单位°、C单位µm。
- terminal_xyz_abc_20：最后200周期XYZ和ABC残余偏差。

每图包含PNG/PDF，CSV保留32000个原始周期。没有插值、平滑或新推理。绘图为小规模CPU任务。
平均终点误差3.169764µm，最大4.872083µm；20/20最终停稳，14/20满足全部表面门槛，0/20满足原0.35µm严格标准。
6例仅全程C反转次数超过4，主要发生在远距离阶段。仿真开发结果不代表硬件精度。
''',encoding='utf-8')
    print(json.dumps({k:v for k,v in report.items() if k!='source_hashes'},ensure_ascii=False))


if __name__ == '__main__':
    main()
