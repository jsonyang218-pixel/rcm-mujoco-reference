"""Verify immutable inputs, regression/teacher evidence and every dual-log receipt."""
from evidence import *
import traceback


def verify_logs():
    events = [json.loads(s) for s in (OUT / 'log_readback.jsonl').read_text().splitlines()]
    for event in events:
        for receipt in event['receipts']:
            with Path(receipt['path']).open('rb') as f:
                f.seek(receipt['offset'])
                line = f.read(receipt['bytes'])
            assert len(line) == receipt['bytes'] and hashlib.sha256(line).hexdigest() == receipt['sha256']
    return dict(events=len(events), copies=len(events) * 2, independently_reopened=True)


def main():
    identity = json.loads((OUT / 'frozen_identity.json').read_text())
    mismatches = [p for p, expected in identity.items() if sha(p) != expected]
    assert not mismatches, mismatches
    checkpoint = ROOT / 'runs/20261202/terminal_stability_repair/precision_oct20/guarded_training/training/checkpoint_1200.pth'
    assert sha(checkpoint) == '0071e6f0c3ca5055a9bac1bf26d44f48f90fcc00e8a5b33ac6ce2b9e4cdd7160'
    tests = json.loads((OUT / 'unit_results.json').read_text())
    assert tests == dict(passed=True, tests=7, failures=0, errors=0), tests
    reproduction = json.loads((OUT / 'reproduction.json').read_text())
    assert reproduction['pending_cases'] == 24 and reproduction['cancelled'] == 18
    cases = [json.loads(p.read_text()) for p in sorted((OUT / 'cases').glob('*.json'))]
    assert len(cases) == 4
    for case in cases:
        assert case['status'] == 'passed' and all(case['checks'].values())
        assert case['near_surface_moving_zero_checks'] > 0
        assert all(case['full_axis_direction_reversals'][i] == 0 for i in range(3))
        assert case['training_updates'] == 0
    compact = [{k: c[k] for k in c if k not in ('trace_ticks', 'near_surface_zero_checks')} for c in cases]
    log('final_frozen_identity_and_evidence', dict(status='passed', frozen_files=len(identity),
        mismatches=0, regression_tests=tests['tests'], teacher_cases=len(cases),
        moving_near_surface_zero_checks=sum(c['near_surface_moving_zero_checks'] for c in cases)))
    receipt = verify_logs()
    summary = dict(status='implemented_and_minimally_verified_not_adopted', regression=tests,
        original_pending_cases=24, original_zero_cancellation_witnesses=18,
        teacher_cases=compact, frozen_files_verified=len(identity), frozen_files_unchanged=True,
        dual_logs=receipt, training_updates=0, new_checkpoints=0, new_training_labels=0,
        full14_new_policy_validation=False, current_model_unchanged=True,
        approach_speed_gate='deferred', puncture_safety_verified=False,
        limitations=['finite local teacher search; no global optimality proof',
                     'initial depth>2um rejected; no dedicated recovery controller',
                     'typed handle teacher is not an admitted neural-policy training recipe',
                     'old labels need re-execution and provenance/coverage audit before training'])
    save('summary.json', summary)
    files = {p.name: sha(p) for p in OUT.glob('*.py')}
    files['RELABEL_PLAN.md'] = sha(OUT / 'RELABEL_PLAN.md')
    save('implementation_sha256.json', files)
    text = ['# 表面目标与执行语义：代码及最小验证', '',
        '已完成隔离实现和最小验证；当前模型未切换，没有训练、新权重或新训练标签。', '',
        '目标为原始0 μm表面点，最多2 μm几何穿入，OCT归一化保持20 μm。速度门槛延期。', '',
        '原后端24个未完成状态中18例被当前位置零增量改写目标。新适配器按轴保留零动作对应的原累计手柄目标，并将显式仿真取消分开。7项回归检查通过，包括18个三轴/方向/阶段组合、6个持续零动作收敛检查、混合动作、完整子步轨迹、停止后保持、输入与旧标签拒绝。', '',
        '离线教师不再保留旧平台/内缩停止目标；按真实目标误差排序，检查全部积分子步及渐近终点。以下结果属于离线教师闭环，不是神经网络或14起点验收。', '',
        '| 状态 | 初始→最终三维误差 μm | 最终A误差 ° | 最终B误差 ° | 最终C误差 μm | 最大穿入 μm | ABC反转 |',
        '|---|---:|---:|---:|---:|---:|---|']
    for c in compact:
        a, b, cc = c['final_axis_abs_Adeg_Bdeg_Cum']
        text.append(f"| {c['case']} | {c['initial_world_error_um']:.3f} → {c['final_world_error_um']:.3f} | {a:.6f} | {b:.6f} | {cc:.3f} | {c['maximum_actual_penetration_um']:.4f} | 0/0/0 |")
    text.extend(['', '4例均完成行程并保持250子步零运动；共24次贴表附近仍有运动的全零动作检查与教师继续指令的目标、编码器和原生子步轨迹完全一致。', '',
        f'核验{len(identity)}个原文件未变，双日志已按每条记录的偏移与哈希独立重读。首轮快照类型错误及源代码已归档，修正为读取原始哈希校验二进制快照后重跑通过。', '',
        '本实现位于独立实验目录，尚未接管当前推理入口。旧训练入口不支持新配方；元数据检查不能代替真实标签重放。接入前需按RELABEL_PLAN.md审查现有数据覆盖、重建新执行规则下的标签与监督区间，再决定单因素训练与14起点模型验证。', '',
        '局限：未验证接近速度或防穿刺；没有组织接触力模型；超出2 μm穿入的初态会明确拒绝；有限局部搜索不证明全局精度下限。未增加注意力模块。'])
    (OUT / 'RESULTS.md').write_text('\n'.join(text) + '\n')
    (OUT / 'WORK_PLAN.md').write_text('# 表面目标修复计划\n\n- [x] 原后端24状态复现：18例零增量改写未完成目标。\n- [x] 隔离执行适配器、表面教师、独立语义与标签元数据检查。\n- [x] 7项回归检查、4个既有状态离线教师闭环、24次贴表运动中零动作精确重放验证通过。\n- [x] 原文件身份和双TEST_LOG.md追加/独立重读核验；报告与后续重标计划已保存。\n\n训练/采集/模型切换均未进行；新模型14起点验证未进行。剩余风险和下一步见RESULTS.md与RELABEL_PLAN.md。\n')
    save('STATUS.json', summary)
    print(json.dumps(dict(status=summary['status'], frozen_files=len(identity), logs=receipt, teacher_cases=4), ensure_ascii=False))


if __name__ == '__main__':
    try:
        main()
    except BaseException as e:
        log('finalization_failed', dict(status='failed', error=repr(e), traceback=traceback.format_exc()))
        raise
