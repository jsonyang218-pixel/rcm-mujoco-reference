"""Plot recorded ABC task-state errors relative to frozen goal states."""

import argparse
import csv
import datetime
import hashlib
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np


ROOT = Path(__file__).resolve().parents[3]
NEAR = ROOT / "runs/20261201/policy_braking_host_v2/nearfield"
FULL = ROOT / "runs/20261128/xz_oscillation_v5/full_start"
PLAN = ROOT / "runs/20261127/dit_v3_generalization_v1/frozen_plan.json"
MODELS = ("high_speed_original", "high_speed_candidate")
LABELS = ("原数据对照", "高速补充数据候选")
COLORS = ("#2463A6", "#D56B24")
UNITS = ("°", "°", "μm")


def load(path):
    return json.loads(path.read_bytes())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save_json(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False) + "\n")


def read_run(folder, model, targets):
    summary_path = folder / "summary.json"
    summary = load(summary_path)
    assert summary["status"] == "completed"
    job = summary["job"]
    target = targets[job["target_id"]]
    np.testing.assert_allclose(job["target_robot_mm"], target["target_robot_mm"], atol=1e-12, rtol=0)
    goal_si = np.asarray(target["goal_state_si"])
    if "goal_state_si" in job:
        np.testing.assert_allclose(job["goal_state_si"], goal_si, atol=1e-14, rtol=0)
    goal_native = goal_si * [180 / np.pi, 180 / np.pi, 1000]
    path = folder / "cycles.jsonl"
    before = path.stat()
    data = path.read_bytes()
    after = path.stat()
    assert (before.st_size, before.st_mtime_ns) == (after.st_size, after.st_mtime_ns)
    rows = [json.loads(line) for line in data.splitlines() if line.strip()]
    assert len(rows) == summary["metrics"]["completed_cycles"]
    first = rows[0]
    t0 = first.get("time_before_s", first["pre"].get("time_s"))
    states = [first["pre"]["state_deg_deg_mm"]]
    times = [0.0]
    for index, row in enumerate(rows, 1):
        assert row["cycle"] == index
        states.append(row["post"]["state_deg_deg_mm"])
        times.append(row.get("time_after_s", row["post"].get("time_s")) - t0)
    states = np.asarray(states)
    times = np.asarray(times)
    errors = (states - goal_native) * [1, 1, 1000]
    assert np.isfinite(errors).all()
    np.testing.assert_allclose(np.diff(times), 0.05, atol=1e-8, rtol=0)
    # Independently reverse unit conversion and recover the logged task states.
    np.testing.assert_allclose(errors / [1, 1, 1000] + goal_native, states, atol=1e-12, rtol=0)
    return dict(model=model, job=job["id"], target=job["target_id"], seed=job["seed"],
                goal_si=goal_si.tolist(), goal_deg_deg_mm=goal_native.tolist(),
                time=times, state=states, error=errors, summary=summary,
                source=str(path.relative_to(ROOT)), source_sha256=hashlib.sha256(data).hexdigest(),
                summary_source=str(summary_path.relative_to(ROOT)), summary_sha256=sha(summary_path))


def metrics(run):
    tail = run["error"][-200:]
    return {k: v for k, v in run.items() if k not in {"time", "state", "error", "summary"}} | dict(
        units=["degree", "degree", "micrometer"], cycles=len(run["time"]) - 1,
        endpoint_error_A_deg_B_deg_C_um=run["error"][-1].tolist(),
        last200_rmse_A_deg_B_deg_C_um=np.sqrt(np.mean(tail ** 2, axis=0)).tolist(),
        last200_max_abs_A_deg_B_deg_C_um=np.max(np.abs(tail), axis=0).tolist(),
        last200_peak_to_peak_A_deg_B_deg_C_um=np.ptp(tail, axis=0).tolist(),
        checkpoint=run["summary"].get("model_path"),
        checkpoint_sha256=run["summary"].get("model_checkpoint_sha256"),
        far_checkpoint_sha256=run["summary"].get("far_checkpoint_sha256"))


def decorate(ax, axis):
    ax.axhline(0, color="#626A73", lw=0.7, zorder=0)
    ax.grid(alpha=0.2)
    ax.spines[["top", "right"]].set_visible(False)
    ax.ticklabel_format(axis="y", style="plain", useOffset=False)
    ax.set_ylabel(f"{'ABC'[axis]} 误差 ({UNITS[axis]})")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    out = args.output_dir.resolve()
    assert out == Path(__file__).resolve().parent
    assert not (out / "summary.json").exists(), "Choose a new versioned output directory"
    plan_hash = sha(PLAN)
    targets = {t["id"]: t for t in load(PLAN)["targets"]}
    card = dict(purpose="Plot existing ABC goal-state error", mode="Offline visualization; no experiment launch",
                hypothesis="Not applicable: descriptive visualization of recorded states",
                change="Only plots and CSV derived from completed trajectories",
                baseline=MODELS[0], candidate=MODELS[1], dataset="Six matched nearfield plus twenty historical full-start episodes",
                checkpoints="Recorded in each summary.json, identities retained in output summary.json",
                tier="Historical development evidence; no new evaluation", nearfield_seed=1926112701,
                full_start_seeds=[1926112701, 1926112702], training_steps=0, new_closed_loop_cycles=0,
                budget="CPU NumPy/Matplotlib I/O only", output_dir=str(out),
                goal_plan=str(PLAN.relative_to(ROOT)), goal_plan_sha256=plan_hash,
                definition="eA_deg=A_actual_deg-rad2deg(A_goal); eB_deg=B_actual_deg-rad2deg(B_goal); eC_um=(C_actual_mm-1000*C_goal_m)*1000",
                gates=["Target IDs and robot coordinates match frozen plan", "Nearfield goal SI matches frozen target",
                       "Recorded cycles complete and sequential", "Finite errors and 50ms timing", "Unit-conversion round trip", "Source SHA256 unchanged"],
                limitations="Task state relative to fixed final goal; not per-tick motor command tracking error or XYZ tip error. No new v3 closed loop exists.")
    save_json(out / "plot_card.json", card)
    font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({"font.family": font_manager.FontProperties(fname=font).get_name(), "axes.unicode_minus": False,
                         "font.size": 10, "svg.fonttype": "none", "savefig.facecolor": "white"})
    runs = [read_run(NEAR / m / "dit/tasks" / f"{t}_s1926112701", m, targets)
            for t in ("G00", "G04", "G06") for m in MODELS]
    full = [read_run(p, "historical_full_start", targets) for p in sorted((FULL / "tasks").iterdir()) if p.is_dir()]
    assert len(full) == 20 and all(len(r["time"]) == 1601 for r in full)
    assert len(runs) == 6 and all(len(r["time"]) == 241 for r in runs)
    assert {r["job"] for r in full} == {f"G{i:02d}_s{s}" for i in range(10) for s in [1926112701, 1926112702]}
    for t in ("G00", "G04", "G06"):
        a, b = [r for r in runs if r["target"] == t]
        np.testing.assert_array_equal(a["state"][0], b["state"][0])
    figures = []

    def finish(fig, name, footer):
        fig.subplots_adjust(left=0.085, right=0.985, bottom=0.14, top=0.90, hspace=0.42, wspace=0.30)
        fig.text(0.02, 0.02, footer, fontsize=9, color="#4E5966", va="bottom")
        for suffix in ("png", "svg"):
            p = out / f"{name}.{suffix}"
            fig.savefig(p, dpi=180, bbox_inches="tight")
            figures.append(p.name)
        plt.close(fig)

    def lines(ax, target, axis, zoom):
        for index, model in enumerate(MODELS):
            run = next(r for r in runs if r["target"] == target and r["model"] == model)
            use = run["time"] >= 10 - 1e-8 if zoom else np.ones(len(run["time"]), dtype=bool)
            ax.plot(run["time"][use], run["error"][use, axis], color=COLORS[index], label=LABELS[index],
                    lw=1.2, marker="." if zoom else None, ms=3.2)
        decorate(ax, axis)

    fig, axes = plt.subplots(3, 3, figsize=(15, 10))
    fig.suptitle("A / B / C 轴目标状态误差：最近完成的近场闭环", fontsize=18, weight="bold")
    for column, target in enumerate(("G00", "G04", "G06")):
        for axis in range(3):
            ax = axes[axis, column]
            lines(ax, target, axis, False)
            if axis == 0:
                ax.set_title(f"{target} · seed 1926112701")
            if axis == 2:
                ax.set_xlabel("近场分叉后时间 (s)")
    axes[0, 0].legend(fontsize=9)
    finish(fig, "abc_error_overview", "误差 = 实际任务轴状态 − 冻结目标状态；A/B：度，C：微米。不同单位不相加。\n来源：policy_braking_host_v2，50 ms/拍，无平滑；不是 terminal_braking_v3 新模型结果。")

    for axis in range(3):
        fig, axes = plt.subplots(2, 3, figsize=(15, 7))
        fig.suptitle(f"{'ABC'[axis]} 轴误差：完整近场过程与最后 2 秒", fontsize=18, weight="bold")
        for column, target in enumerate(("G00", "G04", "G06")):
            for row in range(2):
                ax = axes[row, column]
                lines(ax, target, axis, bool(row))
                ax.set_title(f"{target} · {'最后 2 秒（逐点）' if row else '完整近场过程'}")
                ax.set_xlabel("近场分叉后时间 (s)")
        axes[0, 0].legend(fontsize=9)
        finish(fig, f"{'abc'[axis]}_axis_error", "以最终目标 ABC 状态为参照；误差为零表示该任务轴到达目标。末段使用独立纵轴。\n恒定误差表示该轴保留偏差；不是编码器精度或电机命令跟踪误差。")

    fig, axes = plt.subplots(3, 2, figsize=(13, 10))
    fig.suptitle("G04：A / B / C 误差及末段振荡", fontsize=18, weight="bold")
    for axis in range(3):
        for col in range(2):
            ax = axes[axis, col]
            lines(ax, "G04", axis, bool(col))
            ax.set_title("最后 2 秒 · 原始采样点" if col else "完整近场过程")
            if axis == 2:
                ax.set_xlabel("近场分叉后时间 (s)")
    axes[0, 0].legend(fontsize=9)
    finish(fig, "g04_abc_error_detail", "A/B 单位为度，C 单位为微米；零线是最终目标，不是每拍电机指令。\n原始实际状态逐点绘制：A/B 停止变化不等于误差为零；C 仍有末段振荡。")

    fig, axes = plt.subplots(3, 2, figsize=(14, 10))
    fig.suptitle("历史完整起点开发测试：20 回合 A / B / C 误差", fontsize=18, weight="bold")
    for run in full:
        failed = not run["summary"]["metrics"]["strict20um_pass"]
        color = "#C12430" if failed else plt.get_cmap("tab10")(int(run["target"][1:]))
        for axis in range(3):
            for col in range(2):
                use = np.arange(len(run["time"])) >= len(run["time"]) - 200 if col else np.ones(len(run["time"]), dtype=bool)
                axes[axis, col].plot(run["time"][use], run["error"][use, axis], color=color,
                                    lw=1.6 if failed else 0.7, alpha=1 if failed else 0.45,
                                    label="G02 / seed 1926112702（XYZ 未达标）" if failed else None)
    for axis in range(3):
        for col in range(2):
            ax = axes[axis, col]
            decorate(ax, axis)
            ax.set_title("最后 200 拍 · 含未达标回合" if col else "完整零起点过程 · 1600 拍")
            if axis == 2:
                ax.set_xlabel("从零起点时间 (s)")
    axes[0, 1].legend(fontsize=8)
    finish(fig, "full_start_20_abc_errors", "历史 full_start：10 目标 × 2 种子，全部回合保留；不同目标分别减去各自冻结 ABC 目标。\n原 XYZ 末200拍≤20 μm 为19/20，红色仅沿用该 XYZ 判定；没有设定新的 ABC 成功阈值。")

    with (out / "abc_error_samples.csv").open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["group", "model", "target", "seed", "cycle", "elapsed_s", "actual_A_deg", "actual_B_deg", "actual_C_mm", "goal_A_deg", "goal_B_deg", "goal_C_mm", "error_A_deg", "error_B_deg", "error_C_um"])
        for run in runs + full:
            for index, (time, state, error) in enumerate(zip(run["time"], run["state"], run["error"])):
                writer.writerow(["nearfield" if run["model"] in MODELS else "historical_full_start",
                                 run["model"], run["target"], run["seed"], index, time, *state.tolist(), *run["goal_deg_deg_mm"], *error.tolist()])
    all_runs = runs + full
    for run in all_runs:
        assert sha(ROOT / run["source"]) == run["source_sha256"]
        assert sha(ROOT / run["summary_source"]) == run["summary_sha256"]
    assert sha(PLAN) == plan_hash
    save_json(out / "summary.json", dict(status="passed", definition=card["definition"], units=["degree", "degree", "micrometer"],
              goal_plan=card["goal_plan"], goal_plan_sha256=plan_hash, nearfield=[metrics(r) for r in runs],
              full_start=[metrics(r) for r in full], figures=figures,
              scope="Historical trajectories; no v3 learned-policy closed-loop data; final-goal state error, not command tracking error"))
    save_json(out / "verification.json", dict(status="passed", episodes=26, csv_samples=sum(len(r["time"]) for r in all_runs),
              nearfield_cycles=1440, historical_full_start_cycles=32000, target_plan_matches=True,
              goal_si_matches=True, unit_conversion_roundtrip_passed=True, timing_50ms_passed=True,
              sources_unchanged=True, new_training_steps=0, new_closed_loop_cycles=0,
              computation_device="CPU: small plotting and file I/O workload"))
    (out / "README.md").write_text("# ABC 目标状态误差图\n\n"
        "沿用 XYZ 图的同一组6条近场对照轨迹和20条历史完整起点轨迹。误差是实际任务状态减冻结目标状态，A/B 单位为度，C 单位为微米。任务坐标与日志 state_deg_deg_mm 相同，目标来自 frozen_plan.json 的 goal_state_si，按 rad→deg、m→mm/μm 转换。不是每拍电机指令跟踪误差，不将ABC混合单位取范数，也不把角度直接当微米。\n\n"
        "A/B恒定偏差不代表停稳失败，也不代表该轴误差为零。目标状态分支沿用冻结计划，未重做逆解。全部逐点无平滑，近场横轴从分叉起点归零。末200拍统计仅含post点；CSV另含初始点。\n\n"
        "最新 terminal_braking_v3 未通过离线门，未生成其新模型闭环数据。此处没有启动训练、仿真或新评估；仅CPU处理既有轨迹。历史XYZ判定只作原有标签，未新增ABC成功阈值。所有图为仿真开发证据。\n\n"
        "abc_error_overview.png 为总览；a_axis_error.png、b_axis_error.png、c_axis_error.png 含完整及末段放大；g04_abc_error_detail.png 为重点振荡图；full_start_20_abc_errors.png 为20回合历史图。均附SVG，原数据与指标见CSV和summary.json。\n")
    event = dict(time=datetime.datetime.now().astimezone().isoformat(), experiment="abc_error_plots_v1",
                 stage="existing_trajectory_abc_visualization_completed",
                 command=[".venv/bin/python", "-B", str(Path(__file__).relative_to(ROOT)), "--output-dir", str(out.relative_to(ROOT))],
                 result=load(out / "verification.json") | dict(png_figures=6, svg_figures=6, baseline=MODELS[0], candidate=MODELS[1],
                 seed=1926112701, historical_full_start_seeds=[1926112701, 1926112702], provenance="summary.json"), output=str(out))
    line = "\n- " + json.dumps(event, ensure_ascii=False) + "\n"
    for path in (ROOT / "TEST_LOG.md", out / "TEST_LOG.md"):
        with path.open("a") as handle:
            handle.write(line)
    save_json(out / "artifact_manifest.json", dict(files=[dict(path=p.name, bytes=p.stat().st_size, sha256=sha(p))
              for p in sorted(out.iterdir()) if p.is_file() and p.name != "artifact_manifest.json"]))
    print(json.dumps(dict(status="passed", output_dir=str(out), figures=figures,
                         g04=[metrics(r) for r in runs if r["target"] == "G04"]), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
