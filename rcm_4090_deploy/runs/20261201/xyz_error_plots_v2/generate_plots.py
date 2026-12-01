"""Plot existing Cartesian tip errors without running a policy or simulator."""

import argparse
import csv
import datetime as dt
import hashlib
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np


ROOT = Path(__file__).resolve().parents[3]
NEARFIELD = ROOT / "runs/20261201/policy_braking_host_v2/nearfield"
FULL = ROOT / "runs/20261128/xz_oscillation_v5/full_start"
MODELS = ("high_speed_original", "high_speed_candidate")
LABELS = {"high_speed_original": "原数据对照", "high_speed_candidate": "高速补充数据候选"}
COLORS = {"high_speed_original": "#2463A6", "high_speed_candidate": "#D56B24"}
TARGETS = ("G00", "G04", "G06")


def read_json(path):
    return json.loads(path.read_bytes())


def dump(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_run(folder, group, model):
    summary_path = folder / "summary.json"
    summary = read_json(summary_path)
    job = summary["job"]
    assert summary.get("status") == "completed", folder
    source = folder / "cycles.jsonl"
    before = source.stat()
    records = [json.loads(line) for line in source.read_bytes().splitlines() if line.strip()]
    after = source.stat()
    assert (before.st_size, before.st_mtime_ns) == (after.st_size, after.st_mtime_ns)
    target = np.asarray(job.get("target_world_mm", records[0]["pre"].get("target_world_mm")), dtype=np.float64)
    assert target.shape == (3,)
    first = records[0]
    t0 = first.get("time_before_s", first["pre"].get("time_s"))
    assert t0 is not None
    times = [0.0]
    errors = [(np.asarray(first["pre"]["needle_site_world_mm"]) - target) * 1000.0]
    logged = [first["pre"]["true_error_um"]]
    max_vector_difference = 0.0
    for index, record in enumerate(records, 1):
        assert record["cycle"] == index
        post = record["post"]
        if "target_world_mm" in post:
            np.testing.assert_allclose(post["target_world_mm"], target, rtol=0, atol=1e-10)
        vector = (np.asarray(post["needle_site_world_mm"]) - target) * 1000.0
        if "true_error_xyz_um" in post:
            max_vector_difference = max(max_vector_difference, float(np.max(np.abs(vector - post["true_error_xyz_um"]))))
        errors.append(vector)
        logged.append(post["true_error_um"])
        times.append(record.get("time_after_s", post.get("time_s")) - t0)
    error = np.asarray(errors)
    time = np.asarray(times)
    assert np.isfinite(error).all() and np.isfinite(time).all()
    np.testing.assert_allclose(np.diff(time), 0.05, rtol=0, atol=1e-8)
    norm = np.linalg.norm(error, axis=1)
    np.testing.assert_allclose(norm, logged, rtol=0, atol=1e-6)
    assert max_vector_difference < 1e-6
    assert len(records) == summary["metrics"]["completed_cycles"]
    np.testing.assert_allclose(norm[-1], summary["metrics"]["endpoint_um"], rtol=0, atol=1e-6)
    np.testing.assert_allclose(np.max(norm[-200:]), summary["metrics"]["last200_max_post_error_um"], rtol=0, atol=1e-6)
    return dict(group=group, model=model, target=job["target_id"], seed=job["seed"], job=job["id"],
                time=time, error=error, norm=norm, summary=summary,
                source=str(source.relative_to(ROOT)), source_sha256=digest(source),
                summary_sha256=digest(summary_path),
                max_norm_readback_difference_um=float(np.max(np.abs(norm - logged))),
                max_vector_readback_difference_um=max_vector_difference)


def stats(run):
    error = run["error"]
    tail = error[-200:]
    return {k: v for k, v in run.items() if k not in {"time", "error", "norm", "summary"}} | {
        "checkpoint": run["summary"].get("model_path"),
        "checkpoint_sha256": run["summary"].get("model_checkpoint_sha256"),
        "cycles": len(error) - 1,
        "axis_order": ["X", "Y", "Z"],
        "endpoint_signed_xyz_um": error[-1].tolist(),
        "endpoint_3d_um": float(run["norm"][-1]),
        "last200_axis_rmse_um": np.sqrt(np.mean(tail ** 2, axis=0)).tolist(),
        "last200_axis_mae_um": np.mean(np.abs(tail), axis=0).tolist(),
        "last200_axis_max_abs_um": np.max(np.abs(tail), axis=0).tolist(),
        "last200_axis_peak_to_peak_um": np.ptp(tail, axis=0).tolist(),
        "last200_max_3d_um": float(np.max(run["norm"][-200:])),
        "last200_3d_le20um": bool(np.max(run["norm"][-200:]) <= 20),
    }


def style(ax):
    ax.axhline(0, color="#555D66", linewidth=0.7, zorder=0)
    ax.grid(True, alpha=0.22, linewidth=0.6)
    ax.spines[["top", "right"]].set_visible(False)
    ax.ticklabel_format(axis="y", style="plain", useOffset=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    out = args.output_dir.resolve()
    assert out == Path(__file__).resolve().parent
    assert not (out / "summary.json").exists(), "Use a new versioned destination"
    timestamp = dt.datetime.now().astimezone().isoformat()
    card = dict(purpose="Existing-trajectory XYZ error plots", mode="offline plotting only",
                hypothesis="Visualize signed per-axis errors and terminal oscillations; no model improvement hypothesis tested",
                change="Plot and summarize existing samples only",
                datasets="Six matched nearfield episodes and twenty existing full-start development episodes",
                training_budget=0, closed_loop_budget=0, evaluation_tier="no new evaluation; historical development evidence",
                baseline="high_speed_original; paired high_speed_candidate",
                checkpoints="Taken from each immutable summary and recorded in summary.json",
                seed=1926112701, full_start_seeds=[1926112701, 1926112702],
                gates=["Complete episode counts", "Recomputed XYZ/norm equals logged values within 1e-6 um",
                       "50ms sample timing", "Summary endpoint and last200 agree", "Source hashes unchanged"],
                budget="CPU-only I/O and Matplotlib; no training, rendering, policy or simulation execution",
                definition="error_xyz_um = (needle_site_world_mm - target_world_mm) * 1000",
                frame="MuJoCo world XYZ, not ABC motor axes or OCT observation coordinates",
                output_dir=str(out), created_at=timestamp)
    dump(out / "plot_card.json", card)
    font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({"font.family": font_manager.FontProperties(fname=font).get_name(),
                         "font.size": 10, "axes.unicode_minus": False,
                         "savefig.facecolor": "white", "svg.fonttype": "none"})
    runs = []
    for target in TARGETS:
        for model in MODELS:
            folder = NEARFIELD / model / "dit/tasks" / f"{target}_s1926112701"
            runs.append(read_run(folder, "matched_nearfield", model))
    full = [read_run(folder, "full_start_development", "full_start_historical")
            for folder in sorted((FULL / "tasks").iterdir()) if folder.is_dir()]
    assert len(full) == 20
    assert {r["job"] for r in full} == {f"G{i:02d}_s{seed}" for i in range(10) for seed in [1926112701, 1926112702]}
    assert all(len(r["time"]) == 241 for r in runs)
    assert all(len(r["time"]) == 1601 for r in full)
    for target in TARGETS:
        pair = [r for r in runs if r["target"] == target]
        np.testing.assert_allclose(pair[0]["error"][0], pair[1]["error"][0], rtol=0, atol=1e-7)
    generated = []

    def save(fig, name, footer):
        fig.text(0.015, 0.015, footer, fontsize=9, color="#4E5966", va="bottom")
        for extension in ("png", "svg"):
            path = out / f"{name}.{extension}"
            fig.savefig(path, dpi=180, bbox_inches="tight")
            generated.append(path.name)
        plt.close(fig)

    fig, axes = plt.subplots(3, 3, figsize=(15, 10), sharex=True, layout=None)
    fig.suptitle("最近完成闭环：X / Y / Z 有符号误差", fontsize=19, weight="bold")
    for col, target in enumerate(TARGETS):
        pair = [r for r in runs if r["target"] == target]
        for axis in range(3):
            ax = axes[axis, col]
            for run in pair:
                ax.plot(run["time"], run["error"][:, axis], label=LABELS[run["model"]],
                        color=COLORS[run["model"]], lw=1.2, alpha=0.92)
            style(ax)
            ax.set_ylabel(f"{'XYZ'[axis]} 误差 (μm)")
            if axis == 0:
                ax.set_title(f"{target} · seed 1926112701", fontsize=12)
            if axis == 2:
                ax.set_xlabel("近场分叉后时间 (s)")
    axes[0, 0].legend(loc="best", fontsize=9)
    fig.subplots_adjust(left=0.075, right=0.985, bottom=0.12, top=0.90, hspace=0.38, wspace=0.27)
    save(fig, "xyz_error_overview", "误差 = 实际针尖 − 目标；世界坐标；0–12 s，50 ms/拍，无平滑。来源：policy_braking_host_v2；不是 terminal_braking_v3 新模型结果。")

    for axis, axis_name in enumerate("XYZ"):
        fig, axes = plt.subplots(2, 3, figsize=(15, 7), layout=None)
        fig.suptitle(f"{axis_name} 轴误差：完整近场过程与最后 2 秒", fontsize=18, weight="bold")
        for col, target in enumerate(TARGETS):
            for row in range(2):
                ax = axes[row, col]
                for run in [r for r in runs if r["target"] == target]:
                    use = np.ones(len(run["time"]), dtype=bool) if row == 0 else run["time"] >= run["time"][-1] - 2 - 1e-8
                    ax.plot(run["time"][use], run["error"][use, axis],
                            color=COLORS[run["model"]], label=LABELS[run["model"]],
                            lw=1.2, marker="." if row else None, ms=3)
                style(ax)
                ax.set_title(f"{target} · {'完整过程' if row == 0 else '末段放大（逐点）'}")
                ax.set_xlabel("近场分叉后时间 (s)")
                ax.set_ylabel(f"{axis_name} 误差 (μm)")
        axes[0, 0].legend(fontsize=9)
        fig.subplots_adjust(left=0.075, right=0.985, bottom=0.14, top=0.87, hspace=0.46, wspace=0.27)
        save(fig, f"{axis_name.lower()}_axis_error", "两模型使用相同目标、种子与起始状态。末段使用独立纵轴，细小振荡按原始 50 ms 采样显示；未插值、未滤波。仿真开发结果。")

    fig, axes = plt.subplots(3, 2, figsize=(13, 10), layout=None)
    fig.suptitle("G04 三轴误差对照：末段 X / Z 振荡", fontsize=18, weight="bold")
    pair = [r for r in runs if r["target"] == "G04"]
    for axis in range(3):
        for col in range(2):
            ax = axes[axis, col]
            for run in pair:
                use = np.ones(len(run["time"]), dtype=bool) if col == 0 else run["time"] >= 10 - 1e-8
                ax.plot(run["time"][use], run["error"][use, axis], label=LABELS[run["model"]],
                        color=COLORS[run["model"]], lw=1.2, marker="." if col else None, ms=3.5)
            style(ax)
            ax.set_ylabel(f"{'XYZ'[axis]} 误差 (μm)")
            ax.set_title("完整近场过程" if col == 0 else "最后 2 秒 · 原始采样点")
            if axis == 2:
                ax.set_xlabel("近场分叉后时间 (s)")
    axes[0, 0].legend(fontsize=9)
    text = []
    for run in pair:
        p = np.ptp(run["error"][-200:], axis=0)
        text.append(f"{LABELS[run['model']]}：末 200 拍 X/Y/Z 峰峰值 = {p[0]:.3f} / {p[1]:.3f} / {p[2]:.3f} μm")
    fig.subplots_adjust(left=0.075, right=0.985, bottom=0.14, top=0.91, hspace=0.40, wspace=0.25)
    save(fig, "g04_xyz_error_detail", "\n".join(text) + "\n各轴误差以针尖−目标定义；0 代表该轴到达目标，不代表表面安全或物理接触。")

    fig, axes = plt.subplots(3, 2, figsize=(14, 10), layout=None)
    fig.suptitle("既有完整起点开发测试：20 回合三轴误差", fontsize=18, weight="bold")
    cmap = plt.get_cmap("tab10")
    for run in full:
        failed = np.max(run["norm"][-200:]) > 20
        color = "#C12430" if failed else cmap(int(run["target"][1:]))
        for axis in range(3):
            axes[axis, 0].plot(run["time"], run["error"][:, axis], color=color, lw=1.7 if failed else 0.75, alpha=1 if failed else 0.45)
            use = np.arange(len(run["time"])) >= len(run["time"]) - 200
            label = "G02 / seed 1926112702（未达标）" if failed else None
            axes[axis, 1].plot(run["time"][use], run["error"][use, axis], color=color, lw=1.7 if failed else 0.75, alpha=1 if failed else 0.45, label=label)
    for axis in range(3):
        for col in range(2):
            ax = axes[axis, col]
            style(ax)
            ax.set_ylabel(f"{'XYZ'[axis]} 误差 (μm)")
            ax.set_title("从零起点完整过程 · 1600 拍" if col == 0 else "最后 200 拍 · 含未达标回合")
            if axis == 2:
                ax.set_xlabel("从零起点时间 (s)")
    axes[0, 1].legend(fontsize=8)
    fig.subplots_adjust(left=0.085, right=0.985, bottom=0.12, top=0.91, hspace=0.40, wspace=0.28)
    save(fig, "full_start_20_xyz_errors", "历史 full_start：10 目标×2 种子，最后 200 拍三维误差≤20 μm 为 19/20；所有回合均绘制。不是 v3 新模型或 120 μm 切换复测。")

    with (out / "xyz_error_samples.csv").open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["group", "model", "target", "seed", "cycle", "elapsed_s", "error_x_um", "error_y_um", "error_z_um", "error_3d_um"])
        for run in runs + full:
            for index, (time, error, norm) in enumerate(zip(run["time"], run["error"], run["norm"])):
                writer.writerow([run["group"], run["model"], run["target"], run["seed"], index, time, *error.tolist(), norm])
    report = dict(status="passed", created_at=timestamp, definition=card["definition"], frame=card["frame"],
                  nearfield_runs=[stats(r) for r in runs], full_start_runs=[stats(r) for r in full],
                  full_start_pass20=sum(np.max(r["norm"][-200:]) <= 20 for r in full).item(),
                  figures=generated, source_status="All completed existing trajectories; no new evaluations",
                  latest_v3="Offline gate failed; no v3 learned-policy XYZ closed-loop trace exists",
                  device="CPU for small NumPy summaries and Matplotlib; no tensor training/inference")
    dump(out / "summary.json", report)
    dump(out / "verification.json", {"status": "passed", "episodes": len(runs) + len(full),
         "nearfield_cycles": 1440, "full_start_cycles": 32000,
         "csv_rows_including_initial_samples": sum(len(r["time"]) for r in runs + full),
         "max_norm_readback_difference_um": max(r["max_norm_readback_difference_um"] for r in runs + full),
         "max_vector_readback_difference_um": max(r["max_vector_readback_difference_um"] for r in runs + full),
         "no_source_rewrites": True, "new_policy_or_simulator_executions": 0})
    (out / "README.md").write_text("# XYZ 误差图\n\n"
        "误差定义：e = (实际针尖世界坐标 − 目标世界坐标) × 1000，单位 μm。X/Y/Z 是世界坐标轴，不是 A/B/C 运动轴，也不是 OCT 观测误差。\n\n"
        "`xyz_error_overview.png` 是最近已完成的 G00/G04/G06 两模型近场对照；`x_axis_error.png`、`y_axis_error.png`、`z_axis_error.png` 含完整过程和最后2秒逐点图；`g04_xyz_error_detail.png` 专门展示振荡。各图均有 SVG。\n\n"
        "`full_start_20_xyz_errors.png` 单独展示历史 full_start 的20个回合，不与不同协议拼接。所有曲线保留原始采样点，无平滑/滤波；近场时间从分叉起点归零，原始步长50 ms。csv含每回合初始点及所有post点，统计末200拍仅取post点。\n\n"
        "最新 terminal_braking_v3 因离线门禁失败未做闭环，故没有该模型的实际XYZ轨迹。教师轨迹没有冒充学习策略结果。此任务仅做既有数据可视化，不训练、不启动评估、不改原始实验。\n\n"
        "来源、模型身份、种子、各轴末段RMSE/峰峰值和数值验收见 summary.json、verification.json。全部为仿真开发证据，坐标误差合格不代表物理接触或不穿膜。\n")
    artifacts = [dict(path=str(p.relative_to(out)), bytes=p.stat().st_size, sha256=digest(p))
                 for p in sorted(out.iterdir()) if p.is_file() and p.name != "artifact_manifest.json"]
    dump(out / "artifact_manifest.json", {"files": artifacts})
    event = dict(time=timestamp, experiment="xyz_error_plots_v2", stage="existing_trajectory_xyz_visualization_completed",
                 command=[".venv/bin/python", "-B", str(Path(__file__).relative_to(ROOT)), "--output-dir", str(out.relative_to(ROOT))],
                 result=dict(status="passed", nearfield_episodes=6, full_start_episodes=20, png_figures=6, svg_figures=6,
                             csv_samples=report["nearfield_runs"][0]["cycles"] * 6 + 32000 + 26,
                             full_start_pass20=report["full_start_pass20"], new_training_steps=0, new_closed_loop_cycles=0,
                             baseline="high_speed_original", candidate="high_speed_candidate", seed=1926112701,
                             full_start_seeds=[1926112701, 1926112702],
                             model_and_source_fingerprints="summary.json", device="CPU: small plotting/I/O workload"),
                 output=str(out))
    line = "\n- " + json.dumps(event, ensure_ascii=False) + "\n"
    for log in [ROOT / "TEST_LOG.md", out / "TEST_LOG.md"]:
        with log.open("a") as handle:
            handle.write(line)
    print(json.dumps(dict(status="passed", output_dir=str(out), figures=generated,
                         g04=[stats(r) for r in pair],
                         verification=read_json(out / "verification.json")), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
