#!/usr/bin/env python3
"""Generate G3 report summary CSV (with Wilson 95% CI) and publication-quality PNG figures
from real C++ benchmark, replay fixture, and closed-loop evaluation data.
"""

import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
OUT_DIR = ROOT / "results" / "g3-release"
FIG_DIR = OUT_DIR / "figures"
EVAL_JSON = ROOT / "ros2_ws" / "src" / "capstone_planning" / "models" / "planning_cost_evaluation.json"
BENCH_CSV = OUT_DIR / "benchmark_scenarios.csv"
REPLAY_CSV = OUT_DIR / "replay_fixture_comparison.csv"


def wilson_ci(p: float, n: int, z: float = 1.959963984540054) -> tuple[float, float]:
    denom = 1.0 + z * z / n
    center = (p + z * z / (2.0 * n)) / denom
    half = z * math.sqrt((p * (1.0 - p) + z * z / (4.0 * n)) / n) / denom
    return max(0.0, center - half), min(1.0, center + half)


def write_closed_loop_csv(ev: dict) -> None:
    n = int(ev["queries"])
    out = OUT_DIR / "closed_loop_summary.csv"
    fields = [
        "method", "episodes", "queries", "paired_completed",
        "planning_success", "planning_success_ci_lo", "planning_success_ci_hi",
        "arrival_rate", "arrival_rate_ci_lo", "arrival_rate_ci_hi",
        "travel_time_s", "wait_time_s", "path_length_m",
        "planning_ms_p50", "planning_ms_p95", "expanded_mean",
        "travel_time_diff_to_A_s", "travel_time_diff_ci_lo", "travel_time_diff_ci_hi",
        "wait_time_diff_to_A_s", "wait_time_diff_ci_lo", "wait_time_diff_ci_hi",
    ]
    with out.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for name, m in ev["methods"].items():
            ps_lo, ps_hi = wilson_ci(m["planning_success"], n)
            ar_lo, ar_hi = wilson_ci(m["arrival_rate"], n)
            dt = m["travel_time_diff_to_A_s"]
            dw = m["wait_time_diff_to_A_s"]
            w.writerow({
                "method": name,
                "episodes": ev["episodes"],
                "queries": n,
                "paired_completed": ev["paired_completed"],
                "planning_success": f"{m['planning_success']:.4f}",
                "planning_success_ci_lo": f"{ps_lo:.4f}",
                "planning_success_ci_hi": f"{ps_hi:.4f}",
                "arrival_rate": f"{m['arrival_rate']:.4f}",
                "arrival_rate_ci_lo": f"{ar_lo:.4f}",
                "arrival_rate_ci_hi": f"{ar_hi:.4f}",
                "travel_time_s": f"{m['travel_time_s']:.3f}",
                "wait_time_s": f"{m['wait_time_s']:.3f}",
                "path_length_m": f"{m['path_length_m']:.3f}",
                "planning_ms_p50": f"{m['planning_ms_p50']:.3f}",
                "planning_ms_p95": f"{m['planning_ms_p95']:.3f}",
                "expanded_mean": f"{m['expanded_mean']:.1f}",
                "travel_time_diff_to_A_s": f"{dt[0]:.4f}",
                "travel_time_diff_ci_lo": f"{dt[1]:.4f}",
                "travel_time_diff_ci_hi": f"{dt[2]:.4f}",
                "wait_time_diff_to_A_s": f"{dw[0]:.4f}",
                "wait_time_diff_ci_lo": f"{dw[1]:.4f}",
                "wait_time_diff_ci_hi": f"{dw[2]:.4f}",
            })
    print(f"Wrote {out}")


def plot_benchmark() -> None:
    if not BENCH_CSV.is_file():
        return
    with BENCH_CSV.open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    scenarios = list(dict.fromkeys(r["scenario"] for r in rows))
    by_sm = {(r["scenario"], r["method"]): r for r in rows}

    x = np.arange(len(scenarios))
    w = 0.36
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7.5), sharex=True)

    a_p50 = [float(by_sm[(s, "classical")]["total_ms_p50"]) for s in scenarios]
    a_p99 = [float(by_sm[(s, "classical")]["total_ms_p99"]) for s in scenarios]
    b_p50 = [float(by_sm[(s, "learned")]["total_ms_p50"]) for s in scenarios]
    b_p99 = [float(by_sm[(s, "learned")]["total_ms_p99"]) for s in scenarios]
    b_inf = [float(by_sm[(s, "learned")]["infer_ms_p50"]) for s in scenarios]

    ax1.bar(x - w / 2, a_p50, w, label="Method A (classical) p50", color="#2563eb")
    ax1.bar(x + w / 2, b_p50, w, label="Method B (learned) p50", color="#ea580c")
    ax1.bar(x + w / 2, b_inf, w, label="Method B: ONNX inference p50", color="#9a3412", alpha=0.85)
    ax1.scatter(x - w / 2, a_p99, color="#1e3a8a", marker="^", s=35, zorder=5, label="p99 latency")
    ax1.scatter(x + w / 2, b_p99, color="#7c2d12", marker="^", s=35, zorder=5)
    ax1.set_ylabel("Latency, ms (budget = 200 ms)")
    ax1.set_title("G3 C++ Scenario Benchmark: Latency (p50 / p99) and Expanded Nodes (100 reps, 1 CPU thread)")
    ax1.grid(axis="y", linestyle="--", alpha=0.4)
    ax1.legend(loc="upper left", fontsize=8.5, ncol=2)

    a_exp = [int(by_sm[(s, "classical")]["astar_expanded"]) for s in scenarios]
    b_exp = [int(by_sm[(s, "learned")]["astar_expanded"]) for s in scenarios]
    ax2.bar(x - w / 2, a_exp, w, label="Method A (classical) A* expanded", color="#2563eb")
    ax2.bar(x + w / 2, b_exp, w, label="Method B (learned) A* expanded", color="#ea580c")
    ax2.set_ylabel("Expanded A* nodes")
    ax2.set_xticks(x)
    ax2.set_xticklabels(scenarios, rotation=24, ha="right", fontsize=8.5)
    ax2.grid(axis="y", linestyle="--", alpha=0.4)
    ax2.legend(loc="upper left", fontsize=8.5)

    fig.tight_layout()
    out = FIG_DIR / "g3_scenario_latency_nodes.png"
    fig.savefig(out, dpi=160)
    plt.close(fig)
    print(f"Wrote {out}")


def plot_closed_loop(ev: dict) -> None:
    n = int(ev["queries"])
    names = ["A classical", "B learned", "B without history"]
    short = ["A: classical", "B: learned\n(with history)", "B ablation\n(no history)"]
    colors = ["#2563eb", "#ea580c", "#64748b"]

    fig, axes = plt.subplots(1, 3, figsize=(12.5, 4.2))

    # 1) Arrival rate with Wilson 95% CI
    rates = [ev["methods"][k]["arrival_rate"] * 100.0 for k in names]
    errs_lo, errs_hi = [], []
    for k in names:
        lo, hi = wilson_ci(ev["methods"][k]["arrival_rate"], n)
        errs_lo.append((ev["methods"][k]["arrival_rate"] - lo) * 100.0)
        errs_hi.append((hi - ev["methods"][k]["arrival_rate"]) * 100.0)
    axes[0].bar(short, rates, color=colors, yerr=[errs_lo, errs_hi], capsize=5)
    axes[0].set_ylim(85, 95)
    axes[0].set_ylabel("Arrival within 90 s, %")
    axes[0].set_title(f"Arrival Rate (n={n}, Wilson 95% CI)")
    axes[0].grid(axis="y", linestyle="--", alpha=0.4)

    # 2) Paired travel time diff vs A (95% bootstrap CI)
    diffs = [ev["methods"][k]["travel_time_diff_to_A_s"][0] for k in names[1:]]
    d_lo = [ev["methods"][k]["travel_time_diff_to_A_s"][0] - ev["methods"][k]["travel_time_diff_to_A_s"][1] for k in names[1:]]
    d_hi = [ev["methods"][k]["travel_time_diff_to_A_s"][2] - ev["methods"][k]["travel_time_diff_to_A_s"][0] for k in names[1:]]
    axes[1].axhline(0.0, color="black", linewidth=1.0, linestyle="--")
    axes[1].errorbar(short[1:], diffs, yerr=[d_lo, d_hi], fmt="o", color="#ea580c", capsize=6, markersize=7, linewidth=2)
    axes[1].set_ylabel("Delta travel time vs A, s (lower is better)")
    axes[1].set_title(f"Paired ΔT vs A (n={ev['paired_completed']}, 95% CI)")
    axes[1].grid(axis="y", linestyle="--", alpha=0.4)

    # 3) Mean expanded nodes & p50/p95 planning ms
    exp_means = [ev["methods"][k]["expanded_mean"] / 1000.0 for k in names]
    axes[2].bar(short, exp_means, color=colors)
    for i, k in enumerate(names):
        p50 = ev["methods"][k]["planning_ms_p50"]
        p95 = ev["methods"][k]["planning_ms_p95"]
        axes[2].text(i, exp_means[i] + 0.4, f"p50={p50:.1f} ms\np95={p95:.1f} ms", ha="center", fontsize=8)
    axes[2].set_ylim(0, max(exp_means) * 1.25)
    axes[2].set_ylabel("Mean expanded A* nodes (×1000)")
    axes[2].set_title("Search Effort & Planning Latency")
    axes[2].grid(axis="y", linestyle="--", alpha=0.4)

    fig.suptitle("G3 Closed-Loop Evaluation on 10 Unseen Test Layouts (100 Episodes, 1 200 Queries)", fontsize=11.5)
    fig.tight_layout()
    out = FIG_DIR / "g3_closed_loop_comparison.png"
    fig.savefig(out, dpi=160)
    plt.close(fig)
    print(f"Wrote {out}")


def plot_replay_fixture() -> None:
    if not REPLAY_CSV.is_file():
        return
    with REPLAY_CSV.open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    by_qm = {(int(r["query_id"]), r["method"]): r for r in rows}
    qs = sorted({int(r["query_id"]) for r in rows})
    dt = [float(by_qm[(q, "learned")]["travel_time_s"]) - float(by_qm[(q, "classical")]["travel_time_s"]) for q in qs]
    a_exp = [int(by_qm[(q, "classical")]["expanded"]) for q in qs]
    b_exp = [int(by_qm[(q, "learned")]["expanded"]) for q in qs]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.5), sharex=True)
    bar_colors = ["#16a34a" if v < -0.05 else ("#dc2626" if v > 5.0 else "#64748b") for v in dt]
    ax1.axhline(0.0, color="black", linewidth=0.9)
    ax1.bar(qs, dt, color=bar_colors)
    ax1.annotate("Failure case Q9:\nB stalls 51.1 s → timeout (+43.7 s)", xy=(9, dt[8]), xytext=(5.5, 30),
                 arrowprops={"arrowstyle": "->", "color": "#dc2626"}, fontsize=8.5, color="#991b1b")
    ax1.set_ylabel("ΔT = T(B) − T(A), s")
    ax1.set_title("Deterministic Replay Fixture (Test Layout 2000, Seed 2000000, 12 Queries): Method B vs Method A")
    ax1.grid(axis="y", linestyle="--", alpha=0.4)

    w = 0.38
    x = np.array(qs, dtype=float)
    ax2.bar(x - w / 2, a_exp, w, label="Method A (classical)", color="#2563eb")
    ax2.bar(x + w / 2, b_exp, w, label="Method B (learned)", color="#ea580c")
    ax2.set_ylabel("Expanded A* nodes")
    ax2.set_xlabel("Query ID")
    ax2.set_xticks(qs)
    ax2.grid(axis="y", linestyle="--", alpha=0.4)
    ax2.legend(loc="upper left", fontsize=8.5)

    fig.tight_layout()
    out = FIG_DIR / "g3_replay_failure_cases.png"
    fig.savefig(out, dpi=160)
    plt.close(fig)
    print(f"Wrote {out}")


def main() -> int:
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    ev = json.loads(EVAL_JSON.read_text(encoding="utf-8"))
    write_closed_loop_csv(ev)
    plot_benchmark()
    plot_closed_loop(ev)
    plot_replay_fixture()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
