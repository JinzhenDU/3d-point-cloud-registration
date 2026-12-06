"""Generate summary figures from the published ten-seed benchmark."""
import csv
from pathlib import Path
from main import plt

ROOT = Path("results/global_benchmark")


def read(name):
    with (ROOT / name).open() as f:
        return list(csv.DictReader(f))


def main():
    metrics = read("combined_metrics.csv")
    timings = sorted(read("combined_timings.csv"), key=lambda r: int(r["seed"]))
    for field, ylabel, scale in [("fitness", "Fitness (%)", 100),
                                 ("rmse", "Inlier RMSE", 1)]:
        fig, ax = plt.subplots(figsize=(8, 4.5))
        for stage in ["RANSAC", "RANSAC + ICP"]:
            rows = sorted([r for r in metrics if r["stage"] == stage],
                          key=lambda r: int(r["seed"]))
            ax.plot([int(r["seed"]) for r in rows],
                    [float(r[field]) * scale for r in rows],
                    marker="o", label=stage)
        ax.set(xlabel="Random seed", ylabel=ylabel,
               title="Global registration: " + ylabel)
        ax.legend()
        ax.grid(alpha=0.25)
        ax.set_xticks([int(r["seed"]) for r in timings])
        fig.tight_layout()
        fig.savefig(ROOT / (field + "_by_seed.png"), dpi=180)
        plt.close(fig)
    fig, ax = plt.subplots(figsize=(8, 4.5))
    seeds = [int(r["seed"]) for r in timings]
    bottom = [0.0] * len(seeds)
    for field, label in [("feature_ms", "Global preprocessing + FPFH"),
                         ("ransac_ms", "RANSAC"),
                         ("fine_prep_ms", "Fine preprocessing"),
                         ("icp_ms", "ICP")]:
        values = [float(r[field]) for r in timings]
        ax.bar(seeds, values, bottom=bottom, label=label)
        bottom = [a+b for a, b in zip(bottom, values)]
    ax.set(xlabel="Random seed", ylabel="Time (ms)",
           title="Registration processing time by seed")
    ax.set_xticks(seeds)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(ROOT / "runtime_by_seed.png", dpi=180)
    plt.close(fig)
    print("Saved three benchmark figures to", ROOT)


if __name__ == "__main__":
    main()
