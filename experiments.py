"""Compare ICP methods over paired synthetic clouds and noise levels."""
import argparse
import copy
import csv
import time
from pathlib import Path

import numpy as np
from main import make_clouds, register, pose_error, plt

METHODS = ("point-to-point", "point-to-plane")
NOISE = (0, 0.005, 0.01, 0.02, 0.05, 0.1)
METRICS = {
    "fitness": "Fitness",
    "rmse": "Inlier RMSE (units)",
    "rotation_deg": "Rotation error (degrees)",
    "translation": "Translation error (units)",
    "icp_ms": "ICP runtime (ms)",
    "total_ms": "Registration + normal estimation (ms)",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, default=10)
    parser.add_argument("--output", type=Path, default=Path("results/benchmark"))
    args = parser.parse_args()
    if args.seeds < 1:
        parser.error("--seeds must be positive")
    args.output.mkdir(parents=True, exist_ok=True)

    # Warm up both implementations before recording timings.
    for method in METHODS:
        source, target, _ = make_clouds(0, 42)
        register(source, target, method)

    rows = []
    for noise in NOISE:
        for seed in range(42, 42 + args.seeds):
            source, target, truth = make_clouds(noise, seed)
            # Alternate order to reduce systematic timing bias.
            order = METHODS if seed % 2 == 0 else METHODS[::-1]
            for method in order:
                s, t = copy.deepcopy(source), copy.deepcopy(target)
                start = time.perf_counter()
                result, elapsed = register(s, t, method)
                total = time.perf_counter() - start
                rotation, translation = pose_error(result.transformation, truth)
                rows.append(dict(method=method, noise=noise, seed=seed,
                                 fitness=result.fitness, rmse=result.inlier_rmse,
                                 rotation_deg=rotation, translation=translation,
                                 icp_ms=elapsed * 1000, total_ms=total * 1000))
        print(f"Completed noise={noise:g}")

    with (args.output / "runs.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    summary = []
    for method in METHODS:
        for noise in NOISE:
            group = [r for r in rows if r["method"] == method and r["noise"] == noise]
            row = dict(method=method, noise=noise, n=len(group))
            for metric in METRICS:
                values = [r[metric] for r in group]
                row[metric + "_mean"] = np.mean(values)
                row[metric + "_std"] = np.std(values, ddof=1) if len(values) > 1 else 0.0
            summary.append(row)

    with (args.output / "summary.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(summary[0]))
        writer.writeheader()
        writer.writerows(summary)

    for metric, label in METRICS.items():
        fig, ax = plt.subplots(figsize=(7, 4))
        for method in METHODS:
            group = [r for r in summary if r["method"] == method]
            ax.errorbar([r["noise"] for r in group],
                        [r[metric + "_mean"] for r in group],
                        yerr=[r[metric + "_std"] for r in group],
                        marker="o", capsize=3, label=method)
        ax.set(xlabel="Target Gaussian noise standard deviation (units)", ylabel=label)
        ax.grid(alpha=0.25)
        ax.legend()
        fig.tight_layout()
        fig.savefig(args.output / (metric + ".png"), dpi=160)
        plt.close(fig)
    print(f"Saved {len(rows)} runs, summary and plots to {args.output}")


if __name__ == "__main__":
    main()
