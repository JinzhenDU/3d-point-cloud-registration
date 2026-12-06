"""Compare ICP refinements on two real scans from Open3D's DemoICPPointClouds."""
import argparse
import copy
import csv
import time
from pathlib import Path

import numpy as np
import open3d as o3d
from main import plt

# Initial alignment from the Open3D 0.19 ICP tutorial, not ground truth.
# https://www.open3d.org/docs/0.19.0/tutorial/pipelines/icp_registration.html
INITIAL = np.array([[0.862, 0.011, -0.507, 0.5],
                    [-0.139, 0.967, -0.215, 0.7],
                    [0.487, 0.255, 0.835, -1.4],
                    [0.0, 0.0, 0.0, 1.0]])


def plot_comparison(source, target, transforms, path):
    # Use identical sampled indices and camera bounds in each panel.
    rng = np.random.default_rng(42)
    s, t = np.asarray(source.points), np.asarray(target.points)
    s = s[rng.choice(len(s), min(15000, len(s)), replace=False)]
    t = t[rng.choice(len(t), min(15000, len(t)), replace=False)]
    aligned = [s @ mat[:3, :3].T + mat[:3, 3] for _, mat in transforms]
    all_points = np.vstack([t, *aligned])
    lo, hi = all_points.min(axis=0), all_points.max(axis=0)
    center = (lo + hi) / 2
    half = max(hi - lo) * 0.55
    fig = plt.figure(figsize=(15, 5))
    for i, ((label, _), p) in enumerate(zip(transforms, aligned)):
        ax = fig.add_subplot(1, len(transforms), i + 1, projection="3d")
        ax.scatter(*t.T, s=0.5, alpha=0.5, label="Target", c="tab:orange")
        ax.scatter(*p.T, s=0.5, alpha=0.5, label="Source", c="tab:blue")
        ax.set(xlim=(center[0]-half, center[0]+half),
               ylim=(center[1]-half, center[1]+half),
               zlim=(center[2]-half, center[2]+half), title=label,
               xlabel="X", ylabel="Y", zlabel="Z")
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(elev=25, azim=-60)
        ax.legend()
    fig.subplots_adjust(
            left=0.02,
            right=0.98,
            bottom=0.08,
            top=0.88,
            wspace=0.15
        )
    fig.savefig(
            path,
            dpi=160,
            bbox_inches="tight",
            pad_inches=0.3
        )
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--voxel", type=float, default=0.02)
    parser.add_argument("--threshold", type=float, default=0.04)
    parser.add_argument("--iterations", type=int, default=100)
    parser.add_argument("--output", type=Path, default=Path("results/real_scans"))
    args = parser.parse_args()
    if args.voxel <= 0 or args.threshold <= 0 or args.iterations < 1:
        parser.error("voxel, threshold and iterations must be positive")
    data = o3d.data.DemoICPPointClouds()
    source = o3d.io.read_point_cloud(data.paths[0]).voxel_down_sample(args.voxel)
    target = o3d.io.read_point_cloud(data.paths[1]).voxel_down_sample(args.voxel)
    if source.is_empty() or target.is_empty():
        raise RuntimeError("Dataset loading or downsampling produced an empty cloud")
    print(f"Downsampled points: source={len(source.points)}, target={len(target.points)}")
    reg = o3d.pipelines.registration
    initial = reg.evaluate_registration(source, target, args.threshold, INITIAL)
    rows = [dict(method="initial", fitness=initial.fitness,
                 rmse=initial.inlier_rmse, icp_ms="", normal_ms="", total_ms="")]
    transforms = [("Initial alignment", INITIAL)]
    for method in ("point-to-point", "point-to-plane"):
        t = copy.deepcopy(target)
        normal_ms = 0.0
        if method == "point-to-plane":
            start = time.perf_counter()
            t.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(
                radius=args.voxel * 4, max_nn=50))
            normal_ms = (time.perf_counter() - start) * 1000
            estimator = reg.TransformationEstimationPointToPlane()
        else:
            estimator = reg.TransformationEstimationPointToPoint()
        start = time.perf_counter()
        result = reg.registration_icp(
            source, t, args.threshold, INITIAL.copy(), estimator,
            reg.ICPConvergenceCriteria(max_iteration=args.iterations))
        icp_ms = (time.perf_counter() - start) * 1000
        rows.append(dict(method=method, fitness=result.fitness,
                         rmse=result.inlier_rmse, icp_ms=icp_ms,
                         normal_ms=normal_ms, total_ms=icp_ms+normal_ms))
        transforms.append((method, result.transformation))
        print(method, "\n", result.transformation)
    args.output.mkdir(parents=True, exist_ok=True)
    for row in rows:
        row.update(voxel=args.voxel, threshold=args.threshold,
                   max_iterations=args.iterations, source_points=len(source.points),
                   target_points=len(target.points))
        print(row)
    with (args.output / "metrics.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    for label, mat in transforms:
        np.savetxt(args.output / (label.replace(" ", "_") + "_transform.txt"), mat)
    plot_comparison(source, target, transforms, args.output / "alignment.png")
    print(f"Saved metrics, transforms and alignment plot to {args.output}")


if __name__ == "__main__":
    main()
