"""Synthetic point-cloud registration baseline using Open3D."""
import argparse
import copy
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import open3d as o3d


def make_clouds(noise=0.0, seed=42):
    """Return source, target and known source-to-target rigid transform."""
    rng = np.random.default_rng(seed)
    # Unequal ellipsoid axes and an offset bump reduce rotational ambiguity.
    u = rng.normal(size=(1800, 3))
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    points = u * [1.0, 0.65, 0.4]
    bump = rng.normal(size=(400, 3))
    bump /= np.linalg.norm(bump, axis=1, keepdims=True)
    points = np.vstack([points, bump * 0.2 + [0.8, 0.25, 0.1]])
    angle = np.deg2rad(12)
    transform = np.eye(4)
    transform[:3, :3] = [[np.cos(angle), -np.sin(angle), 0],
                         [np.sin(angle), np.cos(angle), 0], [0, 0, 1]]
    transform[:3, 3] = [0.12, -0.08, 0.06]
    target_points = points @ transform[:3, :3].T + transform[:3, 3]
    target_points += rng.normal(0, noise, target_points.shape)
    clouds = []
    for p in (points, target_points):
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(p)
        clouds.append(cloud)
    return *clouds, transform


def register(source, target, method, threshold=0.15):
    reg = o3d.pipelines.registration
    if method == "point-to-plane":
        target.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(
            radius=0.2, max_nn=30))
        estimator = reg.TransformationEstimationPointToPlane()
    else:
        estimator = reg.TransformationEstimationPointToPoint()
    start = time.perf_counter()
    result = reg.registration_icp(
        source, target, threshold, np.eye(4), estimator,
        reg.ICPConvergenceCriteria(max_iteration=100))
    return result, time.perf_counter() - start


def pose_error(estimate, truth):
    relative = estimate[:3, :3] @ truth[:3, :3].T
    angle = np.degrees(np.arccos(np.clip((np.trace(relative)-1)/2, -1, 1)))
    translation = np.linalg.norm(estimate[:3, 3] - truth[:3, 3])
    return angle, translation


def plot_alignment(source, target, transform, path):
    aligned = copy.deepcopy(source).transform(transform)
    fig = plt.figure(figsize=(10, 5))
    for i, (cloud, title) in enumerate([(source, "Before ICP"), (aligned, "After ICP")]):
        ax = fig.add_subplot(1, 2, i+1, projection="3d")
        for item, color, label in [(cloud, "tab:blue", "Source"), (target, "tab:orange", "Target")]:
            p = np.asarray(item.points)
            ax.scatter(*p.T, s=1, alpha=0.45, c=color, label=label)
        ax.set(xlim=(-1.3, 1.3), ylim=(-1, 1), zlim=(-0.7, 0.7), title=title)
        ax.set_box_aspect((2.6, 2, 1.4))
        ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--method", choices=["point-to-point", "point-to-plane"],
                        default="point-to-point")
    parser.add_argument("--noise", type=float, default=0.0)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output", type=Path, default=Path("results"))
    args = parser.parse_args()
    if args.noise < 0:
        parser.error("--noise must be nonnegative")
    source, target, truth = make_clouds(args.noise, args.seed)
    result, elapsed = register(source, target, args.method)
    rotation, translation = pose_error(result.transformation, truth)
    print(f"Method: {args.method}")
    print(f"Fitness: {result.fitness:.4f}")
    print(f"Inlier RMSE: {result.inlier_rmse:.6f}")
    print(f"Rotation error: {rotation:.4f} degrees")
    print(f"Translation error: {translation:.6f} units")
    print(f"ICP runtime: {elapsed:.4f} seconds")
    print("Estimated source-to-target transform:\n", result.transformation)
    args.output.mkdir(parents=True, exist_ok=True)
    plot_alignment(source, target, result.transformation,
                   args.output / f"{args.method}_noise{args.noise}_seed{args.seed}.png")


if __name__ == "__main__":
    main()
