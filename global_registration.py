"""Register real scans without a manually supplied initial pose."""
import argparse
import csv
import time
from pathlib import Path

import numpy as np
import open3d as o3d
from real_scans import plot_comparison

reg = o3d.pipelines.registration


def features(cloud, voxel):
    down = cloud.voxel_down_sample(voxel)
    down.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(
        radius=2 * voxel, max_nn=30))
    fpfh = reg.compute_fpfh_feature(down,
        o3d.geometry.KDTreeSearchParamHybrid(radius=5 * voxel, max_nn=100))
    return down, fpfh


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--voxel", type=float, default=0.05)
    parser.add_argument("--fine-voxel", type=float, default=0.02)
    parser.add_argument("--threshold", type=float, default=0.04)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output", type=Path, default=Path("results/global_registration"))
    args = parser.parse_args()
    if min(args.voxel, args.fine_voxel, args.threshold) <= 0:
        parser.error("voxel sizes and threshold must be positive")
    o3d.utility.random.seed(args.seed)
    data = o3d.data.DemoICPPointClouds()
    source = o3d.io.read_point_cloud(data.paths[0])
    target = o3d.io.read_point_cloud(data.paths[1])
    if source.is_empty() or target.is_empty():
        raise RuntimeError("Empty input scan")

    start = time.perf_counter()
    s, sf = features(source, args.voxel)
    t, tf = features(target, args.voxel)
    feature_ms = (time.perf_counter() - start) * 1000
    distance = 1.5 * args.voxel
    start = time.perf_counter()
    coarse = reg.registration_ransac_based_on_feature_matching(
        s, t, sf, tf, True, distance,
        reg.TransformationEstimationPointToPoint(False), 3,
        [reg.CorrespondenceCheckerBasedOnEdgeLength(0.9),
         reg.CorrespondenceCheckerBasedOnDistance(distance)],
        reg.RANSACConvergenceCriteria(100000, 0.999))
    ransac_ms = (time.perf_counter() - start) * 1000
    if coarse.fitness == 0 or not np.isfinite(coarse.transformation).all():
        raise RuntimeError("RANSAC found no usable alignment; try another seed or voxel size")

    start = time.perf_counter()
    source = source.voxel_down_sample(args.fine_voxel)
    target = target.voxel_down_sample(args.fine_voxel)
    target.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(
        radius=4 * args.fine_voxel, max_nn=50))
    fine_prep_ms = (time.perf_counter() - start) * 1000
    start = time.perf_counter()
    fine = reg.registration_icp(source, target, args.threshold,
        coarse.transformation, reg.TransformationEstimationPointToPlane(),
        reg.ICPConvergenceCriteria(max_iteration=100))
    icp_ms = (time.perf_counter() - start) * 1000

    # Evaluate all stages on the same fine clouds and distance threshold.
    transforms = [("Unaligned", np.eye(4)),
                  ("RANSAC", coarse.transformation),
                  ("RANSAC + ICP", fine.transformation)]
    args.output.mkdir(parents=True, exist_ok=True)
    rows = []
    for label, mat in transforms:
        result = reg.evaluate_registration(source, target, args.threshold, mat)
        row = dict(stage=label, fitness=result.fitness, rmse=result.inlier_rmse,
                   correspondences=len(result.correspondence_set),
                   seed=args.seed, coarse_voxel=args.voxel,
                   fine_voxel=args.fine_voxel, evaluation_threshold=args.threshold)
        rows.append(row)
        print(row)
        np.savetxt(args.output / (label.replace(" ", "_") + "_transform.txt"), mat)
    timings = dict(feature_ms=feature_ms, ransac_ms=ransac_ms,
                   fine_prep_ms=fine_prep_ms, icp_ms=icp_ms,
                   total_ms=feature_ms+ransac_ms+fine_prep_ms+icp_ms)
    for name, records in [("metrics.csv", rows), ("timings.csv", [timings])]:
        with (args.output / name).open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(records[0]))
            writer.writeheader()
            writer.writerows(records)
    print("Timings:", timings)
    plot_comparison(source, target, transforms, args.output / "alignment.png")
    print("Saved results to", args.output)
    print("Inspect alignment visually: nonzero fitness does not guarantee correct registration.")


if __name__ == "__main__":
    main()
