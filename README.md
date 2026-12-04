# 3D Point Cloud Registration

A learning project exploring rigid 3D point cloud alignment using Python and Open3D, with applications to robotics and 3D perception.

## Current status

Initial implementation developed with AI assistance. Both ICP methods were run locally by the repository owner on Ubuntu using Open3D 0.19.0, NumPy 1.26.4 and Matplotlib 3.11.2. Four baseline runs are documented below. The larger benchmark is implemented but not yet validated.

## Method

Generate 2,200 asymmetric synthetic points and apply a known rotation (12 degrees around Z) and translation (0.12, -0.08, 0.06) to create a target cloud. Optionally add independent Gaussian noise to the target coordinates. Estimate the source-to-target transformation using point-to-point or point-to-plane ICP, initialized at the identity matrix.

## Setup

Use Python 3.11 in an isolated environment.

```bash
git clone https://github.com/JinzhenDU/3d-point-cloud-registration.git
cd 3d-point-cloud-registration
conda create -n pointcloud python=3.11 -y
conda activate pointcloud
python -m pip install -r requirements.txt
```

Alternatively, use a Python 3.11 virtual environment instead of Conda.

## Run

```bash
python main.py --method point-to-point --noise 0
python main.py --method point-to-plane --noise 0
python main.py --method point-to-point --noise 0.01
python main.py --method point-to-plane --noise 0.01
```

The program prints fitness, inlier RMSE, rotation and translation errors, and ICP runtime (excluding normal estimation). It saves a before/after alignment plot in `results/`. Synthetic coordinates use arbitrary units, not physical metres.

## Preliminary results

Measured locally, seed 42, one run per condition. Values are rounded as printed by the program.

| Method | Noise SD | Fitness | Inlier RMSE | Rotation error (deg) | Translation error | ICP time (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Point-to-point | 0 | 1.0000 | 0.000000 | 0.0000 | 0.000000 | 3.7 |
| Point-to-plane | 0 | 1.0000 | 0.000000 | 0.0000 | 0.000000 | 1.1 |
| Point-to-point | 0.01 | 1.0000 | 0.015667 | 0.0558 | 0.000388 | 4.3 |
| Point-to-plane | 0.01 | 1.0000 | 0.015694 | 0.0769 | 0.000886 | 127.0 |

Both methods recovered the noise-free transformation to displayed precision. In the noisy run, point-to-point showed lower pose errors and runtime. Noise affecting estimated normals is a possible explanation, not a demonstrated cause. Single-run timings cannot establish a general speed advantage. Fitness measures the fraction of source points with inlier correspondences, not exact alignment. These synthetic tests do not establish real-world performance.

## Systematic benchmark

```bash
python experiments.py --seeds 1
python experiments.py
```

The first command is a smoke test; the second runs 120 measured registrations (2 methods, 6 noise levels, 10 seeds), plus two unmeasured warm-up runs. Both methods use identical clouds for each condition. Method order alternates by seed.

Outputs in `results/benchmark/`:
- `runs.csv`: individual measurements
- `summary.csv`: means and sample standard deviations (zero placeholder for a single sample)
- Six PNG charts with mean ± standard deviation, including separate ICP-only and registration-plus-normal-estimation timings.

The benchmark overwrites files in its output directory; use `--output` for separate runs. Runtime excludes cloud generation and plotting. Random seeds vary geometry and noise, so timing variation combines dataset and execution effects.

## Next steps

- Run and verify the systematic benchmark.
- Analyze accuracy, runtime and failure cases.
- Evaluate larger initial misalignments and real-world scans.
- Document independently reproduced results and personal contributions.

## Reference

[Open3D ICP registration tutorial](https://www.open3d.org/docs/latest/tutorial/pipelines/icp_registration.html). The baseline uses Open3D's registration API and independently generated synthetic data.
