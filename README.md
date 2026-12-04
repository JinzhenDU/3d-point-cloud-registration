# 3D Point Cloud Registration

A learning project exploring rigid 3D point cloud alignment using Python and Open3D, with applications to robotics and 3D perception.

## Current status

Initial baseline implemented with AI assistance; execution and experimental validation pending. No measured results are claimed yet.

## Method

Generate an asymmetric synthetic point cloud and apply a known rotation (12 degrees around Z) and translation to create a target cloud. Optionally add Gaussian noise to the target. Estimate the source-to-target transformation using point-to-point or point-to-plane ICP, initialized at the identity matrix.

## Setup

Use Python 3.11 in a virtual environment.

```bash
git clone https://github.com/JinzhenDU/3d-point-cloud-registration.git
cd 3d-point-cloud-registration
python -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

On Windows PowerShell, activate with `.venv\Scripts\Activate.ps1` instead.

## Run

```bash
python main.py --method point-to-point
python main.py --method point-to-plane
python main.py --method point-to-plane --noise 0.01
```

The program prints fitness, inlier RMSE, rotation and translation errors, and ICP runtime (excluding normal estimation). It saves a before/after alignment plot in `results/`. Synthetic coordinates use arbitrary units, not physical metres.

## Next steps

- Run and verify both methods.
- Compare multiple noise levels and random seeds.
- Analyze accuracy, runtime and failure cases.
- Document independently reproduced results and personal contributions.

## Reference

[Open3D ICP registration tutorial](https://www.open3d.org/docs/latest/tutorial/pipelines/icp_registration.html). The baseline uses Open3D's registration API and independently generated synthetic data.
