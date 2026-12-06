# 3D Point Cloud Registration

A learning project exploring rigid 3D point cloud alignment using Python and Open3D, with applications to robotics and 3D perception.

## Current status

Initial implementation developed with AI assistance. Both ICP methods were run locally by the repository owner on Ubuntu using Open3D 0.19.0, NumPy 1.26.4 and Matplotlib 3.11.2. Four baseline runs are documented below. The repository owner also executed the full 120-run synthetic benchmark locally and published the raw measurements, statistical summary and figures. Real-scan ICP refinement and a ten-seed FPFH–RANSAC–ICP benchmark have also been executed locally and documented below.

## Registration example

![Measured noise-free point-to-point alignment](results/point-to-point_noise0.0_seed42.png)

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

## Benchmark results

The following means are calculated from 10 paired seeds per noise level. P2P denotes point-to-point ICP and P2L denotes point-to-plane ICP.

| Noise SD | P2P rotation (deg) | P2L rotation (deg) | P2P translation | P2L translation | P2P total (ms) | P2L total (ms) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0 | 0.0000 | 0.0000 | ~0 | ~0 | 5.81 | 2.30 |
| 0.005 | 0.0199 | 0.0553 | 0.000211 | 0.000354 | 5.28 | 18.07 |
| 0.01 | 0.0433 | 0.1558 | 0.000460 | 0.000962 | 4.48 | 24.93 |
| 0.02 | 0.1932 | 0.3486 | 0.001575 | 0.002828 | 6.12 | 9.11 |
| 0.05 | 2.3605 | 1.3853 | 0.014207 | 0.011392 | 13.22 | 5.35 |
| 0.1 | 6.9388 | 6.2502 | 0.050883 | 0.044200 | 11.46 | 6.68 |

### Pose accuracy

![Rotation error versus noise](results/benchmark/rotation_deg.png)

![Translation error versus noise](results/benchmark/translation.png)

P2P had lower mean pose errors at noise levels 0.005–0.02, while P2L had lower mean pose errors at 0.05 and 0.1. At noise SD 0.05, the mean rotation error of P2L was approximately 41% lower. Both methods deteriorated with increasing noise.

### Inlier RMSE and fitness

![Inlier RMSE versus noise](results/benchmark/rmse.png)

Inlier RMSE was similar for both methods. Fitness was 1.0 in every recorded run despite increasing pose errors. Thus, fitness alone did not distinguish alignment accuracy in this setup; the correspondence threshold of 0.15 may contribute to this saturation. Ground-truth pose errors provide an additional measure of registration quality.

### Runtime

![Total registration runtime versus noise](results/benchmark/total_ms.png)

Neither method was consistently faster across conditions. P2L had substantial runtime variation at noise SD 0.01 (ICP-only mean 23.85 ms, sample SD 27.86 ms). Total runtime includes normal estimation for P2L. These timings are specific to the local machine and workload.

### Data and limitations

- [Raw measurements (120 runs)](results/benchmark/runs.csv)
- [Statistical summary](results/benchmark/summary.csv)
- Figures show mean ± sample standard deviation, not confidence intervals.
- These are descriptive comparisons, not statistically established superiority. The experiment uses one synthetic shape family, target-only Gaussian noise, a fixed initial misalignment and correspondence threshold, and no real sensor scans.

## Real-world scan registration

The real-scan experiment uses scans 0 and 1 from Open3D's DemoICPPointClouds dataset and the approximate initial transformation from the official ICP tutorial. Both methods use voxel size 0.02, correspondence threshold 0.04 and at most 100 ICP iterations. After downsampling, the source contains 27,211 points and the target contains 19,137 points.

```bash
python real_scans.py
```

Open3D downloads the dataset on the first run.

![Initial alignment and ICP refinements on real scans](results/real_scans/alignment.png)

| Method | Fitness | Inlier RMSE | ICP (ms) | Normals (ms) | Total (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Initial alignment | 0.313072 | 0.022801 | — | — | — |
| Point-to-point | 0.648083 | 0.010860 | 142.71 | 0 | 142.71 |
| Point-to-plane | 0.647642 | 0.010856 | 31.16 | 13.02 | 44.19 |

Both refinements approximately doubled fitness and reduced inlier RMSE by 52%. Point-to-plane achieved similar correspondence quality with a 3.23x total runtime speedup relative to point-to-point in this single run, including normal estimation. Partial overlap and the correspondence threshold affect fitness. No validated ground-truth pose was used, so the metrics do not establish absolute pose accuracy. Timings exclude data loading, downsampling and visualization; repeated trials would be necessary for a reliable timing comparison.

[Measured metrics](results/real_scans/metrics.csv) · [Real-scan implementation](real_scans.py)

## Global registration without a supplied initial pose

The pipeline uses voxel downsampling, normal estimation, FPFH descriptors and feature-based RANSAC, followed by point-to-plane ICP. It uses the same real scan pair as the local ICP experiment but does not use the tutorial's initial transformation.

```bash
python global_registration.py
for seed in {42..51}; do
    python global_registration.py --seed "$seed" --output "results/global_benchmark/seed_$seed"
done
```

Coarse voxel size: 0.05; fine voxel size: 0.02; common evaluation threshold: 0.04. RANSAC uses a coarse correspondence threshold of 0.075 and up to 100,000 iterations. All three stages are evaluated on the same fine-resolution clouds.

![Global registration example, benchmark seed 42](results/global_benchmark/seed_42/alignment.png)

### Ten-seed repeatability benchmark

Means ± sample standard deviations from the published CSV files (fitness expressed as a percentage).

| Stage | Fitness (%) | Inlier RMSE |
| --- | ---: | ---: |
| Unaligned | 8.3385 ± 0.0000 | 0.024860096 ± 1.156e-18 |
| RANSAC | 60.1893 ± 4.4862 | 0.019240308 ± 2.198e-3 |
| RANSAC + ICP | 64.7642 ± 0.0000 | 0.010841334 ± 1.635e-7 |

Final fitness was identical in all ten trials (17,623 inlier correspondences); final inlier RMSE varied only slightly. Mean total processing time was 203.61 ± 19.64 ms (range 183.78–249.30 ms), excluding data loading, evaluation and visualization. RANSAC coarse fitness varied from 51.43% to 64.75%. These observations support repeatability of the final metrics on this scan pair, not general robustness or ground-truth pose accuracy. Parallel randomized computation may vary even with a fixed seed.

### Benchmark figures

Regenerate the following plots using `python plot_global_benchmark.py` after the combined CSV files are available.

![Fitness across ten seeds](results/global_benchmark/fitness_by_seed.png)

![Inlier RMSE across ten seeds](results/global_benchmark/rmse_by_seed.png)

![Processing time by seed](results/global_benchmark/runtime_by_seed.png)

[Combined metrics](results/global_benchmark/combined_metrics.csv) · [Combined timings](results/global_benchmark/combined_timings.csv) · [Implementation](global_registration.py)

## Contributions and next steps

The repository owner configured the local Python environment, executed the baseline, systematic, real-scan and global registration experiments, studied rigid transformations and ICP objectives, and published the measured outputs. Initial source code and documentation were developed with AI assistance.

- Evaluate sensitivity to correspondence threshold and larger initial misalignments.
- Evaluate global registration across additional scan pairs and validated reference poses.
- Repeat real-scan timing measurements and assess additional scan pairs.
- Investigate convergence and runtime variability.

## Reference

[Open3D ICP registration tutorial](https://www.open3d.org/docs/latest/tutorial/pipelines/icp_registration.html). The baseline uses Open3D's registration API and independently generated synthetic data.
