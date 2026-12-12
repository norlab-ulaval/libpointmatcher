---
venue: IROS
year: 2022
repo: ethz-asl__libpointmatcher
url: https://github.com/ethz-asl/libpointmatcher
commit: 62b3478
paper: Gravity-constrained point cloud registration
languages: C++, Python (bindings)
ros: none
upstream_docker: "none usable (build_system/ubuntu/Dockerfile.* need the empty norlab-build-system submodules)"
replication_files: Dockerfile, docker/gravity_demo.cpp, docker/CMakeLists.txt, docker/run_demo.sh
base_image: ubuntu:22.04
gpu_required: "no"
data: bundled
demo: "unit tests (92) + stock pmicp with force4DOF config + 4-DOF vs 6-DOF point-to-plane ICP on the bundled lidar scan with known ground truth"
run_command: docker build -t osrr/ethz-asl__libpointmatcher:demo . && docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/ethz-asl__libpointmatcher:demo
result: success
result_detail: "utest 92/92 passed; 4-DOF ICP keeps tilt error 0.0000 deg and reaches 0.006-0.012 deg / 1-2 cm vs 6-DOF 0.007-0.031 deg rot, up to 0.040 deg tilt; on the real scan pair 6-DOF drifts to 10 deg roll, 4-DOF stays level"
fixes: built directly (libnabo 1.1.2 from source) instead of the submodule-based upstream build system; added gravity_demo with ground truth
image_size: 819 MB
build_minutes: 5
work_minutes: 40
date: "2026-12-10"
---

## Summary

libpointmatcher is the modular ICP library from ETH ASL and Norlab. The IROS 2022 paper that uses it,
"Gravity-constrained point cloud registration" (Kubelka, Vaidis, Pomerleau, DOI 10.1109/IROS47612.2022.9981916),
is implemented in it as the `force4DOF` option of `PointToPlaneErrorMinimizer`. That option optimizes
only yaw and translation and leaves roll and pitch at the prior, for example the gravity direction from an IMU.
The library builds on Ubuntu 22.04. All 92 unit tests pass, including the ICP regression test that
uses the upstream `force4DOFForPointToPlaneMinimizer.yaml` config. A ground-truth demo shows the expected
behaviour: in 4-DOF mode the tilt error stays exactly at the prior, and yaw and translation are
recovered as well as or better than with the free 6-DOF minimizer.

## Repository

- Library in `pointmatcher/` (YAML-configured modules). The 4-DOF code is in
  `pointmatcher/ErrorMinimizers/PointToPlane.cpp` (`force4DOF` branches, comments marked `VK:`).
  It is also available in `PointToPlaneWithCov`.
- `examples/` (CLI tools such as `pmicp`, plus sample clouds), `utest/` (gtest, bundled), `python/` (pybind11 bindings).
- `build_system/`: upstream's Docker build-matrix system (norlab-build-system). Its
  `build_system/ubuntu/Dockerfile.dependencies` etc. install the NBS/N2ST tools from git submodules,
  which are empty in this checkout, so it cannot be used as-is. The automatic triage, which only checks
  the root folder, reported no Docker files.
- The paper's own experiments use the DARPA SubT/forest datasets, which are not bundled.

## Steps

1. Read the README, CMakeLists (needs CMake >= 3.15, Boost, Eigen, yaml-cpp, libnabo >= 1.1.1) and the
   upstream install scripts. Found the paper in `IROS_2022_code_available.csv` / `pdf_links.csv` (the arXiv PDF cites
   the ethz-asl/libpointmatcher URL). Identified `force4DOF` as the paper's method.
2. Wrote `Dockerfile` (ubuntu:22.04 + apt Boost/Eigen/yaml-cpp, builds libnabo 1.1.2 from source,
   then libpointmatcher with `BUILD_TESTS=ON`, examples on, evaluations and Python off; `-j3`).
3. Wrote `docker/gravity_demo.cpp`. It takes the bundled lidar scan `cloud.00000.vtk` as the reference.
   The reading is the same scan moved by a known pose, subsampled (50/20/10 %) and with Gaussian noise (1/3/5 cm).
   The initial guess has the exact roll and pitch (an ideal gravity prior) and zero yaw and translation.
   The program runs the same upstream config with `force4DOF: 1` and `force4DOF: 0`, and reports rotation, tilt and
   translation errors. It also registers the real consecutive scans 00001 to 00000 with both modes.
   PASS if 4-DOF keeps the tilt error below 1e-3 deg and converges to under 1 deg and 10 cm.
4. `docker/run_demo.sh` (default CMD) runs utest, the stock `pmicp -v` with the 4-DOF config, and then gravity_demo.
5. The build worked on the first attempt (about 4.5 min; libnabo 28 s, libpointmatcher and the tests 143 s). The run takes about 4 min with
   `--cpus=3`, most of it the utest ICP regression (217 s).

## Result

```
[==========] 92 tests from 14 test cases ran. (217364 ms total)
[  PASSED  ] 92 tests.
[demo] === 2/3 stock example: pmicp with the 4-DOF config on two real scans ===
ICP transformation:
 0.998363 -0.057202         0  0.274207
 0.057202  0.998363         0 -0.714078
        0         0         1 -0.294429
[demo] case A: 10deg yaw, 3/-2deg tilt, 1cm noise, 50% pts (reading 12522 pts)
  initial guess: rot err 10.0000 deg, tilt err 0.0000 deg, trans err 0.5916 m
  6-DOF (free)   : rot err 0.0074 deg, tilt err 0.0198 deg, trans err 0.0016 m
  4-DOF (gravity): rot err 0.0060 deg, tilt err 0.0000 deg, trans err 0.0017 m
[demo] case B: 15deg yaw, 5/4deg tilt, 3cm noise, 20% pts (reading 4929 pts)
  6-DOF (free)   : rot err 0.0163 deg, tilt err 0.0000 deg, trans err 0.0105 m
  4-DOF (gravity): rot err 0.0115 deg, tilt err 0.0000 deg, trans err 0.0101 m
[demo] case C: 20deg yaw, -6/5deg tilt, 5cm noise, 10% pts (reading 2502 pts)
  6-DOF (free)   : rot err 0.0308 deg, tilt err 0.0396 deg, trans err 0.0107 m
  4-DOF (gravity): rot err 0.0061 deg, tilt err 0.0000 deg, trans err 0.0105 m
[demo] real consecutive scans: cloud.00001.vtk -> cloud.00000.vtk, identity initial guess
  6-DOF: yaw/pitch/roll [deg] = 10.2152 / 4.9140 / 10.0323   t = [-0.0757, -0.2126, -0.0490]
  4-DOF: yaw/pitch/roll [deg] = 3.2792 / -0.0000 / 0.0000   t = [0.2742, -0.7141, -0.2944]
[demo] OVERALL RESULT: PASS
```

The 4-DOF transform matrix has zeros in its roll and pitch entries, so it only rotates about z. In every synthetic case
the 4-DOF tilt error is exactly the prior's (0). The free 6-DOF solution picks up up to 0.04 deg of tilt error, and its
yaw error grows with noise and sparsity (0.031 deg against 0.006 deg in case C). On the real scan pair, which has no ground truth,
the free minimizer ends at 10 deg roll and 5 deg pitch, which is implausible for consecutive scans from a ground robot.
The 4-DOF result agrees with the stock `pmicp` output (same transform). This matches the paper's argument that
constraining with gravity avoids drift in the poorly observable rotations.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ethz-asl__libpointmatcher.git
cd ethz-asl__libpointmatcher
docker build -t osrr/ethz-asl__libpointmatcher:demo .
docker run --rm osrr/ethz-asl__libpointmatcher:demo
# own clouds:
docker run --rm -v <data>:/data osrr/ethz-asl__libpointmatcher:demo /libpointmatcher/build/examples/pmicp -v \
  --config /libpointmatcher/examples/data/icp_data/force4DOFForPointToPlaneMinimizer.yaml /data/ref.vtk /data/read.vtk
```

## Limitations / notes

- The paper's quantitative experiments (DARPA SubT and forest lidar datasets, with norlab_icp_mapper) were not
  reproduced. The datasets are not bundled, and the full mapping pipeline is a separate repo. The demo shows the method
  works as described on the bundled scan, using a synthetic ground truth and an ideal (noise-free) gravity prior.
- The real-pair comparison has no ground truth, so the 6-DOF drift is judged only by plausibility.
- Python bindings (`BUILD_PYTHON_MODULE`) were not built. CPU only; no GPU code exists.
- The build shows 65 compiler warnings (deprecations), none fatal.
