---
venue: RAL
year: 2021
repo: robot-motion__bench-mr
url: https://github.com/robot-motion/bench-mr
commit: c10ef1c
paper: "Bench-MR: A Motion Planning Benchmark for Wheeled Mobile Robots"
languages: C++, Python (Jupyter)
ros: none
upstream_docker: "Dockerfile broken (NodeSource setup_15.x repo fails with NO_PUBKEY 1655A0AB68576280; it also clones OMPL master instead of 1.5.0)"
replication_files: docker/Dockerfile.demo, docker/run_demo.py
base_image: ubuntu:20.04
gpu_required: "no"
data: synthetic (procedurally generated corridor grids; bundled maps in bin/ not used by the demo)
demo: "reduced CI corridor benchmark (python/benchmark_corridor.py) through the upstream mpb.py front-end: 50x50 corridor grid, Reeds-Shepp steering, 10 planners (OMPL + SBPL) x 3 runs, per-planner table + upstream stats/trajectory plots"
run_command: "docker build -f docker/Dockerfile.demo -t osrr/robot-motion__bench-mr:demo . && docker run --rm --cpus=3 -v <out>:/out -e DEMO_OUT=/out osrr/robot-motion__bench-mr:demo"
result: partial
result_detail: "default demo PASS in 13 s: 10/10 planners found paths in 3/3 runs (exact goal 2-3/3), SBPL AD*/MHA and BFMT shortest (55.7-56.1), SPARS2 longest (90.1); CI-sized run (12 runs, 15 s) PASS in 53 s; dubins/posq/cc_reeds_shepp run too; paper's full benchmark (polygon/MovingAI envs, smoothers, many runs) and its numbers not reproduced"
fixes: "own Dockerfile on Ubuntu 20.04 following .circleci/config.yml (OMPL pinned to 1.5.0, SBPL 1.3.1, libccd 1.4 needs m4); dropped Jupyter/NodeSource; tqdm>=4.36 from pip (tqdm.notebook); submodules must be cloned (--recursive); demo runs one MPB per steer function (mpb.py kill timer ignores the number of steer functions)"
image_size: 1.34 GB
build_minutes: 4
work_minutes: 50
date: "2026-12-18"
---

## Summary

Bench-MR is a C++ benchmark for motion planning of wheeled robots (OMPL sampling-based,
SBPL lattice, Theta*, forward-propagation planners; Reeds-Shepp/Dubins/POSQ/continuous-curvature
steer functions; GRIPS/CHOMP/OMPL smoothers) with a Python front-end (`python/mpb.py`) and
Jupyter notebooks for plotting. The upstream Dockerfile (Jupyter Lab image) no longer builds.
A new `docker/Dockerfile.demo` (Ubuntu 20.04) follows the upstream CircleCI recipe with pinned
OMPL 1.5.0 / SBPL 1.3.1 / libccd 1.4 and builds the `benchmark` executable. The default run is a
reduced version of the CI script `python/benchmark_corridor.py`, driven through the upstream
`mpb.py` front-end, and prints a per-planner table and `[demo] RESULT: PASS`. The planners run
and produce the expected statistics and plots. The paper's full experiments and numbers were
not rerun, so the result is `partial`.

## Repository

- `experiments/benchmark.cpp` → `bin/benchmark <config.json>` (writes `benchmark_template.json`
  when run without arguments); results are JSON logs with per-run, per-planner stats.
- `src/` planners, steer functions, smoothers, metrics; `third_party/` git submodules
  (chomp, steering_functions, params, collision2d, stb), not checked out in the local copy:
  fetched with `git submodule update --init` (only `.git/` changed, no tracked files).
- `python/mpb.py` (MPB class: configure, run, merge, plot), `plot_stats.py`, `trajectory.py`,
  `benchmark_corridor.py` (CI job), about 25 notebooks.
- No ROS, no GPU, no neural networks.

## Steps

1. Read README, CMakeLists.txt, root `Dockerfile`, `.circleci/config.yml`, `python/mpb.py`,
   `experiments/benchmark.cpp`.
2. Tried the upstream root `Dockerfile` (legacy builder, `--cpuset-cpus=0-2`). It fails at
   step 4/29:
   ```
   W: GPG error: https://deb.nodesource.com/node_15.x bionic InRelease: ... NO_PUBKEY 1655A0AB68576280
   E: The repository 'https://deb.nodesource.com/node_15.x bionic InRelease' is not signed.
   ```
   It also clones OMPL master (not 1.5.0, which `find_package(ompl 1.5)` and the CI pin), and it
   pins old pip packages (numpy 1.16, pandas 0.24, ...) for Jupyter Lab. Left untouched.
   The intermediate images and the failed step container from this attempt were removed by ID.
3. Wrote `docker/Dockerfile.demo` on Ubuntu 20.04: apt toolchain, Boost, Eigen, freeglut,
   libpng, expat, cairo, `nlohmann-json3-dev`, and the Python packages from the distro
   (numpy, scipy, matplotlib, pandas, seaborn, click, psutil, bitarray). It builds libccd 1.4
   (with the upstream `CCD_FLOAT` hack), SBPL 1.3.1 and OMPL 1.5.0 from source, then
   `make benchmark`. All builds use `make -j3` (`MAKE_JOBS=3`), and every container ran with
   `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void`. The image ends with the non-root
   `USER mpb` (tested).
   - First build: libccd `m4: not found` → added `m4`.
   - `tqdm.notebook` (imported by mpb.py) needs tqdm ≥ 4.36, but focal ships 4.30 → pip `tqdm>=4.36,<5`.
   - Second build OK (~4 min: OMPL 2 min, bench-mr 1 min).
4. Wrote `docker/run_demo.py`. It imports `mpb.py` from `python/` (cwd must be `python/` because
   `mpb.py` resolves `../bin`) and runs `MPB` with `set_corridor_grid_env(radius=3)` and the CI
   planner list on Reeds-Shepp, writing results into `subfolder=DEMO_OUT` (default: a new
   `tempfile` directory). It then summarises the results JSON (found / exact / collision-free /
   length / time / cusps) and saves the upstream `plot_planner_stats` and
   `visualize_trajectories` plots.
   - First run: `MPB.merge()` builds a fresh `MPB()` whose default template path is relative
     (`../bin/...`), so it failed when cwd was the output dir → run from `python/` and pass an
     absolute `subfolder` instead.
   - `cusps` in the stats is a list of points → the demo counts them.
5. Extra run with `DEMO_STEER=reeds_shepp,dubins,posq,cc_reeds_shepp` in one MPB. mpb.py killed
   4 planners (`Killed demo with planner rrt_star after 12.00s exceeded timeout`), because its kill
   timer is `2 * max_planning_time * runs` and ignores the number of steer functions → the demo
   now runs one MPB per steer function. With that, all four steer functions ran (2 runs, 6
   planners). Observations: `bit_star` also adds a `kBITstar` entry with no stats, which makes the
   upstream plotting fail (`KeyError('stats')`; the demo catches it, plotting is not part of the
   PASS criterion); Theta* found no path with dubins/posq/cc_reeds_shepp in this corridor.
6. CI-sized run (`DEMO_RUNS=12 DEMO_TIME=15`, same as `benchmark_corridor.py`): PASS in 53 s.

## Result

Default `docker run` (3 runs, 3 s max planning time), from `run_final.log`:

```
[demo] Bench-MR corridor benchmark: planners=rrt,rrt_star,informed_rrt_star,sorrt_star,prm_star,cforest,bfmt,spars2,sbpl_adstar,sbpl_mha steer=reeds_shepp runs=3 max_planning_time=3.0s
[demo] [reeds_shepp] benchmark finished in 12.8 s (exit code 0); results: /out/demo_reeds_shepp_results.json
[demo] [reeds_shepp] environment: corridor 50x50
[demo] [reeds_shepp] planner          runs found exact coll.free   length  time[s] cusps
[demo] [reeds_shepp] BFMT                3     3     3         3    56.05    0.497   1.3
[demo] [reeds_shepp] CForest             3     3     3         3    64.04    0.008   3.7
[demo] [reeds_shepp] InformedRRTstar     3     3     3         3    64.19    0.392   4.3
[demo] [reeds_shepp] PRMstar             3     3     3         3    71.35    0.040   3.0
[demo] [reeds_shepp] RRT                 3     3     2         3    79.03    1.024   8.0
[demo] [reeds_shepp] RRTstar             3     3     2         3    66.97    1.038   5.3
[demo] [reeds_shepp] SBPL_ADstar         3     3     3         3    55.68    0.089   1.0
[demo] [reeds_shepp] SBPL_MHA            3     3     3         3    55.74    0.087   1.3
[demo] [reeds_shepp] SORRTstar           3     3     3         2    68.41    0.023   3.0
[demo] [reeds_shepp] SPARStwo            3     3     3         3    90.13    0.607  10.7
[demo] [reeds_shepp] plots: /out/demo_reeds_shepp_stats.png, /out/demo_reeds_shepp_trajectories.png
[demo] [reeds_shepp] 10/10 planners reached the exact goal in at least one run (need 5)
[demo] steer functions passed: reeds_shepp=yes
[demo] RESULT: PASS
```

CI-sized run (12 runs, 15 s): all 10 planners found a path in 12/12 runs, with an exact goal in
11-12/12. Mean path lengths: SBPL AD* 57.7, SBPL MHA 57.7, BFMT 58.6, Informed RRT* 66.1,
RRT* 66.2, SORRT* 68.4, CForest 71.0, PRM* 72.3, RRT 84.3, SPARS2 90.1. Cusps range from
0.6 (SBPL) to 11.1 (SPARS2). The plots (violin stats per metric, trajectories over the three
corridor maps) render as on the project's CI results page. Output files: `demo_reeds_shepp_results.json`
(2.9 MB for 3 runs), `_config.json`, `.log`, `_stats.png`, `_trajectories.png`.

## How to reproduce

```bash
git clone --recursive -b osrr-replication https://github.com/OpenSourceRoboticsRepos/robot-motion__bench-mr.git
cd robot-motion__bench-mr
# (if cloned without --recursive: git submodule update --init)
docker build -f docker/Dockerfile.demo -t osrr/robot-motion__bench-mr:demo .
mkdir -p out && chmod 777 out
docker run --rm --cpus=3 -v "$PWD/out:/out" -e DEMO_OUT=/out osrr/robot-motion__bench-mr:demo
# CI-sized corridor benchmark:
docker run --rm --cpus=3 -v "$PWD/out:/out" -e DEMO_OUT=/out -e DEMO_RUNS=12 -e DEMO_TIME=15 osrr/robot-motion__bench-mr:demo
# several steer functions (one benchmark each):
docker run --rm --cpus=3 -e DEMO_RUNS=2 -e DEMO_STEER=reeds_shepp,dubins,posq,cc_reeds_shepp \
  -e DEMO_PLANNERS=rrt_star,informed_rrt_star,prm_star,sbpl_arastar osrr/robot-motion__bench-mr:demo
```

## Limitations / notes

- Only the procedurally generated corridor scenario of the CI was run. The paper's experiments
  (random/corridor grids over varied parameters, polygon-maze and MovingAI city scenarios, the
  post-smoother comparison, forward-propagation planners, many runs per setting) and its tables
  and figures were not reproduced, so the result is `partial`. The planner ranking in path length
  (SBPL and BFMT shortest, SPARS2 and RRT longest) is plausible, but it was not checked against
  the paper.
- The Jupyter Lab front-end of the upstream image is not included (it needs NodeSource and old
  pinned pip packages). The notebooks were not run.
- Qt5 GUI is not built (optional). The G1 clothoid steering is not open source (`USE_G1=OFF`).
- Upstream front-end quirks seen: the `mpb.py` kill timer ignores the number of steer functions;
  `bit_star` adds a stats-less `kBITstar` entry that breaks `plot_planner_stats`/`visualize`;
  `MPB.merge()` only works when cwd is `python/`.
- CPU only (the host GPU was unavailable, and it is not needed). Runs take seconds to a minute.
- Build logs (`build_*.log`) and run logs (`run_final.log`, `run_ci.log`, `run_steer.log`) were
  kept outside the repository.

## Reviewer note (2026-12-18)

Checked in the source and logs:
- The upstream Dockerfile:44 pipes NodeSource setup_15.x, and our build log of the upstream Dockerfile shows `NO_PUBKEY 1655A0AB68576280`.
- Dockerfile:75 clones OMPL master with no checkout, while .circleci/config.yml:33 checks out 1.5.0.
- run_final.log ends with `[demo] RESULT: PASS`.
- Only untracked files were added to the repo; the upstream Dockerfile is untouched.

The result stays partial: only a reduced version of the repo's CI corridor benchmark was run. The paper's polygon/MovingAI scenarios, the smoother comparison and its tables were not reproduced.
