---
venue: IROS
year: 2019
repo: rbd-benchmarks__rbd-benchmarks
url: https://github.com/rbd-benchmarks/rbd-benchmarks
commit: 75456e9
paper: "Benchmarking and Workload Analysis of Robot Dynamics Algorithms (Neuman, Koolen, Drean, Miller, Devadas), DOI 10.1109/IROS40897.2019.8967694"
languages: C++, Julia, Shell, Python
ros: none
upstream_docker: none
replication_files: docker/Dockerfile, docker/Dockerfile.dockerignore, docker/build_benches.sh, docker/fetch_julia_packages.jl, docker/freqshim.c, docker/bench.py, docker/summary.py, docker/dump.cc, docker/dump_rbdjl.jl, docker/own_dynamics.py, docker/count_instructions.py, docker/run_demo.sh, docker/run_full.sh, docker/suggested_fixes.patch
base_image: ubuntu:18.04 (Julia from julia:1.1.0)
gpu_required: "no"
data: synthetic (upstream's generator, 100 000 random states per robot, fixed seed)
demo: "upstream's checks, own RNEA/CRBA against all four libraries, accumulated results of the timed loop, short timing comparison, callgrind instruction counts"
run_command: docker build -f docker/Dockerfile -t rbd-benchmarks:demo . && docker run --rm rbd-benchmarks:demo
result: partial
result_detail: "36 of 36 run times of Fig. 2 within tolerance (ratio 0.98-1.22 at 3.6 GHz), 5 of 6 ordering claims and 4 of 4 GCC claims hold; partial because upstream's own check script does not pass (19 of 36 fail as shipped, 1 after repairs) and Pinocchio was not faster than RobCoGen for the Atlas mass matrix (-3.5 %, within noise)"
fixes: "RBDL, Eigen, Pinocchio and urdf2kindsl by git; Julia packages by git, stubs for binary dependencies; Maxima built with SBCL (GCL stops under Docker's seccomp); run path for libpinocchio; clang literal error silenced; check_rbdjl repaired in a copy"
image_size: 2.9 GB
build_minutes: 27
work_minutes: 104
date: "2027-01-01"
---

## Summary

The suite times inverse dynamics (ID, RNEA), mass matrix (MM, CRBA) and forward dynamics (FD, ABA) of RBDL 2.6.0, Pinocchio 2.0.0, RigidBodyDynamics.jl 1.4.0 (RBD.jl) and RobCoGen 0.5.1 on iiwa, HyQ and Atlas. All four libraries were built with upstream's Makefiles and run with upstream's timing programs and generated inputs. The run times of Fig. 2 and the GCC comparison are reproduced. By the rule fixed before the first timing the label is **partial**: success also required every output of upstream's `run_all_check.sh` to be good, and Pinocchio to be faster than, or tied within 3 % with, RobCoGen for the Atlas mass matrix.

## Repository

MIT licence (RobCoGen and urdf2kindsl are fetched, not copied here; RobCoGen is BSD-2-Clause). Description files, libraries and inputs are all made by Makefiles; `experiments/*.sh` run the test benches.

## Steps

1. Criterion written 2027-01-01 07:28, before any timing: 36 cells; median of 10 non-consecutive runs, scaled to 3.6 GHz; a cell agrees if ours/paper is in 0.75-1.33 (plus the error of reading the figure: 0.1 us for FD and ID, 0.05 us for MM). Success: all checks, all ordering claims (the Atlas MM one may tie within 3 %), 80 % of the cells, 3 of 4 GCC claims. Partial: 3 libraries run, own check passes, 4 of 6 ordering claims. No amendment was made.
2. Sources. Some of upstream's download addresses exclude automatic clients, so RBDL v2.6.0 (311ec96), Pinocchio v2.0.0 (f665f3f), Eigen 3.3.7 (21ae2af) and urdf2kindsl f67ea10 came by `git clone`; their archive md5 files do not apply. RobCoGen 0.5.1 has the md5 of the repository.
3. Julia packages: cloned by git at the tree hashes of the three manifests. RigidBodyDynamics `1.0.2+`, DiffResults 0.0.3 and DiffRules 0.0.7 are not in today's registry and were added locally. Library steps were built without network.
4. Maxima: Ubuntu's package (GCL) stops with `personality failure` under Docker's seccomp profile; the same version 5.41.0 was compiled with SBCL (upstream's CI used 5.42.2 with SBCL).
5. The regenerated simplified URDFs are identical to the tracked ones. All 100 000 input rows per robot are different.
6. Clang is 6.0.0 (paper 6.0.1), GCC is 7.5 (paper 7.4).

## Result

Machine: i7-7700T, turbo and hyperthreading on, shared with another job (load 1.1-8.8; the sibling thread was busy 29 % of the time, median). The paper used an i7-7700 fixed at 3.6 GHz. The core frequency was measured directly before and after each timed section (3.19-3.78 GHz). Median of 10 runs scaled to 3.6 GHz, with the paper's value in brackets, in us; raw medians, minima and spread (8-51 %) are not in this repository.

| | RBDL | Pinocchio | RBD.jl | RobCoGen |
|---|---|---|---|---|
| FD iiwa | 2.10 (1.9) | 1.46 (1.3) | 2.85 (2.6) | **1.17 (1.1)** |
| FD HyQ | 4.42 (3.9) | 3.62 (3.2) | 5.77 (5.2) | **2.63 (2.4)** |
| FD Atlas | 10.27 (9.2) | 7.55 (6.7) | 16.48 (15.3) | **6.14 (5.9)** |
| MM iiwa | 1.09 (1.03) | 0.79 (0.65) | 1.10 (0.98) | **0.65 (0.6)** |
| MM HyQ | 2.40 (2.30) | 1.41 (1.24) | 2.19 (2.20) | **1.17 (1.1)** |
| MM Atlas | 6.73 (6.17) | 4.00 (3.5) | 5.31 (4.95) | **3.86** (3.54) |
| ID iiwa | 0.83 (0.85) | 0.91 (0.77) | 1.49 (1.28) | **0.60 (0.6)** |
| ID HyQ | 1.56 (1.56) | **1.53 (1.5)** | 2.77 (2.43) | 7.92 (6.75) |
| ID Atlas | 3.96 (3.70) | **3.74 (3.5)** | 6.27 (5.60) | 18.25 (15.96) |

Paper values with two decimals, and those of RBDL, RBD.jl and Pinocchio FD, were read from the bars of Fig. 2; the others are in the text.

- Ordering: RobCoGen fastest for FD on all robots, for MM on iiwa and HyQ, and for ID on iiwa; slowest by far for ID on HyQ and Atlas; Pinocchio fastest there. All hold, but Pinocchio's lead over RBDL for ID is 2 % (HyQ) and 6 % (Atlas), less than the spread. Not reproduced: Pinocchio "slightly faster" for MM on Atlas (RobCoGen 3.5 % faster on the medians, but between 18 % faster and 6 % slower in single passes: not resolved here).
- GCC 7 against Clang 6: Pinocchio FD 75/53/67 % slower (paper: 54 %); RBDL 30 % slower on average; RobCoGen FD and MM within 15 %; RobCoGen ID 40 % faster on HyQ and on Atlas (paper: about 40 %).
- Own RNEA and CRBA (numpy, from the URDF, 100 inputs per robot): relative error at most 1e-12 for Pinocchio and RBD.jl, 4e-8 for RBDL. tau = M qdd + C holds to 2e-12 in all four libraries. RobCoGen differs from the URDF model by up to 1.3 % in ID on Atlas; the paper mentions a larger mismatch for RobCoGen.
- Timed calls: the Pinocchio loop with all results summed gives the same sums as an independent program over the 100 000 inputs, and takes -2 to +8 % more time. The other libraries are called through shared objects.
- Instructions per call (valgrind callgrind, 200 inputs; another instrument than the paper's hardware counters): FD RobCoGen 7851/17222/39428 against 12203/30268/63720 for the next lowest (Pinocchio); ID RobCoGen 57063 (HyQ) and 129939 (Atlas), 4.4 times the next highest (RBDL). RBD.jl does not start under valgrind.

Demo (10 000 inputs, 2 min 41 s, exit code 0). Its timing check covers only the two large effects (FD and floating-base ID of RobCoGen); with fewer inputs Pinocchio was not the fastest for ID on both floating robots in this run:
```
  not good: robcogen.atlas.aba, largest error 8.45313, largest value 1339.32
upstream checks with good results: 35 of 36, known exception: 1
[demo] upstream checks: PASS        [demo] independent dynamics: PASS     [demo] accumulated results: PASS
[demo] FD and ID ordering of RobCoGen: PASS                               [demo] instruction counts: PASS
[demo] RESULT: PASS
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/rbd-benchmarks__rbd-benchmarks.git
cd rbd-benchmarks__rbd-benchmarks
docker build -f docker/Dockerfile -t rbd-benchmarks:demo .
docker run --rm rbd-benchmarks:demo
```
The full experiment with 100 000 inputs (2 GB of CSV, about 20 minutes) is `docker/run_full.sh` in the branch of the pull request. Build on the machine that runs it: RobCoGen's code is compiled with `-march=native`.

## Limitations / notes

Defects seen in a run or confirmed by reading:
- `experiments/run_all_check.sh` ignores failures: it printed `Done!` and returned 0 with 17 of 36 good results. With the two build problems below solved, 31 of 36 are good; with `check_rbdjl` repaired, 35 of 36.
- `testbenches/rbdjl/check_rbdjl/check_rbdjl.cc:197` reads the expected values in RBDL's joint order, so HyQ and Atlas fail; lines 204 and 216 compare nq instead of nv values; the mass matrix loop (line 210) starts at a stale column index and compares nothing, so it always passes. Lines 67 and 69 do not compile with Clang 6.
- `testbenches/pinocchio/pinocchio.mk` sets no run path: on Ubuntu 18.04 the Pinocchio programs do not find `libpinocchio.so`.
- `model.gravity = Eigen::Vector3d(0,0,0)` (`time_pinocchio.cc:78`, `check_pinocchio.cc:70`, `terr_pinocchio.cc:78`, `likwid_pinocchio.cc:190`) assigns 3 values to a 6-vector, an out-of-bounds read hidden by `-DNDEBUG` (the assertion fails without it). It did not change the results here.
- `robcogen.atlas.aba` misses upstream's absolute limit of 0.01: error 8.5 on an acceleration of 1348, 0.6 %.
- RobCoGen's library is compiled with `-march=native`, the other C++ libraries without it. The paper does not say this; its effect was not measured.
- RobCoGen 0.5.1 also generates regular inverse dynamics for floating bases (`id_fully_actuated`), which agrees with our RNEA up to the model mismatch above; the benchmark times only the hybrid `id` (`time_robcogen.cc:131`).

Not run: LIKWID (no access to hardware counters), the per-sample `run_all_terr.sh`. The cells of Figs. 3 and 5-7 were not tested.

## Reviewer note (2027-01-01)

- All 63 medians were recomputed from `times.csv` with separate code and agree; the defects in `check_rbdjl.cc` and the `-march=native` flag of RobCoGen (`robcogen_cmakelists_dont_align_statically.patch:7-8`) were confirmed in the source.
- Label: `partial` follows from the rule as written. **Every run time of Fig. 2 was reproduced**; what fails is upstream's own check script and one near-tie (Atlas mass matrix) that this shared machine cannot resolve.

## Test of this branch

Built from a fresh clone and run on a second computer on 2027-01-01: Intel i7-11700KF (8 cores, AVX-512), turbo on, 4.5-4.95 GHz measured around the timed sections, timing container pinned to one core, load of the host 1.2-1.9, 2 % median use of the sibling thread. CPU limit 3 cores, memory limit 16 GB. The build took 15 minutes.

**Change after the first run.** The first demo on this computer ended with FAIL: valgrind cannot decode the AVX-512 instructions that `-march=native` selects here, so RobCoGen's instructions were not counted. `build_benches.sh` now also compiles RobCoGen's code with `-march=skylake` (the instruction set of the paper's i7-7700), only for this count; the limits are the same. The counts are those of the first computer within 0.4 %. The timing uses `-march=native` as before. The demo now ends with PASS (1.6 minutes).

**Fig. 2** (`docker/run_full.sh`, 100 000 inputs, 10 non-consecutive passes, 10 minutes). Paper / first computer / second computer, medians scaled to 3.6 GHz, recomputed with separate code. The second CPU is newer, so the frequency scaling does not make the absolute times comparable; only the order and the ratios count. Spread of the ten runs at most 11 %.

| us | RBDL | Pinocchio | RBD.jl | RobCoGen |
|---|---|---|---|---|
| FD iiwa | 1.9 / 2.10 / 1.93 | 1.3 / 1.46 / 1.37 | 2.6 / 2.85 / 2.96 | 1.1 / 1.17 / 1.08 |
| FD HyQ | 3.9 / 4.42 / 4.75 | 3.2 / 3.62 / 3.96 | 5.2 / 5.77 / 5.71 | 2.4 / 2.63 / 2.98 |
| FD Atlas | 9.2 / 10.27 / 9.76 | 6.7 / 7.55 / 7.50 | 15.3 / 16.48 / 14.75 | 5.9 / 6.14 / 6.72 |
| MM iiwa | 1.03 / 1.09 / 1.01 | 0.65 / 0.79 / 0.63 | 0.98 / 1.10 / 0.95 | 0.6 / 0.65 / 0.53 |
| MM HyQ | 2.3 / 2.40 / 2.18 | 1.24 / 1.41 / 1.23 | 2.2 / 2.19 / 1.92 | 1.1 / 1.17 / 1.03 |
| MM Atlas | 6.17 / 6.73 / 6.00 | 3.5 / 4.00 / 3.34 | 4.95 / 5.31 / 4.79 | 3.54 / 3.86 / 4.05 |
| ID iiwa | 0.85 / 0.83 / 0.82 | 0.77 / 0.91 / 0.79 | 1.28 / 1.49 / 1.31 | 0.6 / 0.60 / 0.50 |
| ID HyQ | 1.56 / 1.56 / 1.55 | 1.5 / 1.53 / 1.48 | 2.43 / 2.77 / 2.38 | 6.75 / 7.92 / 8.04 |
| ID Atlas | 3.7 / 3.96 / 3.65 | 3.5 / 3.74 / 3.50 | 5.6 / 6.27 / 5.50 | 16 / 18.25 / 18.39 |

- All 36 cells are again inside the tolerance (ratio 0.83-1.24). The five ordering claims other than the Atlas mass matrix hold, and Pinocchio's lead over RBDL for ID (3-5 % HyQ, 4-6 % Atlas) is present in each of the ten passes.
- Mass matrix of Atlas: Pinocchio is faster in all ten passes, as in the paper, but by 21 % (RobCoGen's time over Pinocchio's) where the paper has about 1 %. The criterion allowed 15 % for "slightly faster", so the script prints "does not hold". With the 10 000 inputs of the demo it is a tie (RobCoGen 2 % faster).
- GCC 7 against Clang 6: Pinocchio FD 70/53/61 % slower, RBDL 31 % slower on average, RobCoGen ID 39 % (HyQ) and 45 % (Atlas) faster, RobCoGen FD within 5 %. RobCoGen's mass matrix is 32-41 % slower with GCC here; the paper and the first computer have "roughly the same". Not explained.

**Upstream's checks** (`experiments/run_all_check.sh`, good results of 36):

| | good | exit code |
|---|---|---|
| as shipped, Clang 6 | 17 | 0 |
| as shipped, test benches with g++ 7, `LD_LIBRARY_PATH` set for `libpinocchio.so` | 31 | 0 |
| `docker/suggested_fixes.patch`, Clang 6 | 35 | 1 (names `robcogen.atlas.aba`) |

Each point of `check_rbdjl.cc` alone: reading `csv/rbdjl` instead of `csv/rbdl` turns the four failures (HyQ and Atlas, ID and FD) into good results; the files differ in the order of the joints and in the coordinates of the floating base. The loops to `nq` instead of `nv` read one element too many for a floating base, which changed no result here. The mass matrix loop makes 0 comparisons as shipped, and 28, 171 and 666 with `rowN = colN`, all good.

**`model.gravity = Eigen::Vector3d(0,0,0)`** (Pinocchio 2.0.0): the type is `Motion`, and `operator=` (`motion-dense.hpp:89`) asserts a size of 6. With `-DNDEBUG` the three angular values are read behind the vector: in a small test they became 7 instead of 0, and AddressSanitizer reports the read. Pinocchio's checks are good all the same.

**Instruction set.** RobCoGen's generated CMake file contains `-march=native` by default. The paper says that the default flags of this file were used, but does not name this one (this corrects "Limitations" above). RBDL and Pinocchio are built for generic x86-64. Times in us at 3.6 GHz, medians of 10 passes, same computer:

| | RobCoGen native (as shipped) | RobCoGen `-march=skylake` | RobCoGen generic | Pinocchio generic (as shipped) | Pinocchio native | RBDL generic (as shipped) | RBDL native |
|---|---|---|---|---|---|---|---|
| FD iiwa | 1.08 | 1.10 | 1.56 | 1.37 | 1.29 | 1.93 | 1.79 |
| FD HyQ | 2.96 | 3.01 | 3.40 | 3.95 | 3.67 | 4.77 | 3.85 |
| FD Atlas | 6.82 | 6.97 | 7.85 | 7.50 | 7.20 | 9.74 | 8.96 |
| MM iiwa | 0.53 | 0.55 | 0.60 | 0.63 | 0.63 | 1.00 | 0.99 |
| MM HyQ | 1.04 | 1.04 | 1.44 | 1.23 | 1.24 | 2.18 | 2.09 |
| MM Atlas | 4.05 | 4.08 | 4.73 | 3.33 | 3.34 | 6.02 | 5.88 |
| ID iiwa | 0.50 | 0.50 | 0.55 | 0.80 | 0.80 | 0.82 | 0.82 |
| ID HyQ | 8.04 | 8.00 | 8.39 | 1.48 | 1.48 | 1.55 | 1.54 |
| ID Atlas | 18.39 | 17.89 | 20.00 | 3.48 | 3.53 | 3.65 | 3.60 |

With `-march=native` for all three C++ libraries the order of Pinocchio and RobCoGen is the one of the shipped setting in all nine cells. Without it for all three, Pinocchio would be faster than RobCoGen also for FD iiwa, FD Atlas and MM HyQ. For these builds the flag was replaced in the generated `CMakeLists.txt` of RobCoGen, and added with `CXXFLAGS` to the library and the test bench of RBDL and Pinocchio (their 18 checks are good). RBD.jl was not changed.

Not tested here: LIKWID, `run_all_terr.sh`, Figs. 3 and 5-7.
