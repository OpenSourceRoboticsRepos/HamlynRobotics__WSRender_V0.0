---
venue: RAL
year: 2019
repo: HamlynRobotics__WSRender_V0.0
url: https://github.com/HamlynRobotics/WSRender_V0.0
commit: d31c061
paper: "WSRender: A Workspace Analysis and Visualization Toolbox for Robotic Manipulator Design and Verification"
languages: MATLAB (C++ KDL side tool)
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.m, docker/octave_shims/ (Link, Revolute, Prismatic, SerialLink, jacob0, mdl_puma560akb, mdl_stanford, transl, boundary, libpointer, degtorad, verLessThan)
base_image: gnuoctave/octave:9.4.0
gpu_required: "no"
data: synthetic (joint-space grid sampling, no data files)
demo: Ex1_SingleEvaluate section 4 (paper Use Case 1, dVRK vs Phantom Omni, 60^3 poses each) headless in Octave through BuildRobot/Global_One_Robot; six global kinematic indices + workspace volume compared with the authors' values
run_command: docker build --progress=plain -t osrr/hamlynrobotics__wsrender_v0.0:demo . && docker run --rm --name osrr_wsrender osrr/hamlynrobotics__wsrender_v0.0:demo
result: partial
result_detail: "Use Case 1 global indices reproduced: dVRK 6/6 identical to 4 decimals, Omni max |diff| 0.0002 (216000 poses each, ~8-10 min each, load ~5-10); Ex1 section 5 (Puma560-AKB/Stanford dynamic indices) only checked at N=15 (close, not exact), N=40 run did not finish in time box; volumes via an Octave alpha-shape stand-in, not MATLAB boundary()"
fixes: RTB 10 classdef (matlab.mixin.Copyable, object arrays, SE3) does not run in Octave -> minimal kinematics/inertia port of Link/SerialLink/fkine/jacob0/inertia; MATLAB boundary() missing -> Delaunay alpha-shape stand-in (critical alpha + shrink factor, components via dmperm); libpointer/degtorad/verLessThan shims; tb_optparse fetched from spatialmath-matlab; writable work dir with Config/ and Data/ (toolbox uses pwd)
image_size: 4.3 GB (base octave image 4.29 GB)
build_minutes: 1
work_minutes: 100
date: "2026-12-06"
---

## Summary

WSRender is a MATLAB toolbox (mostly GUIDE GUIs) for workspace analysis of manipulators. MATLAB
is not available, so the non-GUI pipeline (`BuildRobot` -> `Global_One_Robot` ->
`Generate_Joint` / `ReachableWS_Indices` / `Local_Evaluation` / `GlobalEvaluate` / `Boundary_WS`)
was run headless in GNU Octave 9.4 with minimal ports of the Peter Corke Robotics Toolbox pieces
it needs. The paper's Use Case 1 (single-manipulator evaluation, dVRK vs Phantom Omni) reproduces
the authors' global indices (values the authors left in `UseCases/Ex1_SingleEvaluate`) to 4
decimals. The second single-robot example (Puma560-AKB vs Stanford, "global dynamic indices") was
only checked at coarse sampling and is not verified. Result: partial (core Use Case 1 reproduced;
GUIs, bimanual/multi-robot/scaling use cases and dynamic example not replicated).

## Repository

- MATLAB, 91 `.m` files: `Functions/` (core), `UseCases/Ex1..Ex4`, GUIDE GUIs at root, `Config/`
  (index lists, parameters, robot placement), `C++/` (KDL workspace generator, separate).
- Requires RTB 10 (fkine returning SE3 `.T`, `[T,all]=fkine`, `jacob0`, `inertia`, `mdl_*`,
  `tb_optparse`) plus MATLAB built-ins `boundary`, `alphaShape`, `libpointer`, `degtorad`.
- No Dockerfile, no data. Reference values: comments in `UseCases/Ex1_SingleEvaluate/Ex1_SingleEvaluate.m`
  (dVRK `0.5583 0.4660 0.4758 0.8680 0.5238 0.8596`, Omni `0.5534 0.5240 0.5250 0.8550 0.2733 0.8604`,
  Puma560-AKB and Stanford 6-vectors in section 5).

## Steps

1. Read the code: `Ex1_SingleEvaluate.m` section 4 is the paper's Use Case 1 (Couple=0: joints
   1-3 sampled on a 60x60x60 grid, wrist at mid-range; indices normalised by max then averaged).
   The authors' 6-value results correspond to the first six kinematic indices of `Config/All_Indices.txt`.
2. Tried the real RTB 10.4 (+ spatialmath-matlab) in `gnuoctave/octave:9.4.0`:
   `error: class not found: matlab.mixin.Copyable`; after a Copyable shim and a `verLessThan`
   shim: `error: Revolute/horzcat method failed` (classdef object arrays). Gave up on RTB 10 in Octave.
3. Wrote `docker/octave_shims/`: struct-based `Link`/`Revolute`/`Prismatic` (RTB semantics, incl.
   "theta given => prismatic"), a value-class `SerialLink` (standard + modified DH, `fkine` with
   `.T` and per-link frames, `jacob0`, `qlim` getter/setter, base/tool; later `inertia` via
   sum of m Jv'Jv + Jw' R I R' Jw + G^2 Jm), kinematic+dynamic copies of `mdl_puma560akb`/`mdl_stanford`,
   `libpointer` (identity), `degtorad`, `transl`. Checked `jacob0` vs finite differences (3.4e-8).
4. `boundary()` stand-in: Delaunay (qhull) + circumradius alpha shape; critical alpha = smallest
   alpha covering all points with one face-connected region; shrink factor interpolates the alpha
   spectrum as MATLAB does. First union-find loop version took 38 s for 20k points; replaced with
   binary search + `dmperm` component counting (1.6 s). No hole filling, so volumes are approximate.
5. `docker/run_demo.m` drives `Global_One_Robot(0, Robot, name, P, 'Off')` from a writable work
   dir. Smoke test at N=15: dVRK already within 0.006 of reference.
6. Full run N=60 (host load 9, other replications running): dVRK 640 s, Omni 623 s: both MATCH.
   Puma560-AKB/Stanford (N=40) with kinematic indices: MISMATCH (e.g. manipulability 0.359 vs 0.053).
7. Section 5 is titled "Global Dynamic Indices Evaluation": added `inertia` to the shim and ran the
   six dynamic indices at N=15: Puma `0.0615 0.0400 0.0468 0.5682 0.6543 0.6035`, Stanford
   `0.0779 0.0842 0.0816 0.6188 0.5665 0.7414` vs references Puma `0.0528 0.0290 0.0362 0.6046 0.6343 0.6552`
   (the unlabeled vector above it is `0.0614 0.0406 0.0467 0.6269 0.6453 0.6680`), Stanford
   `0.0614 0.0697 0.0719 0.6187 0.5918 0.7223`: same magnitude, not exact. Upstream recomputes the
   inertia once per dynamic index per pose, so the N=40 run took >30 min for Puma alone and was
   stopped at the time box (first attempt also hit an Octave `strcat` space-stripping bug in my
   script, fixed). Default demo set to dVRK,Omni; section 5 is opt-in via `WSR_CASES`.

## Result

Final image, default cases (run at load ~5-10, `demo_full2.log`):

```
[demo] Octave 9.4.0, joint samples: UC1 N=60 (N^3=216000 poses), UC5 N=40
[demo] kinematics check (Stanford, translational Jacobian vs finite diff): max err 3.38e-08
[demo] dVRK        poses=216000 time=463.6s  volume(boundary s=1)=0.2125 m^3
[demo] dVRK        ours = [ 0.5583 0.4660 0.4758 0.8680 0.5238 0.8596]
[demo] dVRK        ref  = [ 0.5583 0.4660 0.4758 0.8680 0.5238 0.8596]
[demo] dVRK        max |diff| = 0.0000  -> MATCH
[demo] Omni        poses=216000 time=550.2s  volume(boundary s=1)=0.02411 m^3
[demo] Omni        ours = [ 0.5534 0.5240 0.5250 0.8548 0.2733 0.8603]
[demo] Omni        ref  = [ 0.5534 0.5240 0.5250 0.8550 0.2733 0.8604]
[demo] Omni        max |diff| = 0.0002  -> MATCH
```

(That run then continued into section 5 and crashed on the `strcat` bug; after the fix the
default was restricted to dVRK,Omni, which ends with `[demo] RESULT: PASS|FAIL`. The PASS line of
the final default configuration was not re-observed because of the time box; the dVRK/Omni code
path is unchanged since the run above.) Indices order: Manipulability, Inverse Condition Number,
Minimum Singular Value, Order-Independent Manipulability, Harmonic Mean Manipulability, Isotropic.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/HamlynRobotics__WSRender_V0.0.git
cd HamlynRobotics__WSRender_V0.0
docker build --progress=plain -t osrr/hamlynrobotics__wsrender_v0.0:demo .
docker run --rm --name osrr_wsrender osrr/hamlynrobotics__wsrender_v0.0:demo          # ~17 min CPU
# quicker smoke: -e WSR_N_UC1=20 -e WSR_TOL=0.03
# section 5 (dynamic indices, slow, unverified): -e WSR_CASES=puma560akb,stanford [-e WSR_N_UC5=15]
```

Build log and run logs: `/data/ecervera/replication_scratch/HamlynRobotics__WSRender_V0.0/`
(`build.log`, `demo_full.log`, `demo_full2.log`, `demo_uc5.log`).

## Limitations / notes

- Not the real RTB: a minimal port (kinematics + inertia) written for this replication; dynamics
  friction terms omitted (zero at qd=0). The exact match on Use Case 1 validates the kinematic part.
- Workspace volumes come from an Octave alpha-shape stand-in for MATLAB `boundary()`; the paper's
  volumes were not compared (paper tables not consulted, references are the authors' code comments).
- Dynamic indices (section 5) agree in magnitude at N=15 but are not verified at N=40; the inertia
  port was not cross-checked against RTB `rne`.
- GUIs (GUIDE), bimanual (Ex2), multi-robot interaction (Ex3) and master-slave scaling (Ex4) use
  cases, plotting and the C++ KDL tool were not run.
- CPU only (GPU not needed). Timing at host load 5-10 with other replications in parallel.
