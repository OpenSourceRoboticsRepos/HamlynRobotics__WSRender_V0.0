# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

WSRender (Zhang, Cursi, Yang, RA-L 2019) is a MATLAB toolbox for workspace analysis and
visualisation of robotic manipulators: it samples joint space, computes the reachable workspace
(Cartesian points), local performance indices per pose (manipulability, inverse condition
number, minimum singular value, order-independent manipulability, harmonic-mean manipulability,
isotropy, and their dynamic variants), global indices (mean of max-normalised local indices),
workspace volume (MATLAB `boundary`/`alphaShape`), and multi-robot interaction / master-slave
scaling analyses. Most interaction is through GUIDE GUIs (`*.fig` + `*.m`). It depends on Peter
Corke's Robotics Toolbox (10.x: `SerialLink`, `fkine` returning SE3 with `.T`, `jacob0`,
`tb_optparse`, `mdl_*` models) and MATLAB built-ins (`boundary`, `alphaShape`, `libpointer`,
`degtorad`). `C++/` is a separate small Orocos-KDL workspace generator (not used by the MATLAB code).

## Layout

- `WSRender.m` - script example (Spherical robot). `WSRender_GUI.m`, `GUI.m`, `MultiRobot_GUI.m`,
  `Customized.m`, `Visual_C_Plus.m` - GUIDE GUIs (need MATLAB display).
- `Functions/` - core: `BuildRobot` (robot library, modified DH + qlim), `Generate_Joint` (grid or
  Monte-Carlo joint samples; `Couple=0` samples only the first N-3 joints, wrist at mid-range),
  `ReachableWS_Indices` (fkine + jacob0 + `Local_Evaluation` per pose, normalisation, volumes),
  `GlobalEvaluate`, `Boundary_WS`, `ReadFiles` (reads `Config/*.txt` from `pwd`), visualisation.
- `UseCases/Ex1..Ex4` - paper use cases (single robot, bimanual, multi-robot, scaling);
  `UseCases/Extended_Functions/Global_One_Robot.m` is the single-robot pipeline.
  `Ex1_SingleEvaluate.m` contains the authors' reference global-index values in comments.
- `Config/` - index lists, parameters, robot placement. Results are saved to `pwd/Data/`.

## Run (MATLAB)

From the repo root: `addpath(genpath(pwd))`, then run `UseCases/Ex1_SingleEvaluate/Ex1_SingleEvaluate.m`
or `WSRender_GUI`. Needs RTB 10 and MATLAB R2017b+ (`boundary`, `alphaShape`).

## Docker (replication, GNU Octave, CPU only)

```bash
docker build --progress=plain -t osrr/hamlynrobotics__wsrender_v0.0:demo .
docker run --rm --name osrr_wsrender osrr/hamlynrobotics__wsrender_v0.0:demo
```

- Base `gnuoctave/octave:9.4.0`; `docker/run_demo.m` runs Ex1 sections 4 (dVRK vs Phantom Omni,
  N=60 samples/joint, paper Use Case 1) and 5 (Puma560-AKB vs Stanford, N=40) through
  `BuildRobot -> Global_One_Robot` headless (`'Off'` plotting) and compares the six kinematic
  global indices with the authors' values; prints `[demo] RESULT: PASS|FAIL`.
  Env `WSR_N_UC1`, `WSR_N_UC5`, `WSR_TOL` override sampling and tolerance.
- RTB 10 does not run in Octave (`matlab.mixin.Copyable`, classdef object arrays, SE3), so
  `docker/octave_shims/` holds a minimal kinematics-only port (`Link`, `Revolute`, `Prismatic`,
  `SerialLink` with `fkine`/`jacob0`, kinematic `mdl_puma560akb`/`mdl_stanford`, `transl`) and
  stand-ins for `boundary` (Delaunay alpha shape with MATLAB's critical-alpha/shrink logic, no
  hole filling), `libpointer` (identity), `degtorad`, `verLessThan`. `tb_optparse.m` is fetched
  unmodified from spatialmath-matlab. Dynamics (`inertia`) and GUIs are not ported.
- Run from a writable work dir (`WSRENDER_WORK`, default `/tmp/wsrender_work`) with `Config/`
  and `Data/` because the toolbox reads/writes relative to `pwd`.
