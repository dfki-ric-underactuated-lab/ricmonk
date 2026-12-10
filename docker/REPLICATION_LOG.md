---
venue: ICRA
year: 2024
repo: dfki-ric-underactuated-lab__ricmonk
url: https://github.com/dfki-ric-underactuated-lab/ricmonk
commit: ca7aff5
paper: "Ricmonk: A Three-Link Brachiation Robot with Passive Grippers for Energy-Efficient Brachiation"
languages: Python (Drake), Jupyter notebook
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/demo/run_demo.sh, docker/demo/run_demo.py, docker/demo/trajopt_cold.py
base_image: python:3.10-slim-bookworm
gpu_required: "no"
data: bundled (URDF, optimised trajectories, Sep-2023 closed-loop sims, recorded hardware runs in results/)
demo: runs the unmodified simulateTrajOpt.py (Drake DirectCollocation+SNOPT) and trajStabilization.py (TVLQR and PID in Drake sim) for ZB/ZF/BF/FB through stdin, plus a cold-start trajopt and an analysis of the hardware logs (energy, CoT vs Table III)
run_command: docker build --progress=plain -t osrr/dfki-ric-underactuated-lab__ricmonk:demo . && docker run --rm --name osrr_ricmonk osrr/dfki-ric-underactuated-lab__ricmonk:demo
result: success
result_detail: 4/4 trajopts solved (warm start reproduces the bundled trajectories exactly; cold start solves 3/4, ZF hits the iteration limit); TVLQR brings the gripper to within 0.2-1.1 cm of the catch point for all 4 maneuvers (PID 0.1-0.6 cm); hardware 6xForward log gives CoT 0.267-0.279 vs the paper's 0.276 (TE definition unstated); 12/12 checks, PASS, 131 s
fixes: Debian 13 base (glibc 2.41) refuses Drake 1.21's exec-stack libmosek -> bookworm; libx11-6/libsm6/libxt6/libglib2.0-0 for pydrake; numpy pinned 1.23.5 (utils.save_data np.vstack(dict.values()) fails on numpy>=1.24); MPLBACKEND=Agg + stdin answers for the interactive scripts; upstream useRefTraj=0 branch broken (6-D vs 4-D stack) -> cold start done by replacing the warm-start loader in docker/demo/trajopt_cold.py
image_size: 783 MB
build_minutes: 3
work_minutes: 30
date: "2026-12-06"
---

## Summary

RicMonk's software pipeline (Drake direct-collocation trajectory optimisation, then TVLQR or PID trajectory stabilisation in a Drake simulation of the fixed-base three-link model) runs headless and CPU-only in Docker. The upstream scripts are not modified. All four atomic behaviours (ZB, ZF, BF, FB) optimise and are stabilised in simulation. The paper's controller (TVLQR) and the PID baseline both bring the swing gripper to the target bar. The bundled hardware logs were analysed, and the Cost of Transport in the paper's Table III is roughly reproduced from the recorded 6x forward run. Hardware experiments are out of reach.

## Repository

- `software/python/simulation/behavior_generation/trajectory_optimization/simulateTrajOpt.py`: interactive (asks for the maneuver and the ladder distance). It runs Drake `DirectCollocation` with SNOPT, warm-started from `data/trajectories/direct_collocation/<M>/<M>_ref_traj.csv`, and writes `<M>_traj.csv`.
- `software/python/simulation/behavior_control/trajStabilization.py`: interactive (asks for the maneuver and the controller, `tvlqr|pid`). It runs a Drake closed-loop sim of `<M>_traj.csv` (FiniteHorizonLQR or PID, torque saturation at 6 Nm) and writes `data/trajectories/closed_loop/<M>_<ctrl>.csv` plus PDF plots.
- `results/*/measured.csv`: recorded hardware runs (single ZB/ZF/BF/FB, 3x and 6x forward, 6x backward, load and disturbance tests).
- `software/python/realSystemTests/`: Raspberry Pi and moteus hardware code (not runnable here).
- No Dockerfile upstream. Requirements are only `pandas~=2.0.3, drake`.

## Steps

1. Read the README, the trajopt and stabilisation code, and the utilities. Both scripts use `input()`, `plt.show()` and Meshcat, and resolve paths by walking up from the CWD. The driver therefore runs them from their own directories with stdin answers and `MPLBACKEND=Agg`. The Meshcat server starts harmlessly inside the container.
2. Fetched the arXiv version of the paper (2403.15762) to get Table I (trajopt hyperparameters), Table II (TVLQR Q/R) and Table III (TE = 15.1947 J, CoT = 0.2760, t = 17 s for five consecutive BF maneuvers, m = 3.3 kg). The code's hyperparameters match Tables I and II (R/K appear there as products of the multipliers).
3. Dockerfile v1 on `python:3.10-slim` with drake==1.21.0 (Sep 2023): `ImportError: libmosek64-...so.10.0: cannot enable executable stack` (that tag is now Debian 13, glibc 2.41). Fix: switched to `python:3.10-slim-bookworm`.
4. `ImportError: libX11.so.6`. Fix: installed libx11-6, libsm6, libxt6 and libglib2.0-0.
5. trajStabilization crashed in `utils.save_data`: `TypeError: arrays to stack must be passed as a "sequence"` (from `np.vstack(dict.values())`). Fix: pinned numpy 1.23.5.
6. Wrote `docker/demo/run_demo.py`:
   - stage 1: TVLQR and PID on the bundled trajectories;
   - stage 2: trajopt for all 4 maneuvers;
   - stage 2b: cold start;
   - stage 3: TVLQR on the new trajectories;
   - stage 4: hardware logs and Table III.
7. First full run: all PASS, but two things needed attention:
   - The bundled closed-loop CSVs (Sep 2023) were simulated on older trajectories and gains (different durations, and R = 25 for ZB instead of 8). Comparing against them is now informational only. Only ZB/PID uses the same desired trajectory, and it is reproduced bit-for-bit (max dev 0.0000 rad).
   - For ZF, BF and FB, `<M>_ref_traj.csv` is identical to `<M>_traj.csv`, so the warm-started trajopt starts at the solution.
8. Added the cold start. The upstream `useRefTraj=0` branch crashes: it runs `column_stack` on the 6-D initial state and the 4-D task-space target. `trajopt_cold.py` keeps `trajopt()` unchanged and substitutes the paper's straight-line first-order-hold guess (from x0 to the inverse-geometry configuration at c*_f, over t_f_hat).

## Result

Final run (`docker run`, CPU-only, 131 s wall; host load average 6.1 at start and 8.2 at end, other replications running in parallel):

```
stab_bundled ZB tvlqr T=2.92s |err|=0.8cm RMSE[rad] arm1=0.001 tail=0.001 phi=0.012 E_mech=11.88J int(u^2)=8.40 max|u|=3.15Nm
stab_bundled ZB pid   T=2.92s |err|=0.4cm RMSE[rad] arm1=0.005 tail=0.013 phi=0.003 E_mech=11.67J int(u^2)=8.15
stab_bundled ZF tvlqr T=3.55s |err|=0.3cm ... E_mech=11.89J int(u^2)=6.68 max|u|=6.00Nm
stab_bundled ZF pid   T=3.55s |err|=0.6cm ... E_mech=11.36J int(u^2)=6.54
stab_bundled BF tvlqr T=2.27s |err|=0.2cm ... E_mech=3.08J  int(u^2)=0.62 max|u|=1.54Nm
stab_bundled BF pid   T=2.27s |err|=0.2cm ... E_mech=3.05J  int(u^2)=0.61
stab_bundled FB tvlqr T=2.07s |err|=1.1cm ... E_mech=3.87J  int(u^2)=1.77 max|u|=3.31Nm
stab_bundled FB pid   T=2.07s |err|=0.1cm ... E_mech=4.03J  int(u^2)=1.88
stage1 ZB pid: same desired traj as bundled closed-loop sim -> max |q_this - q_bundled| = 0.0000 rad
trajopt ZB/ZF/BF/FB: SolutionResult.kSolutionFound, 4-8 s each; new == bundled (RMSE 0.000 rad)
   ZB: T=2.916s int(u^2)=8.38 max|acc|=63 max|jerk|=2465 | ZF: T=3.553s int(u^2)=6.66 max|acc|=555 max|jerk|=13072
   BF: T=2.272s int(u^2)=0.61 max|acc|=224 max|jerk|=3414 | FB: T=2.067s int(u^2)=1.77 max|acc|=110 max|jerk|=2635
COLD ZB success=True T=3.613s int(u^2)=10.04 (differs from bundled: phi RMSE 2.0 rad, other local optimum)
COLD ZF success=False (SNOPT kIterationLimit)
COLD BF success=True T=3.713s int(u^2)=0.68
COLD FB success=True T=2.067s identical to bundled (RMSE 0.000)
stab_new ZB/ZF/BF/FB tvlqr: |err| 0.8/0.4/0.2/1.1 cm
hw TVLQR_ZB  T=2.91s E_mech=10.63J RMSE arm1=0.099 tail=0.153 phi=0.113
hw TVLQR_ZF  T=3.65s E_mech=11.19J RMSE arm1=0.133 tail=0.143 phi=0.054
hw TVLQR_BF  T=2.39s E_mech(swing)=5.55J RMSE arm1=0.237 tail=0.218 phi=0.134
hw TVLQR_FB  T=2.11s E_mech(swing)=7.03J RMSE arm1=0.230 tail=0.185 phi=0.310
hw TVLQR_6xForward T=16.40s swings=6 ; TVLQR_6xBackward T=16.55s swings=6
Table III (paper): RicMonk TE=15.1947 J CoT=0.2760 t=17 s; recorded TVLQR_6xForward: ZF + 5 BF, 16.40 s
  TE candidate net mech. work, 5xBF (release+swing) = 14.69 J -> CoT 0.2670
  TE candidate abs mech. work, 5xBF swings only     = 26.15 J -> CoT 0.4751
  TE candidate int(u_des^2) dt, whole 6x run        = 15.33 J -> CoT 0.2786
  CoT from the paper's TE: 15.1947/(3.3*9.81*1.7) = 0.2761 (paper: 0.2760)
checks passed: 12/12
[demo] RESULT: PASS
```

Comparison:

- **Simulation vs paper.** TVLQR stabilises all four atomic behaviours in simulation, matching the paper's claim. The Table II gains are used.
- **Baseline.** The PID baseline in the repo tracks equally well in the idealised sim (0.1-0.6 cm final error, the same energy within about 5%). The paper only reports TVLQR on hardware, so the sim does not show an advantage for TVLQR.
- **Simulation vs hardware.**
  - Tracking RMSE is 0.001-0.013 rad in simulation against 0.05-0.31 rad on hardware. This is the sim-to-real gap the paper mentions.
  - Mechanical energy per swing on hardware vs TVLQR sim: ZB 10.6 vs 11.9 J, ZF 11.2 vs 11.9 J, BF 5.6 vs 3.1 J, FB 7.0 vs 3.9 J. BF and FB on hardware need about 1.8x the simulated energy (friction and release dynamics are not modelled).
- **Table III.** Five BFs over 5x0.34 m with m = 3.3 kg are consistent with the paper's CoT (15.1947/(3.3·9.81·1.7) = 0.2761). The paper does not define TE. Net mechanical work over the 5 BFs (14.69 J, CoT 0.267) and ∫u*² dt over the whole run (15.33, CoT 0.279) both land within about 3% of the reported 15.19 J / 0.276. The recorded run lasts 16.4 s, against the paper's t = 17 s. The AcroMonk row (8.95 J, 0.3355) comes from another repository and was not rerun.
- **Paper's smoothness limits.** The paper says the hardware cannot track trajectories with |jerk| > 3000 rad/s³ or |acc| > 200 rad/s². The bundled ZF (555 rad/s², 13072 rad/s³, measured on the 1 kHz cubic-spline resampling) and BF (224, 3414) exceed these numbers. This is probably due to spline endpoint effects.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/dfki-ric-underactuated-lab__ricmonk.git
cd dfki-ric-underactuated-lab__ricmonk
docker build --progress=plain -t osrr/dfki-ric-underactuated-lab__ricmonk:demo .
docker run --rm --name osrr_ricmonk osrr/dfki-ric-underactuated-lab__ricmonk:demo
# keep CSV/PDF outputs: -e DEMO_OUT=/out -v $PWD/out:/out ; only some stages: -e DEMO_STAGES=1,4 ; skip cold start: -e DEMO_COLD=0
```

Logs (kept locally, not in the repository): `build_final.log`, `demo_final.log`, `out/` with CSVs, PDF plots and per-script logs; `dl/paper.pdf` is the arXiv version.

## Limitations / notes

- Hardware (moteus QDDs, Raspberry Pi, IMU, passive-gripper release and catch) is not replicable. Gripper heuristics and the state machine are only analysed from the recorded logs.
- The simulation uses the fixed-base model, with no contact, release or catch. "Success" in simulation means the swing gripper ends within 3 cm of the planned catch point. It is not a simulated grasp.
- The warm-started trajopt is a weak test for ZF, BF and FB, because the bundled reference equals the solution. The cold start is the independent check: 3/4 solve, and ZF needs the authors' iterative warm-starting, as the paper describes.
- The bundled closed-loop CSVs and plots in `data/simulation` (Sep 2023) used older trajectories and gains. Only ZB/PID is directly comparable, and it is reproduced exactly.
- The TE definition in Table III is not given in the paper. Two plausible definitions reproduce it within about 3%.
- GPU not used (none needed; the host GPU was down anyway).
