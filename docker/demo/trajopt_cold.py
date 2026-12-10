#!/usr/bin/env python3
"""Cold-start trajectory optimisation (no reference-trajectory warm start).

The upstream hyperparameters set useRefTraj=1, and for ZF/BF/FB the bundled <M>_ref_traj.csv equals
the bundled <M>_traj.csv, so simulateTrajOpt.py starts at the solution. The upstream useRefTraj=0
branch is broken (it stacks the 6-D initial state with the 4-D task-space target c*_f), so this script
keeps trajopt() unchanged but replaces the warm-start loader (trajopt_utils.fit_polynomial) with the
straight-line first-order hold over [0, t_f_hat] described in the paper (Sec. III): from x0 to the
joint configuration reaching c*_f by inverse geometry (tail angle 0, zero velocities).
Usage (cwd = .../trajectory_optimization): python3 trajopt_cold.py ZB|ZF|BF|FB
Prints one line "COLD <M> success=<bool> T=... tip_f=(y,z) int(u^2)=... max|u|=... rmse_vs_bundled=..."
"""
import sys, time
sys.path.append("direct_collocation/")
sys.path.append("../../../../utilities/")
import numpy as np
import pandas as pd
from trajopt_utils import create_acromonk_plant, trajopt, load_default_hyperparameters
from utils import forward_kinematics, inverse_geometry
import trajopt_utils
from pydrake.all import PiecewisePolynomial

m = sys.argv[1]
hp = load_default_hyperparameters(m, 0.34)
th1, th3 = inverse_geometry(hp.final_state[0], hp.final_state[1], "arm")
xf = np.array([th1, 0.0, th3, 0.0, 0.0, 0.0])  # phi = theta3 - theta2, theta2 = 0
x0 = np.array(hp.initial_state, dtype=float)
guess = PiecewisePolynomial.FirstOrderHold(hp.init_guess, np.column_stack((x0, xf)))
trajopt_utils.fit_polynomial = lambda data: (guess, None, None, None, None)
plant, context, _ = create_acromonk_plant(hp.ladder_distance)
t0 = time.time()
try:
    result, dircol, _ = trajopt(plant=plant, context=context, hyper_parameters=hp, traj=m)
    ok = True
except AssertionError:
    ok = False
wall = time.time() - t0
if not ok:
    print(f"COLD {m} success=False wall={wall:.1f}s")
    sys.exit(0)
x = dircol.ReconstructStateTrajectory(result)
u = dircol.ReconstructInputTrajectory(result)
ts = np.linspace(x.start_time(), x.end_time(), 1000)
X = np.hstack([x.value(t) for t in ts])
U = np.hstack([u.value(t) for t in ts])
y, z = forward_kinematics(X[0, -1], X[1, -1] + X[2, -1], "arm")
u2 = float(np.trapz((U ** 2).sum(0), ts))
ref = pd.read_csv(f"/tmp/bundled_trajectories/direct_collocation/{m}/{m}_traj.csv")
s = np.linspace(0, 1, 200)
rm = [float(np.sqrt(np.mean((np.interp(s, ts / ts[-1], X[i]) - np.interp(s, ref.time / ref.time.iloc[-1], ref[c])) ** 2)))
      for i, c in enumerate(["arm1_Ang_pos", "tail_Ang_pos", "phi_pos"])]
print(f"COLD {m} success=True T={x.end_time():.3f}s tip_f=({y:+.3f},{z:+.3f}) int(u^2)={u2:.3f} "
      f"max|u|={np.abs(U).max():.2f}Nm cost={result.get_optimal_cost():.2f} "
      f"rmse_vs_bundled[arm1,tail,phi]=({rm[0]:.3f},{rm[1]:.3f},{rm[2]:.3f})rad wall={wall:.1f}s")
