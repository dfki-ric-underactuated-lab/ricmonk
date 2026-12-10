#!/usr/bin/env python3
"""Headless replication driver for RicMonk (ICRA 2024).

Runs the upstream (interactive) scripts unchanged, feeding their input() prompts via stdin,
and evaluates the CSV files they write:
  1. TVLQR + PID stabilisation of the bundled trajectories (trajStabilization.py)
  2. direct-collocation trajectory optimisation (simulateTrajOpt.py, Drake + SNOPT)
  3. TVLQR stabilisation of the newly optimised trajectories
  4. analysis of the bundled hardware runs in results/ (tracking, energy, CoT vs paper Table III)
Prints "[demo] RESULT: PASS|FAIL".
"""
import os, re, shutil, subprocess, sys, time
import numpy as np
import pandas as pd

REPO = "/ricmonk"
TRAJ_DIR = f"{REPO}/data/trajectories"
STAB_CWD = f"{REPO}/software/python/simulation/behavior_control"
OPT_CWD = f"{REPO}/software/python/simulation/behavior_generation/trajectory_optimization"
BUNDLED = "/tmp/bundled_trajectories"
WORK = "/tmp/demo_out"
MANEUVERS = ["ZB", "ZF", "BF", "FB"]
L_ARM = 0.314645
STAGES = [int(s) for s in os.environ.get("DEMO_STAGES", "1,2,3,4").split(",") if s]
TOL_TIP = 0.03  # m: final gripper position error to count a simulated maneuver as "caught"

checks = []


def log(msg):
    print(f"[demo] {msg}", flush=True)


def check(name, ok):
    checks.append((name, bool(ok)))
    log(f"CHECK {'ok  ' if ok else 'FAIL'} {name}")


def tip(theta1, theta3abs):
    y = L_ARM * np.sin(theta1) + L_ARM * np.sin(theta1 + theta3abs)
    z = -(L_ARM * np.cos(theta1) + L_ARM * np.cos(theta1 + theta3abs))
    return y, z


def run(script, cwd, stdin, tag, timeout=1800):
    t0 = time.time()
    p = subprocess.run([sys.executable, script], cwd=cwd, input=stdin, text=True,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout)
    dt = time.time() - t0
    os.makedirs(f"{WORK}/logs", exist_ok=True)
    with open(f"{WORK}/logs/{tag}.log", "w") as f:
        f.write(p.stdout)
    return p.returncode, p.stdout, dt


def closed_loop_metrics(csv):
    d = pd.read_csv(csv)
    t = d.time.values
    dt = np.gradient(t)
    yd, zd = tip(d.arm1_Ang_pos.values, d.phi_pos.values + d.tail_Ang_pos.values)
    ym, zm = tip(d.arm1_Ang_meas_pos.values, d.arm2_Ang_meas_pos.values)
    err_tip = float(np.hypot(ym[-1] - yd[-1], zm[-1] - zd[-1]))
    rmse = {k: float(np.sqrt(np.mean((d[a] - d[b]) ** 2))) for k, a, b in [
        ("arm1", "arm1_Ang_pos", "arm1_Ang_meas_pos"), ("tail", "tail_Ang_pos", "tail_Ang_meas_pos"),
        ("phi", "phi_pos", "phi_meas_pos")]}
    P = np.abs(d.tail_meas_torque * d.tail_Ang_meas_vel) + np.abs(d.phi_meas_torque * d.phi_meas_vel)
    E = float(np.sum(P * dt))
    U2 = float(np.sum((d.tail_meas_torque ** 2 + d.phi_meas_torque ** 2) * dt))
    return dict(T=float(t[-1]), tip_des=(float(yd[-1]), float(zd[-1])), tip_meas=(float(ym[-1]), float(zm[-1])),
                err_tip=err_tip, rmse=rmse, E=E, U2=U2,
                umax=float(max(np.abs(d.tail_meas_torque).max(), np.abs(d.phi_meas_torque).max())), df=d)


def fmt_cl(m, c, r):
    return (f"{m:2s} {c:5s} T={r['T']:.2f}s tip_des=({r['tip_des'][0]:+.3f},{r['tip_des'][1]:+.3f}) "
            f"tip_sim=({r['tip_meas'][0]:+.3f},{r['tip_meas'][1]:+.3f}) |err|={r['err_tip']*100:.1f}cm "
            f"RMSE[rad] arm1={r['rmse']['arm1']:.3f} tail={r['rmse']['tail']:.3f} phi={r['rmse']['phi']:.3f} "
            f"E_mech={r['E']:.2f}J int(u^2)={r['U2']:.2f} max|u|={r['umax']:.2f}Nm")


def stabilise(maneuvers, controllers, tag):
    out = {}
    for m in maneuvers:
        for c in controllers:
            csv = f"{TRAJ_DIR}/closed_loop/{m}_{c}.csv"
            if os.path.exists(csv):
                os.remove(csv)
            rc, so, dt = run("trajStabilization.py", STAB_CWD, f"{m}\n{c}\n", f"{tag}_{m}_{c}", timeout=900)
            if rc != 0 or not os.path.exists(csv):
                log(f"{tag} {m} {c}: script failed rc={rc}; tail of log:\n" + "\n".join(so.splitlines()[-15:]))
                out[(m, c)] = None
                continue
            dst = f"{WORK}/{tag}/{m}_{c}.csv"
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            shutil.copy(csv, dst)
            r = closed_loop_metrics(dst)
            r["wall"] = dt
            out[(m, c)] = r
            log(f"{tag} " + fmt_cl(m, c, r) + f" wall={dt:.1f}s")
    return out


def traj_metrics(csv):
    d = pd.read_csv(csv)
    t = d.time.values
    dt = np.gradient(t)
    y, z = tip(d.arm1_Ang_pos.values, d.phi_pos.values + d.tail_Ang_pos.values)
    U2 = float(np.sum((d.tail_torque ** 2 + d.phi_torque ** 2) * dt))
    acc = float(max(np.abs(d[c]).max() for c in ["arm1_Ang_acc", "tail_Ang_acc", "phi_acc"]))
    jerk = float(max(np.abs(d[c]).iloc[5:-5].max() for c in ["arm1_Ang_jerk", "tail_Ang_jerk", "phi_jerk"]))
    return dict(T=float(t[-1]), tip=(float(y[-1]), float(z[-1])), U2=U2,
                umax=float(max(np.abs(d.tail_torque).max(), np.abs(d.phi_torque).max())), acc=acc, jerk=jerk, df=d)


def resampled_rmse(d1, d2, cols, n=200):
    s = np.linspace(0, 1, n)
    out = {}
    for c in cols:
        a = np.interp(s, d1.time / d1.time.iloc[-1], d1[c])
        b = np.interp(s, d2.time / d2.time.iloc[-1], d2[c])
        out[c] = float(np.sqrt(np.mean((a - b) ** 2)))
    return out


def stage1():
    log("===== Stage 1: TVLQR / PID stabilisation of the bundled trajectories (Drake sim) =====")
    res = stabilise(MANEUVERS, ["tvlqr", "pid"], "stab_bundled")
    for m in MANEUVERS:
        for c in ["tvlqr", "pid"]:
            r = res.get((m, c))
            if r is None:
                check(f"stage1 {m} {c} simulation ran", False)
                continue
            ref = closed_loop_metrics(f"{BUNDLED}/closed_loop/{m}_{c}.csv")
            n = min(len(ref["df"]), len(r["df"]))
            dev = max(float(np.abs(ref["df"][k].values[:n] - r["df"][k].values[:n]).max())
                      for k in ["arm1_Ang_meas_pos", "tail_Ang_meas_pos", "phi_meas_pos"])
            same_des = len(ref["df"]) == len(r["df"]) and max(
                float(np.abs(ref["df"][k].values - r["df"][k].values).max())
                for k in ["arm1_Ang_pos", "tail_Ang_pos", "phi_pos"]) < 1e-6
            log(f"stage1 {m} {c}: bundled sim (Sep 2023, T={ref['T']:.3f}s, same desired traj: {same_des}): "
                f"|err|={ref['err_tip']*100:.1f}cm E_mech={ref['E']:.2f}J int(u^2)={ref['U2']:.2f}; "
                f"this run: |err|={r['err_tip']*100:.1f}cm E_mech={r['E']:.2f}J "
                f"int(u^2)={r['U2']:.2f}; max |q_this - q_bundled| = {dev:.4f} rad")
            if c == "tvlqr":
                check(f"stage1 {m} TVLQR reaches the bar (final gripper error < {TOL_TIP*100:.0f} cm)", r["err_tip"] < TOL_TIP)
            if same_des:
                log(f"stage1 {m} {c}: {'reproduces' if dev < 0.05 else 'DIFFERS from'} the bundled closed-loop sim "
                    f"(same desired trajectory; bundled gains in data/trajectories/closed_loop/hyperparameters_{m}_{c}.txt)")
            else:
                log(f"stage1 {m} {c}: bundled closed-loop CSV was simulated on an older trajectory -> informational only")
    return res


def stage2():
    log("===== Stage 2: direct-collocation trajectory optimisation (Drake DirectCollocation + SNOPT) =====")
    res = {}
    for m in MANEUVERS:
        rc, so, dt = run("simulateTrajOpt.py", OPT_CWD, f"{m}\n0.34\n", f"trajopt_{m}", timeout=1800)
        ok = rc == 0 and "Solution found? True" in so
        status = re.findall(r"solver status is (.*)", so)
        log(f"trajopt {m}: rc={rc} solved={ok} status={status[-1] if status else '?'} wall={dt:.1f}s")
        if not ok:
            log("tail of log:\n" + "\n".join(so.splitlines()[-15:]))
            check(f"stage2 {m} trajectory optimisation solved", False)
            continue
        dst = f"{WORK}/trajopt/{m}_traj.csv"
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        shutil.copy(f"{TRAJ_DIR}/direct_collocation/{m}/{m}_traj.csv", dst)
        new, old = traj_metrics(dst), traj_metrics(f"{BUNDLED}/direct_collocation/{m}/{m}_traj.csv")
        rm = resampled_rmse(new["df"], old["df"], ["arm1_Ang_pos", "tail_Ang_pos", "phi_pos"])
        for lab, r in [("new    ", new), ("bundled", old)]:
            log(f"trajopt {m} {lab}: T={r['T']:.3f}s tip_f=({r['tip'][0]:+.3f},{r['tip'][1]:+.3f}) int(u^2)={r['U2']:.3f} "
                f"max|u|={r['umax']:.2f}Nm max|acc|={r['acc']:.0f}rad/s2 max|jerk|={r['jerk']:.0f}rad/s3")
        log(f"trajopt {m}: RMSE new vs bundled (time-normalised) [rad]: " +
            " ".join(f"{k}={v:.3f}" for k, v in rm.items()))
        res[m] = (new, old)
        check(f"stage2 {m} trajectory optimisation solved", True)
    return res


def stage2b():
    log("===== Stage 2b: cold-start trajectory optimisation (straight-line guess, useRefTraj=0) =====")
    for m in MANEUVERS:
        p = subprocess.run([sys.executable, "/opt/demo/trajopt_cold.py", m], cwd=OPT_CWD, text=True,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=1800)
        with open(f"{WORK}/logs/trajopt_cold_{m}.log", "w") as f:
            f.write(p.stdout)
        line = [l for l in p.stdout.splitlines() if l.startswith("COLD")]
        log(line[-1] if line else f"COLD {m}: no result (rc={p.returncode}); " + " | ".join(p.stdout.splitlines()[-5:]))
        # informational: not part of PASS/FAIL


def stage3():
    log("===== Stage 3: TVLQR stabilisation of the newly optimised trajectories =====")
    res = stabilise(MANEUVERS, ["tvlqr"], "stab_new")
    for m in MANEUVERS:
        r = res.get((m, "tvlqr"))
        check(f"stage3 {m} TVLQR on new trajectory reaches the bar (< {TOL_TIP*100:.0f} cm)",
              r is not None and r["err_tip"] < TOL_TIP)
    return res


def segments(flag):
    seg, start = [], None
    for i, f in enumerate(flag):
        if f == 1 and start is None:
            start = i
        if f != 1 and start is not None:
            seg.append((start, i)); start = None
    if start is not None:
        seg.append((start, len(flag)))
    return seg


def stage4():
    log("===== Stage 4: bundled hardware runs (results/) =====")
    import glob
    for f in sorted(glob.glob(f"{REPO}/results/*/*/measured.csv")):
        d = pd.read_csv(f)
        t = d.meas_time.values
        dt = np.diff(t, prepend=t[0])
        P = np.abs(np.nan_to_num(d.tail_meas_tau * d.tail_meas_Ang_vel)) + np.abs(np.nan_to_num(d.phi_meas_tau * d.phi_meas_Ang_vel))
        fl = (d.state_machine_flag == 1).values
        e = lambda a, b: np.sqrt(np.nanmean((d[a] - d[b]).values[fl] ** 2))
        log(f"hw {f.split('/')[-2]:45s} T={t[-1]-t[0]:5.2f}s swings={len(segments(d.state_machine_flag.values))} "
            f"E_mech(all)={np.sum(P*dt):6.2f}J E_mech(swing)={np.sum((P*dt)[fl]):6.2f}J "
            f"RMSE[rad] arm1={e('arm1_des_Ang_pos_store','arm1_meas_Ang_pos'):.3f} "
            f"tail={e('tail_des_Ang_pos_store','tail_meas_Ang_pos'):.3f} phi={e('phi_des_Ang_pos_store','phi_meas_Ang_pos'):.3f}")
    # Paper Table III: TE=15.1947 J, CoT=0.2760, t=17 s for 5 consecutive forward (BF) brachiations
    d = pd.read_csv(f"{REPO}/results/multipleBrachiation_tvlqr/TVLQR_6xForward/measured.csv")
    t = d.meas_time.values
    dt = np.diff(t, prepend=t[0])
    seg = segments(d.state_machine_flag.values)
    p = np.nan_to_num(d.tail_meas_tau * d.tail_meas_Ang_vel) + np.nan_to_num(d.phi_meas_tau * d.phi_meas_Ang_vel)
    Pabs = np.abs(np.nan_to_num(d.tail_meas_tau * d.tail_meas_Ang_vel)) + np.abs(np.nan_to_num(d.phi_meas_tau * d.phi_meas_Ang_vel))
    bf = t >= t[seg[1][0]] - 0.3  # from the first front release after ZF
    u2des = np.nan_to_num(d.tail_des_tau_store) ** 2 + np.nan_to_num(d.phi_des_tau_store) ** 2
    m, g, dist = 3.3, 9.81, 5 * 0.34
    cands = {
        "net mech. work, 5xBF (release+swing)": float(np.sum((p * dt)[bf])),
        "abs mech. work, 5xBF swings only": float(sum(np.sum((Pabs * dt)[a:b]) for a, b in seg[1:])),
        "int(u_des^2) dt, whole 6x run": float(np.sum(u2des * dt)),
    }
    log(f"Table III (paper): RicMonk TE=15.1947 J CoT=0.2760 t=17 s; recorded run TVLQR_6xForward: ZF + {len(seg)-1} BF, "
        f"duration {t[-1]-t[0]:.2f} s ({t[-1]-t[seg[1][0]]:.2f} s for the BFs)")
    for k, v in cands.items():
        log(f"  TE candidate {k:40s} = {v:6.2f} J -> CoT = E/(m g d) = {v/(m*g*dist):.4f} (m=3.3 kg, d=5x0.34 m)")
    log(f"  CoT from the paper's TE: 15.1947/(3.3*9.81*1.7) = {15.1947/(m*g*dist):.4f} (paper: 0.2760)")


def main():
    os.makedirs(WORK, exist_ok=True)
    if os.path.exists(BUNDLED):
        shutil.rmtree(BUNDLED)
    shutil.copytree(TRAJ_DIR, BUNDLED)
    log(f"stages {STAGES}; numpy {np.__version__}, pandas {pd.__version__}")
    from pydrake.solvers import SnoptSolver
    import pydrake
    log(f"drake {getattr(pydrake, '__version__', '?')}; SNOPT available: {SnoptSolver().available()}")
    t0 = time.time()
    if 1 in STAGES: stage1()
    if 2 in STAGES: stage2()
    if 2 in STAGES and os.environ.get('DEMO_COLD', '1') == '1': stage2b()
    if 3 in STAGES and 2 in STAGES: stage3()
    if 4 in STAGES: stage4()
    if os.environ.get("DEMO_OUT"):
        out = os.environ["DEMO_OUT"]
        shutil.copytree(WORK, out, dirs_exist_ok=True)
        if os.path.exists(f"{REPO}/results/simulation"):
            shutil.copytree(f"{REPO}/results/simulation", f"{out}/simulation_plots", dirs_exist_ok=True)
        shutil.copytree(f"{TRAJ_DIR}/direct_collocation", f"{out}/direct_collocation", dirs_exist_ok=True)
    n_ok = sum(ok for _, ok in checks)
    log(f"checks passed: {n_ok}/{len(checks)}; total wall time {time.time()-t0:.0f}s")
    for name, ok in checks:
        if not ok:
            log(f"  failed: {name}")
    # PASS = the paper's software pipeline runs: all 4 trajectories optimise and TVLQR (the paper's
    # controller) brings the gripper to the bar on the bundled trajectories.
    core = [ok for name, ok in checks if ("TVLQR reaches" in name or "solved" in name)]
    log(f"RESULT: {'PASS' if core and all(core) else 'FAIL'}")
    sys.exit(0 if core and all(core) else 1)


if __name__ == "__main__":
    main()
