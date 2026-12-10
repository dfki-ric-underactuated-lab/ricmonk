#### CPU-only, headless replication image for RicMonk (ICRA 2024).
####
#### Debian 12 bookworm (glibc 2.36; Debian 13/glibc 2.41 refuses Drake 1.21's exec-stack MOSEK lib),
#### Python 3.10 + pip Drake 1.21.0 (Sep 2023, the era of the repository; ships SNOPT) +
#### pandas 2.0.3 (as in software/python/simulation/requirements.txt) + numpy 1.23.5 (utils.save_data calls np.vstack(dict.values()), an error since numpy 1.24) + matplotlib.
#### The upstream scripts are interactive (input()) and open a Meshcat server + matplotlib windows;
#### the demo driver feeds their prompts through stdin and uses MPLBACKEND=Agg, so nothing is
#### patched in the upstream code.
####
#### Build (from the repository root; hardware/ and docs/ are excluded by .dockerignore):
####   docker build --progress=plain -t osrr/dfki-ric-underactuated-lab__ricmonk:demo .
####
#### Run the headless demo (~5-10 min on CPU; prints "[demo] RESULT: PASS|FAIL"):
####   docker run --rm --name osrr_ricmonk osrr/dfki-ric-underactuated-lab__ricmonk:demo
#### Stages (docker/demo/run_demo.py):
####   1. TVLQR and PID stabilisation (Drake simulation) of the bundled optimal trajectories
####      ZB/ZF/BF/FB (trajStabilization.py), compared with the bundled closed-loop CSVs;
####   2. direct-collocation trajectory optimisation (simulateTrajOpt.py, SNOPT) of the 4 maneuvers,
####      compared with the bundled trajectories and the paper's Table I constraints;
####   3. TVLQR stabilisation of the newly optimised trajectories;
####   4. analysis of the bundled hardware runs (results/): tracking error, energy, CoT vs Table III.
####   2b. cold-start optimisation (straight-line initial guess) via docker/demo/trajopt_cold.py;
#### Options: -e DEMO_STAGES=1,2,3,4  -e DEMO_COLD=0 (skip 2b)  -e DEMO_OUT=/out (copy CSV/PDF outputs; mount with -v)
####
#### Interactive use of the original scripts:
####   docker run --rm -it --name osrr_ricmonk_sh osrr/dfki-ric-underactuated-lab__ricmonk:demo bash
####   cd software/python/simulation/behavior_control && python3 trajStabilization.py   # ZF, tvlqr
FROM python:3.10-slim-bookworm

ENV DEBIAN_FRONTEND=noninteractive PYTHONUNBUFFERED=1 MPLBACKEND=Agg
RUN apt-get update && apt-get install -y --no-install-recommends libx11-6 libsm6 libxt6 libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*
RUN pip install --no-cache-dir "numpy==1.23.5" "pandas==2.0.3" "matplotlib==3.7.3" "drake==1.21.0"

WORKDIR /ricmonk
COPY . /ricmonk
COPY docker/demo /opt/demo
CMD ["bash", "/opt/demo/run_demo.sh"]
