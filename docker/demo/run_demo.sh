#!/bin/bash
# Headless RicMonk demo: see docker/demo/run_demo.py
export MPLBACKEND=Agg
cd /ricmonk
exec python3 -u /opt/demo/run_demo.py "$@"
