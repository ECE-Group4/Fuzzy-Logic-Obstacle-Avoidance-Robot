#!/usr/bin/env bash
set -e

echo "=== Fuzzy Logic Obstacle Avoidance Robot (KS0489 4WD): Build & Verification ==="
echo ""

echo "[1/4] Running Python Fuzzy Controller Self-Tests..."
python3 simulation/fuzzy_controller.py

echo ""
echo "[2/4] Verifying C++ <-> Python Parity, Header Sync & Monotonicity..."
python3 simulation/verify_parity.py

echo ""
echo "[3/4] Generating Membership Functions, Speed Curve & Block Diagram..."
python3 simulation/generate_plots.py

echo ""
echo "[4/4] Printing Expected Outputs Table..."
python3 simulation/robot_simulation.py --table

echo "=== Done! All code, parity checks, and plots verified. ==="
