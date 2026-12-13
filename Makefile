.PHONY: all sim plot demo verify observe clean help

PYTHON ?= python3

all: plot sim verify

plot:
	@echo "Generating plots..."
	@$(PYTHON) simulation/generate_plots.py

sim:
	@echo "Running simulation table..."
	@$(PYTHON) simulation/robot_simulation.py --table

demo:
	@echo "Running obstacle approach & withdrawal demo..."
	@$(PYTHON) simulation/robot_simulation.py --demo

verify:
	@echo "Verifying C++ <-> Python FLC parity, header sync, and plateau-free monotonicity..."
	@$(PYTHON) simulation/verify_parity.py

observe:
	@echo "Observing live KS0489 hardware over /dev/ttyUSB0..."
	@$(PYTHON) simulation/observe_live_hardware.py --port /dev/ttyUSB0 --frames 20 --self-test

clean:
	@echo "Cleaning temporary files..."
	@rm -rf simulation/__pycache__

help:
	@echo "Available targets:"
	@echo "  make all     - Generate plots, print expected outputs table, and run full parity verification"
	@echo "  make plot    - Generate SVG and PNG plots in images/"
	@echo "  make sim     - Display expected outputs table (10..200 cm)"
	@echo "  make demo    - Run obstacle approach and withdrawal demo"
	@echo "  make verify  - Run C++ <-> Python parity, header sync, and monotonicity checks"
	@echo "  make observe - Monitor live KS0489 fuzzy telemetry & run MCU self-test on /dev/ttyUSB0"
	@echo "  make clean   - Clean temporary pycache files"
