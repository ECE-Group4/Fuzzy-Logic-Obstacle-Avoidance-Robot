.PHONY: all sim plot demo verify observe clean help

PYTHON ?= python3

all: plot sim verify

plot:
	@echo "Generating plots..."
	@$(PYTHON) simulation/generate_plots.py

sim:
	@echo "Running simulation..."
	@$(PYTHON) simulation/robot_simulation.py --table

demo:
	@echo "Running demo approach simulation..."
	@$(PYTHON) simulation/robot_simulation.py --demo

verify:
	@echo "Verifying C++ <-> Python FLC parity and KS0489 obstacle trajectory..."
	@$(PYTHON) simulation/verify_parity.py

observe:
	@echo "Observing live KS0489 hardware over /dev/ttyUSB0..."
	@$(PYTHON) simulation/observe_live_hardware.py --port /dev/ttyUSB0 --frames 10 --test-commands

clean:
	@echo "Cleaning temporary files..."
	@rm -rf simulation/__pycache__

help:
	@echo "Available targets:"
	@echo "  make all     - Generate plots, run simulation, and verify C++/Python parity"
	@echo "  make plot    - Generate SVG and PNG plots in images/"
	@echo "  make sim     - Display experimental results table"
	@echo "  make demo    - Run interactive terminal approach simulation"
	@echo "  make verify  - Run C++ <-> Python parity & KS0489 trajectory checks"
	@echo "  make observe - Run live hardware component & sensor check on /dev/ttyUSB0"
	@echo "  make clean   - Clean temporary pycache files"
