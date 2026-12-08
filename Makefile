# Hearing the Pass - common commands (GNU make, Linux / macOS; on Windows run the commands shown
# by `make help` directly in Git Bash or PowerShell). Nothing here talks to the robot.
#
#   make test                      unit tests (no ROS)
#   make feasibility               feasibility: kinematic sweep (real grid + original-parameter check)
#                                  and the controller-faithful sweep with the shipped config
#   make schedule P=3              data/P003/schedule_P003.csv + .json
#   make demo-offline [P=901]      SYNTHETIC end-to-end demo without ROS (works on the laptop)
#   make demo [P=901]              SYNTHETIC end-to-end demo in Gazebo (needs ROS Noetic + Gazebo 11)
#   make analysis SESSION=data/P003 [OUT=results/P003]   measures + pilot summary of real sessions
#   make check-config              validate config/experiment.yaml and print its warnings

PYTHON ?= python3
P ?= 901
SESSION ?= data
OUT ?= results/analysis
FEAS_OUT ?= results/feasibility
DEMO_ARGS ?=

.PHONY: help test feasibility schedule demo demo-offline analysis check-config

help:
	@sed -n '1,14p' Makefile | sed 's/^# \{0,1\}//'

test:
	$(PYTHON) -m pytest -q

feasibility:
	$(PYTHON) scripts/feasibility_sweep.py --grid real --out $(FEAS_OUT)
	$(PYTHON) scripts/feasibility_sweep.py --grid task --v-h 0.8,1.0,1.2,1.3 --v-robot 1.5 \
	    --trigger-gap 2.0 --offset 0.95 --width 2.7 --h0 3 --out $(FEAS_OUT) --name original_check
	$(PYTHON) scripts/controller_sweep.py --out $(FEAS_OUT)/controller_shipped.md
	@echo "MODEL ESTIMATES (not data): $(FEAS_OUT)/feasibility_real_verdict.md, $(FEAS_OUT)/original_check.md, $(FEAS_OUT)/controller_shipped.md"

schedule:
	$(PYTHON) scripts/make_schedule.py $(P)

demo-offline:
	PYTHON=$(PYTHON) bash scripts/demo_synthetic.sh offline --participant $(P) --force $(DEMO_ARGS)

demo:
	PYTHON=$(PYTHON) bash scripts/demo_synthetic.sh gazebo --participant $(P) --force $(DEMO_ARGS)

analysis:
	$(PYTHON) analysis/compute_measures.py $(SESSION) --out $(OUT)

check-config:
	$(PYTHON) -c "import sys; sys.path.insert(0, 'src'); \
	from hearing_pass.config import load_config, validate; \
	[print('WARNING:', w) for w in validate(load_config())]; print('config OK')"
