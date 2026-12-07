"""Hearing the Pass: shared ROS-free library (docs/INTERFACES.md section 2).

Runs on the laptop (Python 3.8+) and on the robot (ROS Noetic container: Python 3.8.10,
numpy 1.17.4, no pandas). Allowed imports: stdlib, numpy, PyYAML. No ROS here.

Modules (import them directly, e.g. ``from hearing_pass import config``):

- ``config``          load / override / validate ``config/experiment.yaml``
- ``conventions``     sides, messages, stimulus ids, sign conventions, event / state names
- ``geometry``        footprint distances, protected zone, corridor clearances
- ``profiles``        minimum-jerk, lateral reference, longitudinal profile, ``PassPlan``
- ``kinematic_model`` pure kinematic simulation of one pass (feasibility, tests)
- ``io_formats``      file names, column lists, CSV / JSON helpers for every file in section 4
- ``trial_logic``, ``stimuli``, ``audio``, ``session``, ``lidar``: other modules of the package

This ``__init__`` deliberately imports nothing, so a missing optional module never breaks
``import hearing_pass``.
"""

__version__ = "0.1.0"
