"""Offline camera tracking for the real study (T8, no ROS).

One fixed phone camera at the goal end films every walk. The pipeline is:

1. ``calibrate.py``  - floor-tape clicks -> homography image -> corridor (x, y), error in cm
2. ``track_video.py`` - MediaPipe Pose -> ground point -> corridor (x, y) -> ``person_track.csv``
3. ``sync.py``       - chime onsets in the video audio <-> chime events in ``events.csv``
                       -> ``person_track_log.csv`` (t_ros, x, y, confidence)

Pure logic lives in ``homography.py`` (geometry) and in the functions of ``track_video.py`` /
``sync.py`` that do not touch the video; tests run without mediapipe and without ffmpeg.
See ``tracking/README.md``.
"""
import os
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
SRC = os.path.join(REPO_ROOT, "src")


def ensure_paths():
    """Put the repo root (for ``import tracking``) and ``src`` (for ``import hearing_pass``) on
    ``sys.path``. Called by the command-line scripts."""
    for p in (SRC, REPO_ROOT):
        if p not in sys.path:
            sys.path.insert(0, p)


ensure_paths()
