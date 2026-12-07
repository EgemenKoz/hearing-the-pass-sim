"""Shared pytest setup: puts <repo>/src on sys.path (so ``import hearing_pass`` works without
installing anything or ROS) and offers fixtures for the repo paths and the experiment config.

Fixtures:
    repo_root    absolute path of the repository
    config_path  absolute path of config/experiment.yaml
    cfg          fresh ``hearing_pass.config.Config`` loaded from config/experiment.yaml
                 (a new copy per test, so tests may modify it); aliases: ``config``,
                 ``experiment_config``
"""
import os
import sys

import pytest

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
SRC = os.path.join(REPO_ROOT, "src")
if SRC not in sys.path:
    sys.path.insert(0, SRC)

CONFIG_PATH = os.path.join(REPO_ROOT, "config", "experiment.yaml")


@pytest.fixture
def repo_root():
    return REPO_ROOT


@pytest.fixture
def config_path():
    return CONFIG_PATH


@pytest.fixture
def cfg():
    from hearing_pass.config import load_config
    return load_config(CONFIG_PATH)


@pytest.fixture
def config(cfg):
    return cfg


@pytest.fixture
def experiment_config(cfg):
    return cfg
