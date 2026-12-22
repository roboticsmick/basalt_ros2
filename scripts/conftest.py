"""Shared pytest set-up for the script tests."""

import atexit
import os
import shutil
import tempfile

# WHY: every run whose size cannot be estimated, and every run over 2 GB,
# takes the one-large-run lock. Tests that used the real lock in
# /run/user/<uid> failed whenever a real calibration or the app was running,
# so the tests share a private lock folder instead.
if 'BASALT_CALIB_LOCK_DIR' not in os.environ:
    _LOCK_DIR = tempfile.mkdtemp(prefix='basalt_calib_lock_')
    os.environ['BASALT_CALIB_LOCK_DIR'] = _LOCK_DIR
    atexit.register(shutil.rmtree, _LOCK_DIR, True)

# WHY: the app's tests added their temporary recordings to the user's recent
# list in ~/.config/basalt_calib/settings.json.
if 'BASALT_CALIB_CONFIG_DIR' not in os.environ:
    _CONFIG_DIR = tempfile.mkdtemp(prefix='basalt_calib_config_')
    os.environ['BASALT_CALIB_CONFIG_DIR'] = _CONFIG_DIR
    atexit.register(shutil.rmtree, _CONFIG_DIR, True)
