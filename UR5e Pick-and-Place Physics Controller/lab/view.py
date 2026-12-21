# Check everything:  ~/.venv/bin/python -m pytest -v
"""Viewer helpers. On a Mac run scripts with `mjpython`, not `python`."""
import os
import time
import mujoco
import mujoco.viewer


class _NoViewer:
    """Stand-in used when HEADLESS=1 (no window, runs a few seconds of sim)."""
    def __init__(self, seconds=2.0):
        self._until = time.time() + seconds
    def is_running(self):
        return time.time() < self._until
    def sync(self):
        pass
    def close(self):
        pass


def open_viewer(model, data):
    if os.environ.get("HEADLESS") == "1":
        return _NoViewer()
    return mujoco.viewer.launch_passive(model, data)


def idle(model, data, viewer):
    """Just let physics run until you close the window."""
    while viewer.is_running():
        mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(model.opt.timestep)
