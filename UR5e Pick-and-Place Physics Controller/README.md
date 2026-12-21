# UR5e Pick-and-Place: playground

My week-1 code split into small modules, plus one script per topic to experiment with.

```
lab/            reusable functions
  config.py     paths + joint names (set MENAGERIE_ROOT here or as an env var)
  scene.py      load arm / gripper / arm + gripper, reset to keyframe
  inspect_model.py  print sizes, joints, actuators, keyframes, bodies, sites
  control.py    joint targets, errors, arm qpos/dof indices
  trajectory.py linear + smoothstep trajectories, run and score them
  frames.py     observations, local <-> global, 4x4 transforms
  jacobian.py   Jacobian, tool velocity, pseudoinverse (+ unfinished IK)
  gripper.py    open / close the 2F-85
  view.py       viewer helpers

play_01_inspect_model.py     what is inside the model
play_02_move_one_joint.py    one joint to a target, watch the error
play_03_linear_vs_smooth.py  compare two trajectories
play_04_frames.py            tool pose and frame conversions
play_05_jacobian.py          Jacobian, singularities
play_06_gripper.py           bare gripper open/close
play_07_arm_with_gripper.py  arm + gripper together (Lesson 8 starts here)
```

Run from this folder (on macOS use `mjpython` for anything with a viewer):

```bash
mjpython play_02_move_one_joint.py
```

`HEADLESS=1 python play_03_linear_vs_smooth.py` runs without a window.
Each script starts with a "Try:" list of experiments.

## Tests

```bash
~/.venv/bin/pip install pytest            # once
~/.venv/bin/python -m pytest -v           # everything
~/.venv/bin/python -m pytest tests/test_jacobian.py -v   # one file
~/.venv/bin/python -m pytest -k smoothstep -v            # tests whose name matches
```

- `xfail` = a known bug you still have to fix (turns into `XPASS` once fixed).
- `skipped` in `test_ik.py` = the spec for your `numerical_ik`; it runs once you write the function.
- Break a function on purpose and re-run: watching a test go red is the fastest way to see what it checks.
