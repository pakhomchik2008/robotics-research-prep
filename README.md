# Robotics Research Preparation

My preparation for robotics research, with a focus on **robot learning**: when and why machine learning is replacing classical model-based control, and the classical foundations (kinematics, motion planning) that it builds on.

> Work in progress. I update the notes and code as I learn.

## What's inside

| Path | Content |
|---|---|
| [Robot Learning - A Tutorial (notes).txt](Robot%20Learning%20-%20A%20Tutorial%20%28notes%29.txt) | My notes and vocabulary from the *Robot Learning: A Tutorial* (Hugging Face / LeRobot) |
| [Resources.txt](Resources.txt) | Courses, tutorials and code I am using (see also the list below) |
| [projects/](projects/) | Python code for a two-link planar robot arm |

## Topics covered in the notes

- **Classical vs learning-based robotics:** model-based control, data-driven approach, end-to-end perception-to-action, why neither fully replaces the other
- **Robot learning data:** the LeRobot dataset format (tabular data in parquet, MP4 video, JSON metadata, per-episode structure)
- **Types of robot motion:** manipulation, locomotion, mobile manipulation; degrees of freedom
- **Key challenges:** generalisation, robustness, uncertainty, contact modelling, sim-to-real gap, sample efficiency
- **Kinematics:** forward and inverse kinematics, configuration space, workspace, reachability
- **Motion planning:** path vs trajectory, robot constraints, linear interpolation, A*, RRT, PRM

## Code (`projects/`)

A two-link planar arm in plain Python:

| File | What it does |
|---|---|
| `forward_kinematics.py` | Joint angles to end-effector position |
| `inverse_kinematics.py` | Target position to joint angles (law of cosines), with a reachability check |
| `motion_planning.py` | Straight-line interpolation between two configurations in joint space |
| `all_3.py` | Combines the three: target position to joint angles, a path to it, and the end-effector position at each step |

Example, from inside `projects/`:

```python
from all_3 import all_three

# link lengths 2 and 2, target (2, 2), start at angles (0, 0), 5 steps
print(all_three(2, 2, 2, 2, (0, 0), 5))
```

Requires only Python 3 (standard library).

## Resources

- [Robot Learning: A Tutorial (LeRobot)](https://lerobot-robot-learning-tutorial.hf.space/)
- [Machine Learning Specialization, Andrew Ng (Coursera)](https://www.coursera.org/specializations/machine-learning-introduction)
- [MuJoCo interactive tutorial (Colab)](https://colab.research.google.com/github/google-deepmind/mujoco/blob/main/python/tutorial.ipynb)
- [RAX, robot agent exploration (source code)](https://github.com/robot-agent-exploration/rax)
