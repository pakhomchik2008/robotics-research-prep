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

## Roadmap (December 2026 – January 2027)

A five-week plan built around my research group's focus: the **UR5e arm with a Robotiq gripper**, GPU simulation (**Isaac Sim + MuJoCo Warp**), **privileged expert learning**, **VLA / World Action Models**, and the **UR5e RTDE** interface for sending real-time commands to the arm.

**What the research project actually is (from January 2027):** two small **service robots**, one working as a **receptionist** (greets guests, assigns a table) and one as a **waiter** (takes the order, brings food from the kitchen). After that comes a **humanoid robot** that an **LLM** directs (dance, jump, other skills). So on top of arm control I need **mobile-robot navigation**, an **LLM "brain"** that turns speech into actions, and **reinforcement learning** for the low-level skills. Weeks 2–5 below have extra topics for this, and the [Milestone demos](#milestone-demos) section turns each week into something I can run and show.

**The core idea behind all of it, a two-layer robot:**

```
Customer / user  ->  LLM brain (plans: which skill, in what order)  ->  Skills (go_to, pick, say, dance)  ->  Controller or RL policy  ->  Motors
```

Each week reuses the scene and data from the previous one:

```
Week 1: Robot physics & control  ->  Week 2: Simulation & RTDE  ->  Week 3: Teacher-student learning  ->  Week 4: Transformer action prediction  ->  Week 5: LLM brain & service-robot demo
```

**How I study:**
- **Core by hand:** the core of each algorithm (Jacobian, PD law, TD update, policy-gradient loss, PPO clip, attention) is written without AI; boilerplate can be AI-assisted.
- **Daily recall:** 20 minutes at the start of each day explaining the previous topic from a blank page.
- **Weekly rebuild:** at the end of each week, one key piece is rebuilt from scratch without notes or AI.

### Week 1: Robot Physics & Controller (9/10 done)

- [x] Forward & inverse kinematics
- [x] Motion planning
- [x] Robot dynamics, torque & inertia
- [x] UR5e & Robotiq gripper
- [x] Jacobian matrix
- [x] PID & PD control
- [x] Contact physics & grasping
- [x] Coordinate frames & transformations
- [x] Final knowledge check & revision
- [ ] Final Python assignment: UR5e + Robotiq 2F-85 in MuJoCo, with PD control, Jacobian IK and a pick-and-place of a cube

### Week 2: Simulation Infrastructure & Real-Time Control (20–26 Dec)

| Day | Topic | Practice | Reading |
|---|---|---|---|
| 1 | CPU vs GPU, CUDA, parallel computing | Vectorise a NumPy loop and measure the speed-up | [An Even Easier Introduction to CUDA](https://developer.nvidia.com/blog/even-easier-introduction-cuda/) |
| 2 | NVIDIA Warp & MuJoCo Warp | Run many parallel environments on a GPU (Colab) | [Warp](https://github.com/NVIDIA/warp), [MuJoCo Warp](https://github.com/google-deepmind/mujoco_warp) |
| 3 | Isaac Sim & Newton (how they work under the hood) | Diagram: Isaac Sim/Lab -> Newton -> MuJoCo Warp -> Warp -> GPU | [Newton overview](https://newton-physics.github.io/newton/guide/overview.html), [Isaac Sim docs](https://docs.isaacsim.omniverse.nvidia.com/) |
| 4 | Physics solvers, integration, parallel environments | Change timestep and integrator in MuJoCo and find where the physics becomes unstable | [MuJoCo: Computation](https://mujoco.readthedocs.io/en/stable/computation/index.html) |
| 5 | MJCF, URDF, USD, Isaac Lab | Read the UR5e MJCF from MuJoCo Menagerie line by line | [MJCF reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html), [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), [Isaac Lab](https://isaac-sim.github.io/IsaacLab/), [OpenUSD](https://openusd.org/release/intro.html) |
| 6 | UR5e RTDE, URScript, real-time commands | A `ur_rtde` script that moves the arm in URSim | [ur_rtde](https://sdurobotics.gitlab.io/ur_rtde/), [URSim e-Series](https://hub.docker.com/r/universalrobots/ursim_e-series) |
| 7 | Review of weeks 1–2 | Rebuild Jacobian + PD control on the UR5e from scratch | — |

**Added for the service robots (week 2):**

| Topic | Practice |
|---|---|
| Mobile robots: differential drive (two wheels + caster), wheel speeds -> robot velocity | Derive the kinematics by hand (it is the wheeled cousin of my 2-link FK), then drive a robot in MuJoCo |
| Navigation stack at concept level: ROS 2, Nav2, mapping (SLAM), localisation, global vs local planning | One-page diagram: sensors -> map -> localise -> plan path -> follow path -> motors |
| Isaac Sim hardware: needs Linux/Windows + NVIDIA RTX GPU, so it does not run on my Mac | Ask the team lead about a lab machine or cloud GPU; keep hands-on work in MuJoCo until then |

**Milestone:** [M1 Wheels](#m1-wheels-week-2) and [M2 Thousand robots](#m2-thousand-robots-week-2).

### Week 3: Reinforcement Learning & Privileged Expert Distillation (27 Dec – 2 Jan)

| Day | Topic | Practice | Reading |
|---|---|---|---|
| 1 | PyTorch, tensors, neural networks | Training loop for a small MLP by hand | [PyTorch: Learn the Basics](https://docs.pytorch.org/tutorials/beginner/basics/intro.html) |
| 2 | RL, MDP, states & actions | Gridworld + value iteration by hand | [Sutton & Barto](http://incompleteideas.net/book/the-book-2nd.html), ch. 3–4 |
| 3 | Rewards, policies, value functions | Q-learning on the same gridworld | Sutton & Barto, ch. 6 |
| 4 | Policy gradient, actor-critic, PPO | REINFORCE on CartPole by hand, then explain every line of CleanRL's PPO | [Spinning Up](https://spinningup.openai.com/), [PPO](https://arxiv.org/abs/1707.06347), [37 PPO implementation details](https://iclr-blog-track.github.io/2022/03/25/ppo-implementation-details/), [CleanRL](https://github.com/vwxyzjn/cleanrl) |
| 5 | Imitation learning & behaviour cloning | Scripted expert from the week 1 assignment -> BC policy on the UR5e | [DAgger](https://arxiv.org/abs/1011.0686) |
| 6 | Privileged expert distillation, domain randomisation | Teacher sees the exact cube pose, student sees only observations; randomise friction and mass | [Learning by Cheating](https://arxiv.org/abs/1912.12294), [Lee et al. 2020](https://arxiv.org/abs/2010.11251), [Domain randomisation](https://arxiv.org/abs/1703.06907), [RMA](https://arxiv.org/abs/2107.04034) |
| 7 | Project + review | Rebuild the TD update and PPO clip loss from scratch | — |

**Changed for the service robots (week 3):** the main RL target is the waiter's **navigation** (reach a table, avoid obstacles), as well as the UR5e. Teacher-student: the teacher sees exact table and obstacle positions, the student only sees "lidar" distance rays.

**Milestones:** [M3 RL navigator](#m3-rl-navigator-week-3) and [M4 Teacher and student](#m4-teacher-and-student-week-3).

### Week 4: Transformers, VLA & World Action Models (3–9 Jan)

| Day | Topic | Practice | Reading |
|---|---|---|---|
| 1 | Tokenisation, embeddings, positional encoding | BPE on a small text by hand | [Stanford CS336](https://stanford-cs336.github.io/) (tokenisation lectures) |
| 2 | Query, key, value & self-attention | Attention in NumPy by hand | [The Illustrated Transformer](https://jalammar.github.io/illustrated-transformer/), [Attention Is All You Need](https://arxiv.org/abs/1706.03762) |
| 3 | Multi-head attention & transformer architecture | A mini transformer that generates text | CS336 (architecture lectures), [Karpathy: Let's build GPT](https://www.youtube.com/watch?v=kCc8FmEb1nY) |
| 4 | Vision encoders & multimodal learning | Image -> patches -> embeddings | [ViT](https://arxiv.org/abs/2010.11929) |
| 5 | Vision-Language-Action models, π models | One-page summary per paper: input -> architecture -> action output | [RT-2](https://arxiv.org/abs/2307.15818), [π0](https://arxiv.org/abs/2410.24164), [π0.5](https://arxiv.org/abs/2504.16054), [openpi](https://github.com/Physical-Intelligence/openpi) |
| 6 | World Action Models & DreamZero | Comparison table: VLA vs WAM | [DreamZero](https://arxiv.org/abs/2602.15922), [project page](https://dreamzero0.github.io/) |
| 7 | Integration project & final assessment | A transformer that predicts actions from the week 3 BC data + review | — |

**Reading papers:** first pass is abstract, figures and conclusion only; then a one-page summary. π0 and DreamZero are read in full.

**Changed for the service robots (week 4):** VLA / WAM reading is cut to the π0 one-page summary; the time saved goes to day 7 being split with M5 (LLM tool calling).

### Week 5: LLM Brain & Service-Robot Demo (10–16 Jan, overlaps the start of the research)

| Day | Topic | Practice | Reading |
|---|---|---|---|
| 1 | LLM tool calling / function calling, structured JSON output | An LLM turns "a burger and a Coke to table 3" into a list of tool calls (no robot yet) | Anthropic tool use docs |
| 2 | Agents: plan -> act -> observe -> re-plan, error handling | The robot reports "table 3 blocked"; the LLM re-plans | [RAX](https://github.com/robot-agent-exploration/rax) source code |
| 3 | Speech in and out: speech-to-text, text-to-speech | Talk to the receptionist instead of typing | — |
| 4 | Multi-robot hand-off: receptionist -> waiter | Shared task queue: receptionist seats a guest, waiter is sent to that table | — |
| 5 | Humanoids: why legs are hard, skills as keyframes vs RL policies | Load a humanoid from MuJoCo Menagerie, inspect joints and actuators | — |
| 6 | LLM chooses humanoid skills | "Wave, then squat twice" -> sequence of keyframe skills | — |
| 7 | Demo day | Record M5 and M6, update this README, present to a friend in 2 minutes | — |

## Milestone demos

Each milestone ends with a **demo**: a short video or GIF in `demos/`, a results table where it makes sense, and a 2-minute explanation to a friend without notes. If I can't explain it, it's not done.

| # | Milestone | Week | Demo to show |
|---|---|---|---|
| M0 | UR5e pick-and-place | 1 | Arm picks up a cube and places it |
| M1 | Wheels | 2 | Wheeled robot drives to three tables in turn |
| M2 | Thousand robots | 2 | Chart: 1 vs 1,000 simulated robots, CPU vs GPU time |
| M3 | RL navigator | 3 | Side by side: hand-written controller vs PPO policy |
| M4 | Teacher and student | 3 | Table: teacher vs student vs student without teacher |
| M5 | LLM waiter | 4–5 | Type or say an order, the robot serves it |
| M6 | Receptionist + waiter + humanoid skills | 5 | Two robots hand over a guest; humanoid "dances" on command |
| M7 | Port to Isaac Lab | when a GPU is available | M1 or M3 running in Isaac Lab |

### M0 UR5e pick-and-place (week 1)
The final week 1 assignment (already in progress in `UR5e Pick-and-Place Physics Controller/`).
- [ ] PD control + Jacobian IK move the gripper above the cube
- [ ] Gripper closes, lifts, moves, places, opens
- [ ] Success measured over 10 runs with random cube positions
- [ ] Demo: `demos/m0_pick_place.gif`

### M1 Wheels (week 2)
A differential-drive robot in a simple restaurant scene (floor, 4 tables as boxes, a "kitchen" zone), written in MJCF by me.
- [ ] Scene file written by hand, robot has two driven wheels
- [ ] Differential-drive kinematics written by hand (core, no AI)
- [ ] `go_to(x, y)` with PD control on distance and heading
- [ ] Robot visits kitchen -> table 1 -> table 3 -> kitchen
- [ ] Demo: `demos/m1_wheels.gif`
- **Proves:** I can model a mobile robot and control it, not just an arm.

### M2 Thousand robots (week 2)
- [ ] Fix and finish the week 2 benchmark (sequential vs vectorised vs Warp)
- [ ] Same simple physics for 1, 100, 10,000, 1,000,000 robots; time each method
- [ ] Run the GPU version on Colab (Mac has no CUDA)
- [ ] Demo: one chart + 3 sentences on *why* the GPU wins (and when it doesn't)
- **Proves:** I understand why Isaac Sim / MuJoCo Warp train on thousands of parallel environments.

### M3 RL navigator (week 3)
The M1 scene as an RL environment (Gymnasium API): observation = robot pose + target + distance rays, action = wheel speeds, reward = progress to target - collisions - time.
- [ ] Environment written by me, checked with random actions first
- [ ] PPO trained (CleanRL or Stable-Baselines3); I can explain every line of the loss
- [ ] Table layout randomised each episode
- [ ] Results table over 100 episodes: success rate, time to target, collisions, for PD controller vs PPO
- [ ] Demo: side-by-side video + results table
- **Proves:** I can design a reward, train a policy and judge it with numbers, not vibes.

### M4 Teacher and student (week 3)
- [ ] Teacher policy gets privileged info (exact obstacle positions)
- [ ] Student gets only distance rays, trained to copy the teacher (behaviour cloning, then DAgger)
- [ ] Domain randomisation: wheel friction, robot mass, sensor noise
- [ ] Results table: teacher vs student vs student trained with RL alone
- **Proves:** I understand privileged expert distillation, which my team lead listed.

### M5 LLM waiter (weeks 4–5)
- [ ] Tool set: `go_to(place)`, `pick(item)`, `place(table)`, `say(text)`, `status()`
- [ ] LLM turns an order into a JSON list of tool calls; the sim executes them
- [ ] Validation: unknown table or item -> the LLM asks a clarifying question instead of crashing
- [ ] Re-planning when a tool fails (blocked path)
- [ ] API key kept in `.env`, which is in `.gitignore` (never pushed)
- [ ] Demo: 60-second video with the chat on one side and the robot on the other
- **Proves:** I understand the two-layer design (LLM plans, controller/policy acts) that the humanoid work builds on.

### M6 Receptionist + waiter + humanoid skills (week 5)
- [ ] Two robots in one scene, sharing a task queue
- [ ] Receptionist greets (speech in/out), assigns a free table, hands over to the waiter
- [ ] Humanoid from MuJoCo Menagerie with 3–4 keyframe skills (wave, squat, turn, "dance" = a sequence)
- [ ] LLM picks humanoid skills from a text command
- [ ] Demo: full service run + humanoid dancing on command
- **Proves:** I'm ready for the real January project on day one.

### M7 Port to Isaac Lab (when a GPU is available)
- [ ] Rebuild the M1 scene in Isaac Sim / Isaac Lab
- [ ] Train M3 with thousands of parallel environments; compare wall-clock time with MuJoCo
- [ ] Demo: training curve + video

## Resources

- [Robot Learning: A Tutorial (LeRobot)](https://lerobot-robot-learning-tutorial.hf.space/)
- [Machine Learning Specialization, Andrew Ng (Coursera)](https://www.coursera.org/specializations/machine-learning-introduction)
- [MuJoCo interactive tutorial (Colab)](https://colab.research.google.com/github/google-deepmind/mujoco/blob/main/python/tutorial.ipynb)
- [RAX, robot agent exploration (source code)](https://github.com/robot-agent-exploration/rax)

**Videos (search by name):**
- 3Blue1Brown, *Neural Networks* series (transformer and attention chapters)
- Andrej Karpathy, *Let's build GPT: from scratch, in code, spelled out*
- Branch Education, *How do Graphics Cards Work?*
- Steve Brunton, reinforcement learning lectures
- NVIDIA Omniverse YouTube: Isaac Sim and Isaac Lab getting-started playlists
