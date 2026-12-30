# Path Planning and Reinforcement Learning Lab: Experiment Codes

Department of Robotics and Automation, Symbiosis Institute of Technology, Pune | Batch 2024-28, Semester VI

The folders `expt1` … `expt11` follow the numbering of the **PPRL Laboratory Manual**. The table below maps them onto the 30-session **session plan**.

| Expt | Folder | Lab manual aim | Session-plan labs | CO (session plan) | What is inside |
|---|---|---|---|---|---|
| 1 | `expt1` | Introduction to robot simulators | 1–2 | CO1 | Gazebo physics playground world (friction ramps, falling masses, pendulum, drivable robot), install and run sheet |
| 2 | `expt2` | Robot models in the simulator; designing a simple model with environment | 3–4 | CO1 | Empty world, 4-wheel red robot + DiffDrive + keyboard teleop, IMU, lidar, C-shaped wall with contact sensors, ROS 2 lidar obstacle-avoidance node, launch file |
| 3 | `expt3` | GUI, actors, Fuel models, URDF in Gazebo | 5–6 | CO1 | Clockwise walking actor, Fuel-model world, empty world + `rrbot.urdf` spawn commands |
| 4 | `expt4` | A\* / grid-based path planning | 7–10 | CO1 | Notebook: BFS, Dijkstra, Greedy, A\*, Weighted A\*, wavefront (NF1), heuristic study, GIFs, obstacle inflation, unicycle robot following the path; optional Gazebo export + ROS 2 waypoint follower |
| 5 | `expt5` | MDP for a specific application (+ RL tools demo) | Part A: 11–14, Part B: 15–16 | CO2 | Notebook: NumPy/Gymnasium API tour, FrozenLake model, CartPole, wrappers, custom Gymnasium robot env; MDP of a slipping warehouse robot, validated against Russell & Norvig and Sutton & Barto Ex. 3.5 |
| 6 | `expt6` | Value Iteration | 15–16 | CO2 | Notebook: textbook and vectorised VI, convergence, value-wave GIF, effect of slip and γ, link to the wavefront |
| 7 | `expt7` | Policy Iteration | 15–16 | CO2 | Notebook: iterative and exact evaluation, policy evolution, PI vs VI, modified PI, scaling |
| 8 | `expt8` | On-policy Monte Carlo control (+ TD and MC prediction) | 17–20 | CO3 | Notebook: MC vs TD(0) on the random walk (S&B Fig. 6.2), first-visit ε-soft MC control for a robot maze |
| 9 | `expt9` | Q-Learning | 21–22 | CO3 | Notebook: robot maze, α study, exploring starts, FrozenLake (vs DP optimum), Taxi pick-and-drop |
| 10 | `expt10` | SARSA | 23–24 | CO3 | Notebook: Cliff Walking (S&B Fig. 6.4), SARSA vs Q-learning vs Expected SARSA, ε study, decaying ε |
| 11 | `expt11` | Simple RL method for a specific robot model path planning | 25–28 | CO4 | Notebook: differential-drive robot on a (row, col, heading) lattice, SARSA and Q-learning vs Dijkstra optimum vs A\*, robot GIF, slip robustness, exploring starts, reward-hacking example, Gazebo export |
| — | — | Lab ESE and viva | 29–30 | CO1–CO4 | — |

**Session-plan topics not in the manual:** *Demonstration of RL tools and libraries* (Labs 11–14) is Experiment 5 Part A. The *TD* half of *TD and MC methods* (Labs 17–20) is Experiment 8 Part A.
Labs 15–16 cover Experiment 5 Part B, Experiment 6 and Experiment 7. All three use the same grid-MDP code. If time is short, run 6 and 7 in one session or set one as take-home.

## Running the notebooks (Experiments 4–11)

**In the browser, nothing to install (Google Colab).** Click the link, sign in with a Google account, then choose **Runtime → Run all**. Gymnasium is installed automatically where it is needed. The optional "export to Gazebo" step of Experiments 4 and 11 is skipped in Colab, because it needs the files of the `expt4` folder and Gazebo runs only on the lab PCs.

| Expt | Notebook (view on GitHub, with saved outputs) | Run in the browser |
|---|---|---|
| 4 | [expt4.ipynb](expt4/expt4.ipynb) | [Open in Colab](https://colab.research.google.com/github/mrunalcm/Teaching-Materials/blob/main/pprl/lab/expt4/expt4.ipynb) |
| 5 | [expt5.ipynb](expt5/expt5.ipynb) | [Open in Colab](https://colab.research.google.com/github/mrunalcm/Teaching-Materials/blob/main/pprl/lab/expt5/expt5.ipynb) |
| 6 | [expt6.ipynb](expt6/expt6.ipynb) | [Open in Colab](https://colab.research.google.com/github/mrunalcm/Teaching-Materials/blob/main/pprl/lab/expt6/expt6.ipynb) |
| 7 | [expt7.ipynb](expt7/expt7.ipynb) | [Open in Colab](https://colab.research.google.com/github/mrunalcm/Teaching-Materials/blob/main/pprl/lab/expt7/expt7.ipynb) |
| 8 | [expt8.ipynb](expt8/expt8.ipynb) | [Open in Colab](https://colab.research.google.com/github/mrunalcm/Teaching-Materials/blob/main/pprl/lab/expt8/expt8.ipynb) |
| 9 | [expt9.ipynb](expt9/expt9.ipynb) | [Open in Colab](https://colab.research.google.com/github/mrunalcm/Teaching-Materials/blob/main/pprl/lab/expt9/expt9.ipynb) |
| 10 | [expt10.ipynb](expt10/expt10.ipynb) | [Open in Colab](https://colab.research.google.com/github/mrunalcm/Teaching-Materials/blob/main/pprl/lab/expt10/expt10.ipynb) |
| 11 | [expt11.ipynb](expt11/expt11.ipynb) | [Open in Colab](https://colab.research.google.com/github/mrunalcm/Teaching-Materials/blob/main/pprl/lab/expt11/expt11.ipynb) |

**On a lab PC.**
```bash
pip install -r requirements.txt
jupyter lab            # open exptN/exptN.ipynb and choose Run All
```
* Every notebook is self-contained, so you can copy a single folder to a student PC.
* Notebooks are saved **with outputs** (plots, tables, GIFs), so they can be shown before running. Each one runs end-to-end in under 30 s on a normal PC.
* Checked on 30 December 2026: all eight notebooks run from top to bottom without errors on Python 3.10 (Ubuntu 22.04: NumPy 1.26, Matplotlib 3.8, Pandas 2.1, Gymnasium 0.29.1) and on Python 3.13 (NumPy 2.5, Matplotlib 3.11, Pandas 3.0, Gymnasium 1.4), in their folders and alone (as Colab opens them). Gymnasium renamed `Taxi-v3`→`v4` and `CliffWalking-v0`→`v1`, and the notebooks pick whichever exists.
* Experiment 11, Step 9 uses `expt4/expt4_gazebo_export.py`, so keep the `expt4` folder next to `expt11`.

## Gazebo experiments (1–3, and the optional parts of 4 and 11)
Target: **Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress** (`ign gazebo …`), the setup the manual uses.
Each folder's `README.md` lists the exact commands, expected results, student tasks and viva questions. For Gazebo Harmonic, convert an SDF with the `sed` one-liner in `expt1/README.md`.

> The SDF, URDF and ROS 2 files were checked for XML structure (links, joints, plugin references) and Python syntax, but they could not be run in Gazebo in the environment where they were prepared. Do one dry run on a lab PC before Lab 1, in particular for the Fuel downloads (internet) and the `gpu_lidar` sensor (needs OpenGL).

## Notes on the earlier A\* notebook (`A_path_planning_algorithm_using_grid_based_planning.ipynb`)
That notebook was titled *Experiment-5*. In the lab manual, A\* is **Experiment 4**, so it appears here as `expt4`. `expt4.ipynb` keeps its grid, start and goal, and corrects four details. Part B demonstrates each one:
1. Diagonal moves cost 1 while the heuristic is Euclidean, so the heuristic overestimates and the shortest path is not guaranteed. Diagonals now cost √2. On random 10×10 maps the old code returned a longer path in about a quarter of the cases.
2. The goal was tested when *generated*, not when *popped*. Fixed.
3. Stale heap entries were re-expanded. Fixed by lazy deletion.
4. Corner cutting: on the lab grid the goal (2, 7) is reachable **only** by squeezing diagonally between obstacles, which a real robot cannot do. The notebook shows this with three diagonal rules.

Two smaller points: in the heapq example cell, the comments `# Output: 1` and `# Output: [3, 7, 5, 9]` do not match the printed output (`4`, `[5, 7, 9]`). The first notebook (`A_algorithm.ipynb`) uses a 9-row grid, the second a 10-row grid.

## Assessment support (rubric: Journal 3, Performance 4, Viva 2, Timely 1)
Every experiment ends with **Observations and results**, **Student tasks** (for lab performance), **Viva questions** (for the 2 viva marks) and a **Journal checklist** matching the 3 journal marks: aim, theory, algorithm, code/output, results, reflection.

## References
LaValle, *Planning Algorithms* (2006) · Latombe, *Robot Motion Planning* (1990) · Siciliano et al., *Robotics: Modelling, Planning and Control* (2009) · Sutton & Barto, *Reinforcement Learning: An Introduction*, 2nd ed. · Gazebo Fortress tutorials (gazebosim.org) · Gymnasium documentation.
