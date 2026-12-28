# Jacobians and Numerical Inverse Kinematics

I built a kinematics model and a damped numerical inverse kinematics solver for a simulated seven-joint Forte arm. I checked the model against MuJoCo and measured how reference frames, near-singular poses, and solver settings affected convergence.

[![Simulated seven-joint arm iterating toward a target tool pose](media/preview.gif)](media/ik-convergence.mp4)

## Run the standalone demo

The runnable project uses an original seven-axis serial arm defined by its joint axes and link offsets. It checks the analytic Jacobian against central differences and benchmarks body- and world-frame solvers on generated targets. The Forte and MuJoCo benchmarks below come from the earlier simulation study.

From the repository root, create and activate a Python virtual environment, then install the dependencies.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

```bash
python kinematics.py
python kinematics.py --targets 200 --seed 23 --spread 0.9 --output runs/wide-workspace
python kinematics.py --step-size 0.5 --joint-step-cap 0.2 --output runs/capped
```

The [arm model](arm.py) provides forward kinematics, the geometric Jacobian and the damped pose solver. The [benchmark CLI](kinematics.py) writes per-target success, errors and solver iterations to CSV, as well as a workspace and convergence plot.

## What I built

- Composed link transforms in SE(3) to compute the end-effector pose. Sampled joint configurations to estimate radial reach and compared the model's output with MuJoCo.
- Derived a 6 × 7 geometric Jacobian for the tool in both world and body coordinates using adjoint transforms. It maps joint rates to the tool's angular and linear velocities.
- Used singular value decomposition (SVD) to quantify conditioning, identify the least controllable direction, and find a redundant joint-motion direction. Integrated the null-space motion and measured the remaining tool drift.
- Implemented Newton-style IK with a damped least-squares update, matched-frame pose errors, step scaling and a joint-step cap. Benchmarked single-start and randomized restart strategies.

![Diagram of one numerical IK step from joint configuration through pose error, a damped solve, and a joint update](media/method.png)

## Numerical checks

| Check | Result in simulation |
| --- | --- |
| Forward kinematics vs. MuJoCo | Maximum element difference 9.99 × 10⁻¹⁶ across 500 sampled configurations. |
| World and body Jacobians vs. MuJoCo | Maximum differences 1.22 × 10⁻¹⁵ and 1.11 × 10⁻¹⁵, respectively. |
| Sampled radial reach | 0.029–1.181 m from the base in the sampled configurations. |
| Jacobian conditioning | Condition number 144.1 in the straight pose and 6.8 in the ready pose, using the same coordinate scaling. |
| Numerical null space | Joint displacement norm 1.947 rad with 1.036 mm of tool translation and 0.00165 rad of rotation over the finite rollout. |

## Solver benchmark

Matching the Jacobian and pose-error frames solved **63 of 100** targets in either coordinate system. Mixing the frames solved **7 or 10 of 100**, depending on the mismatch. The two matched methods also agreed on the example iterate sequence to within about 1.6 × 10⁻¹¹ rad per joint component.

A separate 200-target sweep compared the solver settings below. The target distribution, initial pose, damping, and iteration budget affect the measured rates.

| Setting | Solved |
| --- | ---: |
| One attempt, full step | 53.5% |
| Three attempts, full step | 77.5% |
| Five attempts, full step | 89.5% |
| One attempt, step multiplier 0.4 | 61.0% |
| One attempt, full step capped at 1.0 rad | 66.0% |

![Matched and mismatched frame success rates, and success by number of solver attempts](media/benchmark.png)

![Jacobian singular values for two arm poses and solver success by joint-step cap](media/conditioning.png)

[Full benchmark data (CSV)](solver-benchmarks.csv) · [Jacobian spectra (CSV)](jacobian-spectrum.csv)

## Simulation gallery

![Forte arm during pose convergence and frame pairing comparisons](media/simulation-frames.png)

| Replay | What to look for |
| --- | --- |
| [Damped IK convergence](media/ik-convergence.mp4) | The tool frame approaches the reference pose. |
| [World Jacobian with world error](media/matched-world-frame.mp4) · [Body Jacobian with body error](media/matched-body-frame.mp4) | Both express the task error in the frame used by the Jacobian. |
| [Body Jacobian with world error](media/body-jacobian-world-error.mp4) · [World Jacobian with body error](media/world-jacobian-body-error.mp4) | The mismatch can keep the solver from settling on the target. |

The simulation uses the supplied Forte model and rendering tools.

## Skills and tools

| Area | Demonstrated |
| --- | --- |
| Programming and visualization | Python, NumPy, Matplotlib, Jupyter/IPython, Pillow |
| Robot modelling | MuJoCo, MJCF model integration, seven-DOF manipulators, serial-chain transforms, workspace sampling |
| Kinematics | Forward kinematics, spatial and body Jacobians, adjoint maps, SO(3) pose residuals, redundancy and null-space motion |
| Numerical methods | SVD, condition number analysis, damped least squares, Newton-style iteration, step scaling, step caps, randomized restarts |
| Testing | Simulator cross-checks, convergence measurement, frame-pairing ablation, and controlled parameter sweeps |

## Résumé summary

Built forward kinematics and damped numerical IK for a seven-DOF MuJoCo arm. Matched simulator kinematics to floating-point precision and improved solve rate from **53.5% to 89.5%** on 200 simulated targets by allowing randomized restarts.

## Related robotics projects

[Orientation in 3D](https://github.com/ping58972/orientation-in-3d) · [Operational Space Control](https://github.com/ping58972/operational-space-control) · [Learning Inverse Kinematics with Reinforcement Learning](https://github.com/ping58972/learning-inverse-kinematics-with-reinforcement-learning)
