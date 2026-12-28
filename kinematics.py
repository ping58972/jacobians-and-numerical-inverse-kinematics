"""Benchmark a redundant serial arm and visualize numerical pose IK."""

import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from arm import HOME, LIMITS, forward, solve


def finite_difference(q, step=1e-6):
    jacobian = np.empty((6, len(q)))
    for joint, unit in enumerate(np.eye(len(q))):
        p_plus, r_plus = forward(q + step * unit)
        p_minus, r_minus = forward(q - step * unit)
        jacobian[:3, joint] = (p_plus[-1] - p_minus[-1]) / (2 * step)
        jacobian[3:, joint] = Rotation.from_matrix(r_plus @ r_minus.T).as_rotvec() / (2 * step)
    return jacobian


def benchmark(rng, n, spread, step_size, step_cap, iterations):
    center = HOME
    goal_q = np.clip(center + rng.normal(0, spread, (n, 7)), -LIMITS, LIMITS)
    targets = [forward(q) for q in goal_q]
    settings = [("world/world", "world", "world", 1), ("body/body", "body", "body", 1),
                ("world/body", "world", "body", 1), ("body/world", "body", "world", 1),
                ("world/world + restarts", "world", "world", 3)]
    seeds = rng.uniform(-0.8, 0.8, (n, 2, 7)) + HOME
    results = []
    for label, jf, ef, attempts in settings:
        for i, (positions, rotation) in enumerate(targets):
            total_iterations = 0
            for start in [center, *seeds[i]][:attempts]:
                result = solve(start, positions[-1], rotation, jf, ef, gain=step_size,
                               max_step=step_cap, max_iter=iterations)
                total_iterations += len(result.trajectory) - 1
                if result.solved:
                    break
            results.append((label, i, int(result.solved), total_iterations, *result.errors[-1]))
    return settings, results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--targets", type=int, default=60)
    parser.add_argument("--spread", type=float, default=0.72, help="target joint-angle spread in rad")
    parser.add_argument("--step-size", type=float, default=0.75)
    parser.add_argument("--joint-step-cap", type=float, default=0.35)
    parser.add_argument("--iterations", type=int, default=120)
    parser.add_argument("--seed", type=int, default=11)
    parser.add_argument("--output", type=Path, default=Path("runs/ik"))
    args = parser.parse_args()
    if min(args.targets, args.spread, args.step_size, args.joint_step_cap, args.iterations) <= 0:
        parser.error("Target count, spread, step settings and iterations must be positive")
    args.output.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(args.seed)
    check_poses = HOME + rng.uniform(-0.55, 0.55, (12, 7))
    worst = max(np.max(np.abs(forward(q, jacobian=True)[2] - finite_difference(q))) for q in check_poses)
    if worst > 1e-6:
        raise RuntimeError(f"Jacobian finite-difference mismatch: {worst:.2e}")
    print(f"Maximum Jacobian finite-difference error: {worst:.2e}")

    settings, rows = benchmark(rng, args.targets, args.spread, args.step_size, args.joint_step_cap, args.iterations)
    with (args.output / "ik-benchmark.csv").open("w", newline="") as file:
        out = csv.writer(file, lineterminator="\n")
        out.writerow(["configuration", "target_index", "success", "iterations", "position_error_m", "orientation_error_rad"])
        out.writerows(rows)
    for label, *_ in settings:
        subset = [r for r in rows if r[0] == label]
        print(f"{label:25s} {sum(r[2] for r in subset):3d}/{len(subset)} solved")
    _, _, j = forward(HOME, jacobian=True)
    _, singular_values, vh = np.linalg.svd(j, full_matrices=True)
    print(f"Home condition number: {singular_values[0] / singular_values[-1]:.1f}; null-space residual: {np.linalg.norm(j @ vh[-1]):.2e}")

    goal, rotation = forward(HOME + np.array([0.3, 0.28, -0.16, 0.26, -0.13, 0.15, -0.4]))
    replay = solve(HOME, goal[-1], rotation)
    fig = plt.figure(figsize=(10, 4.5), layout="constrained")
    view = fig.add_subplot(121, projection="3d")
    work = np.array([forward(q)[0][-1] for q in rng.uniform(-LIMITS, LIMITS, (1000, 7))])
    view.scatter(*work.T, s=2, alpha=0.13, color="#3663a4")
    for q, color, name in [(HOME, "0.5", "Initial"), (replay.q, "#087f79", "Solved")]:
        view.plot(*forward(q)[0].T, "o-", ms=3, linewidth=2, color=color, label=name)
    view.scatter(*goal[-1], marker="x", linewidth=2, color="#b74c29", label="Target")
    view.set(xlabel="x (m)", ylabel="y (m)", zlabel="z (m)", title="Sampled workspace and tool pose")
    view.legend()
    error = fig.add_subplot(122)
    for values, label in zip(replay.errors.T, ("Position (m)", "Orientation (rad)")):
        error.semilogy(np.maximum(values, 1e-15), label=label)
    error.set(xlabel="Solver iteration", ylabel="Pose error", title="Damped least-squares convergence")
    error.legend()
    error.grid(alpha=0.2)
    fig.savefig(args.output / "ik-convergence.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
