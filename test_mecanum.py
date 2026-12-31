"""Tests for mecanum-robot. Run with: .venv/bin/python -m pytest -q

The first group describes behaviour that already works and must not break.
The second group describes three real bugs, so it fails until they are fixed.
"""
import signal

import matplotlib

matplotlib.use("Agg")

import numpy as np
import pytest

import robot as rb
import simulator

L, W, R = 2, 1.4, 0.3


def make_robot(modo, goal=(0, 0, 0)):
    return rb.MecanumRobot(modo, np.array(goal, dtype=float), R, L, W, 1.6, 1)


# --- Already works: keep it working -----------------------------------------

@pytest.mark.parametrize("modo, signs", [
    (0, (1, 1, 1, 1)),      # forward
    (1, (-1, -1, -1, -1)),  # backward
    (2, (-1, 1, 1, -1)),    # left
    (3, (1, -1, -1, 1)),    # right
    (8, (-1, 1, -1, 1)),    # rotate on the spot
])
def test_wheel_directions(modo, signs):
    robot = make_robot(modo)
    robot.controller(np.zeros(3), 0.0)
    assert tuple(np.sign(robot.wheelsW[-1][1:])) == signs


def test_body_velocity_is_rotated_to_world_frame():
    # Facing +y and driving forward must move the robot along +y.
    np.testing.assert_allclose(
        make_robot(0)(np.array([0, 0, np.pi / 2]), 0.0), [0, 1, 0], atol=1e-6)


def test_controller_stops_at_goal():
    u = make_robot("std", (3, 4, 0)).controller(np.array([3.0, 4.0, 0.5]), 0.0)
    np.testing.assert_allclose(u[:2], [0, 0], atol=1e-6)


def test_controller_drives_towards_goal():
    dx, dy, _ = make_robot("std", (10, 0, 0))(np.array([0.0, 0.0, 0.7]), 0.0)
    assert dx == pytest.approx(1, abs=1e-5)
    assert dy == pytest.approx(0, abs=1e-5)


# --- Real bugs: these fail until they are fixed -------------------------------

@pytest.fixture
def run_simulation(monkeypatch):
    """Run simulacion() with no windows and, optionally, a chosen first start pose."""
    seen = {}

    class FakeGraphics:
        def __init__(self, rob, *args, **kwargs):
            self.rob = rob

        def AnimateTrajectory(self, T, X, start, goal):
            seen.update(T=np.array(T), X=np.array(X),
                        start=np.array(start), goal=np.array(goal))

        def PlotVariables(self, T, X):
            pass

        def PlotTrajectory(self, X):
            pass

        def PlotWheelVelocities(self):
            seen["wheels"] = np.array(self.rob.wheelsW, dtype=float)

    monkeypatch.setattr(rb, "GraphicsRobot", FakeGraphics)

    def run(modo, first_draws=()):
        np.random.seed(0)
        real_uniform = np.random.uniform
        queue = [np.array(d, dtype=float) for d in first_draws]
        monkeypatch.setattr(
            np.random, "uniform",
            lambda *a, **k: queue.pop(0) if queue else real_uniform(*a, **k))

        def too_slow(signum, frame):
            raise TimeoutError("simulacion() did not finish: it is stuck in a loop")

        previous = signal.signal(signal.SIGALRM, too_slow)
        signal.alarm(10)
        try:
            simulator.simulacion(modo)
        finally:
            signal.alarm(0)
            signal.signal(signal.SIGALRM, previous)
        return seen

    return run


def test_start_near_the_centre_does_not_hang(run_simulation):
    # Goals are drawn in [-9, 9] and must be at least 14 m away. From the
    # centre the farthest corner is only 12.7 m away, so no goal is ever valid.
    seen = run_simulation("std", first_draws=[(0, 0)])
    start, goal = seen["start"], seen["goal"]
    assert np.hypot(*(goal[:2] - start[:2])) >= 14
    assert np.all(np.abs(start[:2]) <= 10)
    assert np.all(np.abs(goal[:2]) <= 9)


def test_heading_has_no_jump_in_the_last_sample(run_simulation):
    # The robot starts at 3.1 rad and turns past pi. Every plotted heading must
    # follow on from the one before, including the last.
    seen = run_simulation("std", first_draws=[(9, 9), (3.1,), (-8, -5)])
    assert seen["X"][:, 2].max() > np.pi or seen["X"][:, 2].min() < -np.pi
    assert np.abs(np.diff(seen["X"][:, 2])).max() < 0.1


def test_wheel_speeds_are_recorded_in_time_order(run_simulation):
    # odeint calls the robot at its own internal times: it repeats some, steps
    # back and runs past the end. The plotted wheel speeds must match T instead.
    seen = run_simulation("std", first_draws=[(9, 9), (0,), (-8, -5)])
    times = seen["wheels"][:, 0]
    assert len(times) == len(seen["T"])
    np.testing.assert_allclose(times, seen["T"])