# Mecanum Wheel Robot Simulator

Simulation of an omnidirectional robot with Mecanum (Swedish) wheels. Implements the full inverse kinematics model and a proportional controller with approach zones, visualized through a real-time Matplotlib animation.

## What it does

A Mecanum wheel robot can move in any direction without rotating first — forwards, sideways, diagonally, and combined — by independently controlling the speed of each of its four wheels. This project simulates that behavior:

- **Inverse kinematics**: given desired linear velocities (forward `uf`, lateral `ul`) and angular velocity `w`, computes the angular speed of each of the four wheels (w1–w4).
- **Proportional controller** (`std` mode): drives the robot from a random start pose to a random goal. Uses two concentric zones:
  - `KR` (outer radius): full-speed approach
  - `Kr` (inner radius): speed proportionally reduced to avoid overshooting
- **Predefined movement modes**: 12 hard-coded motions (cardinal, diagonal, rotational) to showcase omnidirectional capabilities.
- **Real-time animation**: the robot body and its four wheels are drawn and animated frame by frame.
- **Post-simulation plots**: trajectory in 2D, state variables over time (x, y, θ), and individual wheel angular velocity profiles.

## Project structure

```
01_mecanum_robot/
├── robot.py        # MecanumRobot class (kinematics + controller) and GraphicsRobot class (visualization)
├── simulator.py    # Simulation loop, ODE integration (scipy.odeint), interactive menu
└── requirements.txt
```

## Quick start

```bash
# Create and activate environment with uv
uv venv
uv pip install -r requirements.txt

# Run
python simulator.py
```

The interactive menu lets you choose between:
1. **Standard simulation** — random start and goal, proportional controller
2. **Predefined movements** — cardinals, diagonals, rotational

## Physics & math

The inverse kinematics for a Mecanum robot with wheel radius `r`, half-length `a = l/2`, and half-width `b = w/2` is:

```
w1 = (uf - ul - (a + b) * w) / r
w2 = (uf + ul + (a + b) * w) / r
w3 = (uf + ul - (a + b) * w) / r
w4 = (uf - ul + (a + b) * w) / r
```

The system ODE (integrated with `scipy.odeint`) is:

```
ẋ = uf·cos(θ) - ul·sin(θ)
ẏ = uf·sin(θ) + ul·cos(θ)
θ̇ = w
```

## Dependencies

| Package | Role |
|---|---|
| `numpy` | Vector math, state representation |
| `matplotlib` | Real-time animation, plots |
| `scipy` | ODE integration (`odeint`) |

## Notes

- The simulation time step is `dt = 0.1 s`; total simulation time is 20 s (standard) or 5 s (predefined modes).
- Robot parameters: wheel radius `r = 0.3 m`, body length `l = 2 m`, body width `w = 1.4 m`.
- Controller gains: `KR = 1.6`, `Kr = 1.0`.
