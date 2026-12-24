# Differential Drive Robot Kinematics (`diffdrive`)

A Python library for implementing differential drive robot kinematics and odometry. This project is developed as part of **RET502 Practice 3 – Robot Kinematics**.

The library provides mathematical functions for calculating robot motion, converting between robot velocity and wheel velocity, limiting wheel speeds, and estimating robot position using encoder data.

## Implemented Features

The following features have been implemented:

1. **Forward Kinematics** – Calculates the robot's linear and angular velocity from wheel velocities.
2. **Inverse Kinematics** – Converts the robot's linear and angular velocity into left and right wheel velocities.
3. **Pose Integration** – Updates the robot's position and orientation using the Euler integration method.
4. **Wheel Velocity Saturation** – Limits wheel velocities while maintaining their velocity ratio.
5. **Encoder-Based Odometry** – Estimates robot pose from changes in wheel encoder angles.
6. **Odometry from Encoder Ticks** – Converts encoder tick counts into wheel angular displacement and updates the robot pose.
7. **Unit Testing** – Tests the implemented functions using Pytest.
8. **Code Quality Checking** – Checks Python code quality using Ruff.
9. **Continuous Integration (CI)** – Automatically runs code checks and unit tests using GitHub Actions.

## Repository Structure

```text
RET502_Practice-3_Robot-Kinematics/
├── .github/
│   └── workflows/
│       └── ci.yml
├── diffdrive/
│   ├── __init__.py
│   ├── kinematics.py
│   └── odometry.py
├── tests/
│   └── test_kinematics.py
├── docs/
│   └── teori-kinematika.md
├── ros2_ws/
│   └── src/
│       ├── robot_control/
│       ├── robot_description/
│       ├── robot_navigation/
│       └── robot_perception/
├── .gitignore
├── pyproject.toml
├── requirements-dev.txt
└── README.md
```

## Installation

Clone the repository:

```bash
git clone https://github.com/AgasRizky/RET502_Practice-3_Robot-Kinematics.git
cd RET502_Practice-3_Robot-Kinematics
```

Create a Python virtual environment:

```bash
python3 -m venv .venv
```

Activate the environment:

```bash
source .venv/bin/activate
```

Install development dependencies:

```bash
pip install -r requirements-dev.txt
```

## Library Functions

The `diffdrive` package provides the following functions:

| Function | Description |
|---|---|
| `forward()` | Calculates robot linear and angular velocity. |
| `inverse()` | Calculates left and right wheel velocities. |
| `integrate_pose()` | Updates robot pose using velocity and time. |
| `saturate_wheel_speeds()` | Limits wheel velocities to a specified maximum. |
| `update_odometry()` | Updates robot pose using wheel angular displacement. |
| `odometry_from_ticks()` | Updates robot pose using encoder tick changes. |

## Running Unit Tests

Run all unit tests using Pytest:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -v
```

The current test suite contains **25 unit tests** covering forward kinematics, inverse kinematics, velocity saturation, encoder odometry, and input validation.

## Code Quality Check

Run Ruff to check code quality:

```bash
ruff check .
```

## Continuous Integration

This repository uses GitHub Actions for Continuous Integration.

The CI workflow automatically checks the Python code and runs unit tests when changes are pushed or a Pull Request is created.

## Future Development

Potential future development includes:

1. Differential Drive Robot Simulation.
2. ROS 2 Integration.
3. Real-time encoder data processing.
4. Robot motion visualization.

## Author

**Agastya Ezaldi Rizky**

Politeknik Negeri Batam
RET502 – Robot Kinematics

GitHub: [AgasRizky](https://github.com/AgasRizky)
