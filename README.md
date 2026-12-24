# Differential Drive Robot Kinematics (`diffdrive`)

Setup awal pustaka kinematika *differential drive* untuk `RET502_Practice-3_Robot-Kinematics`.

## Implemented Features

1. Forward Kinematics
2. Inverse Kinematics
3. Pose Integration using Euler Method
4. Unit Testing using Pytest
5. Code Quality Checking using Ruff
6. GitHub Actions CI
7. Encoder-Based Odometry

## Future Development

1. Wheel Velocity Saturation
2. Encoder-Based Odometry
3. Differential Drive Simulation

## Repository Structure

```text
.
├── .github/
│   └── workflows/
│       └── ci.yml
├── diffdrive/
│   ├── __init__.py
│   └── kinematics.py
├── tests/
│   └── test_kinematics.py
├── docs/
│   └── teori-kinematika.md
├── .gitignore
├── pyproject.toml
├── requirements-dev.txt
└── README.md
