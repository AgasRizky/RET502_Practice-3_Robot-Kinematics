# Differential Drive Robot Kinematics (`diffdrive`)

Setup awal pustaka kinematika *differential drive* untuk `RET502_Practice-3_Robot-Kinematics`.

## Rencana Pengembangan Selanjutnya
1. Forward & Pose Integration (awal)
2. Dokumentasi teori & CI workflow
3. Inverse Kinematics
4. Saturasi Kecepatan Roda
5. Odometry berdasarkan Encoder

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
