# Three-Wheel Inverse Kinematics

Library: `software/kinematics/three_wheel.py` (`ThreeWheelKinematics`).

## Konvensi

- Kerangka robot: x ke depan, y ke kiri, omega positif CCW.
- Roda ke-i berada pada sudut `a_i` (default 60°, 180°, 300°) dan jarak `L`
  dari pusat; arah putar positif roda = tangensial CCW.

## Persamaan

    v_i = -sin(a_i) * vx + cos(a_i) * vy + L * omega
    w_i = v_i / r

dengan `r` = jari-jari roda (m), `L` = jarak roda ke pusat (m).

## Penggunaan

    from kinematics import ThreeWheelKinematics

    robot = ThreeWheelKinematics(wheel_radius=0.05, robot_radius=0.15)
    w1, w2, w3 = robot.inverse(vx=0.5, vy=0.0, omega=0.0)   # rad/s

Fungsi lain: `inverse_global` (kecepatan di kerangka dunia + heading),
`forward` (kecepatan roda -> vx, vy, omega), dan `normalize_speeds`
(batasi kecepatan roda tanpa mengubah arah gerak).

Jalankan demo: `PYTHONPATH=software python -m kinematics.main`
Jalankan test: `PYTHONPATH=software python -m unittest discover -s tests -v`
