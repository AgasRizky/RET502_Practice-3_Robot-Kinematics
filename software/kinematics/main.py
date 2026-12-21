from kinematics.three_wheel import ThreeWheelKinematics

robot = ThreeWheelKinematics(wheel_radius=0.05, robot_radius=0.15)

print("=== 3-WHEEL INVERSE KINEMATICS ===")
for name, cmd in [
    ("Maju 0.5 m/s", (0.5, 0.0, 0.0)),
    ("Geser kiri 0.5 m/s", (0.0, 0.5, 0.0)),
    ("Putar 1 rad/s", (0.0, 0.0, 1.0)),
]:
    w = robot.inverse(*cmd)
    print(f"{name:20s} -> w1={w[0]:7.2f} w2={w[1]:7.2f} w3={w[2]:7.2f} rad/s")
