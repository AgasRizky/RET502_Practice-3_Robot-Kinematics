from pid_controller.pid import PIDController

# PID configuration
pid = PIDController(
    kp=2.0,
    ki=0.5,
    kd=0.1,
    setpoint=100
)

# Initial motor speed
motor_speed = 0

# Simulation parameters
dt = 0.1

print("=== PID MOTOR SPEED SIMULATION ===")
print("Setpoint:", pid.setpoint)

for step in range(20):

    output = pid.compute(motor_speed, dt)

    # Simple motor response model
    motor_speed += output * 0.1

    print(
        f"Step: {step + 1:02d} | "
        f"Motor Speed: {motor_speed:.2f} | "
        f"PID Output: {output:.2f}"
    )
