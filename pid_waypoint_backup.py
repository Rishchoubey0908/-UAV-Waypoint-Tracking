import math
import matplotlib.pyplot as plt

# -----------------------------
# Initial UAV State
# -----------------------------
x = 0.0
y = 0.0

heading = 0.0      # degrees (East)
speed = 1.0        # m/s
dt = 1.0

# -----------------------------
# Waypoint
# -----------------------------
x_wp = 100.0
y_wp = 100.0

# -----------------------------
# PID Gains
# -----------------------------
Kp = 0.2
Ki = 0.0
Kd = 0.1

integral = 0.0
prev_error = 0.0

# -----------------------------
# Data Storage for Plot
# -----------------------------
x_history = [x]
y_history = [y]

step = 0

while True:

    # Distance to waypoint
    distance = math.sqrt((x_wp - x)**2 + (y_wp - y)**2)

    if distance < 1.0:
        print("\n🎯 Waypoint Reached!")
        break

    # Desired Heading
    desired_heading = math.degrees(
        math.atan2(y_wp - y, x_wp - x)
    )

    # Heading Error
    error = desired_heading - heading

    # Wrap
