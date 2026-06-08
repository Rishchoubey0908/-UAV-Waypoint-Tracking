import math
import matplotlib.pyplot as plt

# -------------------------
# Initial UAV State
# -------------------------
x = 0.0
y = 0.0

heading = 0.0      # degrees
speed = 1.0        # m/s
dt = 1.0

# -------------------------
# Waypoint
# -------------------------
x_wp = 100.0
y_wp = 100.0

# -------------------------
# Wind Disturbance
# -------------------------
wind_x = 0.2
wind_y = -0.3

# -------------------------
# PID Gains
# -------------------------
Kp = 0.2
Ki = 0.0
Kd = 0.1

integral = 0.0
prev_error = 0.0

# -------------------------
# Data Storage
# -------------------------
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

    # Angle wrapping
    while error > 180:
        error -= 360

    while error < -180:
        error += 360

    # PID Controller
    integral += error * dt
    derivative = (error - prev_error) / dt

    u = Kp * error + Ki * integral + Kd * derivative

    prev_error = error

    # Update heading
    heading += u * dt

    # UAV motion + wind
    x += speed * math.cos(math.radians(heading)) * dt + wind_x
    y += speed * math.sin(math.radians(heading)) * dt + wind_y

    # Store trajectory
    x_history.append(x)
    y_history.append(y)

    print(
        f"Step={step} | "
        f"X={x:.2f} | "
        f"Y={y:.2f} | "
        f"Heading={heading:.2f}° | "
        f"Error={error:.2f}° | "
        f"Distance={distance:.2f}"
    )

    step += 1

# -------------------------
# Plot Results
# -------------------------
plt.figure(figsize=(8,8))

plt.plot(x_history, y_history, label="PID + Wind")
plt.plot(x_wp, y_wp, "ro", markersize=10, label="Waypoint")

plt.xlabel("X Position (m)")
plt.ylabel("Y Position (m)")
plt.title("PID Waypoint Tracking with Wind Disturbance")

plt.grid(True)
plt.legend()
plt.axis("equal")

plt.show()
