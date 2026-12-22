
import math

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from diffdrive.kinematics import forward, integrate_pose

# Parameter robot
WHEEL_BASE = 0.30
DT = 0.05

# Pose awal robot
x, y, theta = 0.0, 0.0, 0.0

# Kecepatan roda kiri dan kanan
V_LEFT = 0.3
V_RIGHT = 0.5

# Data lintasan
trajectory_x = [x]
trajectory_y = [y]

fig, ax = plt.subplots(figsize=(8, 6))

ax.set_xlim(-1, 5)
ax.set_ylim(-2, 2)
ax.set_aspect("equal")
ax.grid(True)
ax.set_title("Simulasi Robot Differential Drive")
ax.set_xlabel("Posisi X (meter)")
ax.set_ylabel("Posisi Y (meter)")

path, = ax.plot([], [], "b-", label="Lintasan robot")
robot, = ax.plot([], [], "ro-", linewidth=3, label="Robot")

ax.legend()


def update(frame):
    global x, y, theta

    v, w = forward(V_LEFT, V_RIGHT, WHEEL_BASE)

    x, y, theta = integrate_pose(
        x, y, theta, v, w, DT
    )

    trajectory_x.append(x)
    trajectory_y.append(y)

    # Bentuk sederhana robot
    half_length = WHEEL_BASE / 2

    rear_x = x - half_length * math.sin(theta)
    rear_y = y + half_length * math.cos(theta)

    front_x = x + half_length * math.sin(theta)
    front_y = y - half_length * math.cos(theta)

    path.set_data(trajectory_x, trajectory_y)
    robot.set_data(
        [rear_x, front_x],
        [rear_y, front_y]
    )

    return path, robot


ani = FuncAnimation(
    fig,
    update,
    frames=200,
    interval=50,
    blit=True
)

plt.show()
