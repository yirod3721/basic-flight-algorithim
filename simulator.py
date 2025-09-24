import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider

# Simulation parameters
dt = 0.01
T_sim = 20
time = np.arange(0, T_sim, dt)

# Aircraft parameters (toy model)
m = 1200.0
g = 9.81
Cd = 0.02
A = 1.0

# Desired altitude
z_target = 60.0

def simulate_pid(Kp, Ki, Kd):
    z = 0.0
    vz = 0.0
    err_prev = 0.0
    err_int = 0.0

    zs = []
    for t in time:
        error = z_target - z
        err_int += error * dt
        derror = (error - err_prev)/dt
        err_prev = error
        thrust = Kp*error + Ki*err_int + Kd*derror
        thrust = np.clip(thrust, 0, 20000)
        drag = Cd * A * vz * abs(vz)
        a = (thrust - m*g - drag)/m
        vz += a*dt
        z += vz*dt
        if z < 0:
            z = 0
            vz = 0
        zs.append(z)
    return zs

# Initial PID gains
Kp0, Ki0, Kd0 = 2000.0, 50.0, 500.0
zs = simulate_pid(Kp0, Ki0, Kd0)

# Plot setup
fig, ax = plt.subplots(figsize=(10,6))
plt.subplots_adjust(left=0.1, bottom=0.35)
line, = ax.plot(time, zs, label="Altitude")
target_line, = ax.plot(time, [z_target]*len(time), '--', label="Target")
ax.set_ylabel("Altitude (m)")
ax.set_xlabel("Time (s)")
ax.legend()
ax.set_ylim(0, 150)

# Slider axes
ax_Kp = plt.axes([0.1, 0.25, 0.8, 0.03])
ax_Ki = plt.axes([0.1, 0.18, 0.8, 0.03])
ax_Kd = plt.axes([0.1, 0.11, 0.8, 0.03])

sKp = Slider(ax_Kp, 'Kp', 0, 5000.0, valinit=Kp0)
sKi = Slider(ax_Ki, 'Ki', 0, 200.0, valinit=Ki0)
sKd = Slider(ax_Kd, 'Kd', 0, 2000.0, valinit=Kd0)

# Update function
def update(val):
    Kp = sKp.val
    Ki = sKi.val
    Kd = sKd.val
    zs_new = simulate_pid(Kp, Ki, Kd)
    line.set_ydata(zs_new)
    fig.canvas.draw_idle()

sKp.on_changed(update)
sKi.on_changed(update)
sKd.on_changed(update)

plt.show()
