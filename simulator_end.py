# Simple 2D altitude controller (toy model)
import numpy as np
import matplotlib.pyplot as plt

# Simulation parameters
dt = 0.01
T_sim = 60.0
steps = int(T_sim/dt)

# Aircraft parameters (toy)
m = 1200.0        # mass kg
g = 9.81
Cd = 0.02         # simple drag coefficient (toy)
A = 1.0           # reference area (toy)

# State: z (altitude), vz (vertical speed)
z = 0.0
vz = 0.0

# Desired altitude profile
def desired_altitude(t):
    if t < 5: return 0.0
    if (t >= 5) and (t <= 15): return 60
    if (t > 15) and (t <= 50): return 120.0      # climb to 100 m
    return 50.0                  # then descend to 50 m

# Simple PID for thrust (vertical)
Kp, Ki, Kd = 1000.0, 60, 1275.0
err_int = 0.0
err_prev = 0.0
thrust_min, thrust_max = 0.0, 15000.0

# logs
time = np.arange(0, T_sim, dt)
zs, vzs, zs_cmd, thrusts = [], [], [], []

for i,t in enumerate(time):
    z_cmd = desired_altitude(t)
    err = z_cmd - z
    err_int += err * dt
    derr = (err - err_prev)/dt if i>0 else 0.0
    u = Kp*err + Ki*err_int + Kd*derr   # control action (force)
    err_prev = err
    # saturate thrust
    thrust = np.clip(u, thrust_min, thrust_max)
    # simple dynamics: m * a = thrust - m*g - drag
    drag = Cd * A * vz * abs(vz)    # quadratic drag (toy)
    a = (thrust - m*g - drag)/m
    # integrate
    vz = vz + a*dt
    z = z + vz*dt
    # prevent going below ground
    if z < 0:
        z = 0
        vz = 0
    zs.append(z)
    vzs.append(vz)
    zs_cmd.append(z_cmd)
    thrusts.append(thrust)

# Plot results
plt.figure(figsize=(10,6))
plt.subplot(2,1,1)
plt.plot(time, zs, label='z (altitude)')
plt.plot(time, zs_cmd, '--', label='z_cmd')
plt.legend()
plt.ylabel('Altitude (m)')
plt.subplot(2,1,2)
plt.plot(time, thrusts, label='Thrust (N)')
plt.xlabel('Time (s)')
plt.ylabel('Thrust (N)')
plt.tight_layout()
plt.show()
