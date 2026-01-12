import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import cont2discrete

# ----------------------------
# 1) Physical parameters
# ----------------------------
m = 1.0     # kg
c = 0.4     # N·s/m
k = 4.0     # N/m
dt = 0.01   # s
T = 10.0    # total time
N = int(T/dt)

# Continuous-time state-space
A = np.array([[0.0, 1.0],
              [-k/m, -c/m]])
B = np.array([[0.0],
              [1.0/m]])
C = np.array([[1.0, 0.0]])
D = np.array([[0.0]])

# Discretize (ZOH)
Ad, Bd, Cd, Dd, _ = cont2discrete((A, B, C, D), dt)
print("Discrete-time A:\n", Ad)
print("Discrete-time B:\n", Bd) 
print("Discrete-time C:\n", Cd)


# ----------------------------
# 2) Noise settings (tune these!)
# ----------------------------
# Process noise: model unmodeled force disturbance -> affects acceleration.
# A simple engineering choice: Q on [x, v] states.
q_pos = 1e-6
q_vel = 1e-3
Q = np.diag([q_pos, q_vel])

# Measurement noise variance (position sensor)
r_pos = 1e-3
R = np.array([[r_pos]])

# ----------------------------
# 3) Simulate true system + noisy measurements
# ----------------------------
x_true = np.zeros((2, N))
y_meas = np.zeros(N)
u = np.zeros(N)

# initial true state
x_true[:, 0] = np.array([1.0, 0.0])  # 1m initial displacement

rng = np.random.default_rng(0)

for k_i in range(N-1):
    # external input (optional): here 0
    u_k = 0.0

    # process noise (discrete)
    w_k = rng.multivariate_normal(mean=np.zeros(2), cov=Q)

    # true state propagation
    x_true[:, k_i+1] = (Ad @ x_true[:, k_i] + (Bd.flatten() * u_k) + w_k)

    # measurement
    v_k = rng.normal(0.0, np.sqrt(r_pos))
    y_meas[k_i+1] = (C @ x_true[:, k_i+1]).item() + v_k

# ----------------------------
# 4) Kalman Filter
# ----------------------------
x_hat = np.zeros((2, N))
P = np.diag([1.0, 1.0])  # initial covariance (uncertain)
x_hat[:, 0] = np.array([0.0, 0.0])  # initial estimate

I = np.eye(2)

for k_i in range(N-1):
    u_k = 0.0

    # Predict
    x_pred = Ad @ x_hat[:, k_i] + (Bd.flatten() * u_k)
    P_pred = Ad @ P @ Ad.T + Q

    # Update
    y_pred = (C @ x_pred).item()
    innovation = y_meas[k_i+1] - y_pred

    S = C @ P_pred @ C.T + R          # scalar (1x1)
    K = (P_pred @ C.T) @ np.linalg.inv(S)  # 2x1

    x_upd = x_pred + (K.flatten() * innovation)
    P = (I - K @ C) @ P_pred

    x_hat[:, k_i+1] = x_upd

# ----------------------------
# 5) Plot
# ----------------------------
t = np.arange(N) * dt

plt.figure()
plt.plot(t, x_true[0], label="true x")
plt.plot(t, y_meas, label="measured x (noisy)", linewidth=1)
plt.plot(t, x_hat[0], label="KF estimated x")
plt.xlabel("Time (s)")
plt.ylabel("Position (m)")
plt.legend()
plt.grid(True)

plt.figure()
plt.plot(t, x_true[1], label="true v")
plt.plot(t, x_hat[1], label="KF estimated v")
plt.xlabel("Time (s)")
plt.ylabel("Velocity (m/s)")
plt.legend()
plt.grid(True)

plt.show()
