"""HW1 solution: linear KF, 2D CV tracking, position-only GPS.
Key points: Q from continuous white-noise acceleration; Joseph form keeps P
symmetric PSD; NEES ~ chi2(4) => mean 4 if consistent."""
import numpy as np
rng = np.random.default_rng(7)
dt, T, sa, sr = 0.1, 600, 0.5, 2.0
F = np.eye(4); F[0,2] = F[1,3] = dt
G = np.array([[dt**2/2,0],[0,dt**2/2],[dt,0],[0,dt]], float)
Q = sa**2 * G @ G.T
H = np.array([[1,0,0,0],[0,1,0,0]], float); R = sr**2*np.eye(2)
x = np.array([0.,0.,3.,1.]); xs, ys = [], []
for _ in range(T):
    x = F@x + G@(sa*rng.standard_normal(2)); xs.append(x.copy())
    ys.append(H@x + sr*rng.standard_normal(2))
xs, ys = np.array(xs), np.array(ys)

def run(sa_assumed):
    Q = sa_assumed**2 * G @ G.T
    m = np.zeros(4); P = np.diag([25,25,4,4.]); est, nees = [], []
    for k in range(T):
        m = F@m; P = F@P@F.T + Q                      # predict
        S = H@P@H.T + R; K = P@H.T@np.linalg.inv(S)   # gain
        m = m + K@(ys[k]-H@m)
        I = np.eye(4); P = (I-K@H)@P@(I-K@H).T + K@R@K.T  # Joseph form
        est.append(m.copy()); e = xs[k]-m
        nees.append(e@np.linalg.inv(P)@e)
    est = np.array(est)
    rmse = np.sqrt(np.mean(np.sum((est[:,:2]-xs[:,:2])**2,1)))
    return rmse, np.mean(nees[50:])

gps = np.sqrt(np.mean(np.sum((ys-xs[:,:2])**2,1)))
r, n = run(sa); r2, n2 = run(sa/10)
print(f"raw GPS RMSE {gps:.2f} m | KF RMSE {r:.2f} m | mean NEES {n:.2f} (ideal 4)")
print(f"sigma_a 10x too small: RMSE {r2:.2f} m | mean NEES {n2:.2f} -> overconfident, lagging")
