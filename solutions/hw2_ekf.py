"""HW2 solution: EKF range-bearing tracking.
h(x)=[sqrt(px^2+py^2), atan2(py,px)]; Jacobian rows:
d range = [px/r, py/r, 0, 0]; d bearing = [-py/r^2, px/r^2, 0, 0].
Wrap bearing innovation; velocity is only weakly observable -> larger error
than HW1 GPS, worse at long range / large bearing noise (linearization)."""
import numpy as np
rng = np.random.default_rng(3)
dt, T, sa = 0.1, 600, 0.5
F = np.eye(4); F[0,2]=F[1,3]=dt
G = np.array([[dt**2/2,0],[0,dt**2/2],[dt,0],[0,dt]],float); Q = sa**2*G@G.T
R = np.diag([1.0, np.deg2rad(0.5)**2])
def h(x): return np.array([np.hypot(x[0],x[1]), np.arctan2(x[1],x[0])])
def H(x):
    r2 = x[0]**2+x[1]**2; r = np.sqrt(r2)
    return np.array([[x[0]/r, x[1]/r, 0,0],[-x[1]/r2, x[0]/r2, 0,0]])
x = np.array([50.,20.,-2.,1.]); xs, ys = [], []
for _ in range(T):
    x = F@x + G@(sa*rng.standard_normal(2)); xs.append(x.copy())
    ys.append(h(x) + np.sqrt(np.diag(R))*rng.standard_normal(2))
xs = np.array(xs)
m = np.array([48.,22.,0.,0.]); P = np.diag([25,25,4,4.]); est=[]
for k in range(T):
    m = F@m; P = F@P@F.T+Q
    Hk = H(m); S = Hk@P@Hk.T+R; K = P@Hk.T@np.linalg.inv(S)
    innov = ys[k]-h(m); innov[1] = (innov[1]+np.pi)%(2*np.pi)-np.pi
    m = m + K@innov; I=np.eye(4); P=(I-K@Hk)@P@(I-K@Hk).T+K@R@K.T
    est.append(m.copy())
est=np.array(est)
print(f"EKF position RMSE {np.sqrt(np.mean(np.sum((est[50:,:2]-xs[50:,:2])**2,1))):.2f} m")
print(f"EKF velocity RMSE {np.sqrt(np.mean(np.sum((est[50:,2:]-xs[50:,2:])**2,1))):.2f} m/s")
