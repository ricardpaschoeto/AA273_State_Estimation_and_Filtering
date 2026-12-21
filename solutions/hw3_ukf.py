"""HW3 solution: UKF on the HW2 problem + Monte Carlo vs EKF (imported logic
kept short: same truth/measurement generator, both filters per run).
Sigma points capture mean/covariance through h() to 3rd order (Gaussian),
no Jacobians; cost = 2n+1=9 propagations/step."""
import numpy as np
dt, T, sa = 0.1, 300, 0.5
F = np.eye(4); F[0,2]=F[1,3]=dt
G = np.array([[dt**2/2,0],[0,dt**2/2],[dt,0],[0,dt]],float); Q = sa**2*G@G.T
R = np.diag([1.0, np.deg2rad(0.5)**2])
def h(x): return np.array([np.hypot(x[0],x[1]), np.arctan2(x[1],x[0])])
def wrap(a): return (a+np.pi)%(2*np.pi)-np.pi

def ukf(ys):
    n, alpha, beta, kappa = 4, 0.5, 2.0, 0.0
    lam = alpha**2*(n+kappa)-n; c = n+lam
    Wm = np.full(2*n+1, 1/(2*c)); Wc = Wm.copy()
    Wm[0]=lam/c; Wc[0]=lam/c+(1-alpha**2+beta)
    m=np.array([48.,22.,0.,0.]); P=np.diag([25,25,4,4.]); out=[]
    for y in ys:
        m=F@m; P=F@P@F.T+Q
        S=np.linalg.cholesky(c*P); pts=np.column_stack([m]+[m+S[:,i] for i in range(n)]+[m-S[:,i] for i in range(n)])
        Y=np.array([h(p) for p in pts.T]).T
        ym=Y@Wm; ym[1]=np.arctan2(np.sum(Wm*np.sin(Y[1])),np.sum(Wm*np.cos(Y[1])))
        dY=Y-ym[:,None]; dY[1]=wrap(dY[1]); dX=pts-m[:,None]
        Pyy=dY@(Wc[:,None]*dY.T)+R; Pxy=dX@(Wc[:,None]*dY.T)
        K=Pxy@np.linalg.inv(Pyy); innov=y-ym; innov[1]=wrap(innov[1])
        m=m+K@innov; P=P-K@Pyy@K.T; out.append(m.copy())
    return np.array(out)

def ekf(ys):
    def H(x):
        r2=x[0]**2+x[1]**2; r=np.sqrt(r2)
        return np.array([[x[0]/r,x[1]/r,0,0],[-x[1]/r2,x[0]/r2,0,0]])
    m=np.array([48.,22.,0.,0.]); P=np.diag([25,25,4,4.]); out=[]
    for y in ys:
        m=F@m; P=F@P@F.T+Q; Hk=H(m); Sk=Hk@P@Hk.T+R; K=P@Hk.T@np.linalg.inv(Sk)
        innov=y-h(m); innov[1]=wrap(innov[1]); m=m+K@innov
        I=np.eye(4); P=(I-K@Hk)@P@(I-K@Hk).T+K@R@K.T; out.append(m.copy())
    return np.array(out)

re_, ru_ = [], []
for seed in range(50):
    rng=np.random.default_rng(seed); x=np.array([50.,20.,-2.,1.]); xs,ys=[],[]
    for _ in range(T):
        x=F@x+G@(sa*rng.standard_normal(2)); xs.append(x.copy())
        ys.append(h(x)+np.sqrt(np.diag(R))*rng.standard_normal(2))
    xs=np.array(xs)
    for f,acc in [(ekf,re_),(ukf,ru_)]:
        e=f(ys); acc.append(np.sqrt(np.mean(np.sum((e[50:,:2]-xs[50:,:2])**2,1))))
print(f"50 MC runs position RMSE: EKF {np.mean(re_):.2f} m | UKF {np.mean(ru_):.2f} m")
print("Mild nonlinearity here -> similar; UKF wins as bearing noise/range grows.")
