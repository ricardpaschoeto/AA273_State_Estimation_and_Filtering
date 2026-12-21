"""HW5 solution: EKF-SLAM, known data association.
State = [x,y,theta, lm1x,lm1y, ...]; augment on first sighting using inverse
measurement model and its Jacobian; correlations robot<->landmarks are what
make revisiting a landmark correct the whole map (loop closure)."""
import numpy as np
rng=np.random.default_rng(5)
landmarks=np.array([[2,2],[8,2],[14,2],[2,8],[8,8],[14,8],[5,14],[11,14]],float)
dt=0.2; steps=300; sr,sb=0.1,np.deg2rad(1.0)
def wrap(a): return (a+np.pi)%(2*np.pi)-np.pi
# truth: circular path
true=np.array([8.,8.,0.]); traj=[]
for k in range(steps):
    v,om=0.8,0.25
    true=true+dt*np.array([v*np.cos(true[2]),v*np.sin(true[2]),om]); true[2]=wrap(true[2])
    traj.append(true.copy())
traj=np.array(traj)
# filter
m=np.array([8.,8.,0.]); P=np.diag([0.01,0.01,0.001]); seen={}
for k in range(steps):
    v,om=0.8+rng.normal(0,0.03),0.25+rng.normal(0,0.01)   # noisy odometry
    th=m[2]; m[:3]+=dt*np.array([v*np.cos(th),v*np.sin(th),om]); m[2]=wrap(m[2])
    Fx=np.zeros((3,len(m))); Fx[:3,:3]=np.eye(3)
    J=np.eye(3); J[0,2]=-dt*v*np.sin(th); J[1,2]=dt*v*np.cos(th)
    Ffull=np.eye(len(m)); Ffull[:3,:3]=J
    Q=np.diag([0.002,0.002,0.0002]); P=Ffull@P@Ffull.T+Fx.T@Q@Fx
    for j,lm in enumerate(landmarks):
        d=lm-traj[k,:2]; r=np.hypot(*d)
        if r>8: continue
        z=np.array([r+rng.normal(0,sr), wrap(np.arctan2(d[1],d[0])-traj[k,2]+rng.normal(0,sb))])
        if j not in seen:                                  # augment state
            seen[j]=len(m)
            est_lm=m[:2]+z[0]*np.array([np.cos(z[1]+m[2]),np.sin(z[1]+m[2])])
            # Jacobian of inverse model wrt pose and measurement
            c,s=np.cos(z[1]+m[2]),np.sin(z[1]+m[2])
            Gx=np.array([[1,0,-z[0]*s],[0,1,z[0]*c]]); Gz=np.array([[c,-z[0]*s],[s,z[0]*c]])
            n=len(m); Pn=np.zeros((n+2,n+2)); Pn[:n,:n]=P
            G=np.zeros((2,n)); G[:,:3]=Gx
            Pn[n:,n:]=G@P@G.T+Gz@np.diag([sr**2,sb**2])@Gz.T
            Pn[:n,n:]=P@G.T; Pn[n:,:n]=G@P; P=Pn; m=np.concatenate([m,est_lm])
            continue
        i=seen[j]; d=m[i:i+2]-m[:2]; q=d@d; r=np.sqrt(q)
        zp=np.array([r,wrap(np.arctan2(d[1],d[0])-m[2])])
        H=np.zeros((2,len(m)))
        H[0,:3]=[-d[0]/r,-d[1]/r,0]; H[0,i:i+2]=[d[0]/r,d[1]/r]
        H[1,:3]=[d[1]/q,-d[0]/q,-1]; H[1,i:i+2]=[-d[1]/q,d[0]/q]
        R=np.diag([sr**2,sb**2]); S=H@P@H.T+R; K=P@H.T@np.linalg.inv(S)
        innov=z-zp; innov[1]=wrap(innov[1]); m=m+K@innov; m[2]=wrap(m[2])
        I=np.eye(len(m)); P=(I-K@H)@P@(I-K@H).T+K@R@K.T
pose_err=np.hypot(*(m[:2]-traj[-1,:2]))
lm_err=[np.hypot(*(m[seen[j]:seen[j]+2]-landmarks[j])) for j in seen]
print(f"landmarks mapped {len(seen)}/8 | final pose error {pose_err:.2f} m")
print(f"mean landmark error {np.mean(lm_err):.2f} m | trace(P) {np.trace(P):.3f}")
