"""HW4 solution: bootstrap particle filter, Gordon et al. benchmark.
y=x^2/20 is sign-ambiguous -> posterior can be bimodal; PF represents it,
EKF cannot. Resample (systematic) when ESS<N/2 to fight degeneracy."""
import numpy as np
rng=np.random.default_rng(11); T,N=100,500
def f(x,k): return 0.5*x+25*x/(1+x**2)+8*np.cos(1.2*k)
x=0.1; xs,ys=[],[]
for k in range(1,T+1):
    x=f(x,k)+rng.standard_normal(); xs.append(x); ys.append(x**2/20+rng.standard_normal())
xs,ys=np.array(xs),np.array(ys)
def systematic(w):
    pos=(rng.random()+np.arange(N))/N; c=np.cumsum(w); c[-1]=1.0
    return np.searchsorted(c,pos)
p=rng.standard_normal(N); w=np.full(N,1/N); est,ess_hist=[],[]
for k in range(T):
    p=f(p,k+1)+rng.standard_normal(N)                 # propagate (prior proposal)
    logw=-0.5*(ys[k]-p**2/20)**2; logw-=logw.max()
    w=w*np.exp(logw); w/=w.sum()                      # weight by likelihood
    ess=1/np.sum(w**2); ess_hist.append(ess)
    est.append(np.sum(w*p))
    if ess<N/2:
        p=p[systematic(w)]; w=np.full(N,1/N)          # resample
est=np.array(est)
print(f"PF RMSE {np.sqrt(np.mean((est-xs)**2)):.2f} | mean ESS {np.mean(ess_hist):.0f}/{N}")
print("Without resampling ESS collapses to ~1 (one particle carries all weight).")
