# Exercises

## HW1 — Linear Kalman Filter (2D tracking)
A target moves with constant velocity in the plane, state x = [px, py, vx, vy],
dt = 0.1 s, process noise = continuous white-noise acceleration (sigma_a = 0.5 m/s^2).
A GPS measures position only, R = (2 m)^2 I.
(a) Derive F, Q (discretized), H. (b) Implement predict/update with the Joseph
covariance form. (c) Report position RMSE vs. raw GPS RMSE over 60 s.
(d) Compute NEES; is the filter consistent? (e) What happens if you set
sigma_a 10x too small? Explain via innovation sequence.

## HW2 — Extended Kalman Filter (range-bearing)
Same target, now a fixed sensor at origin measures range (sigma 1 m) and
bearing (sigma 0.5 deg). (a) Derive h(x) and its Jacobian H(x).
(b) Implement EKF; wrap the bearing innovation to (-pi, pi].
(c) Compare RMSE with HW1. (d) Move the sensor far away / increase bearing
noise: when does linearization hurt? Connect to observability of velocity.

## HW3 — Unscented Kalman Filter
Repeat HW2 with a UKF (alpha=1e-3..1, beta=2, kappa=0).
(a) Derive sigma points and weights. (b) Compare RMSE and NEES with EKF
over 50 Monte Carlo runs. (c) Discuss cost: 2n+1 propagations vs. Jacobians.

## HW4 — Particle Filter (nonlinear, non-Gaussian)
1D system: x_k = 0.5 x_{k-1} + 25 x_{k-1}/(1+x_{k-1}^2) + 8 cos(1.2 k) + w,
w ~ N(0,1); y_k = x_k^2/20 + v, v ~ N(0,1) (classic Gordon et al. benchmark;
measurement is sign-ambiguous). (a) Implement bootstrap PF, N=500,
systematic resampling when ESS < N/2. (b) Show posterior mean tracks truth
despite bimodality. (c) Plot/report ESS over time; what if you never resample?

## HW5 — EKF-SLAM
Differential-drive robot (pose x,y,theta) in a 20x20 m room with 8 point
landmarks; odometry input noise, range-bearing landmark measurements
(known data association, max range 8 m). (a) Augment state on first sighting
of a landmark; derive the augmentation Jacobian. (b) Run EKF-SLAM 300 steps.
(c) Report final pose/landmark RMSE and trace(P). (d) Why do landmark
estimates become correlated, and why does that help loop closure?
