# AA273 — State Estimation and Filtering for Robotic Perception

Practice material in the style of Stanford AA273, part of the
[Robotics and Autonomous Systems Graduate Certificate](https://github.com/ricardpaschoeto/Robotics-and-Autonomous-Systems-Graduate-Certificate)
(in progress, expected June 2027).

> **Note:** these are original exercises written for study, with commented
> reference solutions — not official Stanford homework or course material.

## Topics

Kalman filtering, recursive Bayesian filtering, and nonlinear filter
architectures — extended Kalman filter (EKF), unscented Kalman filter (UKF),
and particle filter — applied to navigation, tracking, sensor fusion, and
SLAM for robotic perception.

## Contents

| # | Topic | Scenario | Key skills |
|---|-------|----------|------------|
| HW1 | Linear Kalman filter | 2D constant-velocity tracking, position-only GPS | predict/update, Joseph form, NEES consistency, Q/R tuning |
| HW2 | Extended Kalman filter | Range–bearing tracking of a maneuvering target | Jacobians, angle wrapping, linearization error |
| HW3 | Unscented Kalman filter | Same problem as HW2 | sigma points, EKF vs. UKF comparison (50 Monte Carlo runs) |
| HW4 | Particle filter | 1D nonlinear/non-Gaussian localization (Gordon et al. benchmark) | importance weights, systematic resampling, ESS, degeneracy |
| HW5 | EKF-SLAM | Robot + 8 point landmarks, range–bearing | state augmentation, known data association, covariance growth |

Exercise statements (theory + implementation) are in
[`homeworks/EXERCISES.md`](homeworks/EXERCISES.md); commented solutions are in
[`solutions/`](solutions/).

## Running

Only dependency: NumPy. All random seeds are fixed, so results are
reproducible.

```bash
pip install -r requirements.txt
python3 solutions/hw1_kalman_filter.py
python3 solutions/hw2_ekf.py
python3 solutions/hw3_ukf.py
python3 solutions/hw4_particle_filter.py
python3 solutions/hw5_ekf_slam.py
```

Verified output:

```text
HW1  raw GPS RMSE 2.80 m | KF RMSE 0.72 m | mean NEES 3.85 (ideal 4)
HW2  EKF position RMSE 0.44 m | velocity RMSE 0.32 m/s
HW3  50 MC runs position RMSE: EKF 0.34 m | UKF 0.34 m
HW4  PF RMSE 3.70 | mean ESS 268/500
HW5  landmarks mapped 8/8 | mean landmark error 0.01 m | trace(P) 0.564
```

## How to study with this repo

1. Attempt each exercise theory-first, stating assumptions explicitly
   (Gaussianity, independence, linearization point).
2. Implement before opening the reference solution.
3. Grade yourself AA273-style: RMSE vs. raw measurements, NEES within
   chi-square bounds ~95% of steps, and one paragraph on *why* the filter
   behaves as observed.

## Author

Ricardo Paschoeto — Machine Learning Engineer | Data Analytics for Systems
Operations (DASO). [LinkedIn](https://www.linkedin.com/in/ricardo-paschoeto-719a9824/) ·
[GitHub](https://github.com/ricardpaschoeto)
