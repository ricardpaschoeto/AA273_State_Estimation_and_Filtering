# AA273 — State Estimation and Filtering for Robotic Perception

[![Stanford](https://img.shields.io/badge/Stanford-AA273-8C1515.svg)](https://online.stanford.edu/programs/robotics-and-autonomous-systems-graduate-certificate)
[![Robotics](https://img.shields.io/badge/Robotics-Autonomous_Systems-blue.svg)](https://github.com/ricardpaschoeto/Robotics-and-Autonomous-Systems-Graduate-Certificate)

Course repository for **Stanford AA273 — State Estimation and Filtering for
Robotic Perception**, part of the
[Robotics and Autonomous Systems Graduate Certificate](https://github.com/ricardpaschoeto/Robotics-and-Autonomous-Systems-Graduate-Certificate)
(in progress, expected June 2027).

## Overview

A robot never observes its own state directly. Sensors are noisy, partial,
and sometimes ambiguous: GPS gives position but not velocity, a range–bearing
sensor gives geometry but not identity, and odometry drifts over time. State
estimation is the discipline of maintaining a **belief** — a best estimate
plus a principled measure of uncertainty — and updating it recursively as
measurements arrive:

```text
predict:  belief propagates through the motion model   (uncertainty grows)
update:   belief is corrected by the measurement       (uncertainty shrinks)
```

AA273 develops this idea from first principles: Kalman filtering, recursive
Bayesian filtering, and nonlinear filter architectures, with applications in
control, navigation, sensor fusion, and autonomy for aerospace robotics —
fixed-wing aircraft, rotorcraft, spacecraft, and planetary rovers. Students
of data assimilation, forecasting, and tracking will find the same machinery
at work.

## Topics

- **Recursive Bayesian filtering** — belief representation, Markov assumption,
  predict/update structure
- **Kalman filter** — linear-Gaussian estimation, optimality, covariance
  propagation, consistency
- **Extended Kalman filter (EKF)** — linearization of nonlinear dynamics and
  measurement models
- **Unscented Kalman filter (UKF)** — sigma points and the unscented transform
- **Particle filter** — sequential Monte Carlo, importance sampling,
  resampling, non-Gaussian and multimodal posteriors
- **Observer-based state estimation** for linear and nonlinear systems
- **Applications** — navigation, tracking, sensor fusion, SLAM, and autonomy

## Filter architectures at a glance

| Filter | Dynamics / measurement | Posterior | Key idea |
|--------|------------------------|-----------|----------|
| Kalman | linear / linear | Gaussian, exact | closed-form predict/update |
| EKF | nonlinear, linearized | Gaussian approximation | Jacobians at the current estimate |
| UKF | nonlinear, sampled points | Gaussian approximation | sigma points through the true nonlinearity |
| Particle | nonlinear, sampled | arbitrary / multimodal | weighted particle set, resampling |

## Related coursework

This repository is one of the course repositories in the
[Robotics and Autonomous Systems Graduate Certificate](https://github.com/ricardpaschoeto/Robotics-and-Autonomous-Systems-Graduate-Certificate),
alongside AA203 (Optimal and Learning-Based Control), AA274A (Principles of
Robot Autonomy I), and Principles of Robot Autonomy II.

## References

- Bar-Shalom, Li & Kirubarajan, *Estimation with Applications to Tracking
  and Navigation*, Wiley, 2001.
- Thrun, Burgard & Fox, *Probabilistic Robotics*, MIT Press, 2005.
- Simon, *Optimal State Estimation*, Wiley, 2006.
- Gordon, Salmond & Smith, "Novel approach to nonlinear/non-Gaussian
  Bayesian state estimation," *IEE Proceedings F*, 1993.
- Julier & Uhlmann, "Unscented filtering and nonlinear estimation,"
  *Proceedings of the IEEE*, 2004.

## Author

Ricardo Paschoeto — Machine Learning Engineer | Data Analytics for Systems
Operations (DASO): predictive analytics, statistical modeling, optimization,
digital twins & MPC.
[LinkedIn](https://www.linkedin.com/in/ricardo-paschoeto-719a9824/) ·
[GitHub](https://github.com/ricardpaschoeto)
