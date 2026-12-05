Units: positions m, angles deg, times s, energy = int sum(thruster force^2) dt [N^2 s], peak thrust N, sat_fraction = fraction of samples with >= 1 thruster at its limit, thrust_jitter = RMS sample-to-sample change of thruster force [N].
S1-S6 are idealized (controller model == plant, perfect state measurement); S7 adds noise and mismatch, and its helix errors are measured after t = 20 s.
converged: 1 = yes, 0 = no. rise = 10-90 %, settling = 2 % band, ss_error = mean |error| over the last 2 s (5 s for S5).

| scenario | controller | dof | overshoot_pct | rise_time | settling_time | ss_error | rms | max_abs | iae | itae | converged | energy | peak_thrust | sat_fraction | thrust_jitter |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S1 step | Backstepping | x | 0 | 3.9 | 7.02 | 1.47e-10 | – | – | – | – | – | 2.01e+03 | 26.2 | 0 | 0.0433 |
| S1 step | Backstepping | y | 0 | 3.77 | 6.86 | 7.84e-11 | – | – | – | – | – | 1.26e+03 | 13.8 | 0 | 0.00965 |
| S1 step | Backstepping | z | 0 | 3.78 | 6.85 | 6.06e-11 | – | – | – | – | – | 1.98e+03 | 27.8 | 0 | 0.0155 |
| S1 step | Backstepping | roll | 0 | 3.87 | 7.05 | 2.79e-09 | – | – | – | – | – | 1.14e+03 | 4.33 | 0 | 0.00053 |
| S1 step | Backstepping | pitch | 0 | 4.06 | 7.26 | 6.29e-09 | – | – | – | – | – | 2.59e+03 | 5.52 | 0 | 0.000846 |
| S1 step | Backstepping | yaw | 0 | 3.75 | 6.82 | 2.63e-09 | – | – | – | – | – | 1.02e+03 | 4.4 | 0 | 0.00283 |
| S1 step | PD (as provided) | x | 0 | 3.96 | 7.15 | 9.98e-11 | – | – | – | – | – | 1.73e+03 | 14.1 | 0 | 0.0117 |
| S1 step | PD (as provided) | y | 1.24 | 1.88 | 2.89 | 0 | – | – | – | – | – | 1.44e+03 | 14.1 | 0 | 0.00783 |
| S1 step | PD (as provided) | z | 0 | 5.37 | 9.07 | 8.16e-11 | – | – | – | – | – | 1.2e+03 | 10.1 | 0 | 0.00313 |
| S1 step | PD (as provided) | roll | 5.85 | 0.76 | 2.26 | 1.18e-12 | – | – | – | – | – | 1.15e+03 | 6.36 | 0 | 0.00193 |
| S1 step | PD (as provided) | pitch | 1.63 | 0.707 | 1.08 | 8.73e-12 | – | – | – | – | – | 2.67e+03 | 9.13 | 0 | 0.00751 |
| S1 step | PD (as provided) | yaw | 0.397 | 1.47 | 2.33 | 8.1e-12 | – | – | – | – | – | 1.09e+03 | 10.4 | 0 | 0.00808 |
| S1 step | PD (bandwidth-matched) | x | 0 | 4.18 | 7.01 | 1.13e-09 | – | – | – | – | – | 1.81e+03 | 14.3 | 0 | 0.00876 |
| S1 step | PD (bandwidth-matched) | y | 0 | 3.79 | 6.69 | 1.77e-11 | – | – | – | – | – | 1.18e+03 | 7.1 | 0 | 0.00289 |
| S1 step | PD (bandwidth-matched) | z | 0.0788 | 3.79 | 6.07 | 1.85e-13 | – | – | – | – | – | 1.54e+03 | 14.7 | 0 | 0.00533 |
| S1 step | PD (bandwidth-matched) | roll | 0 | 3.88 | 7.03 | 2.44e-09 | – | – | – | – | – | 1.13e+03 | 4.33 | 0 | 0.000345 |
| S1 step | PD (bandwidth-matched) | pitch | 0 | 4.05 | 7.23 | 4.38e-08 | – | – | – | – | – | 2.59e+03 | 5.52 | 0 | 0.000639 |
| S1 step | PD (bandwidth-matched) | yaw | 0 | 3.75 | 6.61 | 1.3e-10 | – | – | – | – | – | 1.02e+03 | 3.67 | 0 | 0.00164 |
| S2 combined | Backstepping | x | 0 | 3.87 | 6.9 | 1.99e-10 | – | – | – | – | – | 4.5e+03 | 45.4 | 0.000167 | 0.0524 |
| S2 combined | Backstepping | y | 0 | 4.07 | 7.44 | 5.03e-10 | – | – | – | – | – | 4.5e+03 | 45.4 | 0.000167 | 0.0524 |
| S2 combined | Backstepping | z | 0 | 3.75 | 6.86 | 6.09e-11 | – | – | – | – | – | 4.5e+03 | 45.4 | 0.000167 | 0.0524 |
| S2 combined | Backstepping | yaw | 0 | 3.87 | 7.15 | 3.27e-09 | – | – | – | – | – | 4.5e+03 | 45.4 | 0.000167 | 0.0524 |
| S2 combined | Backstepping | roll (peak dev.) | – | – | – | – | – | 2.7 | – | – | – | – | – | – | – |
| S2 combined | Backstepping | pitch (peak dev.) | – | – | – | – | – | 16 | – | – | – | – | – | – | – |
| S2 combined | PD (as provided) | x | 0 | 4.18 | 7.35 | 1.16e-10 | – | – | – | – | – | 3.01e+03 | 38.7 | 0 | 0.0197 |
| S2 combined | PD (as provided) | y | 0 | 4.23 | 7.39 | 1.16e-10 | – | – | – | – | – | 3.01e+03 | 38.7 | 0 | 0.0197 |
| S2 combined | PD (as provided) | z | 0 | 5.76 | 9.45 | 1.05e-10 | – | – | – | – | – | 3.01e+03 | 38.7 | 0 | 0.0197 |
| S2 combined | PD (as provided) | yaw | 0.00125 | 1.23 | 2.23 | 1e-11 | – | – | – | – | – | 3.01e+03 | 38.7 | 0 | 0.0197 |
| S2 combined | PD (as provided) | roll (peak dev.) | – | – | – | – | – | 8.06 | – | – | – | – | – | – | – |
| S2 combined | PD (as provided) | pitch (peak dev.) | – | – | – | – | – | 18.2 | – | – | – | – | – | – | – |
| S2 combined | PD (bandwidth-matched) | x | 0 | 5.2 | 10 | 1.34e-06 | – | – | – | – | – | 3.11e+03 | 24.6 | 0 | 0.0162 |
| S2 combined | PD (bandwidth-matched) | y | 0 | 8.43 | 13.9 | 4.63e-06 | – | – | – | – | – | 3.11e+03 | 24.6 | 0 | 0.0162 |
| S2 combined | PD (bandwidth-matched) | z | 0.0495 | 4.39 | 7.17 | 2.53e-12 | – | – | – | – | – | 3.11e+03 | 24.6 | 0 | 0.0162 |
| S2 combined | PD (bandwidth-matched) | yaw | 0.887 | 3.32 | 5.35 | 3.15e-08 | – | – | – | – | – | 3.11e+03 | 24.6 | 0 | 0.0162 |
| S2 combined | PD (bandwidth-matched) | roll (peak dev.) | – | – | – | – | – | 12.1 | – | – | – | – | – | – | – |
| S2 combined | PD (bandwidth-matched) | pitch (peak dev.) | – | – | – | – | – | 35.5 | – | – | – | – | – | – | – |
| S3 far IC | Backstepping | position | – | – | 7.29 | 2.33e-12 | – | 3 | – | – | 1 | 1.66e+04 | 49.8 | 0.0257 | 0.0777 |
| S3 far IC | Backstepping | attitude | – | – | – | 8.59e-13 | – | 158 | – | – | 1 | 1.66e+04 | 49.8 | 0.0257 | 0.0777 |
| S3 far IC | PD (as provided) | position | – | – | 10.1 | 1.94e-12 | – | 3 | – | – | 1 | 1e+04 | 49.8 | 0.00711 | 0.071 |
| S3 far IC | PD (as provided) | attitude | – | – | – | 2.98e-14 | – | 158 | – | – | 1 | 1e+04 | 49.8 | 0.00711 | 0.071 |
| S3 far IC | PD (bandwidth-matched) | position | – | – | 11.4 | 1.04e-12 | – | 3 | – | – | 1 | 9.37e+03 | 43.4 | 0.00278 | 0.0374 |
| S3 far IC | PD (bandwidth-matched) | attitude | – | – | – | 2.84e-11 | – | 158 | – | – | 1 | 9.37e+03 | 43.4 | 0.00278 | 0.0374 |
| S4 helix | Backstepping | position |e| | – | – | – | – | 4.53e-12 | 6.1e-12 | 5.26e-10 | 4.02e-08 | – | 5.34e+03 | 3.44 | 0 | 1.71e-13 |
| S4 helix | Backstepping | x | – | – | – | – | 9.65e-14 | 2.31e-13 | 8.67e-12 | 7.66e-10 | – | – | – | – | – |
| S4 helix | Backstepping | y | – | – | – | – | 1.08e-13 | 2.46e-13 | 9.98e-12 | 8.89e-10 | – | – | – | – | – |
| S4 helix | Backstepping | z | – | – | – | – | 4.53e-12 | 6.1e-12 | 5.25e-10 | 4.02e-08 | – | – | – | – | – |
| S4 helix | Backstepping | roll | – | – | – | – | 3.23e-12 | 6.08e-12 | 3.32e-10 | 2.65e-08 | – | – | – | – | – |
| S4 helix | Backstepping | pitch | – | – | – | – | 6.03e-11 | 9.85e-11 | 5.88e-09 | 5.33e-07 | – | – | – | – | – |
| S4 helix | Backstepping | yaw | – | – | – | – | 1.93e-10 | 3.25e-10 | 1.89e-08 | 1.71e-06 | – | – | – | – | – |
| S4 helix | PD (as provided) | position |e| | – | – | – | – | 0.216 | 0.219 | 27.1 | 1.73e+03 | – | 4.95e+03 | 3.67 | 0 | 0.000842 |
| S4 helix | PD (as provided) | x | – | – | – | – | 0.122 | 0.172 | 13.8 | 882 | – | – | – | – | – |
| S4 helix | PD (as provided) | y | – | – | – | – | 0.12 | 0.172 | 13.6 | 858 | – | – | – | – | – |
| S4 helix | PD (as provided) | z | – | – | – | – | 0.132 | 0.135 | 16.5 | 1.06e+03 | – | – | – | – | – |
| S4 helix | PD (as provided) | roll | – | – | – | – | 2.88 | 2.94 | 358 | 2.32e+04 | – | – | – | – | – |
| S4 helix | PD (as provided) | pitch | – | – | – | – | 0.0216 | 0.13 | 1.74 | 81.1 | – | – | – | – | – |
| S4 helix | PD (as provided) | yaw | – | – | – | – | 1.88 | 2.02 | 236 | 1.49e+04 | – | – | – | – | – |
| S4 helix | PD (bandwidth-matched) | position |e| | – | – | – | – | 0.425 | 0.537 | 52.3 | 3.4e+03 | – | 7.06e+03 | 4.45 | 0 | 0.000881 |
| S4 helix | PD (bandwidth-matched) | x | – | – | – | – | 0.198 | 0.287 | 22.3 | 1.44e+03 | – | – | – | – | – |
| S4 helix | PD (bandwidth-matched) | y | – | – | – | – | 0.339 | 0.507 | 38.1 | 2.48e+03 | – | – | – | – | – |
| S4 helix | PD (bandwidth-matched) | z | – | – | – | – | 0.163 | 0.18 | 20.2 | 1.32e+03 | – | – | – | – | – |
| S4 helix | PD (bandwidth-matched) | roll | – | – | – | – | 26.3 | 30.4 | 3.23e+03 | 2.14e+05 | – | – | – | – | – |
| S4 helix | PD (bandwidth-matched) | pitch | – | – | – | – | 1.83 | 3.76 | 198 | 1.22e+04 | – | – | – | – | – |
| S4 helix | PD (bandwidth-matched) | yaw | – | – | – | – | 6.42 | 7.21 | 801 | 5.04e+04 | – | – | – | – | – |
| S5 helix + current | Backstepping | position |e| | – | – | – | – | 0.191 | 0.197 | 23.8 | 1.52e+03 | – | 4.47e+04 | 10.5 | 0 | 0.00309 |
| S5 helix + current | Backstepping | x | – | – | – | – | 0.129 | 0.188 | 14.5 | 903 | – | – | – | – | – |
| S5 helix + current | Backstepping | y | – | – | – | – | 0.14 | 0.197 | 15.9 | 1.04e+03 | – | – | – | – | – |
| S5 helix + current | Backstepping | z | – | – | – | – | 0.00514 | 0.00954 | 0.631 | 40.5 | – | – | – | – | – |
| S5 helix + current | Backstepping | roll | – | – | – | – | 1.93 | 2.21 | 239 | 1.55e+04 | – | – | – | – | – |
| S5 helix + current | Backstepping | pitch | – | – | – | – | 1.71 | 6.14 | 206 | 1.29e+04 | – | – | – | – | – |
| S5 helix + current | Backstepping | yaw | – | – | – | – | 14.6 | 14.9 | 1.83e+03 | 1.17e+05 | – | – | – | – | – |
| S5 helix + current | PD (as provided) | position |e| | – | – | – | – | 0.443 | 0.448 | 55.3 | 3.54e+03 | – | 3.17e+04 | 9.65 | 0 | 0.00302 |
| S5 helix + current | PD (as provided) | x | – | – | – | – | 0.297 | 0.429 | 33.5 | 2.06e+03 | – | – | – | – | – |
| S5 helix + current | PD (as provided) | y | – | – | – | – | 0.302 | 0.429 | 34 | 2.27e+03 | – | – | – | – | – |
| S5 helix + current | PD (as provided) | z | – | – | – | – | 0.128 | 0.131 | 16 | 1.03e+03 | – | – | – | – | – |
| S5 helix + current | PD (as provided) | roll | – | – | – | – | 4.34 | 4.44 | 540 | 3.5e+04 | – | – | – | – | – |
| S5 helix + current | PD (as provided) | pitch | – | – | – | – | 2.65 | 3.58 | 329 | 2.13e+04 | – | – | – | – | – |
| S5 helix + current | PD (as provided) | yaw | – | – | – | – | 5.94 | 6.03 | 743 | 4.75e+04 | – | – | – | – | – |
| S5 helix + current | PD (bandwidth-matched) | position |e| | – | – | – | – | 0.929 | 1.18 | 113 | 7.52e+03 | – | 3.34e+04 | 10.4 | 0 | 0.00238 |
| S5 helix + current | PD (bandwidth-matched) | x | – | – | – | – | 0.452 | 0.674 | 50.6 | 3.14e+03 | – | – | – | – | – |
| S5 helix + current | PD (bandwidth-matched) | y | – | – | – | – | 0.812 | 1.17 | 89.6 | 6.15e+03 | – | – | – | – | – |
| S5 helix + current | PD (bandwidth-matched) | z | – | – | – | – | 0.0215 | 0.0761 | 2.12 | 118 | – | – | – | – | – |
| S5 helix + current | PD (bandwidth-matched) | roll | – | – | – | – | 45.9 | 53.9 | 5.63e+03 | 3.75e+05 | – | – | – | – | – |
| S5 helix + current | PD (bandwidth-matched) | pitch | – | – | – | – | 44.7 | 51.3 | 5.5e+03 | 3.6e+05 | – | – | – | – | – |
| S5 helix + current | PD (bandwidth-matched) | yaw | – | – | – | – | 16.7 | 18.9 | 2.08e+03 | 1.34e+05 | – | – | – | – | – |
| S5 surge step + current | Backstepping | x | – | – | – | 0.199 | 0.225 | – | – | – | – | 1.17e+04 | 26.2 | 0 | 0.0421 |
| S5 surge step + current | Backstepping | position |e| | – | – | – | 0.199 | – | – | – | – | – | – | – | – | – |
| S5 surge step + current | Backstepping | yaw | – | – | – | 2.85e-14 | – | – | – | – | – | – | – | – | – |
| S5 surge step + current | PD (as provided) | x | – | – | – | 0.368 | 0.374 | – | – | – | – | 1.14e+04 | 14.1 | 0 | 0.013 |
| S5 surge step + current | PD (as provided) | position |e| | – | – | – | 0.368 | – | – | – | – | – | – | – | – | – |
| S5 surge step + current | PD (as provided) | yaw | – | – | – | 2.12e-15 | – | – | – | – | – | – | – | – | – |
| S5 surge step + current | PD (bandwidth-matched) | x | – | – | – | 0.363 | 0.369 | – | – | – | – | 1.16e+04 | 14.3 | 0 | 0.0096 |
| S5 surge step + current | PD (bandwidth-matched) | position |e| | – | – | – | 0.363 | – | – | – | – | – | – | – | – | – |
| S5 surge step + current | PD (bandwidth-matched) | yaw | – | – | – | 3.74e-10 | – | – | – | – | – | – | – | – | – |
| S6 mismatch | Backstepping | x | 0 | 3.21 | 5.41 | 4.19e-13 | – | – | – | – | – | 1.78e+03 | 26.2 | 0 | 0.0471 |
| S6 mismatch | Backstepping | y | 0 | 3.03 | 5.37 | 2.11e-13 | – | – | – | – | – | 1.1e+03 | 13.8 | 0 | 0.00984 |
| S6 mismatch | Backstepping | z | 0 | 3.02 | 5.78 | 0.00882 | – | – | – | – | – | 1.86e+03 | 27.8 | 0 | 0.0161 |
| S6 mismatch | Backstepping | roll | 0 | 2.93 | 5.23 | 6.54e-12 | – | – | – | – | – | 1.01e+03 | 4.23 | 0 | 0.00054 |
| S6 mismatch | Backstepping | pitch | 1.11e-10 | 3.11 | 5.2 | 1.61e-11 | – | – | – | – | – | 2.51e+03 | 5.32 | 0 | 0.000924 |
| S6 mismatch | Backstepping | yaw | 0 | 2.93 | 5.11 | 7.54e-12 | – | – | – | – | – | 891 | 4.4 | 0 | 0.00281 |
| S6 mismatch | PD (as provided) | x | 2.28 | 2.59 | 5.82 | 1.94e-13 | – | – | – | – | – | 1.48e+03 | 14.1 | 0 | 0.0129 |
| S6 mismatch | PD (as provided) | y | 9.51 | 1.49 | 4.77 | 1.96e-13 | – | – | – | – | – | 1.31e+03 | 14.1 | 0 | 0.00872 |
| S6 mismatch | PD (as provided) | z | 0 | 3.83 | – | 0.0245 | – | – | – | – | – | 1.11e+03 | 10.1 | 0 | 0.00348 |
| S6 mismatch | PD (as provided) | roll | 17.6 | 0.68 | 3.48 | 1.88e-12 | – | – | – | – | – | 1.02e+03 | 6.36 | 0 | 0.00202 |
| S6 mismatch | PD (as provided) | pitch | 2.35 | 0.633 | 2.17 | 1.54e-12 | – | – | – | – | – | 2.58e+03 | 9.13 | 0 | 0.00762 |
| S6 mismatch | PD (as provided) | yaw | 5.36 | 1.21 | 3.46 | 8.24e-12 | – | – | – | – | – | 981 | 10.4 | 0 | 0.00817 |
| S6 mismatch | PD (bandwidth-matched) | x | 3.07 | 3.39 | 7.97 | 1.42e-09 | – | – | – | – | – | 1.66e+03 | 14.3 | 0 | 0.011 |
| S6 mismatch | PD (bandwidth-matched) | y | 2.69 | 2.61 | 6.49 | 2.1e-11 | – | – | – | – | – | 1.03e+03 | 7.1 | 0 | 0.00326 |
| S6 mismatch | PD (bandwidth-matched) | z | 3.31 | 2.74 | 11.3 | 0.0167 | – | – | – | – | – | 1.44e+03 | 14.7 | 0 | 0.00596 |
| S6 mismatch | PD (bandwidth-matched) | roll | 1.15 | 2.55 | 3.93 | 9.79e-11 | – | – | – | – | – | 1.01e+03 | 4.12 | 0 | 0.00039 |
| S6 mismatch | PD (bandwidth-matched) | pitch | 0.65 | 2.99 | 4.35 | 5.69e-09 | – | – | – | – | – | 2.52e+03 | 5.33 | 0 | 0.000715 |
| S6 mismatch | PD (bandwidth-matched) | yaw | 0.882 | 2.76 | 4.27 | 2.29e-12 | – | – | – | – | – | 887 | 3.67 | 0 | 0.0017 |
| S7 helix (fixed heading) + noise + mismatch | Backstepping | position |e| | – | – | – | – | 0.0515 | 0.0565 | 5.44 | 288 | – | 8.2e+03 | 19.2 | 0 | 1.07 |
| S7 helix (fixed heading) + noise + mismatch | Backstepping | attitude |e| | – | – | – | – | 7.7 | 9.96 | 796 | 4.25e+04 | – | 8.2e+03 | 19.2 | 0 | 1.07 |
| S7 combined step + noise + mismatch | Backstepping | x | 0.164 | 3.42 | 5.57 | 0.000871 | – | – | – | – | – | 4.75e+03 | 46.5 | 0.00183 | 1.05 |
| S7 combined step + noise + mismatch | Backstepping | y | 0.173 | 3.71 | 6.29 | 3.89e-05 | – | – | – | – | – | 4.75e+03 | 46.5 | 0.00183 | 1.05 |
| S7 combined step + noise + mismatch | Backstepping | z | 0 | 2.85 | 5.46 | 0.00956 | – | – | – | – | – | 4.75e+03 | 46.5 | 0.00183 | 1.05 |
| S7 combined step + noise + mismatch | Backstepping | yaw | 0.162 | 3.09 | 5.46 | 0.0645 | – | – | – | – | – | 4.75e+03 | 46.5 | 0.00183 | 1.05 |
| S7 helix (fixed heading) + noise + mismatch | PD (as provided) | position |e| | – | – | – | – | 0.236 | 0.284 | 24.6 | 1.31e+03 | – | 8.15e+03 | 9.64 | 0 | 0.522 |
| S7 helix (fixed heading) + noise + mismatch | PD (as provided) | attitude |e| | – | – | – | – | 3.81 | 4.79 | 395 | 2.08e+04 | – | 8.15e+03 | 9.64 | 0 | 0.522 |
| S7 combined step + noise + mismatch | PD (as provided) | x | 2.07 | 3 | 5.97 | 0.000634 | – | – | – | – | – | 2.96e+03 | 39.1 | 0 | 0.524 |
| S7 combined step + noise + mismatch | PD (as provided) | y | 1.49 | 3.05 | 4.35 | 0.000164 | – | – | – | – | – | 2.96e+03 | 39.1 | 0 | 0.524 |
| S7 combined step + noise + mismatch | PD (as provided) | z | 0 | 4.4 | – | 0.0256 | – | – | – | – | – | 2.96e+03 | 39.1 | 0 | 0.524 |
| S7 combined step + noise + mismatch | PD (as provided) | yaw | 3.19 | 1.01 | 2.92 | 0.0394 | – | – | – | – | – | 2.96e+03 | 39.1 | 0 | 0.524 |
| S7 helix (fixed heading) + noise + mismatch | PD (bandwidth-matched) | position |e| | – | – | – | – | 0.408 | 0.475 | 42.8 | 2.26e+03 | – | 1.13e+04 | 10.5 | 0 | 0.507 |
| S7 helix (fixed heading) + noise + mismatch | PD (bandwidth-matched) | attitude |e| | – | – | – | – | 37.6 | 40.1 | 3.96e+03 | 2.13e+05 | – | 1.13e+04 | 10.5 | 0 | 0.507 |
| S7 combined step + noise + mismatch | PD (bandwidth-matched) | x | 0.108 | 3.72 | 5.37 | 0.000629 | – | – | – | – | – | 3.15e+03 | 25.1 | 0 | 0.478 |
| S7 combined step + noise + mismatch | PD (bandwidth-matched) | y | 0.093 | 5.96 | 8.29 | 0.000271 | – | – | – | – | – | 3.15e+03 | 25.1 | 0 | 0.478 |
| S7 combined step + noise + mismatch | PD (bandwidth-matched) | z | 0 | 3.15 | 5.01 | 0.0176 | – | – | – | – | – | 3.15e+03 | 25.1 | 0 | 0.478 |
| S7 combined step + noise + mismatch | PD (bandwidth-matched) | yaw | 5.96 | 2.57 | 8.66 | 0.0548 | – | – | – | – | – | 3.15e+03 | 25.1 | 0 | 0.478 |
