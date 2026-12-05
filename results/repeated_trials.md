### A. Repeatability: S7 conditions, only the noise sequence changes (20 trials)

Each cell: mean ± std [min, max].

| Metric | Backstepping | PD (as provided) | PD (bandwidth-matched) |
|---|---|---|---|
| Helix position error (RMS) (cm) | 5.16 ± 0.016 [5.13, 5.19] | 23.6 ± 0.017 [23.5, 23.6] | 40.8 ± 0.015 [40.8, 40.9] |
| Helix attitude error (RMS) (deg) | 7.71 ± 0.021 [7.66, 7.74] | 3.81 ± 0.0028 [3.8, 3.81] | 37.6 ± 0.011 [37.6, 37.6] |
| Thrust jitter, helix (RMS change per step) (N) | 1.07 ± 0.0042 [1.06, 1.08] | 0.523 ± 0.0024 [0.519, 0.527] | 0.507 ± 0.0015 [0.505, 0.51] |
| Thrust energy, helix (N^2 s) | 8.19e+03 ± 6.3 [8.18e+03, 8.21e+03] | 8.14e+03 ± 1.5 [8.14e+03, 8.15e+03] | 1.13e+04 ± 10 [1.13e+04, 1.13e+04] |
| Combined step: x overshoot (%) | 0.19 ± 0.06 [0.0882, 0.349] | 1.9 ± 0.11 [1.73, 2.07] | 0.184 ± 0.055 [0.0918, 0.296] |
| Combined step: depth offset (mm) | 9.07 ± 0.87 [7.09, 10.7] | 24.7 ± 0.81 [23.1, 25.9] | 17 ± 0.95 [15, 18.5] |

Per trial, PD / backstepping helix position-error ratio: mean 4.56, min 4.53, max 4.60 (backstepping better in 20/20).  
Backstepping / PD thrust-jitter ratio: mean 2.05, min 2.03, max 2.06.  
Backstepping / PD helix attitude-error ratio: mean 2.03, min 2.01, max 2.03.

### B. Monte Carlo: random model error (added mass and damping U[-30, +30] %, buoyancy U[-1, +1] %), random offset direction, new noise (20 trials)

Each cell: mean ± std [min, max].

| Metric | Backstepping | PD (as provided) | PD (bandwidth-matched) |
|---|---|---|---|
| Helix position error (RMS) (cm) | 2.51 ± 1.5 [0.646, 5.52] | 31.1 ± 5 [21.9, 38.7] | 46.3 ± 6.4 [33.9, 61.2] |
| Helix attitude error (RMS) (deg) | 1.97 ± 1.1 [0.295, 4.35] | 2.49 ± 0.48 [1.89, 3.58] | 25.5 ± 4.8 [19.5, 35] |
| Thrust jitter, helix (RMS change per step) (N) | 1.07 ± 0.0073 [1.05, 1.08] | 0.524 ± 0.0022 [0.52, 0.528] | 0.495 ± 0.0058 [0.484, 0.507] |
| Thrust energy, helix (N^2 s) | 1.39e+04 ± 3.2e+03 [9.02e+03, 1.94e+04] | 1.29e+04 ± 2.9e+03 [8.39e+03, 1.78e+04] | 1.23e+04 ± 2.4e+03 [8.4e+03, 1.7e+04] |
| Combined step: x overshoot (%) | 0.165 ± 0.053 [0.0577, 0.243] | 0.193 ± 0.13 [0.0471, 0.547] | 0.139 ± 0.06 [0.035, 0.243] |
| Combined step: depth offset (mm) | 4.74 ± 2.6 [0.342, 8.88] | 13.2 ± 6.7 [0.229, 23.4] | 9.01 ± 4.7 [0.551, 16.1] |

Per trial, PD / backstepping helix position-error ratio: mean 19.49, min 3.97, max 48.73 (backstepping better in 20/20).  
Backstepping / PD thrust-jitter ratio: mean 2.04, min 2.01, max 2.06.  
Backstepping / PD helix attitude-error ratio: mean 0.83, min 0.11, max 1.82.

