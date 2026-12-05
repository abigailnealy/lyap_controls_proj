"""
Step metrics (per DOF, for a step of size y_final - y0):
  overshoot_pct   100 * max excursion past y_final / |step|
  rise_time       10% -> 90% of the step (first crossings)
  settling_time   last time |y - y_final| > band * |step| (default 2 %)
  ss_error        |y_final - mean(y over last `tail` seconds)|
Tracking / effort metrics:
  rms, max_abs, iae, itae of an error signal; control energy int ||u||^2 dt; saturation fraction.
"""
import numpy as np


def _trapz(y, t):
    return float(np.trapezoid(y, t)) if hasattr(np, "trapezoid") else float(np.trapz(y, t))


def step_metrics(t, y, y_final, y0=None, band=0.02, tail=2.0):
    t, y = np.asarray(t), np.asarray(y)
    y0 = y[0] if y0 is None else y0
    step = y_final - y0
    if abs(step) < 1e-12:
        raise ValueError("zero step size")
    yn = (y - y0) / step                                # normalized: 0 -> 1
    over = max(0.0, (yn.max() - 1.0) * 100.0)

    def first_cross(level):
        idx = np.nonzero(yn >= level)[0]
        return t[idx[0]] if idx.size else np.nan
    t10, t90 = first_cross(0.1), first_cross(0.9)
    outside = np.nonzero(np.abs(yn - 1.0) > band)[0]
    if outside.size == 0:
        ts = t[0]
    elif outside[-1] == len(t) - 1:
        ts = np.nan                                     # never settled within the run
    else:
        ts = t[outside[-1] + 1]
    ss = abs(y_final - y[t >= t[-1] - tail].mean())
    return {"overshoot_pct": over, "rise_time": t90 - t10, "settling_time": ts - t[0],
            "ss_error": ss}


def error_metrics(t, e):
    """e: (N,) or (N, k). Returns per-column metrics."""
    t, e = np.asarray(t), np.atleast_2d(np.asarray(e).T).T
    return {"rms": np.sqrt([_trapz(c**2, t) / (t[-1] - t[0]) for c in e.T]),
            "max_abs": np.abs(e).max(0),
            "iae": np.array([_trapz(np.abs(c), t) for c in e.T]),
            "itae": np.array([_trapz((t - t[0]) * np.abs(c), t) for c in e.T])}


def effort_metrics(t, u, u_max=None):
    """u: (N, m) actuator commands (thruster forces [N] or tau)."""
    u = np.asarray(u)
    out = {"energy": _trapz((u**2).sum(1), t), "peak": np.abs(u).max(0)}
    if u_max is not None:
        out["sat_fraction"] = float((np.abs(u) >= 0.999 * u_max).any(1).mean())
    return out
