"""
Nothing in the simulator is modified; its files are only loaded. The controller is
loaded from this repository (controllers/backstepping.py).
"""
import importlib.util
import json
import os

import casadi as ca
import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS = os.environ.get("BLUEBOAT_WS", os.path.dirname(REPO))      # default: repo cloned inside ~/blueboat_ws
SIMLAB = os.path.join(WS, "src", "uvms-simlab")
LIB = os.path.join(WS, "install", "ros2_control_blue_reach_5", "lib")
MODEL_FN = os.path.join(SIMLAB, "resource", "model_functions", "vehicle")
PROFILE = os.path.join(SIMLAB, "resource", "dynamics_profiles", "dory_alpha.json")

DT = 1.0 / 150.0                 # ros2_control update_rate (Hz) -> controller period
F_MIN, F_MAX = -39.92, 49.82     # per-thruster limits from the sim's pwm_to_thrusts (1100/1900 us)


def _load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# The controller file is loaded by path so the harness does not need ROS.
bs = _load_module("backstepping_ctrl", os.path.join(REPO, "controllers", "backstepping.py"))
_sim_params = _load_module("uvms_parameters_sim", os.path.join(SIMLAB, "simlab", "uvms_parameters_sim.py"))
VP = _sim_params.VehicleControllerParams

_profile = json.load(open(PROFILE))["vehicle"]
T_ALLOC = np.array(_profile["thrust_configuration_matrix"], dtype=float)     # 6 x 8
T_PINV = np.linalg.pinv(T_ALLOC)

VNEXT = ca.external("Vnext_reg", os.path.join(LIB, "libUV_xnext.so"))
PID_FN = ca.Function.load(os.path.join(MODEL_FN, "uv_reg_pid_controller.casadi"))

P_NOMINAL = np.asarray(VP.model_params, dtype=float).copy()                 # 27


def plant_params(p27=P_NOMINAL, current=np.zeros(6)):
    """33-vector expected by Vnext_reg: 27 model params + 6 current velocity."""
    return np.concatenate([np.asarray(p27, float), np.asarray(current, float)])


def perturbed_params(added_mass=0.30, damping=-0.30, buoyancy=0.01):
    """
    S6 plant: added mass +30 %, damping -30 %, buoyancy +1 %.
    Translational added mass = (m - X_udot) - m with m = W/g. Rotational rigid
    inertia is not given separately, so the whole rotational inertia term is
    scaled by +30 % (a conservative upper bound on the added-mass error).
    """
    p = P_NOMINAL.copy()
    m = p[10] / bs.G
    for i in (0, 1, 2):
        p[i] = m + (p[i] - m) * (1 + added_mass)
    for i in (3, 4, 5, 6, 7, 8, 9):
        p[i] *= 1 + added_mass
    p[15:27] *= 1 + damping
    p[11] *= 1 + buoyancy
    return p


# =============================================================================
# CONTROLLERS (same call signature: state, eta_d, eta_d_dot, eta_d_ddot)
# =============================================================================
class PIDSim:
    """The simulator's PID exactly as pid.py calls it (target_vel is body-frame)."""

    def __init__(self, kp=VP.pid_kp, ki=VP.pid_ki, kd=VP.pid_kd, name="PD (as provided)"):
        self.kp, self.ki, self.kd = (np.asarray(k, float) for k in (kp, ki, kd))
        self.name = name

    def __call__(self, x, eta_d, eta_d_dot, eta_d_ddot):
        nu_d, _ = bs.ned_to_body_reference(eta_d, eta_d_dot, eta_d_ddot)
        out, _ = PID_FN(P_NOMINAL, self.kp, self.ki, self.kd, ca.DM(np.zeros(6)),
                        ca.DM(x), ca.DM(eta_d), ca.DM(nu_d), float(DT))
        return np.asarray(out).ravel()


class BacksteppingSim:
    def __init__(self, wn=bs.WN, p27=P_NOMINAL, name="Backstepping"):
        self.model = bs.VehicleModel(p27)
        self.law = bs.BacksteppingLaw.from_bandwidth(self.model, wn)
        self.name = name

    def __call__(self, x, eta_d, eta_d_dot, eta_d_ddot):
        return self.law.tau(x[:6], x[6:], eta_d, eta_d_dot, eta_d_ddot)


# =============================================================================
# ACTUATORS AND SIMULATION LOOP
# =============================================================================
def allocate(tau, saturate=True):
    """Thruster forces u = pinv(T) tau, clamped; returns (tau_applied, u, saturated?)."""
    u = T_PINV @ tau
    if not saturate:
        return tau.copy(), u, np.zeros(8, bool)
    u_sat = np.clip(u, F_MIN, F_MAX)
    return T_ALLOC @ u_sat, u_sat, (u < F_MIN) | (u > F_MAX)


def simulate(ctrl, ref, x0, T_end, p_plant=None, saturate=True, noise=None, seed=0):
    """
    ctrl  : callable(x, eta_d, eta_d_dot, eta_d_ddot) -> tau (body wrench)
    ref   : callable(t) -> (eta_d, eta_d_dot, eta_d_ddot) in NED
    noise : optional 12-vector of std devs; the CONTROLLER sees x + N(0, noise),
            the log keeps the true state. Same seed -> same noise for every controller.
    Returns dict with t, x (N x 12), eta_d, tau_cmd, tau, u (thrusters), sat (bool per step).
    """
    p_plant = plant_params() if p_plant is None else p_plant
    rng = np.random.default_rng(seed)
    n = int(round(T_end / DT)) + 1
    t = np.arange(n) * DT
    X = np.zeros((n, 12)); ETA_D = np.zeros((n, 6)); ETA_D_DOT = np.zeros((n, 6))
    TAU_CMD = np.zeros((n, 6)); TAU = np.zeros((n, 6)); U = np.zeros((n, 8)); SAT = np.zeros(n, bool)
    x = np.asarray(x0, float).copy()
    zero6 = np.zeros(6)
    for k in range(n):
        eta_d, eta_d_dot, eta_d_ddot = ref(t[k])
        x_meas = x if noise is None else x + rng.normal(0.0, noise)
        tau_cmd = ctrl(x_meas, eta_d, eta_d_dot, eta_d_ddot)
        tau, u, sat = allocate(tau_cmd, saturate)
        X[k], ETA_D[k], ETA_D_DOT[k] = x, eta_d, eta_d_dot
        TAU_CMD[k], TAU[k], U[k], SAT[k] = tau_cmd, tau, u, sat.any()
        if k < n - 1:
            x = np.asarray(VNEXT(x, tau, p_plant, DT, zero6)).ravel()
            if not np.all(np.isfinite(x)):
                X[k + 1:] = np.nan
                break
    return dict(t=t, x=X, eta_d=ETA_D, eta_d_dot=ETA_D_DOT, tau_cmd=TAU_CMD, tau=TAU, u=U, sat=SAT)


# =============================================================================
# REFERENCES
# =============================================================================
def step_ref(eta_d):
    eta_d = np.asarray(eta_d, float)
    z = np.zeros(6)
    return lambda t: (eta_d, z, z)


def helix_ref(R=2.0, w=0.1, vz=0.05, center=(0.0, 0.0, 5.0), yaw_rate=None):
    """
    x = R cos wt, y = R sin wt, z = z0 + vz t, psi = yaw_rate t (unwrapped).
    yaw_rate=None -> psi = wt: a steady turn whose BODY-frame velocity is constant,
    so the required thrust is constant (an easy case for a model-based law).
    yaw_rate=0 -> fixed heading: the body-frame reference rotates over time.
    """
    cx, cy, cz = center
    wy = w if yaw_rate is None else yaw_rate

    def ref(t):
        c, s = np.cos(w * t), np.sin(w * t)
        eta = np.array([cx + R * c, cy + R * s, cz + vz * t, 0.0, 0.0, wy * t])
        deta = np.array([-R * w * s, R * w * c, vz, 0.0, 0.0, wy])
        ddeta = np.array([-R * w**2 * c, -R * w**2 * s, 0.0, 0.0, 0.0, 0.0])
        return eta, deta, ddeta
    return ref
