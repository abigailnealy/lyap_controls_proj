"""
===============================================================================
Lyapunov backstepping pose controller for the underwater vehicle (6 DOF)
===============================================================================

PLANT (Fossen 6-DOF model, the simulator's own parameters)
    eta' = J(eta) nu                                   (kinematics)
    M nu' + C(nu) nu + D(nu) nu + g(eta) = tau         (kinetics)

    eta = [x, y, z, phi, theta, psi]   NED position [m], ZYX Euler angles [rad]
    nu  = [u, v, w, p, q, r]           body velocities [m/s, rad/s]
    tau = body wrench [Fx, Fy, Fz, Tx, Ty, Tz]          (the real input)

"Strict-feedback" form (ME 7673 Week 10):  tau --> nu --> eta.
nu drives eta, and tau drives nu, so we design in two steps:

  STEP 0 (eta-subsystem). Treat nu as a fictitious input. Virtual control
         (the notes' phi_0, called alpha here because phi is roll):
             alpha = J(eta)^-1 (eta_d' - Lam z1),     z1 = eta - eta_d
         With V0 = 1/2 z1^T Kp z1 and nu = alpha:  V0' = -z1^T Kp Lam z1.

  STEP 1 (nu-subsystem). The REAL input tau appears in z2' where z2 = nu - alpha.
         With V = V0 + 1/2 z2^T M z2 (the velocity-error kinetic energy) choose
             tau = M alpha' + C(nu) alpha + D(nu) alpha + g(eta)
                   - J^T Kp z1          (cancels the cross term z1^T Kp J z2)
                   - Kd z2
         so that  V' = -z1^T Kp Lam z1 - z2^T (Kd + D(nu)) z2  <= 0.
         C is skew-symmetric, so z2^T C z2 = 0 and C needs no cancelling.
         D(nu) z2 is KEPT because it helps (it adds to Kd).

This is law (b) of the design table in docs/controller.md Sec. 2.4.
Gains (Sec. 2.6), per DOF, put a critically damped double pole at -wn:
    lam = wn / 2,   kd = 1.5 m_ii wn,   kp = 0.25 m_ii wn^2
    
"""

import numpy as np

# =============================================================================
# DESIGN PARAMETERS (gains)
# =============================================================================
# Closed-loop bandwidth wn [rad/s] per DOF [x, y, z, phi, theta, psi].
# Larger wn -> faster response but larger thrust.
WN = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])

# Gravity [m/s^2]. Not used by the law (W and B come from the parameters);
# kept here only to document the rigid-body mass m = W / G.
G = 9.81


# =============================================================================
# NOMINAL MODEL PIECES (built from the simulator's 27 model parameters)
# =============================================================================
def S(a):
    """Skew-symmetric cross-product matrix, S(a) b = a x b."""
    return np.array([[0.0, -a[2], a[1]],
                     [a[2], 0.0, -a[0]],
                     [-a[1], a[0], 0.0]])


class VehicleModel:
    """
    M, C(nu), D(nu), g(eta) and J(eta) in the SAME form as the simulator's
    compiled plant (libUV_xnext.so). Parameter order is
    VehicleControllerParams.model_params (simlab/uvms_parameters_sim.py).
    """

    def __init__(self, p):
        p = np.asarray(p, dtype=float).reshape(-1)
        self.p = p
        # ---- inertia (rigid body + added mass, already summed) ----
        M = np.diag([p[0], p[1], p[2], p[7], p[8], p[9]])
        M[0, 4], M[4, 0] = p[3], p[6]        # surge  <-> pitch coupling
        M[1, 3], M[3, 1] = p[4], p[5]        # sway   <-> roll  coupling
        self.M = M
        # ---- restoring ----
        self.W, self.B = p[10], p[11]
        self.BG = p[12:15]                   # x_g W - x_b B, y_g W - y_b B, z_g W - z_b B
        # ---- damping (negative coefficients in the parameter vector) ----
        self.d_lin = -p[15:21]
        self.d_quad = -p[21:27]

    def C(self, nu):
        """Coriolis-centripetal matrix, skew-symmetric parametrization from M."""
        M = self.M
        n1, n2 = nu[:3], nu[3:]
        s1 = S(M[:3, :3] @ n1 + M[:3, 3:] @ n2)
        s2 = S(M[3:, :3] @ n1 + M[3:, 3:] @ n2)
        return np.block([[np.zeros((3, 3)), -s1], [-s1, -s2]])

    def D(self, nu):
        """Linear + quadratic damping, D(nu) = D_L + D_NL |nu| (positive)."""
        return np.diag(self.d_lin + self.d_quad * np.abs(nu))

    def buoyancy(self, z):
        """Depth-dependent buoyancy used by the simulator (full below 3 m)."""
        if z < 0.0:
            return 0.0
        if z < 3.0:
            return self.W + (self.B - self.W) * z / 3.0
        return self.B

    def g(self, eta):
        """Restoring forces/moments g(eta) (Fossen sign: on the left-hand side)."""
        phi, th = eta[3], eta[4]
        cf, sf, ct, st = np.cos(phi), np.sin(phi), np.cos(th), np.sin(th)
        dW = self.W - self.buoyancy(eta[2])
        bx, by, bz = self.BG
        return np.array([dW * st,
                         -dW * ct * sf,
                         -dW * ct * cf,
                         -by * ct * cf + bz * ct * sf,
                         bz * st + bx * ct * cf,
                         -bx * ct * sf - by * st])


def J(eta):
    """Kinematic transformation eta' = J(eta) nu,  J = blkdiag(R_zyx, T)."""
    phi, th, psi = eta[3:6]
    cf, sf, ct, st, cp, sp = np.cos(phi), np.sin(phi), np.cos(th), np.sin(th), np.cos(psi), np.sin(psi)
    R = np.array([[cp * ct, -sp * cf + cp * st * sf, sp * sf + cp * cf * st],
                  [sp * ct, cp * cf + sf * st * sp, -cp * sf + st * sp * cf],
                  [-st, ct * sf, ct * cf]])
    T = np.array([[1.0, sf * st / ct, cf * st / ct],
                  [0.0, cf, -sf],
                  [0.0, sf / ct, cf / ct]])
    Jm = np.zeros((6, 6))
    Jm[:3, :3], Jm[3:, 3:] = R, T
    return Jm


def J_inv(eta):
    """Analytic inverse J^-1 = blkdiag(R^T, T^-1) (used only in the controller)."""
    phi, th = eta[3], eta[4]
    cf, sf, ct, st = np.cos(phi), np.sin(phi), np.cos(th), np.sin(th)
    Ji = np.zeros((6, 6))
    Ji[:3, :3] = J(eta)[:3, :3].T
    Ji[3:, 3:] = np.array([[1.0, 0.0, -st], [0.0, cf, ct * sf], [0.0, -sf, ct * cf]])
    return Ji


def J_dot(eta, nu):
    """Time derivative of J(eta) along eta' = J nu (analytic)."""
    phi, th = eta[3], eta[4]
    eta_dot = J(eta) @ nu
    phid, thd = eta_dot[3], eta_dot[4]
    cf, sf, ct, st = np.cos(phi), np.sin(phi), np.cos(th), np.sin(th)
    Jd = np.zeros((6, 6))
    Jd[:3, :3] = J(eta)[:3, :3] @ S(nu[3:])               # R' = R S(omega)
    Jd[3:, 3:] = np.array([
        [0.0, cf * phid * st / ct + sf * thd / ct**2, -sf * phid * st / ct + cf * thd / ct**2],
        [0.0, -sf * phid, -cf * phid],
        [0.0, (cf * phid * ct + sf * st * thd) / ct**2, (-sf * phid * ct + cf * st * thd) / ct**2]])
    return Jd


def J_inv_dot(eta, nu):
    """Time derivative of J^-1 along the trajectory (needs only measured eta, nu)."""
    phi, th = eta[3], eta[4]
    eta_dot = J(eta) @ nu
    phid, thd = eta_dot[3], eta_dot[4]
    cf, sf, ct, st = np.cos(phi), np.sin(phi), np.cos(th), np.sin(th)
    Jd = np.zeros((6, 6))
    Jd[:3, :3] = -S(nu[3:]) @ J(eta)[:3, :3].T            # (R^T)' = -S(omega) R^T
    Jd[3:, 3:] = np.array([[0.0, 0.0, -ct * thd],
                           [0.0, -sf * phid, -st * sf * thd + ct * cf * phid],
                           [0.0, -cf * phid, -st * cf * thd - ct * sf * phid]])
    return Jd


def body_to_ned_reference(eta_d, nu_d, nu_d_dot):
    """
    The simulator gives the reference velocity/acceleration in the BODY frame
    of the reference pose. Convert to eta_d' and eta_d'':
        eta_d'  = J(eta_d) nu_d
        eta_d'' = J(eta_d) nu_d' + J'(eta_d, nu_d) nu_d
    """
    Jd = J(eta_d)
    return Jd @ nu_d, Jd @ nu_d_dot + J_dot(eta_d, nu_d) @ nu_d


def ned_to_body_reference(eta_d, eta_d_dot, eta_d_ddot):
    """Inverse of body_to_ned_reference (used by the offline harness)."""
    nu_d = J_inv(eta_d) @ eta_d_dot
    nu_d_dot = J_inv(eta_d) @ (eta_d_ddot - J_dot(eta_d, nu_d) @ nu_d)
    return nu_d, nu_d_dot


# =============================================================================
# CONTROLLER: BACKSTEPPING (law (b) of docs/controller.md Sec. 2.4)
# =============================================================================
class BacksteppingLaw:
    """
    Pure-numpy backstepping law (no ROS), shared by the simulator plug-in and
    the offline comparison harness.

    Gains are diagonal 6-vectors:
        Lam (k0 in the notes) : rate of the Step-0 virtual control
        Kd  (k1 in the notes) : damping on the velocity error z2
        Kp                    : weight of V0 = 1/2 z1^T Kp z1
    """

    def __init__(self, model, Kp, Kd, Lam):
        self.model = model
        self.Kp, self.Kd, self.Lam = np.diag(Kp), np.diag(Kd), np.diag(Lam)
        assert np.all(np.asarray(Kp) > 0) and np.all(np.asarray(Kd) > 0) and np.all(np.asarray(Lam) > 0)

    @classmethod
    def from_bandwidth(cls, model, wn=WN):
        """Sec. 2.6 rule: lam = wn/2, kd = 1.5 m_ii wn, kp = 0.25 m_ii wn^2."""
        wn = np.asarray(wn, dtype=float)
        m = np.diag(model.M)
        return cls(model, Kp=0.25 * m * wn**2, Kd=1.5 * m * wn, Lam=0.5 * wn)

    def errors(self, eta, nu, eta_d, eta_d_dot):
        """Backstepping coordinates z1, z2 and the virtual control alpha."""
        z1 = eta - eta_d                                    # STEP 0 error
        alpha = J_inv(eta) @ (eta_d_dot - self.Lam @ z1)    # virtual control phi_0
        z2 = nu - alpha                                     # STEP 1 error
        return z1, z2, alpha

    def tau(self, eta, nu, eta_d, eta_d_dot, eta_d_ddot):
        """
        Control law tau(eta, nu).

        STEP 0: z1 = eta - eta_d,  alpha = J^-1 (eta_d' - Lam z1)
        STEP 1: z2 = nu - alpha,
                alpha' = (J^-1)' (eta_d' - Lam z1) + J^-1 (eta_d'' - Lam z1')
                (analytic, no finite differences)
                tau = M alpha' + C alpha + D alpha + g - J^T Kp z1 - Kd z2
        """
        mdl = self.model
        Jm = J(eta)
        z1, z2, alpha = self.errors(eta, nu, eta_d, eta_d_dot)
        z1_dot = Jm @ nu - eta_d_dot
        r = eta_d_dot - self.Lam @ z1
        alpha_dot = J_inv_dot(eta, nu) @ r + J_inv(eta) @ (eta_d_ddot - self.Lam @ z1_dot)
        return (mdl.M @ alpha_dot + mdl.C(nu) @ alpha + mdl.D(nu) @ alpha + mdl.g(eta)
                - Jm.T @ self.Kp @ z1 - self.Kd @ z2)

    def lyapunov(self, eta, nu, eta_d, eta_d_dot):
        """V = 1/2 z1^T Kp z1 + 1/2 z2^T M z2."""
        z1, z2, _ = self.errors(eta, nu, eta_d, eta_d_dot)
        return 0.5 * z1 @ self.Kp @ z1 + 0.5 * z2 @ self.model.M @ z2

    def lyapunov_dot(self, eta, nu, eta_d, eta_d_dot):
        """Theory: V' = -z1^T Kp Lam z1 - z2^T (Kd + D(nu)) z2 (nominal, no saturation)."""
        z1, z2, _ = self.errors(eta, nu, eta_d, eta_d_dot)
        return -(z1 @ self.Kp @ self.Lam @ z1) - z2 @ (self.Kd + self.model.D(nu)) @ z2


# =============================================================================
# SIMULATOR PLUG-IN (same interface as the PID, so they are interchangeable)
# =============================================================================
try:
    from rclpy.node import Node

    from simlab.controllers.pid import LowLevelPidController
except ImportError:            # offline use without ROS: only the law above is needed
    LowLevelPidController = None


if LowLevelPidController is not None:

    class LowLevelBacksteppingController(LowLevelPidController):
        """
        Vehicle: backstepping law above.  Arm: the existing arm PID, unchanged
        (inherited), so the arm behaves identically in PID and backstepping runs.
        """

        name = "Backstepping"
        registry_name = "Backstepping"

        def __init__(self, node: Node, arm_dof: int = 4, robot_prefix: str = ""):
            super().__init__(node, arm_dof, robot_prefix)
            self.bs_model = VehicleModel(self.vehicle_model_params)
            self.bs_law = BacksteppingLaw.from_bandwidth(self.bs_model, WN)
            self.node.get_logger().info(
                f"Backstepping gains: wn={WN.tolist()}, "
                f"Kp={np.diag(self.bs_law.Kp).round(3).tolist()}, "
                f"Kd={np.diag(self.bs_law.Kd).round(3).tolist()}, "
                f"Lam={np.diag(self.bs_law.Lam).round(3).tolist()}"
            )

        def vehicle_controller(
            self,
            state: np.ndarray,
            target_pos: np.ndarray,
            target_vel: np.ndarray,
            target_acc: np.ndarray,
            dt: float,
        ) -> np.ndarray:
            state = self.vector(state, 12, "state")
            eta_d = self.vector(target_pos, 6, "target_pos")
            nu_d = self.vector(target_vel, 6, "target_vel")
            nu_d_dot = self.vector(target_acc, 6, "target_acc")
            eta_d_dot, eta_d_ddot = body_to_ned_reference(eta_d, nu_d, nu_d_dot)
            return self.bs_law.tau(state[:6], state[6:], eta_d, eta_d_dot, eta_d_ddot)
