"""Multirotor rate model with PX4's rate-loop lag, plus a body-fixed line projected onto the ground.

Differences from the base MultirotorRateModel (which stays as it is):
  * Body rates are states, w, following the commanded rates (the inputs) with a first-order lag:
        w_dot = (w_cmd - w) / tau,   tau = (tau_rp, tau_rp, tau_yaw)
    The base model assumes the commanded rates happen instantly. That is harmless when the cost
    only cares about position, but here attitude moves the controlled output directly (see
    below), and an MPC that thinks attitude is instant uses it as a fast actuator. PX4's lag
    (~0.08 s roll/pitch, ~0.5 s yaw in SITL) then turns into a limit cycle.
  * Linear horizontal drag, -drag * v_xy (rotor drag: about 0.12 /s on the x500, 1.2 m/s^2 at
    10 m/s). The base model leaves drag to the disturbance estimate d, which is fine at 2 m/s but
    at 10 m/s the estimate lags behind the speed and pushes the vehicle after it stops.
  * A line leaves the body forward and `angle` below the body x axis (FLU body:
    d_B = [cos(angle), 0, -sin(angle)]). It moves with the body, so it tilts with roll and pitch.
    Its intersection with the ground plane z = z_g is
        p_g = p + t d,   d = R(q) d_B,   t = (z_g - p_z) / d_z
    and the controller (MultirotorPointingMPC) keeps p_g inside a circle (centre c, radius r_c)
    on the ground, as close to its centre as it can.

States x = [p (3), v (3), q (4), w (3)]; inputs u = [T, w_cmd (3)], as in the base model.
"""

import casadi as cs
from acados_template import AcadosModel

from px4_mpc.models.multirotor_rate_model import MultirotorRateModel


def _rotation(q):
    qw, qx, qy, qz = q[0], q[1], q[2], q[3]
    return cs.vertcat(
        cs.horzcat(1 - 2 * (qy ** 2 + qz ** 2), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy)),
        cs.horzcat(2 * (qx * qy + qw * qz), 1 - 2 * (qx ** 2 + qz ** 2), 2 * (qy * qz - qw * qx)),
        cs.horzcat(2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx ** 2 + qy ** 2)))


class MultirotorPointingModel(MultirotorRateModel):
    # Runtime parameters after the base model's 18:
    EXTRA = ('target_cx', 'target_cy', 'target_r', 'ground_z', 'line_angle', 'cos_tilt_max',
             'tau_rp', 'tau_yaw', 'drag')
    N_EXTRA = len(EXTRA)
    NX = 13
    # The line's world z component is kept below this in the hit-point formula, so t stays finite.
    MIN_DOWN = 0.05
    # Soft constraint: the line must point at least this far down (sin of ~10 deg).
    LINE_DOWN = 0.17

    def __init__(self):
        super().__init__()
        self.name = 'multirotor_pointing_model'
        self.np = 18 + self.N_EXTRA

    def get_acados_model(self):
        model = AcadosModel()

        p = cs.MX.sym('p', 3)
        v = cs.MX.sym('v', 3)
        q = cs.MX.sym('q', 4)
        w = cs.MX.sym('w', 3)
        x = cs.vertcat(p, v, q, w)
        T = cs.MX.sym('T')
        w_cmd = cs.MX.sym('w_cmd', 3)
        u = cs.vertcat(T, w_cmd)

        # Parameters: base [T_hover, d (3), r (14)] + EXTRA.
        T_hover = cs.MX.sym('T_hover')
        d = cs.MX.sym('d', 3)
        r = cs.MX.sym('r', 14)
        c = cs.MX.sym('target_c', 2)
        r_c = cs.MX.sym('target_r')
        z_g = cs.MX.sym('ground_z')
        angle = cs.MX.sym('line_angle')
        cos_tilt_max = cs.MX.sym('cos_tilt_max')
        tau_rp = cs.MX.sym('tau_rp')
        tau_yaw = cs.MX.sym('tau_yaw')
        drag = cs.MX.sym('drag')
        model.p = cs.vertcat(T_hover, d, r, c, r_c, z_g, angle, cos_tilt_max, tau_rp, tau_yaw, drag)
        self.ref_param = r

        R = _rotation(q)
        thrust_accel = T * self.g / T_hover
        omega = cs.vertcat(cs.horzcat(0, -w[0], -w[1], -w[2]),
                           cs.horzcat(w[0], 0, w[2], -w[1]),
                           cs.horzcat(w[1], -w[2], 0, w[0]),
                           cs.horzcat(w[2], w[1], -w[0], 0))
        tau = cs.vertcat(tau_rp, tau_rp, tau_yaw)
        f_expl = cs.vertcat(v,
                            cs.mtimes(R, cs.vertcat(0.0, 0.0, thrust_accel))
                            + cs.vertcat(0.0, 0.0, -self.g) + d
                            - drag * cs.vertcat(v[0], v[1], 0.0),
                            0.5 * cs.mtimes(omega, q),
                            (w_cmd - w) / tau)
        xdot = cs.MX.sym('xdot', self.NX)
        model.f_expl_expr = f_expl
        model.f_impl_expr = xdot - f_expl
        model.x, model.xdot, model.u = x, xdot, u
        model.name = self.name

        self.thrust_excess_expr = thrust_accel - (self.g - d[2])

        # Ground point of the body line.
        dl = cs.mtimes(R, cs.vertcat(cs.cos(angle), 0.0, -cs.sin(angle)))
        t = (z_g - p[2]) / cs.fmin(dl[2], -self.MIN_DOWN)
        ground_point = p[0:2] + t * dl[0:2]
        self.target_error_expr = ground_point - c   # (2,), metres

        # Soft constraints, all <= 0 and scaled to about [-1, 0] where satisfied (the QP needs
        # them well scaled: an unscaled circle constraint cost 50 QP iterations per solve):
        #   circle  |e|^2 / r^2 - 1                              (0 on the circle)
        #   tilt    (cos_tilt_max - R22) / (1 - cos_tilt_max)    (-1 level, 0 at the limit)
        #   line    d_z + LINE_DOWN                              (keeps pointing at the ground)
        self.h_expr = cs.vertcat(
            cs.sumsqr(self.target_error_expr) / r_c ** 2 - 1.0,
            (cos_tilt_max - R[2, 2]) / (1.0 - cos_tilt_max),
            dl[2] + self.LINE_DOWN)
        return model
