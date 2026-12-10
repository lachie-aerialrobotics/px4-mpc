"""Base multirotor rate model + a body-fixed line projected onto the ground (ground target).

A line leaves the body forward and `angle` below the body x axis (FLU body frame:
d_B = [cos(angle), 0, -sin(angle)]); it moves with the body, so it tilts with roll and pitch.
Its intersection with the ground plane z = z_g is

    p_g = p + t d,   d = R(q) d_B,   t = (z_g - p_z) / d_z

and the controller (MultirotorPointingMPC) keeps p_g inside a circle (centre c, radius r_c) on the
ground and as close to its centre as it can.
"""

import casadi as cs

from px4_mpc.models.multirotor_rate_model import MultirotorRateModel


class MultirotorPointingModel(MultirotorRateModel):
    # Runtime parameters after the base model's 18: circle centre (2, MPC frame), circle radius,
    # ground height (MPC frame), line angle below the body x axis [rad].
    N_EXTRA = 5
    # The line's world z component is kept below this, so t stays finite (the line only comes
    # near horizontal at ~70 deg of nose-up pitch).
    MIN_DOWN = 0.05

    def __init__(self):
        super().__init__()
        self.name = 'multirotor_pointing_model'
        self.np = 18 + self.N_EXTRA

    def get_acados_model(self):
        model = super().get_acados_model()

        c = cs.MX.sym('target_c', 2)
        r_c = cs.MX.sym('target_r')
        z_g = cs.MX.sym('ground_z')
        angle = cs.MX.sym('line_angle')
        model.p = cs.vertcat(model.p, c, r_c, z_g, angle)
        self.np = 18 + self.N_EXTRA  # (the base call reset it)

        p, q = model.x[0:3], model.x[6:10]
        qw, qx, qy, qz = q[0], q[1], q[2], q[3]
        R = cs.vertcat(
            cs.horzcat(1 - 2 * (qy ** 2 + qz ** 2), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy)),
            cs.horzcat(2 * (qx * qy + qw * qz), 1 - 2 * (qx ** 2 + qz ** 2), 2 * (qy * qz - qw * qx)),
            cs.horzcat(2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx ** 2 + qy ** 2)))
        d = cs.mtimes(R, cs.vertcat(cs.cos(angle), 0.0, -cs.sin(angle)))
        d_z = cs.fmin(d[2], -self.MIN_DOWN)
        t = (z_g - p[2]) / d_z
        ground_point = p[0:2] + t * d[0:2]

        self.target_error_expr = ground_point - c                          # (2,), metres
        # Normalised: h in [-1, 0] inside the circle (0 on its edge), well scaled for the QP.
        self.target_h_expr = cs.sumsqr(self.target_error_expr) / r_c ** 2 - 1.0
        return model
