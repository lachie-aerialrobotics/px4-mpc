"""Ground-target MPC: the base MPC's cost and structure on MultirotorPointingModel (rate-loop lag
states + the body line's ground point).

Adds to the base MPC:
  cost        the ground point's distance from the circle centre (2 residuals, metres), weights
              'pointing' (stages) and 'pointing_terminal'. While the ground target is active the
              horizontal position weights drop to 'anchor' / 'anchor_terminal' (on the level
              reference position behind the centre): the hit point decides where the vehicle is,
              and the anchor stops it running away when the hit point stops meaning much (line near
              horizontal, big tilt).
  terminal    level attitude ('tilt_terminal'), see cost_weights.
  constraints soft (slacked, so the QP is always feasible), stages 1..N:
                circle  |ground point - centre|^2 / r^2 - 1 <= 0, cost 'circle_slack' per unit
                tilt    tilt <= max tilt                       (fixed cost TILT_SLACK)
                line    the line keeps pointing at the ground  (fixed cost TILT_SLACK)
The rate-loop lag time constants are parameters (stage params), not weights.
With the target inactive (set_pointing(False)) the pointing weights are zero, the radius and tilt
limit are huge, and this is the base MPC on a model with rate lag.
"""

import casadi as cs
import numpy as np
import scipy.linalg

from px4_mpc.controllers.multirotor_rate_mpc import MultirotorRateMPC


class MultirotorPointingMPC(MultirotorRateMPC):
    DEFAULT_WEIGHTS = dict(MultirotorRateMPC.DEFAULT_WEIGHTS,
                           pointing=10.0, pointing_terminal=300.0, circle_slack=500.0,
                           anchor=2.0, anchor_terminal=60.0, tilt_terminal=100.0)
    json_file = 'acados_ocp_pointing.json'
    INACTIVE_RADIUS = 1e3
    INACTIVE_COS_TILT = np.cos(np.radians(85.0))
    TILT_SLACK = 1000.0
    NH = 3

    def __init__(self, model):
        self.pointing_active = False
        super().__init__(model)

    def initial_state(self):
        return np.concatenate([super().initial_state(), np.zeros(3)])

    def init_params(self, params):
        params[18:18 + self.model.N_EXTRA] = self.pointing_params(
            1, np.zeros((1, 2)), self.INACTIVE_RADIUS, 0.0, np.radians(70.0),
            self.INACTIVE_COS_TILT, 0.08, 0.5, 0.0)[0]

    def cost_expressions(self, model):
        # As the base cost, on the first 10 states (the rate states have no reference: the
        # commanded rates are penalised, as before), plus the hit point's error.
        r = self.model.ref_param
        x = model.x[0:10]
        e = self.model.target_error_expr
        y = cs.vertcat(cs.vertcat(x, self.model.thrust_excess_expr, model.u[1:]) - r, e)
        return y, cs.vertcat(x - r[0:10], e)

    def cost_weights(self):
        w = self.weights
        Q_mat, R_mat, Q_e = self.weight_matrices(w)
        if self.pointing_active:
            Q_mat[0, 0] = Q_mat[1, 1] = 2 * w['anchor']
            Q_e[0, 0] = Q_e[1, 1] = 2 * w['anchor_terminal']
            # The plan must end level. Otherwise pitching nose-up is the quickest way to fling the
            # hit point forward (and nose-down to pull it back) over a 1 s horizon, though it
            # accelerates the vehicle the wrong way: positive feedback, the runaway seen in
            # flight. Level at the horizon's end, the terminal hit point is where a level vehicle
            # points, which only moving can fix.
            Q_e[7, 7] = Q_e[8, 8] = 2 * w['tilt_terminal']
            wp, wp_e = w['pointing'], w['pointing_terminal']
        else:
            wp = wp_e = 0.0
        W = scipy.linalg.block_diag(Q_mat, R_mat, 2 * wp * np.eye(2))
        W_e = scipy.linalg.block_diag(Q_e, 2 * wp_e * np.eye(2))
        return W, W_e

    def slack_costs(self):
        return np.array([self.weights['circle_slack'], self.TILT_SLACK, self.TILT_SLACK])

    def configure_ocp(self, ocp):
        ocp.code_export_directory = 'c_generated_code_pointing'
        h = self.model.h_expr
        nh = self.NH
        s = self.slack_costs()
        ocp.model.con_h_expr = h
        ocp.model.con_h_expr_e = h
        for suffix in ('', '_e'):
            setattr(ocp.constraints, 'lh' + suffix, np.full(nh, -1e3))  # never active (h >= -1)
            setattr(ocp.constraints, 'uh' + suffix, np.zeros(nh))
            setattr(ocp.constraints, 'idxsh' + suffix, np.arange(nh))
            setattr(ocp.cost, 'zl' + suffix, np.ones(nh))
            setattr(ocp.cost, 'Zl' + suffix, np.ones(nh))
            setattr(ocp.cost, 'zu' + suffix, s)
            setattr(ocp.cost, 'Zu' + suffix, s)

    def apply_weights(self):
        super().apply_weights()
        s = self.slack_costs()
        for i in range(1, self.N + 1):  # stage 0 has no h constraint (x0 is fixed)
            self.ocp_solver.cost_set(i, 'zu', s)
            self.ocp_solver.cost_set(i, 'Zu', s)

    def set_pointing(self, active):
        if active != self.pointing_active:
            self.pointing_active = active
            self.apply_weights()

    @staticmethod
    def pointing_params(n, centres, radius, ground_z, angle, cos_tilt_max, tau_rp, tau_yaw,
                        drag):
        """Extra parameter block (n, 9) for set_stage_params: centres (n, 2) in the MPC frame."""
        extra = np.empty((n, 9))
        extra[:, 0:2] = centres
        extra[:, 2] = radius
        extra[:, 3] = ground_z
        extra[:, 4] = angle
        extra[:, 5] = cos_tilt_max
        extra[:, 6] = tau_rp
        extra[:, 7] = tau_yaw
        extra[:, 8] = drag
        return extra
