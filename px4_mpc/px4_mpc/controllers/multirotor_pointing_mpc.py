"""Base MPC + ground-target constraint (see MultirotorPointingModel).

Adds to the base MPC:
  cost        the ground point's distance from the circle centre (2 residuals, metres), weights
              'pointing' (stages) and 'pointing_terminal'. While the ground target is active the
              horizontal *position* weights are zero: where the vehicle is horizontally is decided
              by where its line hits the ground (height, yaw, velocity are still tracked).
  constraint  |ground point - centre|^2 <= r^2 at every stage and the terminal stage, soft (slack)
              so the QP is always feasible. Written as h = |e|^2 / r^2 - 1 <= 0; violation is charged
              'circle_slack' per unit of h (linear and quadratic; 10% outside the radius is h = 0.21). This is what bounds the attitude when it would push the line out.
With the target inactive (set_pointing(False)) the pointing weights are zero, the radius is huge
and the controller is exactly the base MPC.
"""

import casadi as cs
import numpy as np
import scipy.linalg

from px4_mpc.controllers.multirotor_rate_mpc import MultirotorRateMPC


class MultirotorPointingMPC(MultirotorRateMPC):
    DEFAULT_WEIGHTS = dict(MultirotorRateMPC.DEFAULT_WEIGHTS,
                           pointing=10.0, pointing_terminal=300.0, circle_slack=500.0)
    json_file = 'acados_ocp_pointing.json'
    INACTIVE_RADIUS = 1e3

    def __init__(self, model):
        self.pointing_active = False
        super().__init__(model)

    def init_params(self, params):
        params[18 + 2] = self.INACTIVE_RADIUS
        params[18 + 4] = np.radians(70.0)

    def cost_expressions(self, model):
        y, y_e = super().cost_expressions(model)
        e = self.model.target_error_expr
        return cs.vertcat(y, e), cs.vertcat(y_e, e)

    def cost_weights(self):
        w = self.weights
        Q_mat, R_mat, Q_e = self.weight_matrices(w)
        if self.pointing_active:
            for Q in (Q_mat, Q_e):
                Q[0, 0] = Q[1, 1] = 0.0  # horizontal position follows from the ground point
            wp, wp_e = w['pointing'], w['pointing_terminal']
        else:
            wp = wp_e = 0.0
        W = scipy.linalg.block_diag(Q_mat, R_mat, 2 * wp * np.eye(2))
        W_e = scipy.linalg.block_diag(Q_e, 2 * wp_e * np.eye(2))
        return W, W_e

    def configure_ocp(self, ocp):
        ocp.code_export_directory = 'c_generated_code_pointing'
        h = self.model.target_h_expr
        s = self.weights['circle_slack']
        ocp.model.con_h_expr = h
        ocp.constraints.lh = np.array([-2.0])  # h >= -1 always
        ocp.constraints.uh = np.array([0.0])
        ocp.constraints.idxsh = np.array([0])
        ocp.cost.zl = np.array([1.0])  # lower bound never active
        ocp.cost.Zl = np.array([1.0])
        ocp.cost.zu = np.array([s])
        ocp.cost.Zu = np.array([s])
        ocp.model.con_h_expr_e = h
        ocp.constraints.lh_e = np.array([-2.0])
        ocp.constraints.uh_e = np.array([0.0])
        ocp.constraints.idxsh_e = np.array([0])
        ocp.cost.zl_e = np.array([1.0])
        ocp.cost.Zl_e = np.array([1.0])
        ocp.cost.zu_e = np.array([s])
        ocp.cost.Zu_e = np.array([s])

    def apply_weights(self):
        super().apply_weights()
        s = np.array([self.weights['circle_slack']])
        for i in range(1, self.N + 1):  # stage 0 has no h constraint (x0 is fixed)
            self.ocp_solver.cost_set(i, 'zu', s)
            self.ocp_solver.cost_set(i, 'Zu', s)

    def set_pointing(self, active):
        if active != self.pointing_active:
            self.pointing_active = active
            self.apply_weights()

    @staticmethod
    def pointing_params(n, centres, radius, ground_z, angle):
        """Extra parameter block (n, 5) for set_stage_params: centres (n, 2) in the MPC frame."""
        extra = np.empty((n, 5))
        extra[:, 0:2] = centres
        extra[:, 2] = radius
        extra[:, 3] = ground_z
        extra[:, 4] = angle
        return extra
