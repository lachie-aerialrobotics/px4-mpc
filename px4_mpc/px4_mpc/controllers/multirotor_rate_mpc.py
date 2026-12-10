############################################################################
#
#   Copyright (C) 2022 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################

from acados_template import AcadosOcp, AcadosOcpSolver, AcadosSimSolver
import numpy as np
import scipy.linalg
import casadi as cs

class MultirotorRateMPC():
    # Cost weights (acados' NONLINEAR_LS cost is 1/2 |y - yref|^2_W, so W = 2 * these).
    #   pos, vel           stage position / velocity error
    #   tilt               roll/pitch (quaternion qx, qy); small, so position drives the tilt
    #   yaw                quaternion qz (~ yaw error / 2), stage and terminal
    #   thrust             thrust acceleration away from equilibrium (m/s^2)
    #   rate, yaw_rate     roll/pitch and yaw body rates
    #   pos_terminal, vel_terminal
    # Yaw: roll and pitch are driven by the position cost, but yaw is not, so yaw is set only by
    # the yaw weight against the yaw-rate weight. Originally (qz 0.2 vs yaw rate 1000, no terminal
    # qz) yaw was effectively uncontrolled. For small errors it is an LQR with time constant
    # ~ sqrt(4 * yaw_rate / yaw) ~ 0.5 s.
    DEFAULT_WEIGHTS = {
        # yaw 320 / yaw_rate 20 (time constant ~0.5 s) overshot: PX4's yaw-rate loop lags ~0.35 s.
        # 160 / 40 (~1 s): joystick cross drift 0.22 -> 0.19 m; 100 / 50 gave 0.14 m but 0.35 m
        # overshoot on fast forward+descent steps (measured 2026-12-10).
        'pos': 10.0, 'vel': 10.0, 'tilt': 0.1, 'yaw': 160.0,
        'thrust': 10.0, 'rate': 50.0, 'yaw_rate': 40.0,   # rate was 500 (see model.max_rate)
        'pos_terminal': 300.0, 'vel_terminal': 100.0,
    }

    @staticmethod
    def weight_matrices(w):
        Q_mat = 2*np.diag([w['pos']]*3 + [w['vel']]*3 + [0.0, w['tilt'], w['tilt'], w['yaw']])
        R_mat = 2*np.diag([w['thrust'], w['rate'], w['rate'], w['yaw_rate']])
        Q_e = 2*np.diag([w['pos_terminal']]*3 + [w['vel_terminal']]*3 + [0.0, 0.0, 0.0, w['yaw']])
        return Q_mat, R_mat, Q_e

    def __init__(self, model):
        self.model = model
        self.Tf = 1.0
        self.N = 50

        self.x0 = self.initial_state()

        self.weights = dict(self.DEFAULT_WEIGHTS)

        # Runtime parameters, per stage: [T_hover, d_x, d_y, d_z, r (14)]; see MultirotorRateModel.
        # Default reference: hold the origin, level, at heading 0.
        self.params = np.zeros(model.np)
        self.params[0] = model.hover_thrust
        self.params[4 + 6] = 1.0  # qw
        self.init_params(self.params)

        self.ocp_solver = self.setup(self.x0, self.N , self.Tf)

    def setup(self, x0, N_horizon, Tf):
        # create ocp object to formulate the OCP
        ocp = AcadosOcp()

        # set model
        model = self.model.get_acados_model()
        Tmax = self.model.max_thrust
        wmax = self.model.max_rate

        ocp.model = model

        nx = model.x.size()[0]
        # Cache the dimensions: rebuilding the casadi model just to read them cost ~2.5 ms per solve().
        self.nx = nx
        self.nu = model.u.size()[0]
        nu = model.u.size()[0]
        ny = nx + nu
        ny_e = nx

        # set dimensions
        ocp.dims.N = N_horizon

        # set cost: weights come from self.weights (see weight_matrices); they can also be changed
        # at runtime with set_weights(), without regenerating the solver.
        W, W_e = self.cost_weights()

        # the 'EXTERNAL' cost type can be used to define general cost terms
        # NOTE: This leads to additional (exact) hessian contributions when using GAUSS_NEWTON hessian.
        # ocp.cost.cost_type = 'EXTERNAL'
        # ocp.cost.cost_type_e = 'EXTERNAL'
        # ocp.model.cost_expr_ext_cost = model.x.T @ Q_mat @ model.x + model.u.T @ R_mat @ model.u
        # ocp.model.cost_expr_ext_cost_e = model.x.T @ Q_e @ model.x

        ocp.cost.cost_type = 'NONLINEAR_LS'
        ocp.cost.cost_type_e = 'NONLINEAR_LS'
        ocp.cost.W = W
        ocp.cost.W_e = W_e


        # y = [x, thrust acceleration above hover (m/s^2), body rates]. The thrust term has
        # reference 0, i.e. it pulls thrust towards hover, not towards zero thrust as before.
        # The reference is the parameter r (see the model), so y is the error and yref is 0.
        y_expr, y_expr_e = self.cost_expressions(model)
        ocp.model.cost_y_expr = y_expr
        ocp.model.cost_y_expr_e = y_expr_e
        ocp.cost.yref = np.zeros(y_expr.size1())
        ocp.cost.yref_e = np.zeros(y_expr_e.size1())

        # set constraints (input bounds; changeable at runtime with set_input_bounds())
        wmax_yaw = self.model.max_yaw_rate
        ocp.constraints.lbu = np.array([0.0, -wmax, -wmax, -wmax_yaw])
        ocp.constraints.ubu = np.array([+Tmax,  wmax, wmax, wmax_yaw])
        ocp.constraints.idxbu = np.array([0, 1, 2, 3])

        ocp.constraints.x0 = x0
        ocp.parameter_values = self.params

        # set options
        ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM' # FULL_CONDENSING_QPOASES
        # PARTIAL_CONDENSING_HPIPM, FULL_CONDENSING_QPOASES, FULL_CONDENSING_HPIPM,
        # PARTIAL_CONDENSING_QPDUNES, PARTIAL_CONDENSING_OSQP, FULL_CONDENSING_DAQP
        ocp.solver_options.hessian_approx = 'GAUSS_NEWTON' # 'GAUSS_NEWTON', 'EXACT'
        ocp.solver_options.integrator_type = 'ERK'
        # ocp.solver_options.print_level = 1
        use_RTI=True
        if use_RTI:
            ocp.solver_options.nlp_solver_type = 'SQP_RTI' # SQP_RTI, SQP
            ocp.solver_options.sim_method_num_stages = 4
            ocp.solver_options.sim_method_num_steps = 3
        else:
            ocp.solver_options.nlp_solver_type = 'SQP' # SQP_RTI, SQP

        ocp.solver_options.qp_solver_cond_N = N_horizon

        # set prediction horizon
        ocp.solver_options.tf = Tf

        self.configure_ocp(ocp)

        ocp_solver = AcadosOcpSolver(ocp, json_file = self.json_file)
        # (The upstream code also built an AcadosSimSolver here; it was never used.)

        return ocp_solver

    # --- Extension hooks (a subclass adds cost terms / constraints / parameters through these;
    # --- the defaults are exactly the base MPC) ---------------------------------------------
    json_file = 'acados_ocp.json'

    def initial_state(self):
        """State the solver is generated with (overwritten by every solve)."""
        return np.array([0.01, 0.0, 0.0, 1.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0])

    def init_params(self, params):
        """Fill extra (subclass) entries of the default parameter vector."""

    def cost_expressions(self, model):
        """(y, y_e) residuals. Base: y = [x, thrust acceleration above equilibrium (m/s^2), body
        rates] - r, y_e = x - r[0:10]; the reference r is a parameter, so yref is 0."""
        r = self.model.ref_param
        y = cs.vertcat(model.x, self.model.thrust_excess_expr, model.u[1:]) - r
        return y, model.x - r[0:10]

    def cost_weights(self):
        """(W, W_e) for the residuals of cost_expressions, from self.weights."""
        Q_mat, R_mat, Q_e = self.weight_matrices(self.weights)
        return scipy.linalg.block_diag(Q_mat, R_mat), Q_e

    def configure_ocp(self, ocp):
        """Last changes to the OCP before the solver is generated (e.g. nonlinear constraints)."""

    def set_weights(self, weights):
        """Change cost weights at runtime (dict with any of DEFAULT_WEIGHTS' keys)."""
        self.weights.update(weights)
        self.apply_weights()

    def apply_weights(self):
        W, W_e = self.cost_weights()
        for i in range(self.N):
            self.ocp_solver.cost_set(i, 'W', W)
        self.ocp_solver.cost_set(self.N, 'W', W_e)

    def set_input_bounds(self, thrust_min, thrust_max, max_rate, max_yaw_rate):
        """Change input bounds at runtime (normalised thrust, rad/s)."""
        lbu = np.array([thrust_min, -max_rate, -max_rate, -max_yaw_rate])
        ubu = np.array([thrust_max, max_rate, max_rate, max_yaw_rate])
        for i in range(self.N):
            self.ocp_solver.constraints_set(i, 'lbu', lbu)
            self.ocp_solver.constraints_set(i, 'ubu', ubu)

    def set_stage_params(self, hover_thrust, disturbance, yref, yref_e, extra=None):
        """Set every stage's parameters in one call: hover thrust, disturbance (MPC frame) and the
        cost reference, yref (N, 14) = [x, thrust excess, body rates] and yref_e (10,).
        extra (N + 1, model.np - 18): a subclass's parameters, after these."""
        N = self.N
        P = np.zeros((N + 1, self.model.np))
        if extra is not None:
            P[:, 18:] = extra
        P[:, 0] = hover_thrust
        P[:, 1:4] = disturbance
        P[:N, 4:18] = yref
        P[N, 4:14] = yref_e
        self.ocp_solver.set_flat('p', P.ravel())

    def solve(self, x0, verbose=False):

        # preparation phase
        ocp_solver = self.ocp_solver

        # set initial state
        ocp_solver.set(0, "lbx", x0)
        ocp_solver.set(0, "ubx", x0)

        status = ocp_solver.solve()
        if verbose:
            self.ocp_solver.print_statistics() # encapsulates: stat = ocp_solver.get_stats("statistics")

        if status != 0:
            raise Exception(f'acados returned status {status}.')

        N = self.N
        nx = self.nx
        nu = self.nu

        # get solution (one call per field, not one per stage: this runs at 50 Hz)
        simX = self.ocp_solver.get_flat("x").reshape(N + 1, nx)
        simU = self.ocp_solver.get_flat("u").reshape(N, nu)

        return simU, simX
