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

from acados_template import AcadosModel
import casadi as cs

class MultirotorRateModel():
    def __init__(self):
        self.name = 'multirotor_rate_model'

        # Thrust is PX4's normalised collective thrust T in [0, 1] (what the rate setpoint carries),
        # so there is no mass and no thrust scale factor. The only thrust parameter is the hover
        # thrust T_hover, and it is a runtime parameter (see get_acados_model), normally PX4's
        # online hover thrust estimate. This value is only the nominal one used until then.
        self.g = 9.81
        self.hover_thrust = 0.73  # nominal, measured on the gz x500 in SITL
        self.max_thrust = 1.0
        # Roll/pitch rate limit [rad/s]. Was 0.5; 1.5 (with rate weight 50) measured 2026-12-10:
        # joystick stop overshoot 1.1 m -> 0.1 m, setpoint steps unchanged or better.
        self.max_rate = 1.5
        # Yaw has its own limit: max_rate / 2 (the old bound) is 14 deg/s, i.e. >12 s for a 180 deg
        # turn. 1 rad/s = 57 deg/s, well inside PX4's own multicopter yaw-rate limits.
        self.max_yaw_rate = 1.0
        self.np = 4 + 14  # runtime parameters per stage (see get_acados_model)

    def get_acados_model(self) -> AcadosModel:
        def skew_symmetric(v):
            return cs.vertcat(cs.horzcat(0, -v[0], -v[1], -v[2]),
                cs.horzcat(v[0], 0, v[2], -v[1]),
                cs.horzcat(v[1], -v[2], 0, v[0]),
                cs.horzcat(v[2], v[1], -v[0], 0))

        def q_to_rot_mat(q):
            qw, qx, qy, qz = q[0], q[1], q[2], q[3]

            rot_mat = cs.vertcat(
                cs.horzcat(1 - 2 * (qy ** 2 + qz ** 2), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy)),
                cs.horzcat(2 * (qx * qy + qw * qz), 1 - 2 * (qx ** 2 + qz ** 2), 2 * (qy * qz - qw * qx)),
                cs.horzcat(2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx ** 2 + qy ** 2)))

            return rot_mat

        def v_dot_q(v, q):
            rot_mat = q_to_rot_mat(q)

            return cs.mtimes(rot_mat, v)

        model = AcadosModel()

        # set up states & controls
        p      = cs.MX.sym('p', 3)
        v      = cs.MX.sym('v', 3)
        q = cs.MX.sym('q', 4)

        x = cs.vertcat(p, v, q)

        T = cs.MX.sym('T')  # normalised collective thrust, 0..1
        w = cs.MX.sym('w', 3)
        u = cs.vertcat(T, w)

        # Runtime parameters (set every solve, no regeneration needed):
        #   T_hover  hover thrust (normalised)
        #   d        unmodelled constant acceleration [m/s^2] in the state's (world) frame:
        #            wind, drag, thrust error... estimated by the node (offset-free MPC)
        #   r        the stage's cost reference (14 = ny; the terminal stage uses its first 10):
        #            references are parameters so that all of them are set in one call
        #            (set_flat('p')) each step, instead of one cost_set per stage
        T_hover = cs.MX.sym('T_hover')
        d = cs.MX.sym('d', 3)
        r = cs.MX.sym('r', 14)
        p_param = cs.vertcat(T_hover, d, r)
        self.ref_param = r
        self.np = 4 + 14

        # xdot
        p_dot      = cs.MX.sym('p_dot', 3)
        v_dot      = cs.MX.sym('v_dot', 3)
        q_dot      = cs.MX.sym('q_dot', 4)

        xdot = cs.vertcat(p_dot, v_dot, q_dot)
        g = cs.vertcat(0.0, 0.0, -self.g) # gravity [m/s^2]

        # Thrust acceleration: T_hover gives exactly g.
        thrust_accel = T * self.g / T_hover
        a_thrust = v_dot_q(cs.vertcat(0.0, 0.0, thrust_accel), q)

        # dynamics
        f_expl = cs.vertcat(v,
                        a_thrust + g + d,
                        1 / 2 * cs.mtimes(skew_symmetric(w), q)
                        )

        # Thrust acceleration in excess of the equilibrium value [m/s^2], for the cost. Penalising
        # it pulls thrust towards what holds the vehicle still *including* the disturbance,
        # g - d_z, not towards g (let alone zero). With any other reference the cost asks for a
        # thrust that can't hold position, so the plan always intends to drift away later in
        # the horizon and the vehicle settles offset from the setpoint (this was the cause of
        # the +5 cm vertical offset of the original, F -> 0, cost). Same units as before.
        self.thrust_excess_expr = thrust_accel - (self.g - d[2])

        f_impl = xdot - f_expl


        model.f_impl_expr = f_impl
        model.f_expl_expr = f_expl
        model.x = x
        model.xdot = xdot
        model.u = u
        model.p = p_param
        model.name = self.name

        return model
