# Copyright 2025 Marc Duclusaud & Grégoire Passault

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:

#     http://www.apache.org/licenses/LICENSE-2.0

# Modified for Pikachu: extracted Model.compute_frictions, replaced optimizer
# parameters with numeric defaults from Model.set_actuator. Rhoban/bam, bam/model.py.
import math

# Parameter bounds follow BAM model.py. All inputs here are scalar joint values.
BOUNDS = {
    "friction_base": (0., .2), "friction_viscous": (0., .5),
    "friction_stribeck": (0., .2), "dtheta_stribeck": (.1, 1.), "alpha": (1., 10.),
    "load_friction_base": (0., .5), "load_friction_stribeck": (0., 1.),
    "load_friction_motor": (0., .5), "load_friction_external": (0., .5),
    "load_friction_motor_stribeck": (0., 1.), "load_friction_external_stribeck": (0., 1.),
    "load_friction_motor_quad": (0., .01), "load_friction_external_quad": (0., .01),
}
BASE = ("friction_base", "friction_viscous")
LOW = ("friction_stribeck", "dtheta_stribeck", "alpha")
DIRECTION = ("load_friction_motor", "load_friction_external",
             "load_friction_motor_stribeck", "load_friction_external_stribeck")
FIELDS = {
    "m1": BASE,
    "m2": BASE + LOW,
    "m3": BASE + ("load_friction_base",),
    "m4": BASE + LOW + ("load_friction_base", "load_friction_stribeck"),
    "m5": BASE + LOW + DIRECTION,
    "m6": BASE + LOW + DIRECTION + ("load_friction_motor_quad", "load_friction_external_quad"),
}


class Friction:
    friction_base = friction_stribeck = 0.05
    friction_viscous = 0.1
    dtheta_stribeck, alpha = 0.2, 1.35
    load_friction_base = load_friction_stribeck = 0.05
    load_friction_motor = load_friction_external = 0.05
    load_friction_motor_stribeck = load_friction_external_stribeck = 0.05
    load_friction_motor_quad = load_friction_external_quad = 0.0

    def __init__(self, key):
        self.load_dependent = key in ("m3", "m4", "m5", "m6")
        self.stribeck = key in ("m2", "m4", "m5", "m6")
        self.directional = key in ("m5", "m6")
        self.quadratic = key == "m6"

    def compute_frictions(
        self, motor_torque: float, external_torque: float, dtheta: float
    ) -> tuple:
        """Compute the friction budget for the current state.

        Returns the two MuJoCo friction parameters that implement the BAM
        friction-budget formulation: ``frictionloss`` (Coulomb-like constant
        term) and ``damping`` (viscous term).  The simulator applies friction
        by clipping the stopping torque in
        :math:`[-\\text{frictionloss} - \\text{damping}\\cdot|\\dot{\\theta}|,\\ +\\ldots]`.

        :param motor_torque: Torque produced by the motor [Nm].
        :param external_torque: External (gravity/load) torque seen at the joint [Nm].
        :param dtheta: Joint velocity [rad/s].
        :returns: Tuple ``(frictionloss, damping)`` ready to be written into
            ``mj_model.dof_frictionloss`` and ``mj_model.dof_damping``.
        """
        # Torque applied to the gearbox
        if self.directional:
            gearbox_torque = abs(
                external_torque * self.load_friction_external
                - motor_torque * self.load_friction_motor
            )
            if self.stribeck:
                gearbox_torque_stribeck = abs(
                    external_torque * self.load_friction_external_stribeck
                    - motor_torque * self.load_friction_motor_stribeck
                )
        else:
            gearbox_torque = abs(external_torque - motor_torque)

        if self.stribeck:
            # Stribeck coeff (1 when stopped to 0 when moving)
            stribeck_coeff = math.exp(
                -(abs(dtheta / self.dtheta_stribeck) ** self.alpha)
            )

        # Static friction
        frictionloss = self.friction_base
        if self.load_dependent:
            if self.directional:
                frictionloss += gearbox_torque
            else:
                frictionloss += self.load_friction_base * gearbox_torque

        if self.stribeck:
            frictionloss += stribeck_coeff * self.friction_stribeck

            if self.load_dependent:
                if self.directional:
                    frictionloss += gearbox_torque_stribeck * stribeck_coeff
                else:
                    frictionloss += (
                        self.load_friction_stribeck
                        * gearbox_torque
                        * stribeck_coeff
                    )

                if self.quadratic:
                    enable_quadratic = external_torque * motor_torque < 0
                    direction_motor = abs(external_torque) < abs(motor_torque)
                    direction_external = abs(external_torque) > abs(motor_torque)

                    gearbox_torque2_motor = (
                        self.load_friction_external_quad
                        * abs(external_torque) ** 2
                    )
                    gearbox_torque2_external = (
                        self.load_friction_motor_quad * abs(motor_torque) ** 2
                    )

                    frictionloss += (
                        stribeck_coeff
                        * (
                            direction_motor * gearbox_torque2_motor
                            + direction_external * gearbox_torque2_external
                        )
                        * enable_quadratic
                    )

        # Viscous friction
        damping = self.friction_viscous

        return frictionloss, damping
