# SPDX-License-Identifier: LGPL-2.1-or-later
"""Datos de robot que se añaden a las uniones nativas de Assembly (grupo «Robot»)."""

import math

GROUP = "Robot"
INTERFACES = ["position", "velocity", "effort"]

# nombre, tipo, valor inicial giratorio, valor inicial lineal, descripción
_PROPERTIES = [
    ("RobotActuated", "App::PropertyBool", True, True, "La articulación tiene motor"),
    ("RobotEffort", "App::PropertyFloat", 10.0, 100.0, "Esfuerzo máximo (N·m o N)"),
    ("RobotVelocity", "App::PropertyFloat", 3.14, 0.5, "Velocidad máxima (rad/s o m/s)"),
    ("RobotDamping", "App::PropertyFloat", 0.1, 1.0, "Amortiguamiento (N·m·s/rad o N·s/m)"),
    ("RobotFriction", "App::PropertyFloat", 0.0, 0.0, "Fricción estática (N·m o N)"),
]

MOVABLE = ("Revolute", "Slider", "Cylindrical", "Ball")


class JointSettings:
    def __init__(self, actuated, effort, velocity, damping, friction, interface):
        self.actuated = actuated
        self.effort = effort
        self.velocity = velocity
        self.damping = damping
        self.friction = friction
        self.interface = interface


def isLinear(joint):
    return joint.JointType == "Slider"


def hasSettings(joint):
    return hasattr(joint, "RobotEffort")


def ensureProperties(joint):
    """Añade las propiedades que falten sin tocar las existentes."""
    column = 3 if isLinear(joint) else 2
    for prop in _PROPERTIES:
        if not hasattr(joint, prop[0]):
            joint.addProperty(prop[1], prop[0], GROUP, prop[4])
            setattr(joint, prop[0], prop[column])
    if not hasattr(joint, "RobotInterface"):
        joint.addProperty(
            "App::PropertyEnumeration", "RobotInterface", GROUP, "Interfaz de mando de ros2_control"
        )
        joint.RobotInterface = INTERFACES
        joint.RobotInterface = "position"


def read(joint):
    """Lee los datos de una unión. Si no tiene, devuelve los iniciales sin modificarla."""
    column = 3 if isLinear(joint) else 2
    values = [getattr(joint, p[0], p[column]) for p in _PROPERTIES]
    return JointSettings(*values, getattr(joint, "RobotInterface", "position"))


def limits(joint, linear):
    """Límites (mínimo, máximo) de Assembly en mm o radianes. None si no están activados."""
    if linear:
        low = joint.LengthMin.Value if joint.EnableLengthMin else None
        high = joint.LengthMax.Value if joint.EnableLengthMax else None
    else:
        low = math.radians(joint.AngleMin.Value) if joint.EnableAngleMin else None
        high = math.radians(joint.AngleMax.Value) if joint.EnableAngleMax else None
    return low, high
