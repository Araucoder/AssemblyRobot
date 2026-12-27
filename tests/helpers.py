# SPDX-License-Identifier: LGPL-2.1-or-later
"""Construcción de ensamblajes de prueba y cinemática directa del modelo exportado."""

import FreeCAD as App

import JointObject

V = App.Vector
Rot = App.Rotation


def plc(x=0, y=0, z=0, axis=(0, 0, 1), angle=0):
    return App.Placement(V(x, y, z), Rot(V(*axis), angle))


def newAssembly(doc, name="Robot"):
    assembly = doc.addObject("Assembly::AssemblyObject", name)
    assembly.Type = "Assembly"
    return assembly, assembly.newObject("Assembly::JointGroup", "Joints")


def addBox(container, name, size, placement=None):
    box = container.newObject("Part::Box", name)
    box.Length, box.Width, box.Height = size
    if placement:
        box.Placement = placement
    return box


def ground(group, obj):
    joint = group.newObject("App::FeaturePython", "GroundedJoint")
    JointObject.GroundedJoint(joint, obj)
    return joint


def addJoint(group, kind, a, b, frame, frameB=None, label=None):
    """Une a y b con conectores en las posiciones globales frame y frameB."""
    joint = group.newObject("App::FeaturePython", label or kind)
    JointObject.Joint(joint, JointObject.JointTypes.index(kind))
    joint.Detach1 = joint.Detach2 = True
    joint.Placement1 = a.Placement.inverse() * frame
    joint.Placement2 = b.Placement.inverse() * (frameB or frame)
    joint.Reference1 = (a, ["Face1", "Vertex1"])
    joint.Reference2 = (b, ["Face1", "Vertex1"])
    return joint


def simulate(assembly, motions, end=1.0, step=0.1):
    """Mueve uniones con el solver de Assembly. `motions`: lista de (unión, tipo, fórmula)."""
    group = assembly.newObject("Assembly::SimulationGroup", "Simulations")
    sim = group.newObject("App::FeaturePython", "Simulation")
    # Mismas propiedades que CommandCreateSimulation, que solo se puede importar con interfaz.
    sim.addExtension("App::GroupExtensionPython")
    for prop, value in (("aTimeStart", 0.0), ("bTimeEnd", end), ("cTimeStepOutput", step)):
        sim.addProperty("App::PropertyTime", prop)
        setattr(sim, prop, value)
    sim.addProperty("App::PropertyFloat", "fGlobalErrorTolerance")
    sim.fGlobalErrorTolerance = 1e-6
    items = []
    for joint, kind, formula in motions:
        motion = assembly.newObject("App::FeaturePython", "Motion")
        motion.addProperty("App::PropertyXLinkSubHidden", "Joint")
        motion.addProperty("App::PropertyString", "Formula")
        motion.addProperty("App::PropertyEnumeration", "MotionType")
        motion.MotionType = ["Angular", "Linear"]
        motion.MotionType, motion.Joint, motion.Formula = kind, joint, formula
        items.append(motion)
    sim.Group = items
    code = assembly.generateSimulation(sim)
    return code, assembly.numberOfFrames()


def forward(model, values):
    """Posición de cada eslabón (marco del ensamblaje, mm) para unos valores en rad o mm."""
    poses = {model.base: model.base.frame}
    pending = list(model.joints)
    while pending:
        rest = []
        for joint in pending:
            if joint.parent not in poses:
                rest.append(joint)
                continue
            q = values.get(joint.name, 0.0)
            if joint.mimic:
                q = values.get(joint.mimic[0].name, 0.0) * joint.mimic[1]
            if joint.linear:
                move = App.Placement(joint.axis * q, Rot())
            else:
                move = App.Placement(V(), Rot(joint.axis, q * 57.29577951308232))
            origin = joint.parent.frame.inverse() * joint.frame
            poses[joint.child] = poses[joint.parent] * origin * move
        if len(rest) == len(pending):
            raise AssertionError("el árbol no está conectado")
        pending = rest
    return poses


def mobileRobot(doc, yaw=0.0, swapped=False):
    """Robot de dos ruedas motrices y una loca. Avanza hacia +X girado `yaw` grados.

    Los ejes de las dos ruedas apuntan hacia fuera, como al modelar en simetría.
    """
    turn = plc(angle=yaw)
    assembly, group = newAssembly(doc, "Movil")
    chassis = addBox(assembly, "Chasis", (300, 200, 60), turn * plc(-200, -100, 40))
    wheels, joints = [], []
    for name, side in (("RuedaIzq", 1), ("RuedaDer", -1)):
        wheel = assembly.newObject("Part::Cylinder", name)
        wheel.Radius, wheel.Height = 50, 20
        axis = Rot(V(1, 0, 0), -90 * side)
        wheel.Placement = turn * App.Placement(V(50, 105 * side, 50), axis)
        wheels.append(wheel)
    caster = assembly.newObject("Part::Sphere", "RuedaLoca")
    caster.Radius = 20
    caster.Placement = turn * plc(-160, 0, 20)
    doc.recompute()
    ground(group, chassis)
    for wheel in wheels:
        pair = (wheel, chassis) if swapped else (chassis, wheel)
        joint = addJoint(group, "Revolute", *pair, wheel.Placement, label="Eje" + wheel.Name)
        joints.append(joint)
    addJoint(group, "Fixed", chassis, caster, turn * plc(-160, 0, 40))
    return assembly, chassis, wheels, caster, joints
