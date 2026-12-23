# SPDX-License-Identifier: LGPL-2.1-or-later
"""Genera el texto URDF o Xacro de un RobotModel. Pasa de mm y kg*mm^2 a metros y kg*m^2."""

import math
import xml.etree.ElementTree as ET

import FreeCAD as App

XACRO_URI = "http://www.ros.org/wiki/xacro"

GAZEBO_NONE = "none"
GAZEBO_SIM = "gz"
GAZEBO_CLASSIC = "classic"

_CONTROL = {
    GAZEBO_SIM: {
        "hardware": "gz_ros2_control/GazeboSimSystem",
        "filename": "gz_ros2_control-system",
        "name": "gz_ros2_control::GazeboSimROS2ControlPlugin",
    },
    GAZEBO_CLASSIC: {
        "hardware": "gazebo_ros2_control/GazeboSystem",
        "filename": "libgazebo_ros2_control.so",
        "name": "gazebo_ros2_control",
    },
}


class ExportOptions:
    def __init__(self, **kwargs):
        self.xacro = False
        self.gazebo = GAZEBO_NONE
        self.collision = "mesh"  # mesh, box o none
        self.fixToWorld = True
        self.selfCollide = False
        self.friction = 0.8
        self.linearDeflection = 0.1  # mm
        self.angularDeflection = 15.0  # grados
        self.package = ""
        for key, value in kwargs.items():
            if not hasattr(self, key):
                raise TypeError(f"opción desconocida: {key}")
            setattr(self, key, value)


def num(value):
    text = f"{value:.9g}"
    return "0" if text == "-0" else text


def vec(values):
    return " ".join(num(v) for v in values)


def rpy(rotation):
    """Ángulos fijos X-Y-Z (roll, pitch, yaw) en radianes, como los define URDF."""
    x = rotation.multVec(App.Vector(1, 0, 0))
    y = rotation.multVec(App.Vector(0, 1, 0))
    z = rotation.multVec(App.Vector(0, 0, 1))
    pitch = math.atan2(-x.z, math.hypot(x.x, x.y))
    if math.hypot(x.x, x.y) > 1e-9:
        roll, yaw = math.atan2(y.z, z.z), math.atan2(x.y, x.x)
    else:
        roll, yaw = 0.0, math.atan2(-y.x, y.y)
    return [0.0 if abs(a) < 1e-12 else a for a in (roll, pitch, yaw)]


def _origin(parent, placement):
    base = placement.Base
    xyz = [0.0 if abs(v) < 1e-9 else v / 1000.0 for v in (base.x, base.y, base.z)]
    return ET.SubElement(parent, "origin", xyz=vec(xyz), rpy=vec(rpy(placement.Rotation)))


def linkBox(link):
    """Caja envolvente (BoundBox) del eslabón en su propio marco."""
    box = App.BoundBox()
    inverse = link.frame.inverse()
    for leaf in link.leaves:
        shape = leaf.shape.copy()
        shape.Placement = inverse * shape.Placement
        box.add(shape.optimalBoundingBox(False))
    return box


def materialName(color):
    return "color_" + "_".join(str(int(round(c * 255))) for c in color)


class UrdfBuilder:
    """Construye los elementos XML. `prefix` se antepone a cada nombre (para Xacro)."""

    def __init__(self, model, options, meshes, prefix="", meshRoot=None):
        self.model = model
        self.options = options
        self.meshes = meshes  # eslabón -> {"visual": [(archivo, color)], "collision": archivo}
        self.prefix = prefix
        self.meshRoot = meshRoot or f"package://{options.package}/meshes"

    def name(self, text):
        return self.prefix + text

    # -- eslabones ----------------------------------------------------------------------------

    def addLink(self, parent, link):
        element = ET.SubElement(parent, "link", name=self.name(link.name))
        data = link.localMass()
        inertial = ET.SubElement(element, "inertial")
        _origin(inertial, App.Placement(data.com, App.Rotation()))
        ET.SubElement(inertial, "mass", value=num(data.mass))
        i = data.inertia
        values = {
            "ixx": i[0][0], "ixy": i[0][1], "ixz": i[0][2],
            "iyy": i[1][1], "iyz": i[1][2], "izz": i[2][2],
        }  # fmt: skip
        scale = max(abs(v) for v in values.values())
        ET.SubElement(
            inertial,
            "inertia",
            {k: num(0.0 if abs(v) < scale * 1e-10 else v * 1e-6) for k, v in values.items()},
        )
        if link.dummy:
            return element

        files = self.meshes[link]
        for path, color in files["visual"]:
            visual = ET.SubElement(element, "visual")
            _origin(visual, App.Placement())
            self._mesh(visual, path)
            material = ET.SubElement(visual, "material", name=materialName(color))
            ET.SubElement(material, "color", rgba=vec(color))

        if self.options.collision == "mesh":
            collision = ET.SubElement(element, "collision")
            _origin(collision, App.Placement())
            self._mesh(collision, files["collision"])
        elif self.options.collision == "box":
            box = linkBox(link)
            collision = ET.SubElement(element, "collision")
            _origin(collision, App.Placement(box.Center, App.Rotation()))
            geometry = ET.SubElement(collision, "geometry")
            size = (box.XLength / 1000, box.YLength / 1000, box.ZLength / 1000)
            ET.SubElement(geometry, "box", size=vec(size))
        return element

    def _mesh(self, parent, path):
        geometry = ET.SubElement(parent, "geometry")
        ET.SubElement(
            geometry, "mesh", filename=f"{self.meshRoot}/{path}", scale="0.001 0.001 0.001"
        )

    # -- articulaciones -----------------------------------------------------------------------

    def addJoint(self, parent, joint):
        element = ET.SubElement(parent, "joint", name=self.name(joint.name), type=joint.kind)
        _origin(element, joint.parent.frame.inverse() * joint.frame)
        ET.SubElement(element, "parent", link=self.name(joint.parent.name))
        ET.SubElement(element, "child", link=self.name(joint.child.name))
        if not joint.movable:
            return element

        ET.SubElement(element, "axis", xyz=vec(joint.axis))
        limit = {"effort": num(joint.settings.effort), "velocity": num(joint.settings.velocity)}
        if joint.lower is not None:
            unit = 0.001 if joint.linear else 1.0
            limit["lower"] = num(joint.lower * unit)
            limit["upper"] = num(joint.upper * unit)
        ET.SubElement(element, "limit", limit)
        ET.SubElement(
            element,
            "dynamics",
            damping=num(joint.settings.damping),
            friction=num(joint.settings.friction),
        )
        if joint.mimic:
            master, factor = joint.mimic
            ET.SubElement(
                element,
                "mimic",
                joint=self.name(master.name),
                multiplier=num(mimicFactor(joint)),
                offset="0",
            )
        return element

    def addWorld(self, parent):
        ET.SubElement(parent, "link", name="world")
        joint = ET.SubElement(parent, "joint", name=self.name("world_joint"), type="fixed")
        ET.SubElement(joint, "origin", xyz="0 0 0", rpy="0 0 0")
        ET.SubElement(joint, "parent", link="world")
        ET.SubElement(joint, "child", link=self.name(self.model.base.name))

    # -- Gazebo y ros2_control ----------------------------------------------------------------

    def addGazeboLinks(self, parent):
        for link in self.model.links:
            if link.dummy:
                continue
            element = ET.SubElement(parent, "gazebo", reference=self.name(link.name))
            ET.SubElement(element, "mu1").text = num(self.options.friction)
            ET.SubElement(element, "mu2").text = num(self.options.friction)
            tag = "selfCollide" if self.options.gazebo == GAZEBO_CLASSIC else "self_collide"
            ET.SubElement(element, tag).text = "true" if self.options.selfCollide else "false"

    def addControlPlugin(self, parent):
        control = _CONTROL[self.options.gazebo]
        element = ET.SubElement(parent, "gazebo")
        plugin = ET.SubElement(
            element, "plugin", filename=control["filename"], name=control["name"]
        )
        path = f"$(find {self.options.package})/config/controllers.yaml"
        ET.SubElement(plugin, "parameters").text = path

    def addRos2Control(self, parent):
        root = ET.SubElement(
            parent, "ros2_control", name=self.name(self.model.name), type="system"
        )
        hardware = ET.SubElement(root, "hardware")
        ET.SubElement(hardware, "plugin").text = _CONTROL[self.options.gazebo]["hardware"]
        for joint in self.model.movableJoints():
            element = ET.SubElement(root, "joint", name=self.name(joint.name))
            if isCommanded(joint):
                self._commandInterface(element, joint)
            state = ET.SubElement(element, "state_interface", name="position")
            ET.SubElement(state, "param", name="initial_value").text = "0.0"
            ET.SubElement(element, "state_interface", name="velocity")
            ET.SubElement(element, "state_interface", name="effort")

    def _commandInterface(self, element, joint):
        kind = joint.settings.interface
        command = ET.SubElement(element, "command_interface", name=kind)
        unit = 0.001 if joint.linear else 1.0
        if kind == "position":
            if joint.lower is None:
                return
            low, high = joint.lower * unit, joint.upper * unit
        else:
            high = getattr(joint.settings, kind)
            low = -high
        ET.SubElement(command, "param", name="min").text = num(low)
        ET.SubElement(command, "param", name="max").text = num(high)


def mimicFactor(joint):
    """Multiplicador en unidades de URDF (rad y metros)."""
    master, factor = joint.mimic
    if joint.linear and not master.linear:
        return factor * 0.001
    if master.linear and not joint.linear:
        return factor * 1000.0
    return factor


def isCommanded(joint):
    return joint.movable and joint.mimic is None and joint.settings.actuated


def _toText(root, comment):
    ET.indent(root, space="  ")
    body = ET.tostring(root, encoding="unicode")
    return f'<?xml version="1.0" encoding="utf-8"?>\n<!-- {comment} -->\n{body}\n'


def _comment(model):
    from . import __version__

    label = model.assembly.Label.replace("--", "- -")
    return f"Generado por AssemblyRobot {__version__} para FreeCAD a partir de: {label}"


def _addRobot(builder, parent):
    for link in builder.model.links:
        builder.addLink(parent, link)
    for joint in builder.model.joints:
        builder.addJoint(parent, joint)


def makeUrdf(model, options, meshes):
    root = ET.Element("robot", name=model.name)
    builder = UrdfBuilder(model, options, meshes)
    if options.fixToWorld:
        builder.addWorld(root)
    _addRobot(builder, root)
    if options.gazebo != GAZEBO_NONE:
        builder.addGazeboLinks(root)
        if any(isCommanded(j) for j in model.joints):
            builder.addRos2Control(root)
            builder.addControlPlugin(root)
    return _toText(root, _comment(model))


def _xacroRoot(name=None):
    ET.register_namespace("xacro", XACRO_URI)
    return ET.Element("robot", {"name": name} if name else {})


def _x(tag):
    return f"{{{XACRO_URI}}}{tag}"


def makeXacro(model, options, meshes):
    """Devuelve {archivo: texto}: principal, macro del robot y, si procede, macro de Gazebo."""
    name = model.name
    files = {}
    find = f"$(find {options.package})/urdf"

    # Macro del robot: se puede instanciar varias veces cambiando el prefijo.
    root = _xacroRoot()
    for joint in model.movableJoints():
        s = joint.settings
        for key in ("effort", "velocity", "damping", "friction"):
            ET.SubElement(
                root, _x("property"), name=f"{joint.name}_{key}", value=num(getattr(s, key))
            )
    macro = ET.SubElement(root, _x("macro"), name=name, params="prefix:=''")
    builder = UrdfBuilder(model, options, meshes, prefix="${prefix}")
    _addRobot(builder, macro)
    byName = {builder.name(j.name): j.name for j in model.movableJoints()}
    for element in macro.findall("joint"):
        joint = byName.get(element.get("name"))
        if joint is None:
            continue
        for tag, keys in (("limit", ("effort", "velocity")), ("dynamics", ("damping", "friction"))):
            for key in keys:
                element.find(tag).set(key, f"${{{joint}_{key}}}")
    files[f"{name}_macro.xacro"] = _toText(root, _comment(model))

    hasGazebo = options.gazebo != GAZEBO_NONE
    if hasGazebo:
        root = _xacroRoot()
        macro = ET.SubElement(root, _x("macro"), name=f"{name}_gazebo", params="prefix:=''")
        builder.addGazeboLinks(macro)
        if any(isCommanded(j) for j in model.joints):
            builder.addRos2Control(macro)
            builder.addControlPlugin(macro)
        files[f"{name}_gazebo.xacro"] = _toText(root, _comment(model))

    root = _xacroRoot(name)
    ET.SubElement(root, _x("arg"), name="prefix", default="")
    if hasGazebo:
        ET.SubElement(root, _x("arg"), name="use_gazebo", default="true")
    ET.SubElement(root, _x("include"), filename=f"{find}/{name}_macro.xacro")
    if options.fixToWorld:
        UrdfBuilder(model, options, meshes, prefix="$(arg prefix)").addWorld(root)
    ET.SubElement(root, _x(name), prefix="$(arg prefix)")
    if hasGazebo:
        block = ET.SubElement(root, _x("if"), value="$(arg use_gazebo)")
        ET.SubElement(block, _x("include"), filename=f"{find}/{name}_gazebo.xacro")
        ET.SubElement(block, _x(f"{name}_gazebo"), prefix="$(arg prefix)")
    files[f"{name}.urdf.xacro"] = _toText(root, _comment(model))
    return files
