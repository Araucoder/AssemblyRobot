# SPDX-License-Identifier: LGPL-2.1-or-later
"""Genera el texto URDF o Xacro de un RobotModel. Pasa de mm y kg*mm^2 a metros y kg*m^2."""

import math
import xml.etree.ElementTree as ET

import FreeCAD as App

from . import RobotItems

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


DRIVE_CONTROLLER = "diff_drive_controller"
FOOTPRINT = "base_footprint"
<<<<<<< HEAD
WHEEL_CONTACT = 0.03  # ancho de contacto de una rueda motriz respecto a su radio
# Gazebo Sim deja atascada una articulación que descansa justo en su tope, como una pinza cerrada.
LIMIT_MARGIN = 1e-4  # rad o m
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
# Cámaras de ROS: Z hacia delante, X a la derecha e Y hacia abajo.
OPTICAL_RPY = "-1.57079633 0 -1.57079633"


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
<<<<<<< HEAD
        self.navigation = False  # SLAM y Nav2
        self.moveit = False
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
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


<<<<<<< HEAD
def leavesBox(leaves, axes):
    """Caja envolvente (BoundBox) de unos sólidos en el marco `axes`."""
    box = App.BoundBox()
    inverse = axes.inverse()
    for leaf in leaves:
=======
def linkBox(link):
    """Caja envolvente (BoundBox) del eslabón en su propio marco."""
    box = App.BoundBox()
    inverse = link.frame.inverse()
    for leaf in link.leaves:
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        shape = leaf.shape.copy()
        shape.Placement = inverse * shape.Placement
        box.add(shape.optimalBoundingBox(False))
    return box


def sphereRadius(shape):
    """Radio de una esfera completa, o None si la pieza tiene otra forma."""
    surfaces = [face.Surface for face in shape.Faces]
    if len(shape.Solids) != 1 or any(s.TypeId != "Part::GeomSphere" for s in surfaces):
        return None
    radius = surfaces[0].Radius
    full = 4.0 / 3.0 * math.pi * radius**3
    return radius if abs(shape.Volume - full) < full * 1e-3 else None


<<<<<<< HEAD
def collisionKind(component, options):
    """Forma de colisión de una pieza: la suya o la general.

    Gazebo no aplica bien la fricción a las mallas, así que una pieza con fricción propia y sin
    forma elegida usa «auto»: una esfera si lo es, o la caja envolvente de cada sólido.
    """
    own = RobotItems.collisionShape(component.obj)
    if own is not None or options.collision == "none":
        return own or "none"
    if RobotItems.contactFriction(component.obj) is not None:
        return "auto"
    return options.collision


def isDriveWheel(model, link):
    return model.drive is not None and link in model.drive.wheels


def collisionMeshLeaves(model, options, link):
    """Sólidos de un eslabón que chocan con su malla."""
    if isDriveWheel(model, link):
        return []
    parts = [c for c in link.components if collisionKind(c, options) == "mesh"]
    return [leaf for c in parts for leaf in c.leaves]


def boundingCylinder(box):
    """(centro y eje Z, radio, altura) del cilindro que envuelve una caja alineada.

    El eje es el que deja la sección más parecida a un círculo.
    """
    size = (box.XLength, box.YLength, box.ZLength)
    axes = (App.Vector(1, 0, 0), App.Vector(0, 1, 0), App.Vector(0, 0, 1))

    def oval(k):
        a, b = (size[i] for i in range(3) if i != k)
        return round(abs(a - b) / max(a, b, 1e-9), 2), -abs(size[k] - max(a, b))

    k = min(range(3), key=oval)
    radius = max(size[i] for i in range(3) if i != k) / 2
    rotation = App.Rotation(App.Vector(0, 0, 1), axes[k])
    return App.Placement(box.Center, rotation), radius, size[k]
=======
def usesCollisionMesh(model, options, link):
    isWheel = model.drive is not None and link in model.drive.wheels
    return options.collision == "mesh" and link.friction is None and not isWheel
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e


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

        drive = self.model.drive
<<<<<<< HEAD
        if isDriveWheel(self.model, link):
            if self.options.collision == "none":
                return element
            # Una malla rueda a saltos sobre el suelo: las ruedas motrices usan un cilindro. Es
            # fino porque uno ancho se apoya en su canto interior y el robot gira de más respecto
            # a la separación medida entre centros.
            placement, radius, width = drive.wheels[link]
            width = min(width, radius * WHEEL_CONTACT)
=======
        if drive and link in drive.wheels and self.options.collision != "none":
            # Una malla rueda a saltos sobre el suelo: las ruedas motrices usan un cilindro.
            placement, radius, width = drive.wheels[link]
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
            collision = ET.SubElement(element, "collision")
            _origin(collision, link.frame.inverse() * placement)
            geometry = ET.SubElement(collision, "geometry")
            size = {"radius": num(radius / 1000), "length": num(width / 1000)}
            ET.SubElement(geometry, "cylinder", size)
<<<<<<< HEAD
            return element

        if files["collision"]:
            collision = ET.SubElement(element, "collision")
            _origin(collision, App.Placement())
            self._mesh(collision, files["collision"])
        shared = []  # piezas sin forma propia: una sola caja para todas
        for component in link.components:
            kind = collisionKind(component, self.options)
            if kind == "auto":
                for leaf in component.leaves:
                    kind = "sphere" if sphereRadius(leaf.shape) else "box"
                    self._primitive(element, kind, [leaf], link.frame, link)
            elif kind == "box" and RobotItems.collisionShape(component.obj) is None:
                shared += component.leaves
            elif kind in ("box", "cylinder", "sphere"):
                # En los ejes de la pieza, que ajustan mejor si está montada en ángulo.
                place = RobotItems.componentPlacement(self.model.assembly, component.obj)
                self._primitive(element, kind, component.leaves, place, link)
        if shared:
            self._primitive(element, "box", shared, link.frame, link)
        return element

    def _primitive(self, parent, kind, leaves, axes, link):
        """Colisión simple que envuelve unos sólidos, alineada con el marco `axes`."""
        box = leavesBox(leaves, axes)
        place = App.Placement(box.Center, App.Rotation())
        size = (box.XLength / 1000, box.YLength / 1000, box.ZLength / 1000)
        attributes = {"size": vec(size)}
        if kind == "cylinder":
            place, radius, length = boundingCylinder(box)
            attributes = {"radius": num(radius / 1000), "length": num(length / 1000)}
        elif kind == "sphere":
            attributes = {"radius": num(max(size) / 2)}
        collision = ET.SubElement(parent, "collision")
        _origin(collision, link.frame.inverse() * axes * place)
        ET.SubElement(ET.SubElement(collision, "geometry"), kind, attributes)
=======
        elif link.friction is not None and self.options.collision != "none":
            for leaf in link.leaves:
                self._primitive(element, leaf.shape, link)
        elif self.options.collision == "mesh":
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

    def _primitive(self, parent, shape, link):
        """Colisión con una esfera, si la pieza lo es, o con su caja envolvente.

        Gazebo no aplica la fricción a las mallas, así que una rueda loca frenaría al robot.
        """
        shape = shape.copy()
        shape.Placement = link.frame.inverse() * shape.Placement
        collision = ET.SubElement(parent, "collision")
        radius = sphereRadius(shape)
        box = shape.optimalBoundingBox(False)
        center = shape.CenterOfMass if radius else box.Center
        _origin(collision, App.Placement(center, App.Rotation()))
        geometry = ET.SubElement(collision, "geometry")
        if radius:
            ET.SubElement(geometry, "sphere", radius=num(radius / 1000))
        else:
            size = (box.XLength / 1000, box.YLength / 1000, box.ZLength / 1000)
            ET.SubElement(geometry, "box", size=vec(size))
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e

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
<<<<<<< HEAD
            margin = LIMIT_MARGIN if self.options.gazebo == GAZEBO_SIM else 0.0
            limit["lower"] = num(joint.lower * unit - margin)
            limit["upper"] = num(joint.upper * unit + margin)
=======
            limit["lower"] = num(joint.lower * unit)
            limit["upper"] = num(joint.upper * unit)
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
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

    # -- marcos y sensores --------------------------------------------------------------------

    def _addFixed(self, parent, name, parentLink, childLink, placement=None, angles=None):
        if childLink != self._baseName:
            ET.SubElement(parent, "link", name=childLink)
        joint = ET.SubElement(parent, "joint", name=name, type="fixed")
        if placement is not None:
            _origin(joint, placement)
        else:
            ET.SubElement(joint, "origin", xyz="0 0 0", rpy=angles)
        ET.SubElement(joint, "parent", link=parentLink)
        ET.SubElement(joint, "child", link=childLink)

    def addFootprint(self, parent):
        """Raíz del robot móvil: en el suelo, bajo el centro del eje de las ruedas."""
        root = self.name(FOOTPRINT)
        ET.SubElement(parent, "link", name=root)
        placement = self.model.drive.footprint.inverse() * self.model.base.frame
        self._addFixed(parent, self.name("base_joint"), root, self._baseName, placement)

    @property
    def _baseName(self):
        return self.name(self.model.base.name)

    def addFrames(self, parent):
        for frame in self.model.frames:
            name = self.name(frame.name)
            placement = frame.link.frame.inverse() * frame.placement
            self._addFixed(parent, name + "_joint", self.name(frame.link.name), name, placement)
            if frame.hasOpticalFrame:
                optical = self.name(frame.opticalName)
                self._addFixed(parent, optical + "_joint", name, optical, angles=OPTICAL_RPY)

    def addSensors(self, parent):
        for frame in simulatedSensors(self.model, self.options):
            item, name = frame.item, self.name(frame.name)
            element = ET.SubElement(parent, "gazebo", reference=name)
            kind = _GZ_SENSORS[frame.kind]
            sensor = ET.SubElement(element, "sensor", name=name, type=kind)

            def add(where, tag, value):
                ET.SubElement(where, tag).text = value if isinstance(value, str) else num(value)

            add(sensor, "always_on", "true")
            add(sensor, "update_rate", item.UpdateRate)
            add(sensor, "topic", item.Topic.strip("/ "))
            add(sensor, "gz_frame_id", name)
            if frame.kind == RobotItems.IMU:
                continue
            add(sensor, "visualize", "true")
            lidar = frame.kind == RobotItems.LIDAR
            body = ET.SubElement(sensor, "lidar" if lidar else "camera")
            if lidar:
                scan = ET.SubElement(ET.SubElement(body, "scan"), "horizontal")
                add(scan, "samples", item.Samples)
                add(scan, "resolution", 1)
                add(scan, "min_angle", math.radians(item.MinAngle.Value))
                add(scan, "max_angle", math.radians(item.MaxAngle.Value))
                limits = ET.SubElement(body, "range")
                add(limits, "min", item.MinRange.Value / 1000)
                add(limits, "max", item.MaxRange.Value / 1000)
                add(limits, "resolution", 0.01)
                noise = ET.SubElement(body, "noise")
                add(noise, "type", "gaussian")
                add(noise, "mean", 0)
                add(noise, "stddev", item.Noise.Value / 1000)
            else:
                add(body, "horizontal_fov", math.radians(item.HorizontalFov.Value))
                image = ET.SubElement(body, "image")
                add(image, "width", item.ImageWidth)
                add(image, "height", item.ImageHeight)
                clip = ET.SubElement(body, "clip")
                add(clip, "near", item.MinRange.Value / 1000)
                add(clip, "far", item.MaxRange.Value / 1000)
                if frame.kind == RobotItems.CAMERA:
                    # La de profundidad no lo lleva: Gazebo etiquetaría con él la nube de
                    # puntos, cuyas coordenadas van en el marco normal (X hacia delante).
                    add(body, "optical_frame_id", self.name(frame.opticalName))

    # -- Gazebo y ros2_control ----------------------------------------------------------------

    def addGazeboLinks(self, parent):
        for link in self.model.links:
            if link.dummy:
                continue
            element = ET.SubElement(parent, "gazebo", reference=self.name(link.name))
            friction = self.options.friction if link.friction is None else link.friction
            ET.SubElement(element, "mu1").text = num(friction)
            ET.SubElement(element, "mu2").text = num(friction)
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
        if self.model.drive:
            ros = ET.SubElement(plugin, "ros")
            for topic in ("cmd_vel", "odom"):
                remap = f"/{DRIVE_CONTROLLER}/{topic}:=/{topic}"
                ET.SubElement(ros, "remapping").text = remap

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


_GZ_SENSORS = {
    RobotItems.LIDAR: "gpu_lidar",
    RobotItems.CAMERA: "camera",
    RobotItems.DEPTH_CAMERA: "rgbd_camera",
    RobotItems.IMU: "imu",
}


def simulatedSensors(model, options):
    """Sensores que se simulan. Solo con Gazebo Sim: Classic usa otros plugins."""
    if options.gazebo != GAZEBO_SIM:
        return []
    return [frame for frame in model.frames if frame.isSensor]


def isFixedToWorld(model, options):
    return options.fixToWorld and model.drive is None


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


<<<<<<< HEAD
def toText(root, note):
    ET.indent(root, space="  ")
    body = ET.tostring(root, encoding="unicode")
    return f'<?xml version="1.0" encoding="utf-8"?>\n<!-- {note} -->\n{body}\n'


def comment(model):
=======
def _toText(root, comment):
    ET.indent(root, space="  ")
    body = ET.tostring(root, encoding="unicode")
    return f'<?xml version="1.0" encoding="utf-8"?>\n<!-- {comment} -->\n{body}\n'


def _comment(model):
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    from . import __version__

    label = model.assembly.Label.replace("--", "- -")
    return f"Generado por AssemblyRobot {__version__} para FreeCAD a partir de: {label}"


def _addRobot(builder, parent):
    for link in builder.model.links:
        builder.addLink(parent, link)
    for joint in builder.model.joints:
        builder.addJoint(parent, joint)
    if builder.model.drive:
        builder.addFootprint(parent)
    builder.addFrames(parent)


def makeUrdf(model, options, meshes):
    root = ET.Element("robot", name=model.name)
    builder = UrdfBuilder(model, options, meshes)
    if isFixedToWorld(model, options):
        builder.addWorld(root)
    _addRobot(builder, root)
    if options.gazebo != GAZEBO_NONE:
        builder.addGazeboLinks(root)
        builder.addSensors(root)
        if any(isCommanded(j) for j in model.joints):
            builder.addRos2Control(root)
            builder.addControlPlugin(root)
<<<<<<< HEAD
    return toText(root, comment(model))
=======
    return _toText(root, _comment(model))
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e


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
<<<<<<< HEAD
    files[f"{name}_macro.xacro"] = toText(root, comment(model))
=======
    files[f"{name}_macro.xacro"] = _toText(root, _comment(model))
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e

    hasGazebo = options.gazebo != GAZEBO_NONE
    if hasGazebo:
        root = _xacroRoot()
        macro = ET.SubElement(root, _x("macro"), name=f"{name}_gazebo", params="prefix:=''")
        builder.addGazeboLinks(macro)
        builder.addSensors(macro)
        if any(isCommanded(j) for j in model.joints):
            builder.addRos2Control(macro)
            builder.addControlPlugin(macro)
<<<<<<< HEAD
        files[f"{name}_gazebo.xacro"] = toText(root, comment(model))
=======
        files[f"{name}_gazebo.xacro"] = _toText(root, _comment(model))
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e

    root = _xacroRoot(name)
    ET.SubElement(root, _x("arg"), name="prefix", default="")
    if hasGazebo:
        ET.SubElement(root, _x("arg"), name="use_gazebo", default="true")
    ET.SubElement(root, _x("include"), filename=f"{find}/{name}_macro.xacro")
    if isFixedToWorld(model, options):
        UrdfBuilder(model, options, meshes, prefix="$(arg prefix)").addWorld(root)
    ET.SubElement(root, _x(name), prefix="$(arg prefix)")
    if hasGazebo:
        block = ET.SubElement(root, _x("if"), value="$(arg use_gazebo)")
        ET.SubElement(block, _x("include"), filename=f"{find}/{name}_gazebo.xacro")
        ET.SubElement(block, _x(f"{name}_gazebo"), prefix="$(arg prefix)")
<<<<<<< HEAD
    files[f"{name}.urdf.xacro"] = toText(root, comment(model))
=======
    files[f"{name}.urdf.xacro"] = _toText(root, _comment(model))
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    return files
