# SPDX-License-Identifier: LGPL-2.1-or-later
"""Convierte un ensamblaje de FreeCAD en un árbol de eslabones y articulaciones.

- Eslabón: uno o varios componentes del ensamblaje unidos rígidamente.
- Articulación: unión de Assembly con movimiento relativo entre dos eslabones.

Todas las posiciones se guardan en el marco del ensamblaje y en mm. La posición cero del robot es
la que tiene el ensamblaje al leerlo, así que los límites se desplazan en consecuencia.
"""

import math
import re

import FreeCAD as App
import Part

import UtilsAssembly

from . import JointRobotProperties as Settings
from . import MassProperties, RobotItems
from .UtilsRobot import RobotError, sanitizeName, uniqueName

COUPLINGS = ("Gears", "Belt", "RackPinion", "Screw")
DEFAULT_TRAVEL = 1000.0  # mm: recorrido si una corredera no tiene límites
SLIDING_FRICTION = 0.1  # por encima, un apoyo sin motor frena al robot
DUMMY_MASS = 1e-3  # kg
DUMMY_INERTIA = 1.0  # kg*mm^2


class Leaf:
    """Sólido final del ensamblaje, con su ruta completa desde él."""

    def __init__(self, obj, subname, shape):
        self.obj = obj
        self.subname = subname
        self.shape = shape  # en el marco del ensamblaje
        self.density, self.material, self.hasMaterial = MassProperties.densityOf(obj)
        self.color = (0.7, 0.7, 0.7, 1.0)


class Component:
    """Pieza que el solver de Assembly mueve como un todo."""

    def __init__(self, obj, subname):
        self.obj = obj
        self.subname = subname
        self.leaves = []


class Link:
    def __init__(self, name, components):
        self.name = name
        self.components = components
        self.frame = App.Placement()
        self.mass = None  # MassData en el marco del ensamblaje
<<<<<<< HEAD
        self.extraMasses = []  # MassData en el marco del ensamblaje
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        self.parentJoint = None
        self.dummy = False

    @property
    def leaves(self):
        return [leaf for c in self.components for leaf in c.leaves]

    @property
    def friction(self):
        """Fricción propia (todas las piezas de un eslabón comparten la misma) o None."""
        return RobotItems.contactFriction(self.components[0].obj) if self.components else None

<<<<<<< HEAD
    def measure(self, function):
        """Masa total. `function(sólidos)` da la de las piezas según su material."""
        weighed = [c for c in self.components if RobotItems.realMass(c.obj) is not None]
        plain = [leaf for c in self.components if c not in weighed for leaf in c.leaves]
        parts = [function(plain)] if plain else []
        for component in weighed:
            data = function(component.leaves)
            if data is not None:
                parts.append(data.scaled(RobotItems.realMass(component.obj) / 1000.0))
        return MassProperties.combine(parts + self.extraMasses)

    def quickMass(self):
        """Masa calculada solo con la geometría, sin abrir Std_MassProperties."""
        return self.measure(
            lambda leaves: MassProperties.computeFromShapes(
                [(leaf.shape, leaf.density) for leaf in leaves]
            )
        )

=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    def localMass(self):
        """Propiedades de masa en el marco del eslabón."""
        if self.dummy:
            i = DUMMY_INERTIA
            inertia = [[i, 0.0, 0.0], [0.0, i, 0.0], [0.0, 0.0, i]]
            return MassProperties.MassData(DUMMY_MASS, App.Vector(), inertia, 0.0, "auxiliar")
        return self.mass.inFrame(self.frame) if self.mass else None


class Joint:
    """Articulación ya resuelta. `kind` es fixed, revolute, continuous o prismatic."""

    def __init__(self, name, kind, parent, child, frame, axis=None, source=None):
        self.name = name
        self.kind = kind
        self.parent = parent
        self.child = child
        self.frame = frame
        self.axis = axis or App.Vector(0, 0, 1)
        self.source = source
        self.lower = None  # rad o mm
        self.upper = None
        self.settings = Settings.read(source) if source is not None else None
        self.mimic = None  # (Joint, multiplicador en rad o mm por unidad del maestro)

    @property
    def movable(self):
        return self.kind != "fixed"

    @property
    def linear(self):
        return self.kind == "prismatic"

    def worldAxis(self):
        return self.frame.Rotation.multVec(self.axis)


class Frame:
    """Marco de referencia o sensor: un eslabón sin masa fijo a otro."""

    def __init__(self, name, kind, link, placement, item):
        self.name = name
        self.kind = kind
        self.link = link
        self.placement = placement  # en el marco del ensamblaje
        self.item = item

    @property
    def isSensor(self):
<<<<<<< HEAD
        return self.kind in RobotItems.SENSORS
=======
        return self.kind != RobotItems.FRAME
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e

    @property
    def hasOpticalFrame(self):
        return self.kind in (RobotItems.CAMERA, RobotItems.DEPTH_CAMERA)

    @property
    def opticalName(self):
        return self.name + "_optical_frame"


class Drive:
    """Tracción diferencial ya medida. Longitudes en mm."""

    def __init__(self, item, left, right):
        self.item = item
        self.left = left
        self.right = right
        self.radius = 0.0
        self.separation = 0.0
<<<<<<< HEAD
        self.turnCorrection = getattr(item, "TurnCorrection", 1.0) or 1.0
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        self.footprint = App.Placement()  # suelo bajo el eje, X hacia delante e Y a la izquierda
        self.maxLinear = item.MaxLinearVelocity
        self.maxAngular = item.MaxAngularVelocity
        self.wheels = {}  # eslabón -> Placement del cilindro (Z = eje), radio y ancho

    @property
    def joints(self):
        return self.left + self.right


class RobotModel:
    def __init__(self, assembly, name):
        self.assembly = assembly
        self.name = name
        self.links = []
        self.joints = []
        self.base = None
        self.frames = []
        self.drive = None
        self.linkNames = set()
        self.messages = []  # (nivel, texto) con nivel: error, aviso o info

    def log(self, level, text):
        if (level, text) not in self.messages:
            self.messages.append((level, text))

    @property
    def errors(self):
        return [text for level, text in self.messages if level == "error"]

    def movableJoints(self):
        return [j for j in self.joints if j.movable]

    def computeMasses(self, progress=None):
        """Calcula las propiedades de masa de todos los eslabones con Std_MassProperties."""
        real = [link for link in self.links if not link.dummy]
        for index, link in enumerate(real):
            if progress and not progress(index, len(real), link.name):
                raise RobotError("Operación cancelada.")

            def log(level, text, name=link.name):
                self.log(level, f"Eslabón «{name}»: {text}")

<<<<<<< HEAD
            link.mass = link.measure(
                lambda leaves, log=log: MassProperties.measureLeaves(self.assembly, leaves, log)
            )
=======
            link.mass = MassProperties.measureLeaves(self.assembly, link.leaves, log)
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
            if link.mass is None:
                self.log("error", f"El eslabón «{link.name}» no tiene masa.")
        if progress:
            progress(len(real), len(real), "")


# ---------------------------------------------------------------------------------------------
# Lectura de componentes y sólidos


def _isSuppressed(obj):
    return bool(getattr(obj, "Suppressed", False))


def _findComponents(container, prefix):
    """Componentes móviles y grupos de uniones que hay dentro de un ensamblaje."""
    components, jointGroups = [], []
    for obj in container.Group:
        sub = prefix + obj.Name + "."
        if obj.isDerivedFrom("Assembly::JointGroup"):
            jointGroups.append(obj)
        elif _isSuppressed(obj):
            continue
        elif obj.isDerivedFrom("Assembly::AssemblyLink") and not getattr(obj, "Rigid", True):
            inner, innerJoints = _findComponents(obj, sub)
            components += inner
            jointGroups += innerJoints
        elif UtilsAssembly.isLinkGroup(obj):
            for element in obj.ElementList:
                if not _isSuppressed(element):
                    components.append(Component(element, sub + element.Name + "."))
        elif obj.TypeId == "App::DocumentObjectGroup":
            inner, innerJoints = _findComponents(obj, prefix)
            components += inner
            jointGroups += innerJoints
        elif obj.isDerivedFrom("App::GeoFeature") or UtilsAssembly.isLink(obj):
            components.append(Component(obj, sub))
    return components, jointGroups


def _resolve(obj):
    seen = set()
    while obj is not None and obj not in seen:
        seen.add(obj)
        linked = obj.getLinkedObject(False) if hasattr(obj, "getLinkedObject") else obj
        if linked is None or linked is obj:
            return obj
        obj = linked
    return obj


def _consumed(obj, siblings):
    """True si otra operación del mismo contenedor ya incluye esta pieza (p. ej. un corte)."""
    return any(
        user in siblings and user.isDerivedFrom("Part::Feature") and obj in user.OutList
        for user in obj.InList
    )


def _findLeaves(obj, subname, out):
    target = _resolve(obj)
    if target is None:
        return
    if hasattr(obj, "ElementCount") and obj.ElementCount > 0:
        elements = obj.ElementList
        for index in range(obj.ElementCount):
            if elements:
                if not _isSuppressed(elements[index]):
                    _findLeaves(target, subname + elements[index].Name + ".", out)
            else:
                _findLeaves(target, f"{subname}{index}.", out)
        return
    if target.isDerivedFrom("Part::Feature"):
        out.append((target, subname))
        return
    children = getattr(target, "Group", None)
    if children and not target.isDerivedFrom("Assembly::JointGroup"):
        for child in children:
            if child.isDerivedFrom("App::GeoFeature") or hasattr(child, "Group"):
                if _isSuppressed(child) or _consumed(child, children):
                    continue
                _findLeaves(child, subname + child.Name + ".", out)
            elif UtilsAssembly.isLink(child):
                _findLeaves(child, subname + child.Name + ".", out)


def _leafColor(leaf, component):
    view = getattr(leaf.obj, "ViewObject", None)
    override = getattr(component.obj, "ViewObject", None)
    if override is not None and getattr(override, "OverrideMaterial", False):
        material = override.ShapeMaterial
        color, transparency = material.DiffuseColor, material.Transparency
    elif view is not None and getattr(view, "ShapeAppearance", None):
        material = view.ShapeAppearance[0]
        color, transparency = material.DiffuseColor, material.Transparency
    else:
        return leaf.color
    return tuple(round(c, 3) for c in color[:3]) + (round(1.0 - transparency, 3),)


def _loadLeaves(model, component):
    assembly = model.assembly
    toLocal = assembly.Placement.inverse()
    found = []
    _findLeaves(component.obj, component.subname, found)
    for obj, subname in found:
        shape = Part.getShape(assembly, subname, needSubElement=False, transform=True)
        if shape.isNull() or not shape.Solids:
            if not shape.isNull() and shape.Faces:
                model.log("aviso", f"«{obj.Label}» no es un sólido y no se exporta.")
            continue
        shape = shape.copy()
        shape.Placement = toLocal * shape.Placement
        leaf = Leaf(obj, subname, shape)
        leaf.color = _leafColor(leaf, component)
<<<<<<< HEAD
        if not leaf.hasMaterial and RobotItems.realMass(component.obj) is None:
=======
        if not leaf.hasMaterial:
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
            model.log(
                "aviso", f"«{obj.Label}» no tiene material con densidad: se usan 1000 kg/m³."
            )
        component.leaves.append(leaf)


# ---------------------------------------------------------------------------------------------
# Lectura de uniones


class _Edge:
    """Unión de Assembly entre dos componentes, con sus dos sistemas de coordenadas."""

    def __init__(self, joint, comp1, comp2, plc1, plc2):
        self.joint = joint
        self.comp1 = comp1
        self.comp2 = comp2
        self.plc1 = plc1
        self.plc2 = plc2


def _readEdge(joint, byObject, toLocal):
    placements, components = [], []
    for index in ("1", "2"):
        ref = getattr(joint, "Reference" + index, None)
        if not UtilsAssembly.isRefValid(ref, 1):
            return None
        component = byObject.get(ref[0])
        if component is None:
            return None
        components.append(component)
        plc = UtilsAssembly.getJcsGlobalPlc(getattr(joint, "Placement" + index), ref)
        placements.append(toLocal * plc)
    return _Edge(joint, *components, *placements)


class _Clusters:
    """Conjuntos disjuntos: agrupa componentes unidos rígidamente."""

    def __init__(self, items):
        self.parent = {item: item for item in items}

    def find(self, item):
        while self.parent[item] is not item:
            item = self.parent[item]
        return item

    def join(self, a, b):
        self.parent[self.find(b)] = self.find(a)


def _loadComponents(model):
    components, groups = _findComponents(model.assembly, "")
    for component in components:
        _loadLeaves(model, component)
    return [c for c in components if c.leaves], groups


def solidComponents(assembly):
    """Componentes del ensamblaje que contienen algún sólido."""
    return _loadComponents(RobotModel(assembly, "robot"))[0]


def buildRobot(assembly, name=None, mergeRigid=True, baseObject=None):
    """Lee el ensamblaje y devuelve un RobotModel (sin las masas, ver computeMasses)."""
    model = RobotModel(assembly, sanitizeName(name or assembly.Label, "robot"))
    components, groups = _loadComponents(model)
    if not components:
        model.log("error", "El ensamblaje no contiene piezas sólidas.")
        return model

    byObject = {c.obj: c for c in components}
    toLocal = assembly.getGlobalPlacement().inverse()
    grounded, rigidPairs, edges, couplings = [], [], [], []

    for joint in [j for g in groups for j in g.Group]:
        if _isSuppressed(joint):
            continue
        if hasattr(joint, "ObjectToGround"):
            if joint.ObjectToGround in byObject:
                grounded.append(byObject[joint.ObjectToGround])
        elif hasattr(joint, "ObjectsToRigidGroup"):
            members = [byObject[o] for o in joint.ObjectsToRigidGroup if o in byObject]
            # Las piezas con fricción propia van en su eslabón: que no hagan de centro del grupo.
            members.sort(key=lambda c: RobotItems.contactFriction(c.obj) is not None)
            rigidPairs += [(members[0], m, joint.Label) for m in members[1:]]
        elif hasattr(joint, "JointType"):
            edge = _readEdge(joint, byObject, toLocal)
            if edge is None:
                model.log("aviso", f"La unión «{joint.Label}» está incompleta y se ignora.")
            elif edge.comp1 is edge.comp2:
                continue
            elif joint.JointType == "Fixed":
                rigidPairs.append((edge.comp1, edge.comp2, joint.Label))
            elif joint.JointType in Settings.MOVABLE:
                edges.append(edge)
            elif joint.JointType in COUPLINGS:
                couplings.append(edge)
            else:
                model.log(
                    "aviso",
                    f"La unión «{joint.Label}» ({joint.JointType}) no tiene equivalente en URDF "
                    "y se ignora.",
                )

    if baseObject is not None and baseObject in byObject:
        base = byObject[baseObject]
    elif grounded:
        base = grounded[0]
    else:
        base = components[0]
        model.log(
            "aviso", f"No hay ninguna pieza fija a tierra: se usa «{base.obj.Label}» como base."
        )
    for other in grounded:
        if other is not base:
            rigidPairs.append((base, other, other.obj.Label + " fija"))

    _buildTree(model, components, base, rigidPairs, edges, mergeRigid)
    _applyCouplings(model, couplings)
    _readDrive(model)
    _readFrames(model)
    return model


def _buildTree(model, components, base, rigidPairs, edges, mergeRigid):
    clusters = _Clusters(components)
    if mergeRigid:
        fixed = []
        for a, b, label in rigidPairs:
            # Una pieza con otra fricción necesita su propio eslabón para conservarla.
            same = RobotItems.contactFriction(a.obj) == RobotItems.contactFriction(b.obj)
            if same:
                clusters.join(a, b)
            else:
                fixed.append((a, b, label))
    else:
        fixed = rigidPairs

    members = {}
    for component in components:
        members.setdefault(clusters.find(component), []).append(component)
    baseKey = clusters.find(base)

    usedLinks, usedJoints = model.linkNames, set()
    usedLinks.add("world")
    if RobotItems.findDrive(model.assembly) is not None:
        usedLinks.add("base_footprint")
    linkOf = {}

    def makeLink(key, frame, name=None):
        group = members[key]
        # Da nombre al eslabón la pieza más pesada, para que no lo haga un tornillo.
        main = max(group, key=lambda c: sum(leaf.shape.Volume * leaf.density for leaf in c.leaves))
        link = Link(uniqueName(name or main.obj.Label, usedLinks, "link"), group)
        link.frame = frame
        linkOf[key] = link
        model.links.append(link)
        return link

    # Se reserva base_link para la base, como es habitual en ROS.
    model.base = makeLink(baseKey, App.Placement(), "base_link")

    neighbours = {}
    for edge in edges:
        a, b = clusters.find(edge.comp1), clusters.find(edge.comp2)
        if a is b:
            model.log(
                "aviso",
                f"La unión «{edge.joint.Label}» une piezas del mismo eslabón y se ignora.",
            )
            continue
        neighbours.setdefault(a, []).append((b, edge, False))
        neighbours.setdefault(b, []).append((a, edge, True))
    for a, b, label in fixed:
        a, b = clusters.find(a), clusters.find(b)
        if a is b:
            continue
        neighbours.setdefault(a, []).append((b, label, False))
        neighbours.setdefault(b, []).append((a, label, True))

    usedEdges = set()
    usedPairs = set()

    def expand(start):
        queue = [start]
        while queue:
            key = queue.pop(0)
            for other, edge, reverse in neighbours.get(key, []):
                if id(edge) in usedEdges and isinstance(edge, _Edge):
                    continue
                if isinstance(edge, str):
                    pair = (frozenset((id(key), id(other))), edge)
                    if pair in usedPairs:
                        continue
                    usedPairs.add(pair)
                    if other in linkOf:
                        continue
                    child = makeLink(other, other.leaves[0].shape.Placement.copy())
                    child.frame = linkOf[key].frame.copy()
                    _addFixed(model, linkOf[key], child, edge, usedJoints)
                else:
                    usedEdges.add(id(edge))
                    if other in linkOf:
                        model.log(
                            "aviso",
                            f"La unión «{edge.joint.Label}» cierra un lazo. URDF solo admite "
                            "árboles, así que no se exporta.",
                        )
                        continue
                    child = makeLink(other, edge.plc1)
                    _addMovable(model, linkOf[key], child, edge, reverse, usedJoints, usedLinks)
                queue.append(other)

    expand(baseKey)
    for key in list(members):
        if key in linkOf:
            continue
        link = makeLink(key, App.Placement())
        model.log(
            "aviso",
            f"«{link.name}» no está conectado a la base mediante uniones: se exporta fijo a ella.",
        )
        _addFixed(model, model.base, link, link.name, usedJoints)
        expand(key)


def _addFixed(model, parent, child, label, used):
    if not label.lower().endswith("joint"):
        label += "_joint"
    joint = Joint(uniqueName(label, used, "joint"), "fixed", parent, child, child.frame)
    child.parentJoint = joint
    model.joints.append(joint)
    return joint


def _relativeLimits(joint, linear, current):
    low, high = Settings.limits(joint, linear)
    low = None if low is None else low - current
    high = None if high is None else high - current
    return low, high


def _addMovable(model, parent, child, edge, reverse, usedJoints, usedLinks):
    """Añade una unión móvil.

    El movimiento de Assembly es el del conector 2 respecto al 1 según el eje Z del 1. Si el hijo
    es el conector 1, se invierte el eje para conservar el signo y los límites.
    """
    source = edge.joint
    frame = edge.plc1
    sign = -1.0 if reverse else 1.0
    axis = App.Vector(0, 0, sign)
    relative = edge.plc1.inverse() * edge.plc2
    xAxis = relative.Rotation.multVec(App.Vector(1, 0, 0))
    angle = math.atan2(xAxis.y, xAxis.x)
    label = source.Label
    kind = source.JointType

    def add(suffix, kind, a, b, direction):
        name = uniqueName(label + suffix, usedJoints, "joint")
        joint = Joint(name, kind, a, b, frame, direction, source)
        b.parentJoint = joint
        model.joints.append(joint)
        return joint

    def dummy(suffix):
        link = Link(uniqueName(label + suffix, usedLinks, "link"), [])
        link.dummy = True
        link.frame = frame
        model.links.insert(model.links.index(child), link)
        return link

    def setAngle(joint):
        low, high = _relativeLimits(source, False, angle)
        if low is None and high is None:
            joint.kind = "continuous"
            return
        if low is None or high is None:
            model.log(
                "aviso", f"«{source.Label}» solo tiene un límite de giro: el otro queda a 360°."
            )
            low = high - 2 * math.pi if low is None else low
            high = low + 2 * math.pi if high is None else high
        _setLimits(model, joint, low, high)

    def setLength(joint):
        low, high = _relativeLimits(source, True, relative.Base.z)
        if low is None or high is None:
            model.log(
                "aviso",
                f"«{source.Label}» no tiene los dos límites de recorrido: se usan "
                f"±{DEFAULT_TRAVEL:g} mm donde faltan.",
            )
            low = -DEFAULT_TRAVEL if low is None else low
            high = DEFAULT_TRAVEL if high is None else high
        _setLimits(model, joint, low, high)

    if kind == "Revolute":
        setAngle(add("", "revolute", parent, child, axis))
    elif kind == "Slider":
        setLength(add("", "prismatic", parent, child, axis))
    elif kind == "Cylindrical":
        middle = dummy("_carriage")
        setLength(add("_slide", "prismatic", parent, middle, axis))
        setAngle(add("_turn", "revolute", middle, child, axis))
        model.joints[-2].settings.effort *= 10.0
        model.log("info", f"«{source.Label}» se exporta como corredera más giro.")
    else:  # Ball
        a, b = dummy("_x"), dummy("_y")
        add("_rx", "continuous", parent, a, App.Vector(1, 0, 0))
        add("_ry", "continuous", a, b, App.Vector(0, 1, 0))
        add("_rz", "continuous", b, child, App.Vector(0, 0, 1))
        model.log("info", f"«{source.Label}» (rótula) se exporta como tres giros.")


def _setLimits(model, joint, low, high):
    if low > high:
        model.log("error", f"Los límites de «{joint.source.Label}» están invertidos.")
        low, high = high, low
    if low > 1e-6 or high < -1e-6:
        model.log(
            "aviso", f"«{joint.source.Label}» está ahora mismo fuera de sus límites."
        )
    joint.lower, joint.upper = low, high


# ---------------------------------------------------------------------------------------------
# Tracción, marcos y sensores


<<<<<<< HEAD
def rigidLeaves(model, link):
=======
def _rigidLeaves(model, link):
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    """Sólidos de un eslabón y de los que van fijos a él."""
    leaves = list(link.leaves)
    for joint in model.joints:
        if joint.parent is link and not joint.movable:
<<<<<<< HEAD
            leaves += rigidLeaves(model, joint.child)
=======
            leaves += _rigidLeaves(model, joint.child)
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    return leaves


def _measureWheel(model, joint):
    """(posición del cilindro que envuelve la rueda con Z en su eje, radio, ancho)."""
    axis = App.Placement(
        joint.frame.Base, App.Rotation(App.Vector(0, 0, 1), joint.worldAxis())
    )
    box = App.BoundBox()
<<<<<<< HEAD
    for leaf in rigidLeaves(model, joint.child):
=======
    for leaf in _rigidLeaves(model, joint.child):
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        shape = leaf.shape.copy()
        shape.Placement = axis.inverse() * shape.Placement
        box.add(shape.optimalBoundingBox(False))
    radius = max(abs(v) for v in (box.XMin, box.XMax, box.YMin, box.YMax))
    return axis * App.Placement(App.Vector(0, 0, box.Center.z), App.Rotation()), radius, box.ZLength


<<<<<<< HEAD
def average(vectors):
=======
def _average(vectors):
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    total = App.Vector()
    for vector in vectors:
        total += vector
    return total * (1.0 / len(vectors))


def _readDrive(model):
    item = RobotItems.findDrive(model.assembly)
    if item is None:
        return
    bySource = {j.source: j for j in model.joints if j.source is not None}
    sides = []
    for wheels in (item.LeftWheels, item.RightWheels):
        side = []
        for source in wheels:
            joint = bySource.get(source)
            if joint is None or joint.kind not in ("revolute", "continuous") or joint.mimic:
                model.log("error", f"«{source.Label}» no puede ser rueda motriz: tiene que ser una "
                          "unión de giro exportada y que no siga a otra.")  # fmt: skip
                return
            side.append(joint)
        sides.append(side)
    if not all(sides):
        model.log("error", "La tracción diferencial necesita al menos una rueda en cada lado.")
        return
    if set(sides[0]) & set(sides[1]):
        model.log("error", "Una misma rueda está en los dos lados de la tracción.")
        return

    drive = Drive(item, *sides)
    measures = {joint: _measureWheel(model, joint) for joint in drive.joints}
<<<<<<< HEAD
    centers = [average([measures[j][0].Base for j in side]) for side in sides]
=======
    centers = [_average([measures[j][0].Base for j in side]) for side in sides]
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    up = App.Vector(0, 0, 1)
    left = centers[0] - centers[1]
    left.z = 0.0
    if left.Length < 1e-3:
        model.log("error", "Las ruedas izquierda y derecha están en el mismo sitio.")
        return
    left.normalize()

    for joint in drive.joints:
        direction = joint.worldAxis().dot(left)
        if abs(direction) < 0.98:
            model.log("error", f"El eje de la rueda «{joint.source.Label}» no apunta de un lado al "
                      "otro. El eje Z del ensamblaje tiene que ser la vertical.")  # fmt: skip
            return
        if joint.lower is not None:
            model.log("aviso", f"Se ignoran los límites de la rueda «{joint.source.Label}».")
        joint.kind, joint.lower, joint.upper = "continuous", None, None
        if direction < 0:
            # Giro positivo = avance en todas las ruedas, como pide diff_drive_controller.
            joint.axis = joint.axis * -1.0
            for other in model.joints:
                if other.mimic and other.mimic[0] is joint:
                    other.mimic = (joint, -other.mimic[1])
        joint.settings.actuated = True
        joint.settings.interface = "velocity"

    radii = [measures[j][1] for j in drive.joints]
    if max(radii) > min(radii) * 1.01:
        model.log("aviso", "Las ruedas motrices no tienen todas el mismo radio: se usa la media.")
    drive.radius = item.WheelRadius.Value or sum(radii) / len(radii)
    drive.separation = item.WheelSeparation.Value or (centers[0] - centers[1]).dot(left)
    for joint in drive.joints:
        drive.wheels[joint.child] = measures[joint]

    floor = min(measures[j][0].Base.z - measures[j][1] for j in drive.joints)
    middle = (centers[0] + centers[1]) * 0.5
    drive.footprint = App.Placement(
        App.Vector(middle.x, middle.y, floor), App.Rotation(left.cross(up), left, up, "ZXY")
    )
    for link in model.links:
        for leaf in link.leaves:
            height = leaf.shape.BoundBox.ZMin - floor
            if link in drive.wheels or height > 1.0:
                continue
            if height < -0.5:
                model.log("aviso", f"«{leaf.obj.Label}» queda por debajo de las ruedas motrices.")
            if link.friction is None or link.friction > SLIDING_FRICTION:
                model.log("aviso", f"«{leaf.obj.Label}» se apoya en el suelo y frenará al robot. "
                          "Ponle 0.01 en Fricción de piezas.")  # fmt: skip

    reachable = min(j.settings.velocity for j in drive.joints) * drive.radius / 1000.0
    if drive.maxLinear > reachable * 1.001:
        model.log(
            "aviso",
            f"Las ruedas solo permiten {reachable:.3g} m/s: el avance se limita a ese valor. "
            "Sube su velocidad en Propiedades de articulaciones si el motor puede más.",
        )
        drive.maxLinear = reachable
    model.drive = drive


def _readFrames(model):
    owner = {c.obj: link for link in model.links for c in link.components}
    topics = {}
    for item in RobotItems.frames(model.assembly):
        link = owner.get(item.Component)
        if link is None:
            model.log("aviso", f"«{item.Label}» no está sujeto a ninguna pieza y no se exporta.")
            continue
        placement = RobotItems.componentPlacement(model.assembly, item.Component)
<<<<<<< HEAD
        if item.RobotItem == RobotItems.MASS:
            if item.Mass <= 0:
                model.log("error", f"«{item.Label}»: la masa tiene que ser mayor que cero.")
                continue
            size = [getattr(item, "Size" + axis).Value for axis in "XYZ"]
            link.extraMasses.append(
                MassProperties.boxMass(item.Mass / 1000.0, size, placement * item.LocalPlacement)
            )
            continue
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        frame = Frame(
            uniqueName(item.Label, model.linkNames, "frame"),
            item.RobotItem,
            link,
            placement * item.LocalPlacement,
            item,
        )
        if frame.hasOpticalFrame:
            model.linkNames.add(frame.opticalName)
        if frame.isSensor:
            topic = item.Topic.strip("/ ")
            if not re.fullmatch(r"[A-Za-z_]\w*(/[A-Za-z_]\w*)*", topic, re.ASCII):
                model.log("error", f"El tópico «{item.Topic}» de «{item.Label}» no es válido.")
            elif topic in topics:
                model.log("error", f"«{item.Label}» y «{topics[topic]}» usan el mismo tópico.")
            topics[topic] = item.Label
            if item.UpdateRate <= 0:
                model.log("error", f"«{item.Label}»: la frecuencia tiene que ser mayor que cero.")
            if hasattr(item, "MinRange") and item.MinRange.Value >= item.MaxRange.Value:
                model.log("error", f"«{item.Label}»: la distancia mínima supera a la máxima.")
        model.frames.append(frame)


# ---------------------------------------------------------------------------------------------
# Acoples (engranajes, correas, cremallera y husillo)


def _drivingJoint(model, component, linear):
    for link in model.links:
        if component in link.components:
            joint = link.parentJoint
            if joint is not None and joint.movable and joint.linear == linear:
                return joint
    return None


def _applyCouplings(model, couplings):
    for edge in couplings:
        source = edge.joint
        kind = source.JointType
        z = edge.plc1.Rotation.multVec(App.Vector(0, 0, 1))
        z2 = edge.plc2.Rotation.multVec(App.Vector(0, 0, 1))

        if kind in ("Gears", "Belt"):
            first = _drivingJoint(model, edge.comp1, False)
            second = _drivingJoint(model, edge.comp2, False)
        else:
            first = _drivingJoint(model, edge.comp1, False)
            second = _drivingJoint(model, edge.comp2, True)
            if first is None or second is None:
                first = _drivingJoint(model, edge.comp2, False)
                second = _drivingJoint(model, edge.comp1, True)
                z, z2 = z2, z

        multiplier = None
        if first is not None and second is not None and first is not second:
            multiplier = _couplingRatio(source, first, second, z, z2)
        if multiplier is None:
            model.log(
                "aviso",
                f"El acople «{source.Label}» necesita que cada pieza tenga su propia unión de "
                "giro o corredera: se ignora.",
            )
            continue
        if second.mimic is not None:
            first, second, multiplier = second, first, 1.0 / multiplier
        master, seen = first, set()
        while master is not None and master is not second and master not in seen:
            seen.add(master)
            master = master.mimic[0] if master.mimic else None
        if second.mimic is not None or master is second:
            model.log("aviso", f"El acople «{source.Label}» es redundante y se ignora.")
            continue
        # URDF no garantiza cadenas de mimic: se apunta siempre al primer maestro.
        while first.mimic is not None:
            first, factor = first.mimic
            multiplier *= factor
        second.mimic = (first, multiplier)


def _couplingRatio(source, first, second, z, z2):
    """Movimiento de `second` por unidad de movimiento de `first` (rad y mm).

    `z` y `z2` son los ejes Z de los conectores del acople en cada pieza. Los signos son los que
    aplica el solver de Assembly; tests/TestRobotModel.py los comprueba moviéndolo.
    """
    kind = source.JointType
    w1 = first.worldAxis().dot(z)
    if kind == "Screw":
        w2 = second.worldAxis().dot(z)  # el paso se mide a lo largo de un único eje
    else:
        w2 = second.worldAxis().dot(z2)
    if abs(w1) < 0.99 or abs(w2) < 0.99:
        return None

    distance = source.Distance.Value
    if kind in ("Gears", "Belt"):
        if abs(distance) < 1e-9 or abs(source.Distance2.Value) < 1e-9:
            return None
        ratio = distance * w1 / (source.Distance2.Value * w2)
        return -ratio if kind == "Gears" else ratio
    if abs(distance) < 1e-9:
        return None
    if kind == "RackPinion":
        return distance * w1 / w2
    return -distance / (2 * math.pi) * w1 / w2
