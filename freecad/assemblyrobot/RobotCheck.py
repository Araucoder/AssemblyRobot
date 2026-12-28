# SPDX-License-Identifier: LGPL-2.1-or-later
"""Revisa un ensamblaje antes de exportarlo y propone correcciones.

`checkRobot` devuelve una lista de Issue. Los que se pueden arreglar solos traen una función `fix`,
que cambia el documento: quien la llame se encarga de abrir la transacción de deshacer.
"""

import math

import FreeCAD as App

from . import ExportURDF, RobotItems, RobotModel
from . import JointRobotProperties as Settings
from .UtilsRobot import RobotError

SUPPORT_FRICTION = 0.01
MAX_SUPPORT_TILT = 6.0  # grados: si cae más hasta tocar el suelo, no hay ningún apoyo
VISIBLE_TILT = 1.0
NO_MATERIAL = "no tiene material con densidad"
UP = App.Vector(0, 0, 1)


class Issue:
    def __init__(self, title, detail, fix=None):
        self.title = title
        self.detail = detail
        self.fix = fix


class _Wheel:
    def __init__(self, joint, center, axis, radius):
        self.joint = joint
        self.center = center
        self.axis = axis
        self.radius = radius


class _Stance:
    """Cómo se apoya el robot si el suelo queda en la dirección `down`."""

    def __init__(self, down, forward, middle, wheelLow):
        self.down = down
        self.forward = forward
        self.middle = middle  # centro del eje de las ruedas
        self.wheelLow = wheelLow
        self.sides = {}  # +1 delante, -1 detrás: (ángulo que cae, pieza, brazo, altura)

    @property
    def supportSide(self):
        return min(self.sides, key=lambda side: abs(self.sides[side][0])) if self.sides else None

    @property
    def tilt(self):
        return abs(self.sides[self.supportSide][0]) if self.sides else 90.0

    @property
    def _flat(self):
        """La misma pieza toca el suelo delante y detrás: es el chasis tumbado, no un apoyo."""
        parts = {component for angle, component, _, _ in self.sides.values() if angle < 1.0}
        return len(parts) == 1 and all(angle < 1.0 for angle, *_ in self.sides.values())

    @property
    def valid(self):
        if len(self.sides) == 2 and self._flat:
            return False
        return all(angle > -MAX_SUPPORT_TILT for angle, _, _, _ in self.sides.values())


# ---------------------------------------------------------------------------------------------
# Ruedas


def _asWheel(model, joint):
    """Datos de la rueda que mueve una unión de giro, o None si la pieza no es un disco."""
    if joint.kind not in ("revolute", "continuous") or joint.mimic or not joint.child.leaves:
        return None
    axis = App.Placement(
        joint.frame.Base, App.Rotation(App.Vector(0, 0, 1), joint.worldAxis())
    )
    box = ExportURDF.leavesBox(RobotModel.rigidLeaves(model, joint.child), axis)
    radius = max(box.XLength, box.YLength) / 2
    isRound = abs(box.XLength - box.YLength) < 0.04 * radius
    centered = math.hypot(box.Center.x, box.Center.y) < 0.03 * radius
    if not isRound or not centered or box.ZLength > 2 * radius:
        return None
    center = axis.multVec(App.Vector(0, 0, box.Center.z))
    return _Wheel(joint, center, joint.worldAxis(), radius)


def findWheels(model):
    """Ruedas motrices: las elegidas en la tracción o las que lo parecen, siempre en parejas."""
    wheels = [w for w in (_asWheel(model, j) for j in model.joints) if w is not None]
    if model.drive is not None:
        return [w for w in wheels if w.joint in model.drive.joints]
    result = []
    for i, a in enumerate(wheels):
        for b in wheels[i + 1 :]:
            line = b.center - a.center
            if a.joint.parent is not b.joint.parent or line.Length < a.radius * 0.5:
                continue
            line.normalize()
            sameSize = abs(a.radius - b.radius) < 0.02 * a.radius
            if sameSize and min(abs(line.dot(a.axis)), abs(line.dot(b.axis))) > 0.98:
                result += [w for w in (a, b) if w not in result]
    return result


def _axles(wheels, forward):
    """Posiciones distintas de los ejes a lo largo del avance."""
    found = []
    for wheel in wheels:
        x = wheel.center.dot(forward)
        if all(abs(x - other) > wheel.radius * 0.2 for other in found):
            found.append(x)
    return found


def _stance(model, wheels, points, down):
    axis = wheels[0].axis
    if abs(down.dot(axis)) > 0.1:
        return None
    forward = axis.cross(down)
    forward.normalize()
    middle = RobotModel.average([w.center for w in wheels])
    stance = _Stance(down, forward, middle, max(w.center.dot(down) + w.radius for w in wheels))
    for component, vertices in points:
        for vertex in vertices:
            arm = (vertex - middle).dot(forward)
            height = stance.wheelLow - vertex.dot(down)
            if abs(arm) < wheels[0].radius * 0.1:
                continue
            side = 1 if arm > 0 else -1
            angle = math.degrees(math.atan2(height, abs(arm)))
            if side not in stance.sides or angle < stance.sides[side][0]:
                stance.sides[side] = (angle, component, abs(arm), height)
    return stance


def _stances(model, wheels):
    moving = {link for w in wheels for link in [w.joint.child]}
    points = []
    for link in model.links:
        if link in moving:
            continue
        for component in link.components:
            vertices = []
            for leaf in component.leaves:
                size = leaf.shape.BoundBox.DiagonalLength
                vertices += leaf.shape.tessellate(max(size / 200, 0.05))[0]
            points.append((component, vertices))
    directions = [App.Vector(*v) for v in (
        (0, 0, -1), (0, 0, 1), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0),
    )]  # fmt: skip
    found = [_stance(model, wheels, points, d) for d in directions]
    return found[0], [s for s in found if s is not None]


# ---------------------------------------------------------------------------------------------
# Correcciones


def _settle(assembly):
    assembly.Document.recompute()
    if assembly.solve() != 0:
        raise RobotError("El ensamblaje no se ha podido resolver después del cambio.")
    assembly.Document.recompute()


def _rotationFix(model, stance):
    """Gira todas las piezas a la vez. None si alguna está dentro de un subensamblaje."""
    assembly = model.assembly
    components = [c.obj for link in model.links for c in link.components]
    if any(obj.getParentGeoFeatureGroup() is not assembly for obj in components):
        return None
    if stance.down.z > 0.9:
        rotation = App.Rotation(stance.forward, 180)
    else:
        rotation = App.Rotation(stance.down, App.Vector(0, 0, -1))
    turn = App.Placement(App.Vector(), rotation)

    def fix():
        for obj in components:
            obj.Placement = turn * obj.Placement
        drive = RobotItems.findDrive(assembly)
        if drive is not None and stance.down.z > 0.9:
            # Al ponerlo de pie, el lado izquierdo pasa a ser el derecho.
            drive.LeftWheels, drive.RightWheels = drive.RightWheels, drive.LeftWheels
        _settle(assembly)

    return fix


def _casterFix(assembly, joint, leaf, component):
    def center():
        parts = {c.obj: c for c in RobotModel.solidComponents(assembly)}
        return parts[component.obj].leaves[0].shape.CenterOfMass

    def fix():
        before = center()
        tolerance = ExportURDF.sphereRadius(leaf.shape) * 0.5
        joint.JointType = "Fixed"
        _settle(assembly)
        if (center() - before).Length > tolerance:
            # El solver la puede dejar al otro lado de la cara.
            joint.Proxy.flipOnePart(joint)
            _settle(assembly)
        if (center() - before).Length > tolerance:
            raise RobotError(f"La unión fija mueve «{component.obj.Label}» de sitio: cámbiala a mano.")
        RobotItems.setContactFriction(component.obj, SUPPORT_FRICTION)

    return fix


def _checkCasters(model):
    issues = []
    bySource = {}
    for joint in model.joints:
        if joint.source is not None and joint.source.JointType == "Ball":
            bySource[joint.source] = joint.child  # el último de los tres giros lleva la pieza
    for source, link in bySource.items():
        if len(link.leaves) != 1 or not ExportURDF.sphereRadius(link.leaves[0].shape):
            continue
        component = link.components[0]
        issues.append(
            Issue(
                f"«{component.obj.Label}» está unida con una rótula",
                "Se exportaría como tres giros sueltos, que en Gazebo dan problemas. Se cambia a "
                f"una unión fija con fricción {SUPPORT_FRICTION:g}, para que deslice.",
                _casterFix(model.assembly, source, link.leaves[0], component),
            )
        )
    return issues


# ---------------------------------------------------------------------------------------------
# Revisión


def _checkSupport(model, stance):
    issues = []
    side = stance.supportSide
    if side is None:
        return issues
    angle, component, arm, height = stance.sides[side]
    label = component.obj.Label
    if stance.tilt > MAX_SUPPORT_TILT:
        issues.append(
            Issue(
                "Falta un apoyo",
                f"Con dos ruedas el robot cae {stance.tilt:.0f}° hasta tocar el suelo con «{label}». "
                "Añade una rueda loca o una esfera de apoyo.",
            )
        )
        return issues

    friction = RobotItems.contactFriction(component.obj)
    if friction is None or friction > RobotModel.SLIDING_FRICTION:
        issues.append(
            Issue(
                f"«{label}» frena al robot",
                "Se apoya en el suelo con la fricción general. Se le pone "
                f"{SUPPORT_FRICTION:g} para que deslice.",
                lambda: RobotItems.setContactFriction(component.obj, SUPPORT_FRICTION),
            )
        )
    if stance.tilt > VISIBLE_TILT:
        verb = "Bájala" if height > 0 else "Súbela"
        issues.append(
            Issue(
                f"El robot queda inclinado {stance.tilt:.1f}°",
                f"«{label}» no está a la altura de las ruedas. {verb} {abs(height):.1f} mm para "
                "que quede nivelado.",
            )
        )
    other = stance.sides.get(-side)
    if other is None or abs(other[0]) > MAX_SUPPORT_TILT:
        masses = [link.quickMass() for link in model.links if not link.dummy]
        total = RobotModel.MassProperties.combine(masses)
        balance = (total.com - stance.middle).dot(stance.forward) * side
        if balance < 0.1 * arm:
            where = (
                f"está {-balance:.1f} mm al otro lado del eje de las ruedas"
                if balance < -0.05
                else f"cae casi sobre el eje de las ruedas ({balance:.1f} mm)"
            )
            issues.append(
                Issue(
                    "El robot puede volcar",
                    f"El centro de masas {where}. Acerca peso a «{label}», por ejemplo la batería. "
                    "Con «Añadir masa» puedes incluir lo que no está modelado.",
                )
            )
    return issues


def lidarFloorWarnings(model):
    """[(título, detalle)] de los LiDAR que, por ir inclinados, verán el suelo como un obstáculo.

    Un suelo que se mueve con el robot estropea el mapa y hace que Nav2 esquive paredes falsas.
    """
    wheels = findWheels(model)
    if len(wheels) < 2:
        return []
    stance, _ = _stances(model, wheels)
    if stance is None:
        return []
    lean = App.Rotation()
    several = len(_axles(wheels, stance.forward)) > 1
    if not several and stance.sides and stance.tilt <= MAX_SUPPORT_TILT:
        side = stance.supportSide
        # El robot baja por el lado del apoyo, girando sobre el eje de las ruedas.
        axis = UP.cross(stance.forward * float(side))
        lean = App.Rotation(axis, stance.sides[side][0])
    found = []
    for frame in model.frames:
        if frame.kind != RobotItems.LIDAR:
            continue
        normal = lean.multVec(frame.placement.Rotation.multVec(UP))
        slope = math.hypot(normal.x, normal.y)
        height = frame.placement.Base.z + stance.wheelLow
        if slope < 1e-3 or height / slope >= frame.item.MaxRange.Value:
            continue
        found.append(
            (
                f"«{frame.item.Label}» verá el suelo",
                f"Queda inclinado {math.degrees(math.asin(min(slope, 1.0))):.1f}° y a "
                f"{height:.0f} mm de altura, así que ve el suelo a {height / slope / 1000:.1f} m "
                "como si fuera una pared. El mapa y la navegación fallarán: nivela el robot o el "
                "sensor.",
            )
        )
    return found


def _driveIssue(model, wheels, stance):
    """Propone las ruedas motrices, con el apoyo detrás."""
    forward = stance.forward
    if stance.supportSide is not None and stance.tilt <= MAX_SUPPORT_TILT:
        forward = forward * -float(stance.supportSide)
    left = UP.cross(forward)
    sides = ([], [])
    for wheel in wheels:
        offset = (wheel.center - stance.middle).dot(left)
        sides[0 if offset > 0 else 1].append(wheel.joint.source)
    if not all(sides):
        return None

    def names(joints):
        return ", ".join(f"«{j.Label}»" for j in joints)

    return Issue(
        "Faltan las ruedas motrices",
        f"Se propone {names(sides[0])} a la izquierda y {names(sides[1])} a la derecha, con el "
        "apoyo detrás. Si avanza al revés, cambia los lados en «Tracción diferencial».",
        lambda: (
            RobotItems.createDrive(model.assembly, *sides),
            model.assembly.Document.recompute(),
        ),
    )


def _checkWheels(model):
    wheels = findWheels(model)
    if len(wheels) < 2:
        return []
    current, stances = _stances(model, wheels)
    best = min((s for s in stances if s.valid), key=lambda s: s.tilt, default=None)
    if best is None:
        return []
    several = len(_axles(wheels, best.forward)) > 1
    wrong = current is None or not current.valid
    if not wrong and not several:
        wrong = current.tilt > best.tilt + 3.0 and best.tilt <= MAX_SUPPORT_TILT
    if wrong and best is not current:
        fix = _rotationFix(model, best)
        detail = "La mesa toma el eje Z como la vertical. "
        detail += (
            "Se giran todas las piezas a la vez para que las ruedas queden abajo."
            if fix
            else "Gira el ensamblaje entero: contiene subensamblajes y no se puede hacer solo."
        )
        title = "boca abajo" if best.down.z > 0.9 else "tumbado"
        return [Issue(f"El robot está {title}", detail, fix)]
    if current is None:
        return []

    issues = [] if several else _checkSupport(model, current)
    if model.drive is None and RobotItems.findDrive(model.assembly) is None:
        issue = _driveIssue(model, wheels, current)
        if issue:
            issues.append(issue)
    slow = [w.joint.source.Label for w in wheels if not Settings.hasSettings(w.joint.source)]
    if slow:
        issues.append(
            Issue(
                "Falta la velocidad de los motores",
                f"{', '.join(slow)}: se usan 3.14 rad/s. Pon la real en «Propiedades de "
                "articulaciones».",
            )
        )
    return issues


def _checkArm(model):
    """Avisos para brazos: lo que necesita MoveIt para planificar."""
    wheels = model.drive.joints if model.drive else [w.joint for w in findWheels(model)]
    joints = [j for j in model.movableJoints() if j not in wheels and not j.mimic]
    joints = [j for j in joints if j.source is not None and j.source.JointType != "Ball"]
    issues = []
    free = [j.source.Label for j in joints if j.kind == "continuous"]
    if free:
        issues.append(
            Issue(
                "Hay giros sin límites",
                f"{', '.join(free)}: podrían dar vueltas sin fin. Si el mecanismo real tiene tope, "
                "activa los ángulos mínimo y máximo de la unión.",
            )
        )
    if len(joints) > 1 and not any(f.kind == RobotItems.FRAME for f in model.frames):
        issues.append(
            Issue(
                "El brazo no tiene punto de trabajo",
                "Selecciona la punta y usa «Añadir marco» con el nombre tool0. MoveIt lo usa como "
                "extremo del brazo.",
            )
        )
    return issues


def checkRobot(assembly):
    """Problemas del ensamblaje, primero los que hay que resolver antes."""
    model = RobotModel.buildRobot(assembly)
    issues = [Issue("No se puede exportar", text) for text in model.errors]
    if not model.links:
        return issues
    issues += _checkCasters(model)
    issues += _checkWheels(model)
    issues += [Issue(*texts) for texts in lidarFloorWarnings(model)]
    issues += _checkArm(model)
    covered = (NO_MATERIAL, "frenará", "(rótula)", "por debajo de las ruedas")
    noMaterial = [text.split("»")[0][1:] for _, text in model.messages if NO_MATERIAL in text]
    if noMaterial:
        issues.append(
            Issue(
                "Hay piezas sin material",
                f"{', '.join(noMaterial)}: se usan 1000 kg/m³. Asígnales un material o escribe su "
                "peso en «Masa y contacto de piezas».",
            )
        )
    for level, text in model.messages:
        if level == "aviso" and not any(part in text for part in covered):
            issues.append(Issue("Aviso", text))
    return issues
