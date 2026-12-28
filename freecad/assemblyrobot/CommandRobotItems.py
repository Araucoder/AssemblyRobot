# SPDX-License-Identifier: LGPL-2.1-or-later
<<<<<<< HEAD
"""Comandos para añadir marcos, sensores y masas, y para la tracción y los datos por pieza."""
=======
"""Comandos para añadir marcos, sensores, tracción diferencial y fricción por pieza."""
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e

import FreeCAD as App
import FreeCADGui as Gui
import UtilsAssembly
from PySide import QtWidgets

from . import GuiUtils, RobotItems, RobotModel
from .CommandJointProperties import parseNumber, robotJoints
from .UtilsRobot import RobotError, iconPath, preferences

FIELD_LABELS = {
    "Topic": "Tópico",
    "UpdateRate": "Frecuencia (Hz)",
    "Samples": "Rayos por vuelta",
    "MinAngle": "Ángulo inicial (°)",
    "MaxAngle": "Ángulo final (°)",
    "MinRange": "Distancia mínima (mm)",
    "MaxRange": "Distancia máxima (mm)",
    "Noise": "Ruido (mm)",
    "HorizontalFov": "Campo de visión (°)",
    "ImageWidth": "Ancho (píxeles)",
    "ImageHeight": "Alto (píxeles)",
<<<<<<< HEAD
    "Mass": "Masa (g)",
    "SizeX": "Largo en X (mm)",
    "SizeY": "Ancho en Y (mm)",
    "SizeZ": "Alto en Z (mm)",
    "TurnCorrection": "Corrección de giro",
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    "WheelRadius": "Radio de rueda (mm)",
    "WheelSeparation": "Separación (mm)",
    "MaxLinearVelocity": "Velocidad máxima (m/s)",
    "MaxAngularVelocity": "Giro máximo (rad/s)",
    "MaxLinearAcceleration": "Aceleración (m/s²)",
    "MaxAngularAcceleration": "Aceleración de giro (rad/s²)",
}


def ownerAssembly(obj):
    assembly = obj.getParentGeoFeatureGroup()
    if assembly is None:
        raise RobotError(f"«{obj.Label}» no está dentro de un ensamblaje.")
    return assembly


def makeEditors(obj, properties, form):
    """Añade al formulario un campo por propiedad y devuelve {propiedad: widget}."""
    editors = {}
    for name, _, _, text in properties:
        value = getattr(obj, name)
        value = getattr(value, "Value", value)
        if isinstance(value, str):
            editor = QtWidgets.QLineEdit(value)
        elif isinstance(value, int):
            editor = QtWidgets.QSpinBox()
            editor.setRange(1, 1000000)
            editor.setValue(value)
        else:
            editor = QtWidgets.QDoubleSpinBox()
            editor.setRange(-360.0 if "Angle" in name else 0.0, 1e7)
            editor.setDecimals(3)
            editor.setValue(value)
            if name in ("WheelRadius", "WheelSeparation"):
                editor.setSpecialValueText("Medir en el modelo")
        editor.setToolTip(text)
        form.addRow(FIELD_LABELS[name], editor)
        editors[name] = editor
    return editors


def applyEditors(obj, editors):
    for name, editor in editors.items():
        value = editor.text() if isinstance(editor, QtWidgets.QLineEdit) else editor.value()
        setattr(obj, name, value)


def okCancel(dialog, layout):
    buttons = QtWidgets.QDialogButtonBox(
        QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel
    )
    buttons.accepted.connect(dialog.accept)
    buttons.rejected.connect(dialog.reject)
    layout.addWidget(buttons)


def transaction(document, name, function):
    """Ejecuta `function` como un único paso de deshacer. Si devuelve False, lo cancela."""
    document.openTransaction(name)
    try:
        keep = function()
    except Exception:
        document.abortTransaction()
        raise
    if keep is False:
        document.abortTransaction()
    else:
        document.commitTransaction()
    document.recompute()


class ItemDialog(QtWidgets.QDialog):
    """Edita un marco o sensor. La posición se ve en la vista 3D mientras se cambia."""

    def __init__(self, obj, components, faceRotation=None):
        super().__init__(Gui.getMainWindow())
        self.obj = obj
        self.assembly = ownerAssembly(obj)
        self.setWindowTitle(RobotItems.KIND_LABELS[obj.RobotItem])
        self.setMinimumWidth(420)
        layout = QtWidgets.QVBoxLayout(self)
        form = QtWidgets.QFormLayout()
        layout.addLayout(form)
        self.name = QtWidgets.QLineEdit(obj.Label)
        form.addRow("Nombre", self.name)
        self.components = components
        self.component = QtWidgets.QComboBox()
        self.component.addItems([c.Label for c in components])
        self.component.setCurrentIndex(components.index(obj.Component))
        form.addRow("Sujeto a", self.component)

        note = QtWidgets.QLabel(
<<<<<<< HEAD
            "Posición del centro en el ensamblaje. Sirve para motores, baterías o placas que no "
            "están modelados."
            if obj.RobotItem == RobotItems.MASS
            else "Posición en el ensamblaje. El eje X (rojo) es el frente del sensor y el Z "
            "(azul), hacia arriba."
=======
            "Posición en el ensamblaje. El eje X (rojo) es el frente del sensor y el Z (azul), "
            "hacia arriba."
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        )
        note.setWordWrap(True)
        form.addRow(note)
        self.values = []
        labels = ("X (mm)", "Y (mm)", "Z (mm)", "Alabeo X (°)", "Cabeceo Y (°)", "Guiñada Z (°)")
        for index, text in enumerate(labels):
            box = QtWidgets.QDoubleSpinBox()
            box.setRange(-1e6, 1e6) if index < 3 else box.setRange(-360, 360)
            box.setDecimals(3)
            box.setSingleStep(1 if index < 3 else 15)
            form.addRow(text, box)
            self.values.append(box)
        self._show(obj.Position)
        row = QtWidgets.QHBoxLayout()
        self._rotationButton(row, "Ejes del ensamblaje", App.Rotation())
        if faceRotation is not None:
            self._rotationButton(row, "Z perpendicular a la cara", faceRotation)
        form.addRow("Orientar", row)
        self.editors = makeEditors(obj, RobotItems.SENSOR_PROPERTIES[obj.RobotItem], form)
        okCancel(self, layout)
        for box in self.values:
            box.valueChanged.connect(self._preview)

    def _rotationButton(self, row, text, rotation):
        button = QtWidgets.QPushButton(text)
        button.setAutoDefault(False)
        button.clicked.connect(
            lambda: self._show(App.Placement(self.position().Base, rotation), True)
        )
        row.addWidget(button)

    def _show(self, placement, preview=False):
        yaw, pitch, roll = placement.Rotation.toEuler()
        for box, value in zip(self.values, (*placement.Base, roll, pitch, yaw)):
            box.blockSignals(True)
            box.setValue(value)
            box.blockSignals(False)
        if preview:
            self._preview()

    def position(self):
        x, y, z, roll, pitch, yaw = (box.value() for box in self.values)
        return App.Placement(App.Vector(x, y, z), App.Rotation(yaw, pitch, roll))

    def _preview(self, *_):
        self.obj.Position = self.position()

    @GuiUtils.guarded
    def accept(self):
        if not self.name.text().strip():
            raise RobotError("Escribe un nombre.")
        self.obj.Label = self.name.text().strip()
        self.obj.Component = self.components[self.component.currentIndex()]
        RobotItems.setPosition(self.assembly, self.obj, self.position())
        applyEditors(self.obj, self.editors)
        super().accept()


class DriveDialog(QtWidgets.QDialog):
    """Elige las ruedas motrices de cada lado."""

    SIDES = ["—", "Izquierda", "Derecha"]

    def __init__(self, obj, joints):
        super().__init__(Gui.getMainWindow())
        self.obj = obj
        self.joints = joints
        self.setWindowTitle("Tracción diferencial")
        self.setMinimumWidth(460)
        layout = QtWidgets.QVBoxLayout(self)
        note = QtWidgets.QLabel(
            "Indica de qué lado está cada rueda motriz, mirando hacia donde avanza el robot. Con "
            "eso queda definido el frente. El eje Z del ensamblaje tiene que ser la vertical."
        )
        note.setWordWrap(True)
        layout.addWidget(note)
        form = QtWidgets.QFormLayout()
        layout.addLayout(form)
        self.sides = []
        for joint in joints:
            combo = QtWidgets.QComboBox()
            combo.addItems(self.SIDES)
            combo.setCurrentIndex(
                1 if joint in obj.LeftWheels else 2 if joint in obj.RightWheels else 0
            )
            form.addRow(joint.Label, combo)
            self.sides.append(combo)
        self.editors = makeEditors(obj, RobotItems.DRIVE_PROPERTIES, form)
        okCancel(self, layout)

    def wheels(self, side):
        return [j for j, combo in zip(self.joints, self.sides) if combo.currentIndex() == side]

    @GuiUtils.guarded
    def accept(self):
        if not self.wheels(1) or not self.wheels(2):
            raise RobotError("Elige al menos una rueda de cada lado.")
<<<<<<< HEAD
        if self.editors["TurnCorrection"].value() <= 0:
            raise RobotError("La corrección de giro tiene que ser mayor que cero.")
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        self.obj.LeftWheels = self.wheels(1)
        self.obj.RightWheels = self.wheels(2)
        applyEditors(self.obj, self.editors)
        model = RobotModel.buildRobot(ownerAssembly(self.obj))
        if model.errors:
            raise RobotError("\n".join(model.errors))
        self.summary = driveSummary(model.drive)
        super().accept()


def driveSummary(drive):
    x = drive.footprint.Rotation.multVec(App.Vector(1, 0, 0))
    return (
        f"Radio de rueda: {drive.radius:.2f} mm\n"
        f"Separación: {drive.separation:.2f} mm\n"
        f"Avanza hacia: ({x.x:.2f}, {x.y:.2f}, {x.z:.2f}) en el ensamblaje\n"
        f"Velocidad máxima: {drive.maxLinear:.3g} m/s"
    )


<<<<<<< HEAD
class PartsDialog(QtWidgets.QDialog):
    """Masa real, fricción y forma de colisión de cada pieza."""

    GENERAL = "General"

    def __init__(self, assembly):
        super().__init__(Gui.getMainWindow())
        masses = calculatedMasses(assembly)
        self.components = components = list(masses)
        self.setWindowTitle("Masa y contacto de las piezas")
        self.resize(640, 420)
        layout = QtWidgets.QVBoxLayout(self)
        general = preferences().GetFloat("Friction", 0.8)
        note = QtWidgets.QLabel(
            "Masa real: lo que pesa la pieza en la báscula. Vacía, se calcula con su material.\n"
            f"Fricción: vacía, usa la general ({general:g}). Pon 0.01 en ruedas locas y apoyos. "
            "Una pieza con fricción propia se exporta como eslabón aparte.\n"
            "Colisión: las formas simples son más rápidas y estables que la malla. Las ruedas "
            "motrices usan siempre un cilindro."
        )
        note.setWordWrap(True)
        layout.addWidget(note)
        self.table = QtWidgets.QTableWidget(len(components), 5)
        self.table.setHorizontalHeaderLabels(
            ["Pieza", "Masa calculada (g)", "Masa real (g)", "Fricción", "Colisión"]
        )
        self.table.verticalHeader().hide()
        self.shapes = []
        for row, component in enumerate(components):
            for column, text in enumerate((component.Label, f"{masses[component]:.4g}")):
                item = QtWidgets.QTableWidgetItem(text)
                item.setFlags(item.flags() & ~GuiUtils.QtCore.Qt.ItemIsEditable)
                self.table.setItem(row, column, item)
            values = (RobotItems.realMass(component), RobotItems.contactFriction(component))
            for column, value in enumerate(values, 2):
                text = "" if value is None else f"{value:g}"
                self.table.setItem(row, column, QtWidgets.QTableWidgetItem(text))
            combo = QtWidgets.QComboBox()
            combo.addItem(self.GENERAL, None)
            for key, text in RobotItems.COLLISION_LABELS.items():
                combo.addItem(text, key)
            combo.setCurrentIndex(max(0, combo.findData(RobotItems.collisionShape(component))))
            self.table.setCellWidget(row, 4, combo)
            self.shapes.append(combo)
=======
class FrictionDialog(QtWidgets.QDialog):
    def __init__(self, components):
        super().__init__(Gui.getMainWindow())
        self.components = components
        self.setWindowTitle("Fricción de las piezas")
        self.resize(460, 380)
        layout = QtWidgets.QVBoxLayout(self)
        general = preferences().GetFloat("Friction", 0.8)
        note = QtWidgets.QLabel(
            f"Déjala vacía para usar la general ({general:g}). Pon un valor bajo, como 0.01, en "
            "las ruedas locas y apoyos. Una pieza con fricción propia se exporta como eslabón "
            "aparte."
        )
        note.setWordWrap(True)
        layout.addWidget(note)
        self.table = QtWidgets.QTableWidget(len(components), 2)
        self.table.setHorizontalHeaderLabels(["Pieza", "Fricción"])
        self.table.verticalHeader().hide()
        for row, component in enumerate(components):
            item = QtWidgets.QTableWidgetItem(component.Label)
            item.setFlags(item.flags() & ~GuiUtils.QtCore.Qt.ItemIsEditable)
            self.table.setItem(row, 0, item)
            value = RobotItems.contactFriction(component)
            text = "" if value is None else f"{value:g}"
            self.table.setItem(row, 1, QtWidgets.QTableWidgetItem(text))
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        self.table.resizeColumnsToContents()
        layout.addWidget(self.table)
        okCancel(self, layout)

<<<<<<< HEAD
    def _number(self, row, column):
        text = self.table.item(row, column).text().strip()
        try:
            return parseNumber(text) if text else None
        except ValueError:
            label = self.components[row].Label
            raise RobotError(f"«{label}»: «{text}» no es un número.") from None

=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    @GuiUtils.guarded
    def accept(self):
        values = []
        for row, component in enumerate(self.components):
<<<<<<< HEAD
            mass, friction = self._number(row, 2), self._number(row, 3)
            if mass is not None and mass <= 0:
                raise RobotError(f"«{component.Label}»: la masa tiene que ser mayor que cero.")
            if friction is not None and friction < 0:
                raise RobotError(f"«{component.Label}»: la fricción no puede ser negativa.")
            values.append((component, mass, friction, self.shapes[row].currentData()))

        def apply():
            for component, mass, friction, shape in values:
                RobotItems.setRealMass(component, mass)
                RobotItems.setContactFriction(component, friction)
                RobotItems.setCollisionShape(component, shape)

        transaction(self.components[0].Document, "Masa y contacto de las piezas", apply)
=======
            text = self.table.item(row, 1).text().strip()
            try:
                value = parseNumber(text) if text else None
            except ValueError:
                raise RobotError(f"«{component.Label}»: «{text}» no es un número.") from None
            if value is not None and value < 0:
                raise RobotError(f"«{component.Label}»: la fricción no puede ser negativa.")
            values.append(value)

        def apply():
            for component, value in zip(self.components, values):
                RobotItems.setContactFriction(component, value)

        transaction(self.components[0].Document, "Fricción de las piezas", apply)
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        super().accept()


# ---------------------------------------------------------------------------------------------


def solidComponents(assembly):
    components = [c.obj for c in RobotModel.solidComponents(assembly)]
    if not components:
        raise RobotError("El ensamblaje no contiene piezas sólidas.")
    return components


<<<<<<< HEAD
def calculatedMasses(assembly):
    """{pieza: gramos según su material y geometría}."""
    result = {}
    for component in RobotModel.solidComponents(assembly):
        volumes = (leaf.shape.Volume * leaf.density for leaf in component.leaves)
        result[component.obj] = 1000.0 * sum(volumes)
    if not result:
        raise RobotError("El ensamblaje no contiene piezas sólidas.")
    return result


=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
def selectedReference(assembly):
    """(pieza, posición en el ensamblaje) de la cara, arista, vértice o pieza seleccionada."""
    for sel in Gui.Selection.getSelectionEx("*", 0):
        for sub in sel.SubElementNames or ("",):
            component, relative = UtilsAssembly.getComponentReference(assembly, sel.Object, sub)
            if component is None:
                continue
            reference = (component, [relative, relative])
            placement = UtilsAssembly.getJcsGlobalPlc(
                UtilsAssembly.findPlacement(reference), reference
            )
            return component, assembly.getGlobalPlacement().inverse() * placement
    return None, None


@GuiUtils.guarded
def editItem(obj):
    assembly = ownerAssembly(obj)
    if obj.RobotItem == "DiffDrive":
        dialog = DriveDialog(obj, wheelJoints(assembly))
    else:
        components = solidComponents(assembly)
        if obj.Component not in components:
            obj.Component = components[0]
        dialog = ItemDialog(obj, components)
    transaction(obj.Document, f"Editar {obj.Label}", lambda: bool(dialog.exec()))


def wheelJoints(assembly):
    joints = [j for j in robotJoints(assembly) if j.JointType == "Revolute"]
    if len(joints) < 2:
        raise RobotError("Hacen falta al menos dos uniones de giro, una por rueda.")
    return joints


class CommandAddItem:
<<<<<<< HEAD
    """Crea un marco, un sensor o una masa sobre lo que esté seleccionado."""

    def __init__(self, kind=None):
        self.kind = kind
        self.sensor = kind is None
=======
    """Crea un marco o un sensor sobre lo que esté seleccionado."""

    def __init__(self, sensor):
        self.sensor = sensor
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e

    def GetResources(self):
        if self.sensor:
            return {
                "Pixmap": iconPath("AssemblyRobot_AddSensor"),
                "MenuText": "Añadir sensor",
                "ToolTip": "Coloca un LiDAR, una cámara o una IMU en la cara, arista o vértice "
                "seleccionado",
            }
<<<<<<< HEAD
        if self.kind == RobotItems.MASS:
            return {
                "Pixmap": iconPath("AssemblyRobot_AddMass"),
                "MenuText": "Añadir masa",
                "ToolTip": "Añade el peso de un motor, una batería o una placa sin modelarlos",
            }
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        return {
            "Pixmap": iconPath("AssemblyRobot_AddFrame"),
            "MenuText": "Añadir marco",
            "ToolTip": "Crea un marco con nombre, como tool0, en la cara, arista o vértice "
            "seleccionado",
        }

    def IsActive(self):
        return GuiUtils.isCommandActive()

    def _askKind(self):
<<<<<<< HEAD
        kinds = RobotItems.SENSORS
=======
        kinds = [k for k in RobotItems.KIND_LABELS if k != RobotItems.FRAME]
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        labels = [RobotItems.KIND_LABELS[k] for k in kinds]
        label, ok = QtWidgets.QInputDialog.getItem(
            Gui.getMainWindow(), "Añadir sensor", "Tipo de sensor", labels, 0, False
        )
        return kinds[labels.index(label)] if ok else None

    @GuiUtils.guarded
    def Activated(self, *_):
        assembly = GuiUtils.requireAssembly()
        if assembly is None:
            return
<<<<<<< HEAD
        kind = self._askKind() if self.sensor else self.kind
=======
        kind = self._askKind() if self.sensor else RobotItems.FRAME
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        if kind is None:
            return
        components = solidComponents(assembly)
        component, position = selectedReference(assembly)
        faceRotation = None
        if component not in components:
            component = components[0]
            position = RobotItems.componentPlacement(assembly, component)
        else:
            faceRotation = position.Rotation
        if self.sensor:
            position = App.Placement(position.Base, forwardRotation(assembly))
<<<<<<< HEAD
        elif self.kind == RobotItems.MASS:
            position = App.Placement(position.Base, App.Rotation())
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e

        def create():
            obj = RobotItems.createFrame(assembly, kind, component, position)
            return bool(ItemDialog(obj, components, faceRotation).exec())

        transaction(assembly.Document, "Añadir " + RobotItems.KIND_LABELS[kind], create)


def forwardRotation(assembly):
    """Orientación inicial de un sensor: hacia donde avanza el robot si tiene tracción."""
    if RobotItems.findDrive(assembly) is not None:
        drive = RobotModel.buildRobot(assembly).drive
        if drive is not None:
            return drive.footprint.Rotation
    return App.Rotation()


class CommandDiffDrive:
    def GetResources(self):
        return {
            "Pixmap": iconPath("AssemblyRobot_DiffDrive"),
            "MenuText": "Tracción diferencial",
            "ToolTip": "Elige las ruedas motrices para mover el robot con /cmd_vel",
        }

    def IsActive(self):
        return GuiUtils.isCommandActive()

    @GuiUtils.guarded
    def Activated(self, *_):
        assembly = GuiUtils.requireAssembly()
        if assembly is None:
            return
        joints = wheelJoints(assembly)
        summary = []

        def edit():
            obj = RobotItems.findDrive(assembly) or RobotItems.createDrive(assembly, [], [])
            dialog = DriveDialog(obj, joints)
            if not dialog.exec():
                return False
            summary.append(dialog.summary)
            return True

        transaction(assembly.Document, "Tracción diferencial", edit)
        if summary:
            QtWidgets.QMessageBox.information(Gui.getMainWindow(), GuiUtils.TITLE, summary[0])


<<<<<<< HEAD
class CommandPartProperties:
    def GetResources(self):
        return {
            "Pixmap": iconPath("AssemblyRobot_PartProperties"),
            "MenuText": "Masa y contacto de piezas",
            "ToolTip": "Masa real, fricción y forma de colisión de cada pieza",
=======
class CommandFriction:
    def GetResources(self):
        return {
            "Pixmap": iconPath("AssemblyRobot_Friction"),
            "MenuText": "Fricción de piezas",
            "ToolTip": "Fricción en Gazebo de cada pieza, por ejemplo baja en una rueda loca",
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        }

    def IsActive(self):
        return GuiUtils.isCommandActive()

    @GuiUtils.guarded
    def Activated(self, *_):
        assembly = GuiUtils.requireAssembly()
        if assembly is not None:
<<<<<<< HEAD
            PartsDialog(assembly).exec()


Gui.addCommand("AssemblyRobot_AddFrame", CommandAddItem(RobotItems.FRAME))
Gui.addCommand("AssemblyRobot_AddSensor", CommandAddItem())
Gui.addCommand("AssemblyRobot_AddMass", CommandAddItem(RobotItems.MASS))
Gui.addCommand("AssemblyRobot_DiffDrive", CommandDiffDrive())
Gui.addCommand("AssemblyRobot_PartProperties", CommandPartProperties())
=======
            FrictionDialog(solidComponents(assembly)).exec()


Gui.addCommand("AssemblyRobot_AddFrame", CommandAddItem(False))
Gui.addCommand("AssemblyRobot_AddSensor", CommandAddItem(True))
Gui.addCommand("AssemblyRobot_DiffDrive", CommandDiffDrive())
Gui.addCommand("AssemblyRobot_Friction", CommandFriction())
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
