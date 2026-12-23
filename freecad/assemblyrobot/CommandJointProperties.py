# SPDX-License-Identifier: LGPL-2.1-or-later
"""Comando para editar límites, esfuerzo, velocidad y motor de las articulaciones."""

import FreeCAD as App
import FreeCADGui as Gui
import UtilsAssembly
from PySide import QtCore, QtWidgets

from . import GuiUtils
from . import JointRobotProperties as Settings
from .UtilsRobot import RobotError, iconPath

HEADERS = [
    "Unión", "Tipo", "Motor", "Mando", "Mínimo", "Máximo", "Esfuerzo (N·m / N)",
    "Velocidad (rad/s / m/s)", "Amortiguamiento", "Fricción",
]  # fmt: skip
NUMERIC = ["RobotEffort", "RobotVelocity", "RobotDamping", "RobotFriction"]
LIMITED = ("Revolute", "Slider")


def robotJoints(assembly):
    group = UtilsAssembly.getJointGroup(assembly)
    return [j for j in group.Group if getattr(j, "JointType", None) in Settings.MOVABLE]


def parseNumber(text):
    return float(text.strip().replace(",", "."))


class JointPropertiesDialog(QtWidgets.QDialog):
    def __init__(self, joints):
        super().__init__(Gui.getMainWindow())
        self.joints = joints
        self.setWindowTitle("Propiedades de las articulaciones")
        self.resize(1000, 420)
        layout = QtWidgets.QVBoxLayout(self)
        note = QtWidgets.QLabel(
            "Los límites son los de la unión de Assembly, en grados o mm. Déjalos vacíos para "
            "que no haya límite. Los de las uniones cilíndricas se editan en su propio panel."
        )
        note.setWordWrap(True)
        layout.addWidget(note)
        self.table = QtWidgets.QTableWidget(len(joints), len(HEADERS))
        self.table.setHorizontalHeaderLabels(HEADERS)
        self.table.verticalHeader().hide()
        layout.addWidget(self.table)
        for row, joint in enumerate(joints):
            self._fillRow(row, joint)
        self.table.resizeColumnsToContents()

        buttons = QtWidgets.QDialogButtonBox(
            QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel
        )
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def _item(self, row, column, text, editable=True):
        item = QtWidgets.QTableWidgetItem(text)
        if not editable:
            item.setFlags(item.flags() & ~QtCore.Qt.ItemIsEditable)
        self.table.setItem(row, column, item)
        return item

    def _fillRow(self, row, joint):
        data = Settings.read(joint)
        self._item(row, 0, joint.Label, False)
        self._item(row, 1, joint.JointType, False)
        motor = self._item(row, 2, "", False)
        motor.setFlags(motor.flags() | QtCore.Qt.ItemIsUserCheckable)
        motor.setCheckState(QtCore.Qt.Checked if data.actuated else QtCore.Qt.Unchecked)
        combo = QtWidgets.QComboBox()
        combo.addItems(Settings.INTERFACES)
        combo.setCurrentText(data.interface)
        self.table.setCellWidget(row, 3, combo)
        low = high = ""
        if joint.JointType in LIMITED:
            prop = self._limitName(joint)
            if getattr(joint, f"Enable{prop}Min"):
                low = f"{getattr(joint, prop + 'Min').Value:.6g}"
            if getattr(joint, f"Enable{prop}Max"):
                high = f"{getattr(joint, prop + 'Max').Value:.6g}"
        self._item(row, 4, low, joint.JointType in LIMITED)
        self._item(row, 5, high, joint.JointType in LIMITED)
        for column, value in enumerate(
            (data.effort, data.velocity, data.damping, data.friction), 6
        ):
            self._item(row, column, f"{value:.6g}")

    @staticmethod
    def _limitName(joint):
        return "Length" if Settings.isLinear(joint) else "Angle"

    def _readRow(self, row, joint):
        """Valida una fila completa antes de tocar el documento."""

        def number(column, optional=False):
            text = self.table.item(row, column).text()
            if optional and not text.strip():
                return None
            try:
                return parseNumber(text)
            except ValueError:
                raise RobotError(
                    f"«{joint.Label}»: «{text}» no es un número válido en {HEADERS[column]}."
                ) from None

        values = [number(c) for c in range(6, 10)]
        if min(values) < 0:
            raise RobotError(f"«{joint.Label}»: los valores no pueden ser negativos.")
        limits = None
        if joint.JointType in LIMITED:
            limits = (number(4, True), number(5, True))
            if None not in limits and limits[0] > limits[1]:
                raise RobotError(f"«{joint.Label}»: el mínimo es mayor que el máximo.")
        actuated = self.table.item(row, 2).checkState() == QtCore.Qt.Checked
        return actuated, self.table.cellWidget(row, 3).currentText(), limits, values

    @GuiUtils.guarded
    def accept(self):
        rows = [self._readRow(row, joint) for row, joint in enumerate(self.joints)]
        document = self.joints[0].Document
        document.openTransaction("Propiedades de articulaciones")
        try:
            for joint, (actuated, interface, limits, values) in zip(self.joints, rows):
                Settings.ensureProperties(joint)
                joint.RobotActuated = actuated
                joint.RobotInterface = interface
                for name, value in zip(NUMERIC, values):
                    setattr(joint, name, value)
                if limits is not None:
                    prop = self._limitName(joint)
                    for side, value in zip(("Min", "Max"), limits):
                        setattr(joint, f"Enable{prop}{side}", value is not None)
                        if value is not None:
                            setattr(joint, prop + side, value)
        except Exception:
            document.abortTransaction()
            raise
        document.commitTransaction()
        super().accept()


class CommandJointProperties:
    def GetResources(self):
        return {
            "Pixmap": iconPath("AssemblyRobot_JointProperties"),
            "MenuText": "Propiedades de articulaciones",
            "ToolTip": "Edita límites, esfuerzo, velocidad, amortiguamiento y motor de cada unión",
        }

    def IsActive(self):
        return GuiUtils.isCommandActive()

    @GuiUtils.guarded
    def Activated(self, *_):
        assembly = GuiUtils.requireAssembly()
        if assembly is None:
            return
        joints = robotJoints(assembly)
        if not joints:
            raise RobotError(
                "El ensamblaje no tiene uniones móviles (de giro, corredera, cilíndrica o rótula)."
            )
        JointPropertiesDialog(joints).exec()


Gui.addCommand("AssemblyRobot_JointProperties", CommandJointProperties())
