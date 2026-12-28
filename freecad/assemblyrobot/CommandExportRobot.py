# SPDX-License-Identifier: LGPL-2.1-or-later
"""Comandos de exportación a URDF y Xacro."""

import os

import FreeCADGui as Gui
from PySide import QtCore, QtGui, QtWidgets

from . import ExportPackage, ExportURDF, GuiUtils, RobotItems, RobotModel
from .CommandJointProperties import robotJoints
from .CommandWorlds import WorldPicker
from .UtilsRobot import RobotError, iconPath, preferences, sanitizeName

GAZEBO = [
    ("Sin Gazebo", ExportURDF.GAZEBO_NONE),
    ("Gazebo Sim (Harmonic, gz_ros2_control)", ExportURDF.GAZEBO_SIM),
    ("Gazebo Classic (gazebo_ros2_control)", ExportURDF.GAZEBO_CLASSIC),
]
COLLISION = [("Malla", "mesh"), ("Caja envolvente", "box"), ("Ninguna", "none")]


def robotFeatures(assembly):
    """(tiene brazo, tiene ruedas motrices, tiene LiDAR)"""
    drive = RobotItems.findDrive(assembly)
    wheels = list(drive.LeftWheels) + list(drive.RightWheels) if drive else []
    lidar = any(f.RobotItem == RobotItems.LIDAR for f in RobotItems.frames(assembly))
    joints = [j for j in robotJoints(assembly) if j not in wheels]
    return bool(joints), drive is not None, lidar


class ExportDialog(QtWidgets.QDialog):
    def __init__(self, assembly, xacro):
        super().__init__(Gui.getMainWindow())
        self.setWindowTitle("Exportar robot")
        self.setMinimumWidth(520)
        pref = preferences()
        layout = QtWidgets.QVBoxLayout(self)
        form = QtWidgets.QFormLayout()
        layout.addLayout(form)

        self.name = QtWidgets.QLineEdit(sanitizeName(assembly.Label, "robot"))
        form.addRow("Nombre del robot", self.name)
        self.format = QtWidgets.QComboBox()
        self.format.addItems(["URDF", "Xacro"])
        self.format.setCurrentIndex(1 if xacro else 0)
        form.addRow("Formato", self.format)
        self.gazebo = self._combo(GAZEBO, pref.GetString("Gazebo", ExportURDF.GAZEBO_NONE))
        form.addRow("Gazebo", self.gazebo)
        self.collision = self._combo(COLLISION, pref.GetString("Collision", "mesh"))
        form.addRow("Colisión", self.collision)
        self.deflection = QtWidgets.QDoubleSpinBox()
        self.deflection.setRange(0.001, 100.0)
        self.deflection.setDecimals(3)
        self.deflection.setSuffix(" mm")
        self.deflection.setValue(pref.GetFloat("LinearDeflection", 0.1))
        form.addRow("Precisión de las mallas", self.deflection)

        self.friction = QtWidgets.QDoubleSpinBox()
        self.friction.setRange(0.0, 100.0)
        self.friction.setValue(pref.GetFloat("Friction", 0.8))
        form.addRow("Fricción general (Gazebo)", self.friction)

        self.world = QtWidgets.QCheckBox("Fijar la base al mundo (robot manipulador)")
        self.world.setChecked(pref.GetBool("FixToWorld", True))
        if RobotItems.findDrive(assembly) is not None:
            self.world.setText("Fijar la base al mundo (no con ruedas motrices)")
            self.world.setChecked(False)
            self.world.setEnabled(False)
        self.merge = QtWidgets.QCheckBox("Fusionar en un eslabón las piezas unidas rígidamente")
        self.merge.setChecked(pref.GetBool("MergeRigid", True))
        self.selfCollide = QtWidgets.QCheckBox("Colisión entre eslabones del propio robot (Gazebo)")
        self.selfCollide.setChecked(pref.GetBool("SelfCollide", False))
        joints, wheels, lidar = robotFeatures(assembly)
        self.canNavigate = wheels and lidar
        self.canPlan = joints
        self.navigation = QtWidgets.QCheckBox("Navegación autónoma (SLAM y Nav2)")
        if not self.canNavigate:
            missing = "un LiDAR 2D" if wheels else "ruedas motrices y un LiDAR 2D"
            self.navigation.setText(f"Navegación autónoma: necesita {missing}")
        self.moveit = QtWidgets.QCheckBox("Planificación de brazos (MoveIt 2)")
        if not self.canPlan:
            self.moveit.setText("Planificación de brazos: no hay articulaciones")
        for box in (self.world, self.merge, self.selfCollide, self.navigation, self.moveit):
            form.addRow("", box)
        self.worlds = WorldPicker()
        form.addRow("Mundos", self.worlds)

        row = QtWidgets.QHBoxLayout()
        self.folder = QtWidgets.QLineEdit(pref.GetString("Folder", os.path.expanduser("~")))
        browse = QtWidgets.QPushButton("Examinar…")
        browse.clicked.connect(self._browse)
        row.addWidget(self.folder)
        row.addWidget(browse)
        form.addRow("Carpeta de destino", row)
        self.target = QtWidgets.QLineEdit()
        self.target.setReadOnly(True)
        form.addRow("Se creará", self.target)

        buttons = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Cancel)
        buttons.addButton("Exportar", QtWidgets.QDialogButtonBox.AcceptRole)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)
        self.name.textChanged.connect(self._update)
        self.folder.textChanged.connect(self._update)
        self.gazebo.currentIndexChanged.connect(self._update)
        self._update()

    @staticmethod
    def _combo(items, value):
        combo = QtWidgets.QComboBox()
        for text, data in items:
            combo.addItem(text, data)
        combo.setCurrentIndex(max(0, combo.findData(value)))
        return combo

    def _browse(self):
        folder = QtWidgets.QFileDialog.getExistingDirectory(
            self, "Carpeta de destino", self.folder.text()
        )
        if folder:
            self.folder.setText(folder)

    def packageFolder(self):
        name = sanitizeName(self.name.text(), "robot")
        return os.path.normpath(
            os.path.join(self.folder.text(), ExportPackage.packageName(name))
        )

    def _update(self, *_):
        self.target.setText(self.packageFolder())
        hasGazebo = self.gazebo.currentData() != ExportURDF.GAZEBO_NONE
        self.selfCollide.setEnabled(hasGazebo)
        self.friction.setEnabled(hasGazebo)
        isSim = self.gazebo.currentData() == ExportURDF.GAZEBO_SIM
        self.worlds.setEnabled(isSim)
        self.worlds.setToolTip("" if isSim else "Elige Gazebo Sim para exportar mundos")
        for box, possible in ((self.navigation, self.canNavigate), (self.moveit, self.canPlan)):
            box.setEnabled(isSim and possible)
            box.setToolTip("" if isSim else "Elige Gazebo Sim para activarla")

    @GuiUtils.guarded
    def accept(self):
        if not os.path.isdir(self.folder.text()):
            raise RobotError("La carpeta de destino no existe.")
        if os.path.exists(self.packageFolder()):
            answer = QtWidgets.QMessageBox.question(
                self,
                GuiUtils.TITLE,
                f"«{self.packageFolder()}» ya existe. Se sobrescribirán los archivos con el mismo "
                "nombre, incluidos los que hayas editado a mano. ¿Continuar?",
            )
            if answer != QtWidgets.QMessageBox.Yes:
                return
        pref = preferences()
        pref.SetString("Gazebo", self.gazebo.currentData())
        pref.SetString("Collision", self.collision.currentData())
        pref.SetFloat("LinearDeflection", self.deflection.value())
        if self.world.isEnabled():
            pref.SetBool("FixToWorld", self.world.isChecked())
        pref.SetFloat("Friction", self.friction.value())
        pref.SetBool("MergeRigid", self.merge.isChecked())
        pref.SetBool("SelfCollide", self.selfCollide.isChecked())
        pref.SetString("Folder", self.folder.text())
        if self.worlds.isEnabled():
            self.worlds.save()
        super().accept()

    def options(self):
        return ExportURDF.ExportOptions(
            xacro=self.format.currentIndex() == 1,
            gazebo=self.gazebo.currentData(),
            collision=self.collision.currentData(),
            linearDeflection=self.deflection.value(),
            fixToWorld=self.world.isChecked(),
            selfCollide=self.selfCollide.isChecked(),
            friction=self.friction.value(),
            navigation=self.navigation.isEnabled() and self.navigation.isChecked(),
            moveit=self.moveit.isEnabled() and self.moveit.isChecked(),
            worlds=self.worlds.names() if self.worlds.isEnabled() else [],
            startWorld=self.worlds.start.currentData() if self.worlds.isEnabled() else "",
        )


class ResultDialog(QtWidgets.QDialog):
    def __init__(self, model, folder, written):
        super().__init__(Gui.getMainWindow())
        self.setWindowTitle("Robot exportado")
        self.resize(640, 360)
        layout = QtWidgets.QVBoxLayout(self)
        links = sum(not link.dummy for link in model.links)
        text = QtWidgets.QLabel(
            f"{links} eslabones, {len(model.movableJoints())} articulaciones móviles y "
            f"{len(written)} archivos en:\n{folder}"
        )
        text.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        layout.addWidget(text)
        layout.addWidget(GuiUtils.messageList(model.messages))
        buttons = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Close)
        opener = buttons.addButton("Abrir carpeta", QtWidgets.QDialogButtonBox.ActionRole)
        opener.clicked.connect(
            lambda: QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(folder))
        )
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)


class CommandExportRobot:
    def __init__(self, xacro):
        self.xacro = xacro

    def GetResources(self):
        kind = "Xacro" if self.xacro else "URDF"
        return {
            "Pixmap": iconPath(f"AssemblyRobot_Export{kind}"),
            "MenuText": f"Exportar a {kind}",
            "ToolTip": f"Exporta el ensamblaje como paquete de ROS 2 con {kind}, mallas y, "
            "si quieres, Gazebo",
        }

    def IsActive(self):
        return GuiUtils.isCommandActive()

    @GuiUtils.guarded
    def Activated(self, *_):
        assembly = GuiUtils.requireAssembly()
        if assembly is None:
            return
        dialog = ExportDialog(assembly, self.xacro)
        if not dialog.exec():
            return
        model = RobotModel.buildRobot(
            assembly, dialog.name.text(), mergeRigid=dialog.merge.isChecked()
        )
        if model.errors:
            raise RobotError("\n".join(model.errors))
        with GuiUtils.Progress("Calculando propiedades de masa…") as progress:
            model.computeMasses(progress)
        with GuiUtils.Progress("Escribiendo mallas…") as progress:
            folder, written = ExportPackage.exportPackage(
                model, dialog.options(), dialog.folder.text(), progress
            )
        ResultDialog(model, folder, written).exec()


Gui.addCommand("AssemblyRobot_ExportURDF", CommandExportRobot(False))
Gui.addCommand("AssemblyRobot_ExportXacro", CommandExportRobot(True))
