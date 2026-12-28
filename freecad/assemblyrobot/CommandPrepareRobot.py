# SPDX-License-Identifier: LGPL-2.1-or-later
"""Asistente que revisa el ensamblaje y corrige lo que se puede arreglar solo."""

import FreeCADGui as Gui
from PySide import QtCore, QtWidgets

from . import GuiUtils, RobotCheck
from .CommandRobotItems import transaction
from .UtilsRobot import iconPath


class PrepareDialog(QtWidgets.QDialog):
    def __init__(self, assembly):
        super().__init__(Gui.getMainWindow())
        self.assembly = assembly
        self.setWindowTitle("Preparar robot")
        self.resize(560, 480)
        layout = QtWidgets.QVBoxLayout(self)
        self.summary = QtWidgets.QLabel()
        self.summary.setWordWrap(True)
        layout.addWidget(self.summary)
        self.area = QtWidgets.QScrollArea()
        self.area.setWidgetResizable(True)
        layout.addWidget(self.area)
        buttons = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Close)
        self.fixButton = buttons.addButton(
            "Corregir lo marcado", QtWidgets.QDialogButtonBox.ActionRole
        )
        self.fixButton.clicked.connect(self.fixSelected)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)
        self.refresh()

    def refresh(self):
        self.issues = RobotCheck.checkRobot(self.assembly)
        self.boxes = []
        content = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(content)
        for issue in self.issues:
            if issue.fix:
                title = QtWidgets.QCheckBox(issue.title)
                title.setChecked(True)
                self.boxes.append((title, issue))
            else:
                title = QtWidgets.QLabel(issue.title)
            font = title.font()
            font.setBold(True)
            title.setFont(font)
            layout.addWidget(title)
            detail = QtWidgets.QLabel(issue.detail)
            detail.setWordWrap(True)
            detail.setIndent(22 if issue.fix else 0)
            detail.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
            layout.addWidget(detail)
            layout.addSpacing(8)
        layout.addStretch()
        self.area.setWidget(content)
        self.fixButton.setEnabled(bool(self.boxes))
        if not self.issues:
            text = "Todo listo: no se ha encontrado ningún problema."
        elif self.boxes:
            text = "Lo marcado se puede corregir desde aquí. Se deshace con Ctrl+Z."
        else:
            text = "Lo que queda depende de tu diseño: revísalo antes de exportar."
        self.summary.setText(text)

    @GuiUtils.guarded
    def fixSelected(self, *_):
        chosen = [issue for box, issue in self.boxes if box.isChecked()]

        def apply():
            for issue in chosen:
                issue.fix()

        try:
            if chosen:
                transaction(self.assembly.Document, "Preparar robot", apply)
        finally:
            self.refresh()


class CommandPrepareRobot:
    def GetResources(self):
        return {
            "Pixmap": iconPath("AssemblyRobot_Prepare"),
            "MenuText": "Preparar robot",
            "ToolTip": "Revisa orientación, apoyos, equilibrio y uniones, y corrige lo que se puede",
        }

    def IsActive(self):
        return GuiUtils.isCommandActive()

    @GuiUtils.guarded
    def Activated(self, *_):
        assembly = GuiUtils.requireAssembly()
        if assembly is not None:
            PrepareDialog(assembly).exec()


Gui.addCommand("AssemblyRobot_Prepare", CommandPrepareRobot())
