# SPDX-License-Identifier: LGPL-2.1-or-later
"""Comando que muestra eslabones, articulaciones y avisos antes de exportar."""

import math

import FreeCADGui as Gui
from PySide import QtCore, QtWidgets

from . import GuiUtils, RobotItems, RobotModel
from .UtilsRobot import iconPath, preferences


def formatValues(values, scale, digits=4):
    """Une varios números y muestra como 0 el ruido numérico respecto a `scale`."""
    return "; ".join(f"{0.0 if abs(v) < scale * 1e-9 else v:.{digits}g}" for v in values)


class AnalyzeDialog(QtWidgets.QDialog):
    def __init__(self, model):
        super().__init__(Gui.getMainWindow())
        self.setWindowTitle(f"Análisis del robot: {model.assembly.Label}")
        self.resize(980, 480)
        layout = QtWidgets.QVBoxLayout(self)
        tabs = QtWidgets.QTabWidget()
        layout.addWidget(tabs)
        tabs.addTab(self._links(model), "Eslabones")
        tabs.addTab(self._joints(model), "Articulaciones")
        if model.frames:
            tabs.addTab(self._frames(model), "Marcos y sensores")
        if model.drive:
            from .CommandRobotItems import driveSummary

            text = QtWidgets.QLabel(driveSummary(model.drive))
            text.setMargin(12)
            text.setAlignment(QtCore.Qt.AlignTop | QtCore.Qt.AlignLeft)
            tabs.addTab(text, "Tracción")
        warnings = sum(level != "info" for level, _ in model.messages)
        tabs.addTab(GuiUtils.messageList(model.messages), f"Avisos ({warnings})")

        buttons = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Close)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def _links(self, model):
        rows, total = [], 0.0
        for link in model.links:
            if link.dummy:
                continue
            data = link.localMass()
            if data is None:
                continue
            total += data.mass
            i = data.inertia
            size = max(i[k][k] for k in range(3)) * 1e-6
            materials = sorted({leaf.material or "sin material" for leaf in link.leaves})
            rows.append(
                [
                    link.name,
                    ", ".join(c.obj.Label for c in link.components),
                    ", ".join(materials),
                    f"{data.mass:.6g}",
                    formatValues([v / 1000 for v in data.com], 1.0, 5),
                    formatValues([i[k][k] * 1e-6 for k in range(3)], size),
                    formatValues([v * 1e-6 for v in (i[0][1], i[0][2], i[1][2])], size),
                    data.source,
                ]
            )
        rows.append(["TOTAL", "", "", f"{total:.6g}", "", "", "", ""])
        headers = [
            "Eslabón", "Piezas", "Material", "Masa (kg)", "Centro de gravedad (m)",
            "Ixx; Iyy; Izz (kg·m²)", "Ixy; Ixz; Iyz (kg·m²)", "Origen",
        ]  # fmt: skip
        return GuiUtils.makeTable(headers, rows)

    def _frames(self, model):
        rows = []
        for frame in model.frames:
            place = frame.link.frame.inverse() * frame.placement
            rows.append(
                [
                    frame.name,
                    RobotItems.KIND_LABELS[frame.kind],
                    frame.link.name,
                    formatValues([v / 1000 for v in place.Base], 1.0, 5),
                    getattr(frame.item, "Topic", ""),
                ]
            )
        return GuiUtils.makeTable(["Marco", "Tipo", "Sujeto a", "Posición (m)", "Tópico"], rows)

    def _joints(self, model):
        rows = []
        for joint in model.joints:
            limits = ""
            if joint.lower is not None:
                if joint.linear:
                    limits = f"{joint.lower:.4g} a {joint.upper:.4g} mm"
                else:
                    low, high = math.degrees(joint.lower), math.degrees(joint.upper)
                    limits = f"{low:.4g} a {high:.4g}°"
            mimic = joint.mimic[0].name if joint.mimic else ""
            rows.append(
                [joint.name, joint.kind, joint.parent.name, joint.child.name, limits, mimic]
            )
        return GuiUtils.makeTable(
            ["Articulación", "Tipo URDF", "Padre", "Hijo", "Límites desde la pose actual", "Sigue a"],
            rows,
        )


class CommandAnalyzeRobot:
    def GetResources(self):
        return {
            "Pixmap": iconPath("AssemblyRobot_Analyze"),
            "MenuText": "Analizar robot",
            "ToolTip": "Muestra los eslabones con sus propiedades de masa (Std_MassProperties), "
            "las articulaciones y los avisos",
        }

    def IsActive(self):
        return GuiUtils.isCommandActive()

    @GuiUtils.guarded
    def Activated(self, *_):
        assembly = GuiUtils.requireAssembly()
        if assembly is None:
            return
        merge = preferences().GetBool("MergeRigid", True)
        model = RobotModel.buildRobot(assembly, mergeRigid=merge)
        with GuiUtils.Progress("Calculando propiedades de masa…") as progress:
            model.computeMasses(progress)
        AnalyzeDialog(model).exec()


Gui.addCommand("AssemblyRobot_Analyze", CommandAnalyzeRobot())
