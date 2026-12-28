# SPDX-License-Identifier: LGPL-2.1-or-later
"""Registro de la mesa de trabajo AssemblyRobot."""

import FreeCAD as App
import FreeCADGui as Gui

from .UtilsRobot import iconPath


class AssemblyRobotWorkbench(Gui.Workbench):
    """Mesa Assembly completa con herramientas para exportar robots."""

    MenuText = "AssemblyRobot"
    ToolTip = "Ensamblaje de robots con exportación a URDF, Xacro y Gazebo"
    Icon = iconPath("AssemblyRobotWorkbench")

    def Initialize(self):
        # Estos módulos registran los comandos nativos de la mesa Assembly.
        import AssemblyGui  # noqa: F401
        import CommandCreateAssembly  # noqa: F401
        import CommandCreateBom  # noqa: F401
        import CommandCreateJoint  # noqa: F401
        import CommandCreateSimulation  # noqa: F401
        import CommandCreateSnapshot  # noqa: F401
        import CommandCreateView  # noqa: F401
        import CommandExportASMT  # noqa: F401
        import CommandInsertLink  # noqa: F401
        import CommandInsertNewPart  # noqa: F401
        import CommandSolveAssembly  # noqa: F401
        import MeasureGui  # noqa: F401  (registra Std_MassProperties)

        from . import CommandAnalyzeRobot  # noqa: F401
        from . import CommandExportRobot  # noqa: F401
        from . import CommandJointProperties  # noqa: F401
<<<<<<< HEAD
        from . import CommandPrepareRobot  # noqa: F401
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        from . import CommandRobotItems  # noqa: F401

        Gui.addLanguagePath(":/translations")
        Gui.addIconPath(":/icons")

        assembly = [
            "Assembly_CreateAssembly",
            "Assembly_Insert",
            "Part_LinkArrays",
            "Assembly_SolveAssembly",
            "Assembly_CreateView",
            "Assembly_CreateSnapshot",
            "Assembly_CreateSimulation",
            "Assembly_CreateBom",
        ]
        menuOnly = [
            "Assembly_LinkSelectLinked",
            "Assembly_ExportASMT",
            "Assembly_SelectJointsOfComponent",
        ]
        joints = [
            "Assembly_ToggleGrounded",
            "Assembly_CreateJointRigidGroup",
            "Separator",
            "Assembly_CreateJointFixed",
            "Assembly_CreateJointRevolute",
            "Assembly_CreateJointCylindrical",
            "Assembly_CreateJointSlider",
            "Assembly_CreateJointBall",
            "Separator",
            "Assembly_CreateJointDistance",
            "Assembly_CreateJointParallel",
            "Assembly_CreateJointPerpendicular",
            "Assembly_CreateJointAngle",
            "Separator",
            "Assembly_CreateJointRackPinion",
            "Assembly_CreateJointScrew",
            "Assembly_CreateJointGearBelt",
        ]
        robot = [
<<<<<<< HEAD
            "AssemblyRobot_Prepare",
            "Separator",
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
            "AssemblyRobot_JointProperties",
            "AssemblyRobot_DiffDrive",
            "AssemblyRobot_AddSensor",
            "AssemblyRobot_AddFrame",
<<<<<<< HEAD
            "AssemblyRobot_AddMass",
            "AssemblyRobot_PartProperties",
=======
            "AssemblyRobot_Friction",
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
            "Separator",
            "Std_MassProperties",
            "AssemblyRobot_Analyze",
            "Separator",
            "AssemblyRobot_ExportURDF",
            "AssemblyRobot_ExportXacro",
        ]
        self.appendToolbar("Assembly", assembly)
        self.appendToolbar("Assembly Joints", joints)
        self.appendToolbar("Robot", robot)
        self.appendMenu("&Assembly", assembly + menuOnly + ["Separator"] + joints)
        self.appendMenu("&Robot", robot)

    def Activated(self):
        Gui.updateLocale()
        # Mismos accesos contextuales del panel de tareas que la mesa Assembly.
        native = Gui.listWorkbenches().get("AssemblyWorkbench")
        if hasattr(native, "setWatchers"):
            native.setWatchers()

    def Deactivated(self):
        Gui.Control.clearTaskWatcher()

    def ContextMenu(self, _recipient):
        import UtilsAssembly

        assembly = UtilsAssembly.activeAssembly()
        if assembly is None:
            return
        for sel in Gui.Selection.getSelectionEx("*", 0):
            for sub in sel.SubElementNames:
                if UtilsAssembly.getComponentReference(assembly, sel.Object, sub)[0]:
                    self.appendContextMenu("", ["Assembly_SelectJointsOfComponent"])
                    return

    def GetClassName(self):
        return "Gui::PythonWorkbench"


if App.GuiUp:
    Gui.addWorkbench(AssemblyRobotWorkbench())
