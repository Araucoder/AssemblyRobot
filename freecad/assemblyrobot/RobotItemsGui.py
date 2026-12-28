# SPDX-License-Identifier: LGPL-2.1-or-later
"""Representación en el árbol y en la vista 3D de marcos, sensores y tracción."""

from .UtilsRobot import iconPath

AXIS_LENGTH = 40.0  # mm
COLORS = ((0.9, 0.1, 0.1), (0.1, 0.7, 0.1), (0.1, 0.3, 0.95))
ICONS = {
    "Frame": "AssemblyRobot_AddFrame",
    "Lidar": "AssemblyRobot_AddSensor",
    "Camera": "AssemblyRobot_AddSensor",
    "DepthCamera": "AssemblyRobot_AddSensor",
    "Imu": "AssemblyRobot_AddSensor",
<<<<<<< HEAD
    "Mass": "AssemblyRobot_AddMass",
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    "DiffDrive": "AssemblyRobot_DiffDrive",
}


class ViewProviderRobotItem:
    def __init__(self, vobj):
        vobj.Proxy = self

    def attach(self, vobj):
        from pivy import coin

        self.Object = vobj.Object
        self.transform = coin.SoTransform()
        self.text = coin.SoText2()
        root = coin.SoSeparator()
        if hasattr(vobj.Object, "Position"):
            root.addChild(self.transform)
            for index, color in enumerate(COLORS):
                axis = coin.SoSeparator()
                material = coin.SoBaseColor()
                material.rgb.setValue(*color)
                style = coin.SoDrawStyle()
                style.lineWidth = 3
                end = [0.0, 0.0, 0.0]
                end[index] = AXIS_LENGTH
                points = coin.SoCoordinate3()
                points.point.setValues(0, 2, [(0.0, 0.0, 0.0), tuple(end)])
                line = coin.SoLineSet()
                line.numVertices.setValue(2)
                for node in (material, style, points, line):
                    axis.addChild(node)
                root.addChild(axis)
            root.addChild(self.text)
        vobj.addDisplayMode(root, "Axes")
        self._update(vobj.Object)

    def _update(self, obj):
        if not hasattr(self, "transform") or not hasattr(obj, "Position"):
            return
        self.transform.translation.setValue(*obj.Position.Base)
        self.transform.rotation.setValue(*obj.Position.Rotation.Q)
        self.text.string.setValue(obj.Label)

    def updateData(self, obj, prop):
        if prop in ("Position", "Label"):
            self._update(obj)

    def getDisplayModes(self, _vobj):
        return ["Axes"]

    def getDefaultDisplayMode(self):
        return "Axes"

    def getIcon(self):
        kind = getattr(getattr(self, "Object", None), "RobotItem", "Frame")
        return iconPath(ICONS.get(kind, ICONS["Frame"]))

    def doubleClicked(self, vobj):
        from . import CommandRobotItems

        CommandRobotItems.editItem(vobj.Object)
        return True

    def dumps(self):
        return None

    def loads(self, _state):
        return None
