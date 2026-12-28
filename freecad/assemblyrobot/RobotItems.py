# SPDX-License-Identifier: LGPL-2.1-or-later
"""Objetos de robot que se guardan en el ensamblaje: marcos, sensores y tracción.

Se guardan en un grupo «Robot» dentro del ensamblaje. Un marco o sensor va sujeto a una pieza:
`LocalPlacement` es su posición respecto a ella, así que la sigue cuando el ensamblaje se mueve.
"""

import FreeCAD as App

import UtilsAssembly

FRAME = "Frame"
LIDAR = "Lidar"
CAMERA = "Camera"
DEPTH_CAMERA = "DepthCamera"
IMU = "Imu"
<<<<<<< HEAD
MASS = "Mass"
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e

KIND_LABELS = {
    FRAME: "Marco de referencia",
    LIDAR: "LiDAR 2D",
    CAMERA: "Cámara",
    DEPTH_CAMERA: "Cámara de profundidad",
    IMU: "IMU",
<<<<<<< HEAD
    MASS: "Masa añadida",
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
}
DEFAULT_NAMES = {
    FRAME: "tool0",
    LIDAR: "lidar",
    CAMERA: "camera",
    DEPTH_CAMERA: "depth_camera",
    IMU: "imu",
<<<<<<< HEAD
    MASS: "bateria",
}
FRICTION_PROPERTY = "RobotContactFriction"
MASS_PROPERTY = "RobotRealMass"
COLLISION_PROPERTY = "RobotCollision"
# Formas de colisión que se pueden elegir para una pieza.
COLLISION_LABELS = {
    "mesh": "Malla",
    "box": "Caja",
    "cylinder": "Cilindro",
    "sphere": "Esfera",
    "none": "Ninguna",
}
=======
}
FRICTION_PROPERTY = "RobotContactFriction"
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e

# nombre, tipo, valor inicial, descripción
_COMMON = [("UpdateRate", "App::PropertyFloat", 30.0, "Lecturas por segundo (Hz)")]
_IMAGE = [
    ("HorizontalFov", "App::PropertyAngle", 70.0, "Campo de visión horizontal"),
    ("ImageWidth", "App::PropertyInteger", 640, "Ancho de la imagen (píxeles)"),
    ("ImageHeight", "App::PropertyInteger", 480, "Alto de la imagen (píxeles)"),
]
SENSOR_PROPERTIES = {
    FRAME: [],
    LIDAR: [
        ("Topic", "App::PropertyString", "scan", "Tópico de ROS 2"),
        ("UpdateRate", "App::PropertyFloat", 10.0, "Lecturas por segundo (Hz)"),
        ("Samples", "App::PropertyInteger", 360, "Rayos por vuelta"),
        ("MinAngle", "App::PropertyAngle", -180.0, "Ángulo inicial"),
        ("MaxAngle", "App::PropertyAngle", 180.0, "Ángulo final"),
        ("MinRange", "App::PropertyLength", 120.0, "Distancia mínima"),
        ("MaxRange", "App::PropertyLength", 12000.0, "Distancia máxima"),
        ("Noise", "App::PropertyLength", 10.0, "Desviación típica del ruido"),
    ],
    CAMERA: [("Topic", "App::PropertyString", "camera/image_raw", "Tópico de la imagen")]
    + _COMMON
    + _IMAGE
    + [
        ("MinRange", "App::PropertyLength", 50.0, "Distancia mínima visible"),
        ("MaxRange", "App::PropertyLength", 50000.0, "Distancia máxima visible"),
    ],
    DEPTH_CAMERA: [("Topic", "App::PropertyString", "depth_camera", "Prefijo de los tópicos")]
    + _COMMON
    + _IMAGE
    + [
        ("MinRange", "App::PropertyLength", 200.0, "Distancia mínima"),
        ("MaxRange", "App::PropertyLength", 8000.0, "Distancia máxima"),
    ],
    IMU: [
        ("Topic", "App::PropertyString", "imu", "Tópico de ROS 2"),
        ("UpdateRate", "App::PropertyFloat", 100.0, "Lecturas por segundo (Hz)"),
    ],
<<<<<<< HEAD
    MASS: [
        ("Mass", "App::PropertyFloat", 100.0, "Masa del elemento (g)"),
        ("SizeX", "App::PropertyLength", 0.0, "Largo en X (0: masa puntual)"),
        ("SizeY", "App::PropertyLength", 0.0, "Ancho en Y (0: masa puntual)"),
        ("SizeZ", "App::PropertyLength", 0.0, "Alto en Z (0: masa puntual)"),
    ],
}
SENSORS = (LIDAR, CAMERA, DEPTH_CAMERA, IMU)
DRIVE_PROPERTIES = [
    ("WheelRadius", "App::PropertyLength", 0.0, "Radio de rueda (0: medido en el modelo)"),
    ("WheelSeparation", "App::PropertyLength", 0.0, "Separación (0: medida en el modelo)"),
    ("TurnCorrection", "App::PropertyFloat", 1.0,
     "Giro que indica /odom dividido por el giro real (1: sin corregir)"),
=======
}
DRIVE_PROPERTIES = [
    ("WheelRadius", "App::PropertyLength", 0.0, "Radio de rueda (0: medido en el modelo)"),
    ("WheelSeparation", "App::PropertyLength", 0.0, "Separación (0: medida en el modelo)"),
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    ("MaxLinearVelocity", "App::PropertyFloat", 0.5, "Velocidad máxima de avance (m/s)"),
    ("MaxAngularVelocity", "App::PropertyFloat", 2.0, "Velocidad máxima de giro (rad/s)"),
    ("MaxLinearAcceleration", "App::PropertyFloat", 1.0, "Aceleración máxima (m/s²)"),
    ("MaxAngularAcceleration", "App::PropertyFloat", 4.0, "Aceleración de giro máxima (rad/s²)"),
]


def componentPlacement(assembly, component):
    """Posición de una pieza respecto al ensamblaje."""
    placement = UtilsAssembly.getGlobalPlacement((component, [""]))
    return assembly.getGlobalPlacement().inverse() * placement


def _addProperties(obj, properties, group):
    for name, kind, value, text in properties:
        if not hasattr(obj, name):
            obj.addProperty(kind, name, group, text)
            setattr(obj, name, value)


class RobotFrame:
    """Marco de referencia o sensor sujeto a una pieza."""

    def __init__(self, obj, kind=FRAME):
        obj.Proxy = self
        obj.addProperty("App::PropertyString", "RobotItem", "Robot", "Tipo de elemento")
        obj.RobotItem = kind
        obj.setEditorMode("RobotItem", 1)
        obj.addProperty("App::PropertyLinkGlobal", "Component", "Robot", "Pieza a la que va sujeto")
        obj.addProperty(
            "App::PropertyPlacement", "LocalPlacement", "Robot", "Posición respecto a la pieza"
        )
        obj.addProperty(
            "App::PropertyPlacement", "Position", "Robot", "Posición en el ensamblaje"
        )
        obj.setEditorMode("Position", 1)
        _addProperties(obj, SENSOR_PROPERTIES[kind], "Sensor")

    def execute(self, obj):
        assembly = obj.getParentGeoFeatureGroup()
        if assembly is not None and obj.Component is not None:
            position = componentPlacement(assembly, obj.Component) * obj.LocalPlacement
            if not position.isSame(obj.Position, 1e-9):
                obj.Position = position

    def dumps(self):
        return None

    def loads(self, _state):
        return None


class RobotDrive:
    """Tracción diferencial: qué uniones son las ruedas motrices y a qué velocidad van."""

    def __init__(self, obj):
        obj.Proxy = self
        obj.addProperty("App::PropertyString", "RobotItem", "Robot", "Tipo de elemento")
        obj.RobotItem = "DiffDrive"
        obj.setEditorMode("RobotItem", 1)
        for name, text in (("LeftWheels", "izquierda"), ("RightWheels", "derecha")):
            obj.addProperty(
                "App::PropertyLinkListHidden", name, "Robot", f"Uniones de las ruedas de la {text}"
            )
        _addProperties(obj, DRIVE_PROPERTIES, "Tracción")

<<<<<<< HEAD
    def onDocumentRestored(self, obj):
        _addProperties(obj, DRIVE_PROPERTIES, "Tracción")

=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    def execute(self, _obj):
        pass

    def dumps(self):
        return None

    def loads(self, _state):
        return None


def findGroup(assembly):
    for obj in assembly.Group:
        if hasattr(obj, "RobotItemsGroup"):
            return obj
    return None


def getGroup(assembly):
    group = findGroup(assembly)
    if group is None:
        group = assembly.newObject("App::DocumentObjectGroup", "RobotItems")
        group.Label = "Robot"
        group.addProperty("App::PropertyBool", "RobotItemsGroup", "Robot", "Elementos del robot")
        group.setEditorMode("RobotItemsGroup", 2)
    return group


def frames(assembly):
    group = findGroup(assembly)
    items = group.Group if group else []
    return [o for o in items if getattr(o, "RobotItem", None) in KIND_LABELS]


def findDrive(assembly):
    group = findGroup(assembly)
    for obj in group.Group if group else []:
        if getattr(obj, "RobotItem", None) == "DiffDrive":
            return obj
    return None


def createFrame(assembly, kind, component, position, label=None):
    """Crea un marco o sensor en `position` (respecto al ensamblaje) sujeto a `component`."""
    obj = getGroup(assembly).newObject("App::FeaturePython", kind)
    obj.Label = label or DEFAULT_NAMES[kind]
    RobotFrame(obj, kind)
    obj.Component = component
    setPosition(assembly, obj, position)
    if App.GuiUp:
        from .RobotItemsGui import ViewProviderRobotItem

        ViewProviderRobotItem(obj.ViewObject)
    return obj


def setPosition(assembly, obj, position):
    obj.LocalPlacement = componentPlacement(assembly, obj.Component).inverse() * position
    obj.Position = position


def createDrive(assembly, left, right):
    obj = getGroup(assembly).newObject("App::FeaturePython", "DiffDrive")
    obj.Label = "Tracción diferencial"
    RobotDrive(obj)
    obj.LeftWheels, obj.RightWheels = left, right
    if App.GuiUp:
        from .RobotItemsGui import ViewProviderRobotItem

        ViewProviderRobotItem(obj.ViewObject)
    return obj


<<<<<<< HEAD
def _setOptional(component, name, kind, value, text):
    """Guarda un dato propio de una pieza. Con None lo quita."""
    if value is None:
        if hasattr(component, name):
            component.removeProperty(name)
        return
    if not hasattr(component, name):
        component.addProperty(kind, name, "Robot", text)
    setattr(component, name, value)


=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
def contactFriction(component):
    """Fricción propia de una pieza, o None si usa la general."""
    return getattr(component, FRICTION_PROPERTY, None)


def setContactFriction(component, value):
<<<<<<< HEAD
    text = "Coeficiente de fricción en Gazebo"
    _setOptional(component, FRICTION_PROPERTY, "App::PropertyFloat", value, text)


def realMass(component):
    """Masa pesada de una pieza en gramos, o None si se calcula con su material."""
    return getattr(component, MASS_PROPERTY, None)


def setRealMass(component, value):
    text = "Masa real en gramos: sustituye a la calculada con el material"
    _setOptional(component, MASS_PROPERTY, "App::PropertyFloat", value, text)


def collisionShape(component):
    """Forma de colisión propia (clave de COLLISION_LABELS), o None si usa la general."""
    value = getattr(component, COLLISION_PROPERTY, None)
    return value if value in COLLISION_LABELS else None


def setCollisionShape(component, value):
    text = "Forma de colisión: " + ", ".join(COLLISION_LABELS)
    _setOptional(component, COLLISION_PROPERTY, "App::PropertyString", value, text)
=======
    if value is None:
        if hasattr(component, FRICTION_PROPERTY):
            component.removeProperty(FRICTION_PROPERTY)
        return
    if not hasattr(component, FRICTION_PROPERTY):
        component.addProperty(
            "App::PropertyFloat", FRICTION_PROPERTY, "Robot", "Coeficiente de fricción en Gazebo"
        )
    setattr(component, FRICTION_PROPERTY, value)
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
