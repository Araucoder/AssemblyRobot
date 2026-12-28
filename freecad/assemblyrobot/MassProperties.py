# SPDX-License-Identifier: LGPL-2.1-or-later
"""Propiedades de masa de los eslabones.

Los valores salen de la función nativa de FreeCAD (comando Std_MassProperties). Como no tiene
API de Python, se abre su panel, se pulsa «Guardar» y se lee el objeto Measure::Result que crea,
que contiene los valores sin redondear. Después se deshace esa operación.

Std_MassProperties cuenta una sola vez una pieza App::Part que se repite mediante enlaces si se
mide el ensamblaje entero. Para evitarlo se le pasa cada sólido por su ruta completa, y además se
contrasta el resultado con un cálculo directo sobre la geometría.

Unidades internas: mm, kg y kg*mm^2.
"""

import FreeCAD as App

COMMAND = "Std_MassProperties"
DEFAULT_DENSITY = 1e-6  # kg/mm^3: la que usa Std_MassProperties si no hay material
TOLERANCE = 1e-3


class MassData:
    """Masa, centro de gravedad e inercia respecto a él, en los ejes del marco indicado."""

    def __init__(self, mass, com, inertia, volume, source):
        self.mass = mass
        self.com = com
        self.inertia = inertia  # lista 3x3, convención de tensor (Ixy = -∫xy dm)
        self.volume = volume
        self.source = source

    def inFrame(self, placement):
        """Los mismos datos expresados en el marco `placement`."""
        inv = placement.inverse()
        rot = rotationRows(inv.Rotation)
        tmp = matMul(rot, self.inertia)
        inertia = matMul(tmp, transpose(rot))
        return MassData(self.mass, inv.multVec(self.com), inertia, self.volume, self.source)


<<<<<<< HEAD
    def scaled(self, mass):
        """El mismo cuerpo con otra masa total y la misma distribución."""
        factor = mass / self.mass
        inertia = [[v * factor for v in row] for row in self.inertia]
        return MassData(mass, self.com, inertia, self.volume, "masa real")


def boxMass(mass, size, placement):
    """Masa repartida en una caja centrada en `placement`. Con lados nulos es puntual."""
    x, y, z = (v * v for v in size)
    k = mass / 12.0
    diagonal = (k * (y + z), k * (x + z), k * (x + y))
    inertia = [[diagonal[r] if r == c else 0.0 for c in range(3)] for r in range(3)]
    data = MassData(mass, App.Vector(), inertia, 0.0, "masa añadida")
    return data.inFrame(placement.inverse())


def combine(parts):
    """Suma varios cuerpos expresados en el mismo marco."""
    parts = [part for part in parts if part is not None]
    if len(parts) < 2:
        return parts[0] if parts else None
    mass = sum(part.mass for part in parts)
    center = App.Vector()
    for part in parts:
        center += part.com * (part.mass / mass)
    total = [[0.0] * 3 for _ in range(3)]
    for part in parts:
        d = part.com - center
        for r in range(3):
            for c in range(3):
                shift = (d.dot(d) if r == c else 0.0) - d[r] * d[c]
                total[r][c] += part.inertia[r][c] + part.mass * shift
    source = " + ".join(dict.fromkeys(part.source for part in parts))
    return MassData(mass, center, total, sum(part.volume for part in parts), source)


=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
def rotationRows(rotation):
    cols = [rotation.multVec(App.Vector(*v)) for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
    return [[c[i] for c in cols] for i in range(3)]


def matMul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def transpose(m):
    return [list(row) for row in zip(*m)]


def densityOf(obj):
    """(densidad en kg/mm^3, nombre del material, True si es un valor real del material)."""
    source, seen = obj, set()
    while source is not None and source not in seen and not hasattr(source, "ShapeMaterial"):
        seen.add(source)
        source = source.getLinkedObject(False) if hasattr(source, "getLinkedObject") else None
    material = getattr(source, "ShapeMaterial", None)
    if material is None:
        return DEFAULT_DENSITY, "", False
    if material.Name == "Default" or not material.hasPhysicalProperty("Density"):
        return DEFAULT_DENSITY, material.Name, False
    quantity = material.getPhysicalValue("Density")
    value = getattr(quantity, "Value", quantity)
    if not value:
        return DEFAULT_DENSITY, material.Name, False
    return float(value), material.Name, True


def computeFromShapes(items):
    """Cálculo directo con OpenCASCADE. `items` es una lista de (shape, densidad)."""
<<<<<<< HEAD
=======
    mass = volume = 0.0
    moment = App.Vector()
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    solids = []
    for shape, density in items:
        for solid in shape.Solids:
            m = solid.Volume * density
<<<<<<< HEAD
            i = solid.MatrixOfInertia
            rows = [[i.A[r * 4 + c] * density for c in range(3)] for r in range(3)]
            if m > 0:
                solids.append(MassData(m, solid.CenterOfMass, rows, solid.Volume, "OpenCASCADE"))
    return combine(solids)
=======
            com = solid.CenterOfMass
            i = solid.MatrixOfInertia
            rows = [[i.A[r * 4 + c] * density for c in range(3)] for r in range(3)]
            solids.append((m, com, rows))
            mass += m
            volume += solid.Volume
            moment += com * m
    if mass <= 0:
        return None
    center = moment * (1.0 / mass)
    total = [[0.0] * 3 for _ in range(3)]
    for m, com, rows in solids:
        d = com - center
        for r in range(3):
            for c in range(3):
                shift = (d.dot(d) if r == c else 0.0) - d[r] * d[c]
                total[r][c] += rows[r][c] + m * shift
    return MassData(mass, center, total, volume, "OpenCASCADE")
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e


def isNativeAvailable():
    if not App.GuiUp:
        return False
    import FreeCADGui as Gui

    return COMMAND in Gui.listCommands()


def _findButtonBox():
    import FreeCADGui as Gui
    from PySide import QtWidgets

    apply = QtWidgets.QDialogButtonBox.StandardButton.Apply
    main = Gui.getMainWindow()
    if not main.findChildren(QtWidgets.QLineEdit, "volumeEdit"):
        return None
    for box in main.findChildren(QtWidgets.QDialogButtonBox):
        if box.button(apply) is not None:
            return box.button(apply)
    return None


def _processEvents():
    from PySide import QtCore, QtWidgets

    QtWidgets.QApplication.processEvents(QtCore.QEventLoop.ExcludeUserInputEvents, 50)


def measureNative(root, subnames):
    """Mide con Std_MassProperties los subobjetos de `root`. Devuelve datos en el marco global."""
    import FreeCADGui as Gui

    doc = root.Document
    if Gui.Control.activeDialog():
        raise RuntimeError("hay otro panel de tareas abierto")

    before = {o.Name for o in doc.Objects}
    undoCount = doc.UndoCount
    saved = [(s.Object, s.SubElementNames) for s in Gui.Selection.getSelectionEx("", 0)]
    result = None
    try:
        Gui.Selection.clearSelection()
        for sub in subnames:
            Gui.Selection.addSelection(doc.Name, root.Name, sub)
        Gui.runCommand(COMMAND)
        button = None
        for _ in range(40):
            _processEvents()
            button = _findButtonBox()
            if button is not None and button.isEnabled():
                break
        if button is None:
            raise RuntimeError("no se abrió el panel de Std_MassProperties")
        button.click()
        for obj in doc.Objects:
            if obj.Name not in before and hasattr(obj, "CenterOfGravityX"):
                result = _readResult(obj)
        if result is None:
            raise RuntimeError("Std_MassProperties no devolvió ningún resultado")
    finally:
        if Gui.Control.activeDialog():
            Gui.Control.closeDialog()
        _processEvents()
        if doc.UndoCount > undoCount and doc.UndoNames[0] == "Add Mass Properties":
            doc.undo()
        for name in [o.Name for o in doc.Objects if o.Name not in before]:
            if doc.getObject(name) is not None:
                doc.removeObject(name)
        Gui.Selection.clearSelection()
        for obj, subs in saved:
            for sub in subs or ("",):
                Gui.Selection.addSelection(obj.Document.Name, obj.Name, sub)
    return result


def _readResult(obj):
    if obj.Mode != "Center of gravity":
        raise RuntimeError("Std_MassProperties no está en modo «centro de gravedad»")

    def val(name):
        return float(getattr(obj, name).Value)

    ixy, ixz, iyz = val("InertiaJxy"), val("InertiaJzx"), val("InertiaJzy")
    inertia = [
        [val("InertiaJox"), ixy, ixz],
        [ixy, val("InertiaJoy"), iyz],
        [ixz, iyz, val("InertiaJoz")],
    ]
    com = App.Vector(*(val("CenterOfGravity" + a) for a in "XYZ"))
    return MassData(val("Mass"), com, inertia, val("Volume"), COMMAND)


def difference(a, b):
    """Mayor diferencia relativa entre dos resultados (masa, centro de gravedad e inercia)."""
    size = max(abs(a.volume), 1e-12) ** (1.0 / 3.0)
    scale = max(max(abs(v) for v in row) for row in b.inertia) or 1e-12
    worst = abs(a.mass - b.mass) / max(abs(b.mass), 1e-12)
    worst = max(worst, (a.com - b.com).Length / size)
    for r in range(3):
        for c in range(3):
            worst = max(worst, abs(a.inertia[r][c] - b.inertia[r][c]) / scale)
    return worst


def measureLeaves(assembly, leaves, log):
    """Propiedades de masa de un eslabón en el marco del ensamblaje.

    `leaves` son objetos Leaf (RobotModel) y `log(nivel, texto)` recibe los avisos.
    """
    check = computeFromShapes([(leaf.shape, leaf.density) for leaf in leaves])
    if check is None:
        return None
    if not isNativeAvailable():
        log("aviso", "Std_MassProperties no está disponible: masa calculada con OpenCASCADE.")
        return check
    try:
        native = measureNative(assembly, [leaf.subname for leaf in leaves])
    except RuntimeError as err:
        log("aviso", f"No se pudo usar Std_MassProperties ({err}): masa calculada con OpenCASCADE.")
        return check
    native = native.inFrame(assembly.getGlobalPlacement())
    diff = difference(native, check)
    if diff > TOLERANCE:
        log(
            "aviso",
            f"Std_MassProperties da {native.mass:.6g} kg y la geometría {check.mass:.6g} kg "
            f"(diferencia máxima {diff:.1%}): se usa el valor de la geometría.",
        )
        return check
    return native
