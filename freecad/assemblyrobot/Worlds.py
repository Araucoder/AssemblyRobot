# SPDX-License-Identifier: LGPL-2.1-or-later
"""Biblioteca de mundos de Gazebo Sim que se pueden exportar junto al robot.

Los mundos del usuario viven en su carpeta de datos de FreeCAD, no en la del complemento, porque el
Addon Manager borra esta última al actualizar. Cada mundo es una subcarpeta con su `.sdf`, sus
mallas y sus texturas. También vale dejar allí un `.sdf` suelto o una carpeta copiada a mano.
"""

import os
import re
import shutil
import tempfile
import xml.dom.expatbuilder
from xml.parsers.expat import ExpatError

import FreeCAD as App

from . import SimulationFiles
from .UtilsRobot import RobotError, sanitizeName, uniqueName

BUILTIN = {
    "rooms": ("Dos habitaciones", SimulationFiles.ROOMS_WORLD),
    "sensors": ("Paredes para probar sensores", SimulationFiles.SENSORS_WORLD),
}
EXTENSIONS = (".sdf", ".world")
IGNORED = shutil.ignore_patterns(".git", "__pycache__")

# Etiquetas de SDF, además de <uri>, cuyo texto es un archivo.
_FILE_TAGS = {
    "albedo_map", "ambient_occlusion_map", "cubemap_uri", "diffuse", "emissive_map",
    "environment_map", "filename", "light_map", "metalness_map", "normal", "normal_map",
    "roughness_map", "specular_map", "glossiness_map",
}  # fmt: skip
_HAS_EXTENSION = re.compile(r"\.[A-Za-z]\w{1,5}$")
_SCHEME = re.compile(r"^([A-Za-z][\w+.-]+)://")  # sin confundir la unidad de Windows, C:/
# Archivos que nombran a otros: texturas de Collada, OBJ, MTL y glTF.
_NESTED = {
    ".dae": re.compile(r"<init_from>\s*(?:<ref>)?\s*([^<]+?)\s*<"),
    ".obj": re.compile(r"^\s*mtllib\s+(.+?)\s*$", re.M),
    ".mtl": re.compile(r"^\s*(?:map_\w+|bump|disp|decal|refl|norm)\s+(?:-\S+\s+[\d.]+\s+)*(.+?)\s*$", re.M),
    ".gltf": re.compile(r'"uri"\s*:\s*"((?!data:)[^"]+)"'),
}  # fmt: skip

# El mundo vacío de Gazebo no carga los sensores, y muchos mundos tampoco. Si un mundo nombra algún
# sistema, Gazebo no añade los demás, y sin física ni órdenes no se puede cargar el robot.
_SYSTEMS = [
    ("Physics", "gz-sim-physics-system", ""),
    ("UserCommands", "gz-sim-user-commands-system", ""),
    ("SceneBroadcaster", "gz-sim-scene-broadcaster-system", ""),
    ("Contact", "gz-sim-contact-system", ""),
    ("Imu", "gz-sim-imu-system", ""),
    ("Sensors", "gz-sim-sensors-system", "<render_engine>ogre2</render_engine>"),
]


class World:
    def __init__(self, name, file=None, folder=None):
        self.name = name  # nombre al exportar y para `world:=`
        self.file = file  # None en los incluidos en la mesa
        self.folder = folder  # carpeta propia, o None si es un archivo suelto

    @property
    def builtin(self):
        return self.file is None

    @property
    def path(self):
        return self.folder or self.file


def libraryFolder():
    return os.path.join(App.getUserAppDataDir(), "AssemblyRobot", "worlds")


def builtinText(name):
    return SimulationFiles.world(name, BUILTIN[name][1])


# ---------------------------------------------------------------------------------------------
# Lectura de SDF


# Muchos mundos llevan «--» en los comentarios: Gazebo lo acepta, pero XML no.
_COMMENT = re.compile(rb"<!--(.*?)-->", re.S)


def _cleanComment(match):
    return b"<!--" + re.sub(rb"-(?=-)|-$", b"- ", match.group(1)) + b"-->"


def _parse(path):
    """Árbol del SDF. Conserva comentarios y prefijos como `gz:`, que Gazebo lee tal cual."""
    try:
        with open(path, "rb") as file:
            text = _COMMENT.sub(_cleanComment, file.read())
        # Así, sin escapar, guarda Gazebo el origen de un robot cargado desde ROS.
        text = re.sub(rb"://<(\w+-string)>", rb"://&lt;\1&gt;", text)
        document = xml.dom.expatbuilder.parseString(text, namespaces=False)
    except (ExpatError, ValueError, LookupError) as err:
        raise RobotError(f"«{os.path.basename(path)}» no es un XML válido: {err}") from None
    except OSError as err:
        raise RobotError(f"No se pudo leer «{path}»: {err.strerror}") from None
    return document


def _children(node, *tags):
    return [c for c in node.childNodes if c.nodeType == c.ELEMENT_NODE and c.tagName in tags]


def _worldNode(document, path):
    name = os.path.basename(path)
    root = document.documentElement
    worlds = _children(root, "world") if root.tagName == "sdf" else []
    if not worlds:
        raise RobotError(f"«{name}» no es un mundo de Gazebo: falta <sdf><world>.")
    if len(worlds) > 1:
        raise RobotError(f"«{name}» contiene varios mundos. Deja uno por archivo.")
    return worlds[0]


def _text(node):
    return "".join(c.data for c in node.childNodes if c.nodeType in (3, 4)).strip()


def _setText(node, text):
    for child in list(node.childNodes):
        node.removeChild(child)
    node.appendChild(node.ownerDocument.createTextNode(text))


def _references(root):
    """Elementos cuyo texto nombra un archivo o un modelo."""
    for node in root.getElementsByTagName("*"):
        text = _text(node)
        if not text or text.startswith("__"):
            continue
        if node.tagName == "uri":
            # Los materiales de Gazebo Classic no existen en Gazebo Sim, que los ignora.
            if node.parentNode.nodeName != "script":
                yield node, text
        elif node.tagName in _FILE_TAGS and _HAS_EXTENSION.search(text):
            yield node, text


def _isWorldFile(path):
    if not path.lower().endswith(EXTENSIONS):
        return False
    try:
        _worldNode(_parse(path), path)
    except RobotError:
        return False
    return True


# ---------------------------------------------------------------------------------------------
# Copia de un mundo con todo lo que usa


class Copy:
    """Copia un mundo y sus archivos a `target`. Sin `target` solo comprueba si falta algo."""

    def __init__(self, source, target=None, name="", searchParents=True):
        self.source = os.path.abspath(source)
        self.target = target
        self.name = name
        self.missing = []  # referencias que no se encuentran
        self.online = []  # modelos que Gazebo descarga
        self.notes = []
        self._done = {}
        self._used = set()
        base = os.path.dirname(self.source)
        self.base = base
        self.roots = [base, os.path.join(base, "models")]
        if searchParents:
            # Estructura habitual: paquete/worlds/x.sdf y paquete/models/.
            parent = os.path.dirname(base)
            self.roots += [parent, os.path.join(parent, "models"), os.path.dirname(parent)]
            paths = os.environ.get("GZ_SIM_RESOURCE_PATH", "").split(os.pathsep)
            self.roots += [p for p in paths if p]
            self.roots.append(os.path.join(os.path.expanduser("~"), ".gazebo", "models"))
        self.document = _parse(self.source)
        self.world = _worldNode(self.document, self.source)
        self._removeRobots()
        self._replaceClassic()
        self._scan(self.document, base, rewrite=True)
        self.models = [
            m.getAttribute("name") or _text((_children(m, "name", "uri") or [m])[0])
            for m in _children(self.world, "model", "include")
        ]

    def addSystems(self):
        """Añade los sistemas que necesitan el robot y sus sensores."""
        present = {p.getAttribute("name").split("::")[-1] for p in _children(self.world, "plugin")}
        first = self.world.firstChild
        for name, file, inner in _SYSTEMS:
            if name in present:
                continue
            text = f'<plugin filename="{file}" name="gz::sim::systems::{name}">{inner}</plugin>'
            node = xml.dom.expatbuilder.parseString(text, namespaces=False).documentElement
            self.world.insertBefore(self.document.importNode(node, True), first)
            self.world.insertBefore(self.document.createTextNode("\n"), first)

    def write(self):
        path = os.path.join(self.target, self.name + ".sdf")
        os.makedirs(self.target, exist_ok=True)
        text = self.document.documentElement.toxml()
        with open(path, "w", encoding="utf-8", newline="\n") as file:
            file.write('<?xml version="1.0"?>\n' + text + "\n")
        return path

    def _removeRobots(self):
        """Un mundo guardado desde Gazebo con el robot dentro lo cargaría dos veces."""
        for model in _children(self.world, "model"):
            plugins = _children(model, "plugin")
            if any("ros2_control" in p.getAttribute("filename") for p in plugins):
                self.world.removeChild(model)
                self.notes.append(f"Se quita el robot «{model.getAttribute('name')}» del mundo.")
        for include in _children(self.world, "include"):
            # Así guarda Gazebo lo que se cargó desde ROS: sin archivo, no se puede recuperar.
            if any(re.search(r"<\w+-string>", _text(u)) for u in _children(include, "uri")):
                name = "".join(_text(n) for n in _children(include, "name")) or "sin nombre"
                self.world.removeChild(include)
                self.notes.append(f"Se quita el robot «{name}» del mundo.")

    def _replaceClassic(self):
        """`sun` y `ground_plane` venían con Gazebo Classic, pero no con Gazebo Sim."""
        pieces = {"sun": SimulationFiles.SUN, "ground_plane": SimulationFiles.GROUND}
        for include in _children(self.world, "include"):
            uri = _text((_children(include, "uri") or [include])[0]).rstrip("/")
            name = uri.removeprefix("model://")
            if name in pieces and not self._find(name, self.base):
                node = xml.dom.expatbuilder.parseString(pieces[name], namespaces=False)
                new = self.document.importNode(node.documentElement, True)
                self.world.replaceChild(new, include)

    def _find(self, relative, folder):
        relative = relative.strip("/")
        for root in [folder, *self.roots]:
            path = os.path.join(root, *relative.split("/"))
            if relative and os.path.exists(path):
                return os.path.abspath(path)
        return None

    def _scan(self, root, folder, rewrite):
        for node, text in _references(root):
            scheme = _SCHEME.match(text)
            scheme = scheme.group(1).lower() if scheme else ""
            if scheme in ("http", "https"):
                self._note(self.online, text)
            elif scheme in ("model", "package"):
                self._package(text, folder)
            elif scheme in ("", "file"):
                self._file(node, text, folder, rewrite)

    def _package(self, uri, folder):
        """model://nombre/… va a models/nombre, que el lanzador añade a la ruta de Gazebo."""
        relative = uri.split("://", 1)[1].strip("/")
        if ".." in relative.split("/"):
            self._note(self.missing, uri)
            return
        name, _, inner = relative.partition("/")
        model = self._find(name, folder)
        isModel = model and any(
            os.path.isfile(os.path.join(model, f)) for f in ("model.config", "model.sdf")
        )
        if isModel:
            self._copyTree(model, os.path.join("models", name))
            if inner and not os.path.exists(os.path.join(model, *inner.split("/"))):
                self._note(self.missing, uri)
            return
        path = self._find(relative, folder)
        if path is None:
            self._note(self.missing, uri)
        else:
            self._copy(path, os.path.join("models", *relative.split("/")))

    def _file(self, node, text, folder, rewrite):
        plain = re.sub(r"^file://", "", text)
        path = _localPath(plain, self.source) or self._find(plain, folder)
        if path is None:
            self._note(self.missing, text)
            return
        path = os.path.abspath(path)
        if not rewrite:
            # Archivo de un modelo: ya se ha copiado con él, salvo que esté fuera.
            if not _inside(path, folder):
                self._note(self.missing, text)
            return
        if _inside(path, self.base):
            relative = os.path.relpath(path, self.base)
        elif path in self._done:
            relative = self._done[path]
        else:
            stem, extension = os.path.splitext(os.path.basename(path))
            # Cada archivo de fuera lleva su carpeta, para no mezclar texturas con igual nombre.
            relative = os.path.join("resources", uniqueName(stem, self._used), stem + extension)
        self._copy(path, relative)
        clean = relative.replace("\\", "/")
        if clean != text:
            _setText(node, clean)

    def _copy(self, path, relative):
        if path in self._done:
            return
        self._done[path] = relative
        if os.path.isdir(path):
            self._copyTree(path, relative)
            return
        if path.lower().endswith(".sdf") and os.path.dirname(path) != self.base:
            self._copyTree(os.path.dirname(path), os.path.dirname(relative))  # modelo sin nombre
            return
        self._put(path, relative)
        pattern = _NESTED.get(os.path.splitext(path)[1].lower())
        if pattern is None:
            return
        with open(path, encoding="utf-8", errors="replace") as file:
            names = set(pattern.findall(file.read()))
        for name in names:
            name = re.sub(r"^file://", "", name).replace("%20", " ").replace("\\", "/")
            nested = os.path.normpath(os.path.join(os.path.dirname(path), name))
            inner = os.path.normpath(os.path.join(os.path.dirname(relative), name))
            if not _HAS_EXTENSION.search(name):
                continue  # identificador interno de Collada
            if os.path.isabs(name) or inner.startswith("..") or not os.path.isfile(nested):
                self._note(self.missing, f"{os.path.basename(path)} → {name}")
            else:
                self._copy(nested, inner)

    def _copyTree(self, folder, relative):
        key = ("tree", folder)
        if key in self._done:
            return
        self._done[key] = relative
        if self.target and not _inside(self.target, folder):
            shutil.copytree(
                folder, os.path.join(self.target, relative), ignore=IGNORED, dirs_exist_ok=True
            )
        for name in sorted(os.listdir(folder)):
            if name.lower().endswith(".sdf"):
                path = os.path.join(folder, name)
                self._scan(_parse(path), folder, rewrite=False)

    def _put(self, path, relative):
        if self.target:
            full = os.path.join(self.target, relative)
            os.makedirs(os.path.dirname(full), exist_ok=True)
            if os.path.abspath(full) != path:
                shutil.copyfile(path, full)

    @staticmethod
    def _note(items, text):
        if text not in items:
            items.append(text)


def _localPath(path, source):
    """Archivo al que apunta una ruta absoluta, o None. Traduce las de WSL si se abre en Windows."""
    options = [path] if os.path.isabs(path) else []
    if os.name == "nt" and path.startswith("/"):
        drive = re.match(r"/mnt/([a-z])/(.*)", path)
        if drive:
            options.append(f"{drive.group(1).upper()}:/{drive.group(2)}")
        # Un mundo de //wsl.localhost/<distribución>/… nombra archivos de esa misma distribución.
        share = re.match(r"//wsl(?:\.localhost|\$)/[^/]+", source.replace("\\", "/"), re.I)
        if share:
            options.append(share.group(0) + path)
    return next((os.path.abspath(p) for p in options if os.path.exists(p)), None)


def _inside(path, folder):
    path, folder = (os.path.normcase(os.path.abspath(p)) for p in (path, folder))
    return path == folder or path.startswith(folder.rstrip("\\/") + os.sep)


# ---------------------------------------------------------------------------------------------
# Biblioteca


def listWorlds():
    """Mundos incluidos en la mesa y, después, los guardados."""
    worlds = [World(name) for name in BUILTIN]
    folder = libraryFolder()
    used = set(BUILTIN)
    if not os.path.isdir(folder):
        return worlds
    for entry in sorted(os.listdir(folder), key=str.lower):
        path = os.path.join(folder, entry)
        if entry.startswith("."):
            continue
        if os.path.isdir(path):
            file = _mainFile(path)
            if file:
                worlds.append(World(uniqueName(entry, used, "world"), file, path))
        elif entry.lower().endswith(EXTENSIONS):
            name = uniqueName(os.path.splitext(entry)[0], used, "world")
            worlds.append(World(name, path))
    return worlds


def _mainFile(folder):
    files = [f for f in sorted(os.listdir(folder)) if f.lower().endswith(EXTENSIONS)]
    own = [f for f in files if os.path.splitext(f)[0] == os.path.basename(folder)]
    for name in own + [f for f in files if f not in own]:
        path = os.path.join(folder, name)
        if len(files) == 1 or name in own or _isWorldFile(path):
            return path
    return None


def findWorld(name):
    for world in listWorlds():
        if world.name == name:
            return world
    raise RobotError(f"El mundo «{name}» ya no está en la biblioteca.")


def inspect(world):
    """Comprueba un mundo guardado sin copiar nada."""
    try:
        return Copy(world.file, searchParents=False)
    except OSError as err:
        raise RobotError(f"No se pudo leer «{world.name}»: {err}") from None


def suggestedName(path):
    return sanitizeName(os.path.splitext(os.path.basename(path))[0], "world")


def importWorld(path, name=None, replace=None):
    """Guarda en la biblioteca una copia de `path` con sus modelos, mallas y texturas.

    Devuelve (mundo, copia), donde la copia dice qué falta. `replace` es el mundo al que sustituye.
    """
    library = libraryFolder()
    if _inside(path, library):
        raise RobotError("Ese archivo ya está en la biblioteca de mundos.")
    used = {w.name for w in listWorlds()}
    if replace is not None:
        used.discard(replace.name)
        name = replace.name
    name = uniqueName(name or suggestedName(path), used, "world")
    try:
        os.makedirs(library, exist_ok=True)
        # Se prepara aparte para no dejar un mundo a medias si algo falla.
        temporary = tempfile.mkdtemp(prefix=".nuevo_", dir=library)
        try:
            copy = Copy(path, temporary, name)
            copy.write()
            if replace is not None:
                removeWorld(replace)
            os.rename(temporary, os.path.join(library, name))
        except BaseException:
            shutil.rmtree(temporary, ignore_errors=True)
            raise
    except (OSError, shutil.Error) as err:
        raise RobotError(f"No se pudo guardar el mundo: {err}") from None
    return findWorld(name), copy


def renameWorld(world, name):
    """Cambia el nombre con el que se exporta el mundo."""
    name = sanitizeName(name, "world")
    if name == world.name:
        return world
    if name in {w.name for w in listWorlds()}:
        raise RobotError(f"Ya hay un mundo llamado «{name}».")
    library = libraryFolder()
    try:
        if world.folder:
            target = os.path.join(library, name)
            os.rename(world.folder, target)
            old = os.path.join(target, os.path.basename(world.file))
        else:
            target, old = library, world.file
        os.rename(old, os.path.join(target, name + ".sdf"))
    except OSError as err:
        raise RobotError(f"No se pudo cambiar el nombre: {err}") from None
    return findWorld(name)


def removeWorld(world):
    """Manda un mundo guardado a la papelera."""
    from PySide import QtCore

    if world.builtin or not _inside(world.path, libraryFolder()):
        raise RobotError("Los mundos incluidos en la mesa no se pueden quitar.")
    if not QtCore.QFile(world.path).moveToTrash():
        raise RobotError(f"No se pudo mandar «{world.name}» a la papelera. ¿Está abierto?")


def exportWorld(world, folder, robotName, log):
    """Escribe el mundo en `folder`/worlds, listo para el robot. Devuelve los archivos escritos."""
    if world.builtin:
        relative = f"worlds/{world.name}.sdf"
        full = os.path.join(folder, "worlds", world.name + ".sdf")
        os.makedirs(os.path.dirname(full), exist_ok=True)
        with open(full, "w", encoding="utf-8", newline="\n") as file:
            file.write(builtinText(world.name))
        return [relative]
    target = os.path.join(folder, "worlds", world.name)
    if _inside(target, libraryFolder()):
        raise RobotError("No se puede exportar el robot dentro de la biblioteca de mundos.")
    try:
        copy = Copy(world.file, target, world.name, searchParents=world.folder is None)
        if world.folder:
            # Entera, por si usa algún archivo que no se ha sabido reconocer.
            main = os.path.basename(world.file)

            def ignore(path, names):
                own = [main] if path == world.folder else []
                return set(IGNORED(path, names)) | set(own)

            shutil.copytree(world.folder, target, ignore=ignore, dirs_exist_ok=True)
        copy.addSystems()
        copy.write()
    except (OSError, shutil.Error) as err:
        raise RobotError(f"No se pudo exportar el mundo «{world.name}»: {err}") from None
    for text in copy.missing:
        log("aviso", f"Al mundo «{world.name}» le falta «{text}»: Gazebo puede no abrirlo bien.")
    if robotName in copy.models:
        log(
            "aviso",
            f"El mundo «{world.name}» ya tiene un modelo llamado «{robotName}»: Gazebo no cargará "
            "el robot. Cambia el nombre de uno de los dos.",
        )
    written = []
    for path, _, names in os.walk(target):
        relative = os.path.relpath(path, folder).replace("\\", "/")
        written += [f"{relative}/{name}" for name in names]
    return written
