# SPDX-License-Identifier: LGPL-2.1-or-later
"""Utilidades comunes: rutas, nombres válidos para ROS y acceso al ensamblaje."""

import os
import re
import unicodedata

import FreeCAD as App

ICON_DIR = os.path.join(os.path.dirname(__file__), "resources", "icons")


class RobotError(Exception):
    """Problema que impide continuar y que se muestra al usuario tal cual."""


def iconPath(name):
    return os.path.join(ICON_DIR, name + ".svg").replace("\\", "/")


def preferences():
    return App.ParamGet("User parameter:BaseApp/Preferences/Mod/AssemblyRobot")


def sanitizeName(text, fallback="item"):
    """Convierte una etiqueta en un nombre válido para URDF y ROS (a-z, 0-9, _)."""
    text = unicodedata.normalize("NFKD", text).encode("ascii", "ignore").decode()
    text = re.sub(r"[^0-9a-zA-Z]+", "_", text).strip("_").lower()
    text = re.sub(r"_+", "_", text)
    if not text:
        text = fallback
    if not text[0].isalpha():
        text = fallback + "_" + text
    return text


def uniqueName(text, used, fallback="item"):
    """Igual que sanitizeName, pero sin repetir ninguno de los nombres de `used`."""
    base = sanitizeName(text, fallback)
    name, i = base, 2
    while name in used:
        name = f"{base}_{i}"
        i += 1
    used.add(name)
    return name


def findAssembly():
    """Ensamblaje sobre el que se trabaja: el activo, el seleccionado o el único del documento."""
    doc = App.ActiveDocument
    if doc is None:
        return None
    if App.GuiUp:
        import FreeCADGui as Gui
        import UtilsAssembly

        active = UtilsAssembly.activeAssembly()
        if active is not None:
            return active
        for obj in Gui.Selection.getSelection():
            if obj.isDerivedFrom("Assembly::AssemblyObject"):
                return obj

    found = [o for o in doc.Objects if o.isDerivedFrom("Assembly::AssemblyObject")]
    roots = [o for o in found if not o.getParentGeoFeatureGroup()]
    candidates = roots or found
    return candidates[0] if len(candidates) == 1 else None
