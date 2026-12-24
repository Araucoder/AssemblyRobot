# SPDX-License-Identifier: LGPL-2.1-or-later
"""Ejecuta las pruebas: freecadcmd tests/run_tests.py (o freecad, para usar la masa nativa).

Variable opcional ASSEMBLYROBOT_REPORT: archivo donde se guarda el informe.
"""

import io
import os
import sys
import unittest

import FreeCAD as App

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path[:0] = [HERE, ROOT]

import freecad  # noqa: E402

# Se prueba siempre esta copia, aunque haya otra versión instalada como addon.
freecad.__path__ = [os.path.join(ROOT, "freecad"), *freecad.__path__]
for module in [m for m in sys.modules if m.startswith("freecad.assemblyrobot")]:
    del sys.modules[module]
if hasattr(freecad, "assemblyrobot"):
    del freecad.assemblyrobot

import freecad.assemblyrobot  # noqa: E402

if not os.path.samefile(os.path.dirname(freecad.assemblyrobot.__file__),
                        os.path.join(ROOT, "freecad", "assemblyrobot")):  # fmt: skip
    raise RuntimeError("se está probando otra copia de AssemblyRobot")


def run():
    stream = io.StringIO()
    suite = unittest.defaultTestLoader.loadTestsFromName("TestRobotModel")
    result = unittest.TextTestRunner(stream=stream, verbosity=2).run(suite)
    text = stream.getvalue()
    App.Console.PrintMessage(text)
    if os.environ.get("ASSEMBLYROBOT_REPORT"):
        with open(os.environ["ASSEMBLYROBOT_REPORT"], "w", encoding="utf-8") as file:
            file.write(text)
    os._exit(0 if result.wasSuccessful() else 1)


if App.GuiUp:
    from PySide import QtCore

    QtCore.QTimer.singleShot(1500, run)
else:
    run()
