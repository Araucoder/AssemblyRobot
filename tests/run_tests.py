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

freecad.__path__.insert(0, os.path.join(ROOT, "freecad"))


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
