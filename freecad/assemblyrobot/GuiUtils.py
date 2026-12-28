# SPDX-License-Identifier: LGPL-2.1-or-later
"""Piezas comunes de los diálogos."""

import traceback

import FreeCAD as App
import FreeCADGui as Gui
from PySide import QtCore, QtWidgets

from .UtilsRobot import RobotError, findAssembly

TITLE = "AssemblyRobot"


def isCommandActive():
    if App.ActiveDocument is None or Gui.Control.activeDialog():
        return False
    return any(o.isDerivedFrom("Assembly::AssemblyObject") for o in App.ActiveDocument.Objects)


def showError(text):
    QtWidgets.QMessageBox.critical(Gui.getMainWindow(), TITLE, text)


def requireAssembly():
    assembly = findAssembly()
    if assembly is None:
        showError(
            "Hay varios ensamblajes en el documento. Activa o selecciona el que quieres usar."
        )
    return assembly


class Progress:
    """Ventana de progreso cancelable, compatible con los avisos (índice, total, texto)."""

    def __init__(self, title):
        self.dialog = QtWidgets.QProgressDialog(title, "Cancelar", 0, 1, Gui.getMainWindow())
        self.dialog.setWindowTitle(TITLE)
        self.dialog.setWindowModality(QtCore.Qt.ApplicationModal)
        self.dialog.setMinimumDuration(0)
        self.dialog.setAutoClose(False)
        self.dialog.setAutoReset(False)
        self.title = title

    def __call__(self, index, total, text):
        self.dialog.setMaximum(total)
        self.dialog.setLabelText(f"{self.title}\n{text}")
        self.dialog.setValue(index)
        return not self.dialog.wasCanceled()

    def __enter__(self):
        self.dialog.show()
        return self

    def __exit__(self, *_):
        self.dialog.close()
        self.dialog.deleteLater()


def guarded(function):
    """Muestra los errores al usuario en vez de dejarlos solo en la consola."""

    def wrapper(*args, **kwargs):
        try:
            return function(*args, **kwargs)
        except RobotError as err:
            showError(str(err))
        except Exception as err:  # noqa: BLE001 - se informa y se deja el detalle en consola
            App.Console.PrintError(traceback.format_exc())
            showError(f"Error inesperado: {err}\nEl detalle está en la vista de informe.")
        return None

    return wrapper


def makeTable(headers, rows):
    table = QtWidgets.QTableWidget(len(rows), len(headers))
    table.setHorizontalHeaderLabels(headers)
    table.verticalHeader().hide()
    table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
    table.setAlternatingRowColors(True)
    for r, row in enumerate(rows):
        for c, text in enumerate(row):
            table.setItem(r, c, QtWidgets.QTableWidgetItem(str(text)))
    table.resizeColumnsToContents()
    return table


def messageList(messages):
    widget = QtWidgets.QPlainTextEdit()
    widget.setReadOnly(True)
    order = {"error": 0, "aviso": 1, "info": 2}
    lines = [
        f"{level.upper()}: {text}" for level, text in sorted(messages, key=lambda m: order[m[0]])
    ]
    widget.setPlainText("\n".join(lines) or "Sin avisos.")
    return widget
