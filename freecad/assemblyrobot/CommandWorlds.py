# SPDX-License-Identifier: LGPL-2.1-or-later
"""Gestor de la biblioteca de mundos de Gazebo."""

import os

import FreeCADGui as Gui
from PySide import QtCore, QtGui, QtWidgets

from . import GuiUtils, Worlds
from .UtilsRobot import RobotError, iconPath, preferences, sanitizeName


def _plural(count, one, many):
    return f"{count} {one if count == 1 else many}"


class WorldsDialog(QtWidgets.QDialog):
    def __init__(self, parent=None):
        super().__init__(parent or Gui.getMainWindow())
        self.setWindowTitle("Mundos de Gazebo")
        self.resize(620, 420)
        layout = QtWidgets.QVBoxLayout(self)
        text = QtWidgets.QLabel(
            "Guarda aquí tus mundos para elegirlos al exportar un robot. Se copian con sus "
            "modelos, mallas y texturas, y se conservan al actualizar la mesa."
        )
        text.setWordWrap(True)
        layout.addWidget(text)

        row = QtWidgets.QHBoxLayout()
        self.list = QtWidgets.QListWidget()
        self.list.currentRowChanged.connect(self._showDetails)
        row.addWidget(self.list, 2)
        self.details = QtWidgets.QPlainTextEdit()
        self.details.setReadOnly(True)
        row.addWidget(self.details, 3)
        layout.addLayout(row)

        buttons = QtWidgets.QHBoxLayout()
        self.addButton = self._button("Añadir mundo…", self.addWorld, buttons)
        self.renameButton = self._button("Cambiar nombre…", self.renameWorld, buttons)
        self.removeButton = self._button("Quitar", self.removeWorld, buttons)
        buttons.addStretch()
        self.openButton = self._button("Abrir carpeta", self.openFolder, buttons)
        layout.addLayout(buttons)
        close = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Close)
        close.rejected.connect(self.reject)
        layout.addWidget(close)
        self.reload()

    @staticmethod
    def _button(text, action, layout):
        button = QtWidgets.QPushButton(text)
        button.setAutoDefault(False)
        button.clicked.connect(lambda *_: action())
        layout.addWidget(button)
        return button

    def reload(self, name=None):
        self.worlds = Worlds.listWorlds()
        self.list.clear()
        for world in self.worlds:
            self.list.addItem(world.name + (" (incluido)" if world.builtin else ""))
        names = [w.name for w in self.worlds]
        self.list.setCurrentRow(names.index(name) if name in names else 0)

    def current(self):
        row = self.list.currentRow()
        return self.worlds[row] if 0 <= row < len(self.worlds) else None

    def _showDetails(self, *_):
        world = self.current()
        saved = world is not None and not world.builtin
        self.renameButton.setEnabled(saved)
        self.removeButton.setEnabled(saved)
        if world is None:
            self.details.clear()
        elif world.builtin:
            self.details.setPlainText(f"{Worlds.BUILTIN[world.name][0]}.\nIncluido en la mesa.")
        else:
            try:
                self.details.setPlainText(describe(Worlds.inspect(world)))
            except RobotError as err:
                self.details.setPlainText(f"No se puede usar:\n{err}")

    @GuiUtils.guarded
    def addWorld(self):
        pref = preferences()
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self,
            "Añadir mundo",
            pref.GetString("WorldSource", os.path.expanduser("~")),
            "Mundos de Gazebo (*.sdf *.world)",
        )
        if not path:
            return
        pref.SetString("WorldSource", os.path.dirname(path))
        name, replace = Worlds.suggestedName(path), None
        same = [w for w in self.worlds if w.name == name and not w.builtin]
        if same:
            box = QtWidgets.QMessageBox(self)
            box.setWindowTitle(GuiUtils.TITLE)
            box.setText(f"Ya hay un mundo llamado «{name}».")
            replacing = box.addButton("Sustituirlo", QtWidgets.QMessageBox.AcceptRole)
            box.addButton("Guardar los dos", QtWidgets.QMessageBox.ActionRole)
            cancel = box.addButton(QtWidgets.QMessageBox.Cancel)
            box.exec()
            if box.clickedButton() in (cancel, None):
                return
            if box.clickedButton() is replacing:
                replace = same[0]
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            world, copy = Worlds.importWorld(path, name, replace)
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        self.reload(world.name)
        if copy.missing:
            # Lo encontrado ya se ha guardado: los detalles solo ven la copia, sin las notas.
            QtWidgets.QMessageBox.warning(self, GuiUtils.TITLE, describe(copy))
        elif copy.notes:
            QtWidgets.QMessageBox.information(self, GuiUtils.TITLE, "\n".join(copy.notes))

    @GuiUtils.guarded
    def renameWorld(self):
        world = self.current()
        name, ok = QtWidgets.QInputDialog.getText(
            self, "Cambiar nombre", "Nombre del mundo", text=world.name
        )
        if ok and name.strip():
            self.reload(Worlds.renameWorld(world, sanitizeName(name, "world")).name)

    @GuiUtils.guarded
    def removeWorld(self):
        world = self.current()
        answer = QtWidgets.QMessageBox.question(
            self, GuiUtils.TITLE, f"¿Mandar el mundo «{world.name}» a la papelera?"
        )
        if answer == QtWidgets.QMessageBox.Yes:
            Worlds.removeWorld(world)
            self.reload()

    @GuiUtils.guarded
    def openFolder(self):
        folder = Worlds.libraryFolder()
        os.makedirs(folder, exist_ok=True)
        QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(folder))


def describe(copy):
    """Texto con el contenido del mundo y lo que le falta."""
    lines = [_plural(len(copy.models), "modelo", "modelos")]
    lines += [f"  {name}" for name in copy.models[:15]]
    if len(copy.models) > 15:
        lines.append(f"  … y {len(copy.models) - 15} más")
    if copy.missing:
        lines += ["", "No se encuentra:", *(f"  {text}" for text in copy.missing)]
        lines.append("Gazebo puede no abrir bien este mundo.")
    if copy.online:
        lines += ["", "Gazebo lo descargará de Internet la primera vez:"]
        lines += [f"  {text}" for text in copy.online]
    if copy.notes:
        lines += ["", *copy.notes]
    return "\n".join(lines)


class WorldPicker(QtWidgets.QWidget):
    """Lista para marcar los mundos que se exportan y elegir con cuál se abre Gazebo."""

    AUTOMATIC = "Automático, según el robot"

    def __init__(self):
        super().__init__()
        layout = QtWidgets.QGridLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.list = QtWidgets.QListWidget()
        self.list.setMaximumHeight(96)
        self.list.itemChanged.connect(self._updateStart)
        layout.addWidget(self.list, 0, 0, 1, 2)
        self.manage = QtWidgets.QPushButton("Mundos…")
        self.manage.setAutoDefault(False)
        self.manage.clicked.connect(self._manage)
        layout.addWidget(self.manage, 0, 2, QtCore.Qt.AlignTop)
        layout.addWidget(QtWidgets.QLabel("Al abrir Gazebo"), 1, 0)
        self.start = QtWidgets.QComboBox()
        layout.addWidget(self.start, 1, 1, 1, 2)
        layout.setColumnStretch(1, 1)
        pref = preferences()
        self._fill(pref.GetString("Worlds", "").split(","))
        self._select(pref.GetString("StartWorld", ""))

    def _fill(self, checked):
        self.list.blockSignals(True)
        self.list.clear()
        for world in Worlds.listWorlds():
            item = QtWidgets.QListWidgetItem(world.name)
            item.setFlags(QtCore.Qt.ItemIsEnabled | QtCore.Qt.ItemIsUserCheckable)
            marked = world.name in checked
            item.setCheckState(QtCore.Qt.Checked if marked else QtCore.Qt.Unchecked)
            if world.builtin:
                item.setToolTip(Worlds.BUILTIN[world.name][0])
            self.list.addItem(item)
        self.list.blockSignals(False)
        self._updateStart()

    def _select(self, name):
        self.start.setCurrentIndex(max(0, self.start.findData(name)))

    def _updateStart(self, changed=None):
        name = self.start.currentData()
        self.start.clear()
        self.start.addItem(self.AUTOMATIC, "")
        for world in self.names():
            self.start.addItem(world, world)
        # Quien marca su primer mundo quiere verlo al abrir Gazebo.
        if changed is not None and not name and len(self.names()) == 1:
            name = changed.text()
        self._select(name)

    def _manage(self):
        known = {self.list.item(i).text() for i in range(self.list.count())}
        checked, start = self.names(), self.start.currentData()
        WorldsDialog(self).exec()
        new = [w.name for w in Worlds.listWorlds() if w.name not in known]
        self._fill(checked + new)
        self._select(start or (new[0] if new else ""))

    def names(self):
        items = [self.list.item(i) for i in range(self.list.count())]
        return [i.text() for i in items if i.checkState() == QtCore.Qt.Checked]

    def save(self):
        pref = preferences()
        pref.SetString("Worlds", ",".join(self.names()))
        pref.SetString("StartWorld", self.start.currentData() or "")


class CommandWorlds:
    def GetResources(self):
        return {
            "Pixmap": iconPath("AssemblyRobot_Worlds"),
            "MenuText": "Mundos de Gazebo",
            "ToolTip": "Guarda mundos de Gazebo para exportarlos junto al robot",
        }

    def IsActive(self):
        return not Gui.Control.activeDialog()

    @GuiUtils.guarded
    def Activated(self, *_):
        WorldsDialog().exec()


Gui.addCommand("AssemblyRobot_Worlds", CommandWorlds())
