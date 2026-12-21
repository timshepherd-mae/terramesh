# -*- coding: utf-8 -*-
"""
Main plugin controller registering the Dockable Corridor Authoring Panel
and the QGIS Processing Provider.
"""

import os
from qgis.PyQt.QtCore import QCoreApplication, Qt
from qgis.PyQt.QtGui import QIcon
from qgis.PyQt.QtWidgets import QAction
from qgis.core import QgsApplication

from .processing_provider import TerraMeshProcessingProvider
from .dock_widget import TerraMeshDockWidget


class TerraMeshPlugin:
    def __init__(self, iface):
        self.iface = iface
        self.plugin_dir = os.path.dirname(__file__)
        self.provider = None
        self.action = None
        self.dock = None
        self.menu_name = self.tr('TerraMesh Corridor Authoring')

    def tr(self, message):
        return QCoreApplication.translate('TerraMeshPlugin', message)

    def initProcessing(self):
        self.provider = TerraMeshProcessingProvider()
        QgsApplication.processingRegistry().addProvider(self.provider)

    def initGui(self):
        self.initProcessing()

        icon_path = os.path.join(self.plugin_dir, 'icon.svg')
        self.action = QAction(
            QIcon(icon_path),
            self.tr('TerraMesh Corridor Authoring'),
            self.iface.mainWindow(),
        )
        self.action.setCheckable(True)
        self.action.setStatusTip(
            self.tr('Open TerraMesh Corridor Authoring & Curvature-Adaptive OBJ Dock')
        )
        self.action.triggered.connect(self.toggle_dock)

        self.iface.addToolBarIcon(self.action)
        self.iface.addPluginToMenu(self.menu_name, self.action)

    def unload(self):
        if self.provider is not None:
            QgsApplication.processingRegistry().removeProvider(self.provider)
            self.provider = None

        if self.dock is not None:
            if hasattr(self.dock, 'cleanup_map_tools'):
                self.dock.cleanup_map_tools()
            self.iface.removeDockWidget(self.dock)
            self.dock.deleteLater()
            self.dock = None

        if self.action is not None:
            self.iface.removePluginMenu(self.menu_name, self.action)
            self.iface.removeToolBarIcon(self.action)
            self.action = None

    def toggle_dock(self, checked=None):
        if self.dock is None:
            self.dock = TerraMeshDockWidget(self.iface, parent=self.iface.mainWindow())
            self.dock.visibilityChanged.connect(self._on_dock_visibility)
            right_area = getattr(Qt, 'RightDockWidgetArea', None)
            if right_area is None:
                right_area = Qt.DockWidgetArea.RightDockWidgetArea
            self.iface.addDockWidget(right_area, self.dock)

        if self.dock.isVisible() and checked is False:
            self.dock.hide()
        else:
            if (
                self.dock.line_layer_combo.currentLayer() is None
                and self.dock.poly_layer_combo.currentLayer() is None
                and self.dock.junc_layer_combo.currentLayer() is None
            ):
                self.dock.reconnect_project_layers(silent=True)
            else:
                self.dock.refresh_detected_crs()
            self.dock.show()
            self.dock.raise_()

    def _on_dock_visibility(self, visible):
        if self.action is not None:
            self.action.blockSignals(True)
            self.action.setChecked(bool(visible))
            self.action.blockSignals(False)
