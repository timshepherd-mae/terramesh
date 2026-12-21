# -*- coding: utf-8 -*-
"""
QGIS Processing Provider for TerraMesh Corridor Authoring.
"""

import os
from qgis.PyQt.QtGui import QIcon
from qgis.core import QgsProcessingProvider

from .mesh_algorithm import BuildAdaptiveCorridorMeshAlgorithm


class TerraMeshProcessingProvider(QgsProcessingProvider):
    def id(self):
        return 'terramesh_authoring'

    def name(self):
        return self.tr('TerraMesh Corridor Authoring')

    def icon(self):
        icon_path = os.path.join(os.path.dirname(__file__), 'icon.svg')
        if os.path.exists(icon_path):
            return QIcon(icon_path)
        return super().icon()

    def loadAlgorithms(self):
        self.addAlgorithm(BuildAdaptiveCorridorMeshAlgorithm())
