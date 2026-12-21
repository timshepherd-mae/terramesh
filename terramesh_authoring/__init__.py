# -*- coding: utf-8 -*-
"""
TerraMesh Corridor Authoring — QGIS Plugin Entry Point (QGIS 3.28 - 4.99)
"""


def classFactory(iface):
    from .plugin import TerraMeshPlugin
    return TerraMeshPlugin(iface)
