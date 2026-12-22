# -*- coding: utf-8 -*-
"""
Simplified 4-Tab Dockable QGIS Authoring Panel (QgsDockWidget) for TerraMesh Corridor Authoring v4.6.2.

  Tab 1 — Draw:
    * 6 color-coded element cards (Road, Rail, Water, Utility, Footpath, Common Area)
    * 3 same-type connection cards (Junction / Slip-Lane, Roundabout, Layby) + Auto-Detect button
    * Self-contained Draw, Select/Edit, Commit/Save, Undo, and Cancel/Esc buttons
      (auto-commits directly to GeoPackage/layer — zero QGIS toolbar edit saving needed)
    * Real-time map-unit rubberband jigs for corridors, polygons, junctions, roundabouts & laybys
    * Dual-mode Live Attributes Palette (changes attributes mid-draw OR edits clicked features
      with instant parametric geometry regeneration for connections)
    * Friendly one-click setup dialog when clicking Draw with no layers loaded yet

  Tab 2 — Build & Export:
    * Dedicated raster inputs (DTM, DSM, Aerial GeoTIFF/XYZ/WMS), GeoTIFF CRS confirmation,
      texture sizing/baking, progress/log, and Build Mesh & Export OBJ button

  Tab 3 — Settings:
    * Granular under-the-bonnet variables (curvature planar deviation, cell bounds,
      junction/roundabout/fillet kernel defaults, exterior surface, OBJ Y-Up/Z-Up axis,
      .prj sidecars, live jig visual toggles)

  Tab 4 — Overflow:
    * GeoPackage creation, existing vector layer binding (Corridors, Polygons, Connections),
      map-unit style application, and custom attribute column-name field overrides
"""

import json
import os
from qgis.PyQt.QtCore import QCoreApplication, Qt
from qgis.PyQt.QtGui import QColor
from qgis.PyQt.QtWidgets import (
    QCheckBox,
    QColorDialog,
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSlider,
    QSpinBox,
    QTabWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)
from qgis.core import (
    QgsCategorizedSymbolRenderer,
    QgsCoordinateTransform,
    QgsGeometry,
    QgsLineSymbol,
    QgsMapLayerProxyModel,
    QgsPointXY,
    QgsProcessingFeedback,
    QgsProject,
    QgsRendererCategory,
    QgsSingleSymbolRenderer,
    QgsVectorLayer,
    QgsWkbTypes,
)
from qgis.gui import QgsDockWidget, QgsFileWidget, QgsMapLayerComboBox, QgsProjectionSelectionWidget

from .dxf_exporter import write_3d_breaklines_dxf
from .junction_solver import (
    detect_same_type_junctions,
    parse_anchor_meta,
    regenerate_connection_geometry_from_meta,
)
from .layer_manager import (
    commit_new_feature,
    create_styled_geopackage_layers,
    delete_existing_feature,
    discover_terramesh_project_layers,
    ensure_fields_and_style_existing_layer,
    ensure_junction_layer,
    ensure_junction_schema_fields,
    ensure_vector_schema_fields,
    promote_single_junction_feature,
    replace_auto_detected_junctions,
    save_project_layer_bindings,
    suggest_default_gpkg_path,
    update_existing_feature_attributes,
    upgrade_legacy_junction_features,
)
from .map_tools import (
    TerraMeshCorridorEditTool,
    TerraMeshDrawTool,
    TerraMeshJunctionTool,
    TerraMeshLaybyTool,
    TerraMeshRoundaboutTool,
    TerraMeshSelectTool,
)
from .mesh_engine import build_adaptive_curvature_mesh
from .obj_exporter import write_adaptive_crs_obj_bundle
from .styles import (
    CORRIDOR_CATEGORIES,
    DEFAULT_TYPE_BAKE_COLORS,
    apply_junction_style,
    contrast_text_hex,
    format_css_color_label,
)

_SAVE_FILE_MODE = (
    QgsFileWidget.StorageMode.SaveFile
    if hasattr(QgsFileWidget, 'StorageMode')
    else QgsFileWidget.SaveFile
)
_DIALOG_ACCEPTED = (
    QDialog.DialogCode.Accepted
    if hasattr(QDialog, 'DialogCode')
    else QDialog.Accepted
)
_MSG_YES = (
    QMessageBox.StandardButton.Yes
    if hasattr(QMessageBox, 'StandardButton')
    else QMessageBox.Yes
)
_MSG_NO = (
    QMessageBox.StandardButton.No
    if hasattr(QMessageBox, 'StandardButton')
    else QMessageBox.No
)
_QT_HORIZONTAL = (
    Qt.Orientation.Horizontal
    if hasattr(Qt, 'Orientation')
    else Qt.Horizontal
)

_Z_RULE_ITEMS = [
    ('Bare-Earth DTM', 'dtm'),
    ('Surface DSM', 'dsm'),
    ('Fixed Constant Z', 'fixed_z'),
    ('Smooth Blend to Main Edge', 'blend'),
]

_JUNCTION_KIND_ITEMS = [
    ('Curved Junction (T / Y)', 'junction'),
    ('Tapered Slip-Lane', 'slip_lane'),
    ('Tapered Connector (Corridor <-> Corridor)', 'taper_connector'),
    ('Corridor Bend (Filleted Curve)', 'corridor_bend'),
    ('Roundabout Slip (Single)', 'roundabout_slip'),
    ('Dual Roundabout Slip (2 Handles)', 'dual_roundabout_slip'),
    ('Roundabout Arm (Legacy)', 'roundabout_arm'),
    ('Annular Roundabout', 'roundabout'),
    ('Parent-Snapped Layby', 'layby'),
]

_ISLAND_SURFACE_ITEMS = [
    ('Surface DSM (Trees / Mound)', 'dsm'),
    ('Bare-Earth DTM (Ground)', 'dtm'),
]

_CONNECTION_CARDS = [
    ('junction', 'Junction / Slip', '#D97706'),
    ('taper_connector', 'Tapered Connector', '#8B5CF6'),
    ('corridor_bend', 'Bend (Filleted)', '#EC4899'),
    ('roundabout', 'Roundabout', '#0EA5E9'),
    ('layby', 'Layby', '#10B981'),
]

_CATEGORY_BY_KEY = {row[0]: row for row in CORRIDOR_CATEGORIES}


class _DockFeedback(QgsProcessingFeedback):
    def __init__(self, progress_bar: QProgressBar, log_box: QTextEdit):
        super().__init__()
        self._bar = progress_bar
        self._log = log_box

    def setProgress(self, progress):
        self._bar.setValue(int(max(0, min(100, progress))))
        QCoreApplication.processEvents()

    def pushInfo(self, info):
        self._log.append(f'[INFO] {info}')
        QCoreApplication.processEvents()

    def pushWarning(self, warning):
        self._log.append(f'[WARN] {warning}')
        QCoreApplication.processEvents()

    def reportError(self, error, fatalError=False):
        self._log.append(f'[ERROR] {error}')
        QCoreApplication.processEvents()


class _QuickLayerSetupDialog(QDialog):
    """Friendly one-click setup prompt shown when a user clicks Draw without layers loaded."""

    def __init__(self, default_path: str, crs_label: str, parent=None):
        super().__init__(parent)
        self.setWindowTitle('Set Up TerraMesh Layers')
        self.setMinimumWidth(420)
        self.choice = 'cancel'

        root = QVBoxLayout(self)
        intro = QLabel(
            'No TerraMesh corridor, polygon, or connection layers are loaded yet.\n'
            'Create pre-styled GeoPackage layers now to start drawing immediately, '
            'or bind your own existing vector layers in the Overflow tab.'
        )
        intro.setWordWrap(True)
        root.addWidget(intro)

        form = QFormLayout()
        self.path_picker = QgsFileWidget()
        self.path_picker.setStorageMode(_SAVE_FILE_MODE)
        self.path_picker.setFilter('GeoPackage (*.gpkg)')
        self.path_picker.setFilePath(default_path)
        form.addRow('GeoPackage File:', self.path_picker)

        crs_lbl = QLabel(crs_label)
        crs_lbl.setWordWrap(True)
        form.addRow('Target CRS:', crs_lbl)
        root.addLayout(form)

        btn_row = QHBoxLayout()
        create_btn = QPushButton('Create Styled Layers & Draw')
        create_btn.setDefault(True)
        create_btn.clicked.connect(self._on_create)

        existing_btn = QPushButton('Use Existing Layers (Overflow)')
        existing_btn.clicked.connect(self._on_existing)

        cancel_btn = QPushButton('Cancel')
        cancel_btn.clicked.connect(self.reject)

        btn_row.addWidget(create_btn)
        btn_row.addWidget(existing_btn)
        btn_row.addWidget(cancel_btn)
        root.addLayout(btn_row)

    def _on_create(self):
        self.choice = 'create'
        self.accept()

    def _on_existing(self):
        self.choice = 'overflow'
        self.accept()

    def selected_path(self) -> str:
        return self.path_picker.filePath().strip()


class TerraMeshDockWidget(QgsDockWidget):
    def __init__(self, iface, parent=None):
        super().__init__('TerraMesh Corridor Authoring', parent)
        self.iface = iface
        self.setObjectName('terramesh_authoring_dock')

        # Authoring state:
        # 'idle' | 'drawing' | 'selecting' | 'editing' | 'placing_junction' | 'placing_roundabout' | 'placing_layby'
        self._mode = 'idle'
        self._active_type = 'road'
        self._active_is_polygon = False
        self._active_conn_card = None  # None or 'junction' | 'roundabout' | 'layby'
        self._editing_layer = None
        self._editing_fid = None
        self._editing_dirty = False
        self._editing_is_connection = False
        self._editing_live_junction_tool = False
        self._editing_live_roundabout_tool = False
        self._editing_live_layby_tool = False
        self._editing_live_corridor_tool = False
        self._editing_anchor_meta = {}
        self._prev_map_tool = None
        self._syncing_palette = False
        self._switching_tool = False
        self._reconnecting_layers = False
        self._dxf_breakline_color = '#FF5500'
        self._type_colors = dict(DEFAULT_TYPE_BAKE_COLORS)
        self._type_color_btns = {}

        canvas = self.iface.mapCanvas()
        self._draw_tool = TerraMeshDrawTool(canvas)
        self._draw_tool.pointsChanged.connect(self._on_draw_points_changed)
        self._draw_tool.widthWheelChanged.connect(self._on_corridor_width_wheel)
        self._draw_tool.snapPreviewChanged.connect(self._on_draw_snap_preview)
        self._draw_tool.commitRequested.connect(self._commit_active_action)
        self._draw_tool.cancelRequested.connect(self._cancel_active_action)
        self._draw_tool.toolDeactivated.connect(self._on_map_tool_external_deactivate)

        self._select_tool = TerraMeshSelectTool(canvas)
        self._select_tool.featurePicked.connect(self._on_feature_picked)
        self._select_tool.emptyClicked.connect(self._on_empty_select_click)
        self._select_tool.cancelRequested.connect(self._cancel_active_action)
        self._select_tool.toolDeactivated.connect(self._on_map_tool_external_deactivate)

        self._corridor_edit_tool = TerraMeshCorridorEditTool(canvas)
        self._corridor_edit_tool.geometryChanged.connect(self._on_corridor_vertex_changed)
        self._corridor_edit_tool.widthWheelChanged.connect(self._on_corridor_width_wheel)
        self._corridor_edit_tool.reselectRequested.connect(self._on_corridor_edit_reselect)
        self._corridor_edit_tool.extendModeChanged.connect(self._on_corridor_extend_mode_changed)
        self._corridor_edit_tool.splitModeChanged.connect(self._on_corridor_split_mode_changed)
        self._corridor_edit_tool.splitRequested.connect(self._on_corridor_split_requested)
        self._corridor_edit_tool.cancelRequested.connect(self._cancel_active_action)
        self._corridor_edit_tool.toolDeactivated.connect(self._on_map_tool_external_deactivate)

        # v4.2 Interactive Roundabout Jig: drag Center / Outer-Radius / Width handles; STRICT commit-only
        self._roundabout_tool = TerraMeshRoundaboutTool(canvas)
        self._roundabout_tool.stateChanged.connect(self._on_conn_tool_state_changed)
        self._roundabout_tool.radiusDragged.connect(self._on_roundabout_radius_dragged)
        self._roundabout_tool.widthDragged.connect(self._on_roundabout_width_dragged)
        self._roundabout_tool.cancelRequested.connect(self._cancel_active_action)
        self._roundabout_tool.toolDeactivated.connect(self._on_map_tool_external_deactivate)

        self._layby_tool = TerraMeshLaybyTool(canvas)
        self._layby_tool.stateChanged.connect(self._on_conn_tool_state_changed)
        self._layby_tool.paramsDragged.connect(self._on_layby_params_dragged)
        self._layby_tool.commitRequested.connect(self._commit_active_action)
        self._layby_tool.cancelRequested.connect(self._cancel_active_action)
        self._layby_tool.toolDeactivated.connect(self._on_map_tool_external_deactivate)

        # v4.0 Pair-Selected Junction Tool: STRICT commit-only (no double-click / auto-commit signal)
        self._junction_tool = TerraMeshJunctionTool(canvas)
        self._junction_tool.stateChanged.connect(self._on_conn_tool_state_changed)
        self._junction_tool.widthAdopted.connect(self._on_junction_width_adopted)
        self._junction_tool.pairTypeChanged.connect(self._on_junction_pair_type_changed)
        self._junction_tool.paramsDragged.connect(self._on_junction_params_dragged)
        self._junction_tool.bendParamsDragged.connect(self._on_bend_params_dragged)
        self._junction_tool.cancelRequested.connect(self._cancel_active_action)
        self._junction_tool.toolDeactivated.connect(self._on_map_tool_external_deactivate)

        self._build_ui()
        self._select_category_card('road')

        proj = QgsProject.instance()
        if proj is not None:
            try:
                proj.readProject.connect(self._on_project_read)
            except Exception:
                pass
            try:
                proj.cleared.connect(self._on_project_cleared)
            except Exception:
                pass

        self.reconnect_project_layers(silent=True)

    def _all_custom_tools(self) -> tuple:
        return (
            self._draw_tool,
            self._select_tool,
            self._corridor_edit_tool,
            self._roundabout_tool,
            self._layby_tool,
            self._junction_tool,
        )

    def cleanup_map_tools(self):
        """Safely unset all custom map tools, disconnect project hooks & remove rubberbands on plugin unload."""
        proj = QgsProject.instance()
        if proj is not None:
            for sig_name, slot in (('readProject', self._on_project_read), ('cleared', self._on_project_cleared)):
                try:
                    getattr(proj, sig_name).disconnect(slot)
                except Exception:
                    pass
        canvas = self.iface.mapCanvas()
        if canvas is not None:
            curr = canvas.mapTool()
            if curr in self._all_custom_tools():
                canvas.unsetMapTool(curr)
        for tool in self._all_custom_tools():
            tool.cleanup()

    def closeEvent(self, event):
        if self._mode in ('drawing', 'selecting', 'editing', 'placing_junction', 'placing_roundabout', 'placing_layby'):
            self._cancel_active_action()
        super().closeEvent(event)

    def _build_ui(self):
        container = QWidget()
        layout = QVBoxLayout(container)
        layout.setContentsMargins(6, 6, 6, 6)

        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_draw_tab(), '1. Draw')
        self.tabs.addTab(self._build_export_tab(), '2. Build & Export')
        self.tabs.addTab(self._build_settings_tab(), '3. Settings')
        self.tabs.addTab(self._build_overflow_tab(), '4. Overflow')
        layout.addWidget(self.tabs)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(container)
        self.setWidget(scroll)

    # ------------------------------------------------------------------
    # TAB 1: CLEAN SIMPLIFIED DRAW & LIVE ATTRIBUTES PALETTE
    # ------------------------------------------------------------------
    def _build_draw_tab(self):
        tab = QWidget()
        root = QVBoxLayout(tab)
        root.setSpacing(10)

        # 1. Visual Element Type Grid + Same-Type Connections Row
        type_group = QGroupBox('1. Element & Connection Type')
        type_v = QVBoxLayout(type_group)
        type_v.setSpacing(6)

        type_grid = QGridLayout()
        type_grid.setSpacing(6)
        self._type_buttons = {}

        for idx, (key, label, fill_hex, accent_hex, _w, _st, _zr, _gd, _gap) in enumerate(CORRIDOR_CATEGORIES):
            kind_tag = 'Area' if key == 'common_area' else 'Corridor'
            btn = QPushButton(f'{label} ({kind_tag})')
            btn.setCheckable(True)
            btn.setStyleSheet(
                f'QPushButton {{ text-align: left; padding: 6px 8px; border: 1px solid #475569; '
                f'border-left: 6px solid {accent_hex}; border-radius: 4px; }}'
                f'QPushButton:checked {{ font-weight: bold; border: 1px solid {accent_hex}; '
                f'border-left: 8px solid {accent_hex}; background-color: {fill_hex}; color: #FFFFFF; }}'
            )
            btn.clicked.connect(lambda _checked=False, k=key: self._on_type_card_clicked(k))
            self._type_buttons[key] = btn
            type_grid.addWidget(btn, idx // 2, idx % 2)
        type_v.addLayout(type_grid)

        conn_lbl = QLabel('Same-Type Corridor Connections:')
        conn_lbl.setStyleSheet('color: #94A3B8; font-size: 11px; padding-top: 2px;')
        type_v.addWidget(conn_lbl)

        conn_grid = QGridLayout()
        conn_grid.setSpacing(6)
        self._conn_buttons = {}
        for idx_c, (c_key, c_label, c_accent) in enumerate(_CONNECTION_CARDS):
            c_btn = QPushButton(c_label)
            c_btn.setCheckable(True)
            c_btn.setStyleSheet(
                f'QPushButton {{ padding: 5px 6px; border: 1px solid #475569; '
                f'border-left: 5px solid {c_accent}; border-radius: 4px; }}'
                f'QPushButton:checked {{ font-weight: bold; border: 1px solid {c_accent}; '
                f'background-color: {c_accent}; color: #FFFFFF; }}'
            )
            c_btn.clicked.connect(lambda _checked=False, ck=c_key: self._on_conn_card_clicked(ck))
            self._conn_buttons[c_key] = c_btn
            conn_grid.addWidget(c_btn, idx_c // 2, idx_c % 2)
        type_v.addLayout(conn_grid)
        root.addWidget(type_group)

        # 2. Self-Contained Draw / Select / Auto-Detect / Commit / Undo / Cancel Controls
        ctrl_group = QGroupBox('2. Draw & Save Controls')
        ctrl_layout = QVBoxLayout(ctrl_group)
        ctrl_layout.setSpacing(6)

        row_tools = QHBoxLayout()
        self.start_draw_btn = QPushButton('Draw Road Corridor')
        self.start_draw_btn.setStyleSheet(
            'QPushButton { font-weight: bold; padding: 7px 10px; background-color: #D97706; color: #FFFFFF; border-radius: 4px; }'
            'QPushButton:disabled { background-color: #64748B; color: #CBD5E1; }'
        )
        self.start_draw_btn.clicked.connect(self._begin_drawing)
        row_tools.addWidget(self.start_draw_btn, 2)

        self.select_edit_btn = QPushButton('Select / Edit')
        self.select_edit_btn.setCheckable(True)
        self.select_edit_btn.setToolTip(
            'Click any corridor, polygon, roundabout, or junction to edit vertices, drag jig handles & update attributes directly (no QGIS layer-edit mode needed)'
        )
        self.select_edit_btn.setStyleSheet(
            'QPushButton { padding: 7px 8px; border: 1px solid #64748B; border-radius: 4px; }'
            'QPushButton:checked { font-weight: bold; background-color: #2563EB; color: #FFFFFF; border-color: #3B82F6; }'
        )
        self.select_edit_btn.clicked.connect(self._toggle_select_mode)
        row_tools.addWidget(self.select_edit_btn, 1)

        self.auto_detect_btn = QPushButton('Auto-Detect')
        self.auto_detect_btn.setToolTip('Auto-detect same-type corridor junctions & slip-lanes into the editable Connections layer')
        self.auto_detect_btn.setStyleSheet(
            'QPushButton { padding: 7px 8px; border: 1px solid #0EA5E9; color: #38BDF8; border-radius: 4px; }'
            'QPushButton:hover { background-color: #0284C7; color: #FFFFFF; }'
        )
        self.auto_detect_btn.clicked.connect(self._auto_detect_junctions)
        row_tools.addWidget(self.auto_detect_btn, 1)
        ctrl_layout.addLayout(row_tools)

        row_actions = QHBoxLayout()
        self.commit_btn = QPushButton('Commit / Save')
        self.commit_btn.setStyleSheet(
            'QPushButton { font-weight: bold; padding: 7px 10px; background-color: #059669; color: #FFFFFF; border-radius: 4px; }'
            'QPushButton:disabled { background-color: #475569; color: #94A3B8; }'
        )
        self.commit_btn.clicked.connect(self._commit_active_action)
        row_actions.addWidget(self.commit_btn, 2)

        self.undo_pt_btn = QPushButton('Undo Pt')
        self.undo_pt_btn.clicked.connect(self._undo_last_draw_point)
        row_actions.addWidget(self.undo_pt_btn, 1)

        self.delete_btn = QPushButton('Delete')
        self.delete_btn.setToolTip('Delete the currently selected element from its layer (asks for confirmation)')
        self.delete_btn.setStyleSheet(
            'QPushButton { font-weight: bold; padding: 7px 8px; background-color: #B91C1C; color: #FFFFFF; border-radius: 4px; }'
            'QPushButton:hover { background-color: #DC2626; }'
            'QPushButton:disabled { background-color: #334155; color: #64748B; }'
        )
        self.delete_btn.clicked.connect(self._delete_selected_feature)
        self.delete_btn.setEnabled(False)
        row_actions.addWidget(self.delete_btn, 1)

        self.cancel_btn = QPushButton('Cancel / Esc')
        self.cancel_btn.setStyleSheet(
            'QPushButton { padding: 7px 8px; border: 1px solid #DC2626; color: #EF4444; border-radius: 4px; }'
            'QPushButton:disabled { border-color: #475569; color: #94A3B8; }'
        )
        self.cancel_btn.clicked.connect(self._cancel_active_action)
        row_actions.addWidget(self.cancel_btn, 1)
        ctrl_layout.addLayout(row_actions)

        self.swap_pair_btn = QPushButton('Swap Host / Branch Corridor')
        self.swap_pair_btn.setToolTip('Switch which of the two selected corridors is the Host (Amber) vs Joining Branch (Cyan)')
        self.swap_pair_btn.setStyleSheet(
            'QPushButton { font-weight: bold; padding: 6px 10px; border: 1px solid #06B6D4; color: #22D3EE; border-radius: 4px; }'
            'QPushButton:hover { background-color: #0891B2; color: #FFFFFF; }'
            'QPushButton:disabled { border-color: #475569; color: #94A3B8; }'
        )
        self.swap_pair_btn.clicked.connect(self._on_swap_host_branch)
        self.swap_pair_btn.setVisible(False)
        ctrl_layout.addWidget(self.swap_pair_btn)

        self.split_corridor_btn = QPushButton('Split Corridor (Jig-Cut)')
        self.split_corridor_btn.setCheckable(True)
        self.split_corridor_btn.setToolTip(
            'Click a mid-section of the selected corridor to split it at a perpendicular jig-cut line and trim both new ends back slightly'
        )
        self.split_corridor_btn.setStyleSheet(
            'QPushButton { font-weight: bold; padding: 6px 10px; border: 1px solid #F59E0B; color: #FBBF24; border-radius: 4px; }'
            'QPushButton:hover { background-color: #B45309; color: #FFFFFF; }'
            'QPushButton:checked { background-color: #DC2626; color: #FFFFFF; border-color: #EF4444; }'
            'QPushButton:disabled { border-color: #475569; color: #94A3B8; }'
        )
        self.split_corridor_btn.clicked.connect(self._on_toggle_split_corridor)
        self.split_corridor_btn.setVisible(False)
        ctrl_layout.addWidget(self.split_corridor_btn)

        status_row = QHBoxLayout()
        self.draw_status_lbl = QLabel('Pick an element or connection type and click Draw, or click Auto-Detect / Select.')
        self.draw_status_lbl.setWordWrap(True)
        self.draw_status_lbl.setStyleSheet('color: #94A3B8; font-size: 11px; padding-top: 2px;')
        status_row.addWidget(self.draw_status_lbl, 1)

        self.quick_reconnect_btn = QPushButton('Reconnect')
        self.quick_reconnect_btn.setToolTip('Scan open QGIS project to hook up existing TerraMesh layers, append missing columns & promote legacy junctions')
        self.quick_reconnect_btn.setStyleSheet(
            'QPushButton { padding: 3px 7px; font-size: 11px; border: 1px solid #475569; color: #CBD5E1; border-radius: 3px; }'
            'QPushButton:hover { border-color: #38BDF8; color: #FFFFFF; background-color: #0369A1; }'
        )
        self.quick_reconnect_btn.clicked.connect(lambda: self.reconnect_project_layers(silent=False))
        status_row.addWidget(self.quick_reconnect_btn, 0)
        ctrl_layout.addLayout(status_row)
        root.addWidget(ctrl_group)

        # 3. Live Dual-Mode Attributes Palette
        self.palette_group = QGroupBox('3. Attributes Palette (Live During Creation & Editing)')
        pal_v = QVBoxLayout(self.palette_group)

        self.palette_mode_lbl = QLabel('Mode: Ready for New Element')
        self.palette_mode_lbl.setStyleSheet('font-weight: bold; color: #F59E0B; font-size: 11px;')
        pal_v.addWidget(self.palette_mode_lbl)

        self.palette_top_form = QFormLayout()

        self.pal_label = QLineEdit()
        self.pal_label.setPlaceholderText('Optional label (e.g. Main Road)')
        self.pal_label.textChanged.connect(self._on_palette_changed)
        self.palette_top_form.addRow('Label:', self.pal_label)

        self.pal_type = QComboBox()
        for key, label, *_rest in CORRIDOR_CATEGORIES:
            self.pal_type.addItem(label, key)
        self.pal_type.currentIndexChanged.connect(self._on_palette_type_changed)
        self.palette_top_form.addRow('Corridor Type:', self.pal_type)

        # Connection-specific attributes (progressively disclosed)
        self.pal_jkind_lbl = QLabel('Connection Kind:')
        self.pal_jkind = QComboBox()
        for label, code in _JUNCTION_KIND_ITEMS:
            self.pal_jkind.addItem(label, code)
        self.pal_jkind.currentIndexChanged.connect(self._on_palette_jkind_changed)
        self.palette_top_form.addRow(self.pal_jkind_lbl, self.pal_jkind)
        pal_v.addLayout(self.palette_top_form)

        # Left Hand Side group (Green rim / Lime diamond fillet / Teal box width)
        self.pal_lhs_group = QGroupBox('Left Hand Side (Green)')
        self.pal_lhs_group.setStyleSheet(
            'QGroupBox { border: 1px solid #10B981; border-radius: 4px; margin-top: 8px; padding-top: 6px; font-weight: bold; } '
            'QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; color: #10B981; }'
        )
        self.pal_lhs_form = QFormLayout(self.pal_lhs_group)
        self.pal_lhs_form.setContentsMargins(8, 6, 8, 6)
        self.pal_lhs_form.setSpacing(4)

        self.pal_fillet_l_lbl = QLabel('Fillet (m) [Lime ◆]:')
        self.pal_fillet_l = QDoubleSpinBox()
        self.pal_fillet_l.setRange(0.5, 80.0)
        self.pal_fillet_l.setSingleStep(0.5)
        self.pal_fillet_l.setDecimals(1)
        self.pal_fillet_l.setValue(8.0)
        self.pal_fillet_l.setToolTip('Left outer edge fillet curvature (drag Lime diamond handle on map)')
        self.pal_fillet_l.valueChanged.connect(self._on_palette_changed)
        self.pal_lhs_form.addRow(self.pal_fillet_l_lbl, self.pal_fillet_l)

        self.pal_slip_w_lbl = QLabel('Slip Width (m) [Teal ■]:')
        self.pal_slip_w = QDoubleSpinBox()
        self.pal_slip_w.setRange(1.5, 30.0)
        self.pal_slip_w.setSingleStep(0.5)
        self.pal_slip_w.setDecimals(1)
        self.pal_slip_w.setValue(6.0)
        self.pal_slip_w.setToolTip('Left slip lane width (drag Teal box handle on map)')
        self.pal_slip_w.valueChanged.connect(self._on_palette_changed)
        self.pal_lhs_form.addRow(self.pal_slip_w_lbl, self.pal_slip_w)
        pal_v.addWidget(self.pal_lhs_group)

        # Right Hand Side group (Pink rim / Rose diamond fillet / Violet box width)
        self.pal_rhs_group = QGroupBox('Right Hand Side (Pink)')
        self.pal_rhs_group.setStyleSheet(
            'QGroupBox { border: 1px solid #EC4899; border-radius: 4px; margin-top: 8px; padding-top: 6px; font-weight: bold; } '
            'QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; color: #EC4899; }'
        )
        self.pal_rhs_form = QFormLayout(self.pal_rhs_group)
        self.pal_rhs_form.setContentsMargins(8, 6, 8, 6)
        self.pal_rhs_form.setSpacing(4)

        self.pal_fillet_r_lbl = QLabel('Fillet (m) [Rose ◆]:')
        self.pal_fillet_r = QDoubleSpinBox()
        self.pal_fillet_r.setRange(0.5, 80.0)
        self.pal_fillet_r.setSingleStep(0.5)
        self.pal_fillet_r.setDecimals(1)
        self.pal_fillet_r.setValue(8.0)
        self.pal_fillet_r.setToolTip('Right outer edge fillet curvature (drag Rose diamond handle on map)')
        self.pal_fillet_r.valueChanged.connect(self._on_palette_changed)
        self.pal_rhs_form.addRow(self.pal_fillet_r_lbl, self.pal_fillet_r)

        self.pal_slip_w_r_lbl = QLabel('Slip Width (m) [Violet ■]:')
        self.pal_slip_w_r = QDoubleSpinBox()
        self.pal_slip_w_r.setRange(1.5, 30.0)
        self.pal_slip_w_r.setSingleStep(0.5)
        self.pal_slip_w_r.setDecimals(1)
        self.pal_slip_w_r.setValue(6.0)
        self.pal_slip_w_r.setToolTip('Right slip lane width (drag Violet box handle on map)')
        self.pal_slip_w_r.valueChanged.connect(self._on_palette_changed)
        self.pal_rhs_form.addRow(self.pal_slip_w_r_lbl, self.pal_slip_w_r)
        pal_v.addWidget(self.pal_rhs_group)

        # Corridor Bend Geometry group (Fillet Radius, Bend Segments, Leading & Trailing Tangents)
        self.pal_bend_group = QGroupBox('Bend Geometry (Corridor <-> Corridor)')
        self.pal_bend_group.setStyleSheet(
            'QGroupBox { border: 1px solid #EC4899; border-radius: 4px; margin-top: 8px; padding-top: 6px; font-weight: bold; } '
            'QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; color: #F472B6; }'
        )
        self.pal_bend_form = QFormLayout(self.pal_bend_group)
        self.pal_bend_form.setContentsMargins(8, 6, 8, 6)
        self.pal_bend_form.setSpacing(4)

        self.pal_bend_radius_lbl = QLabel('Fillet Radius (m) [Lime ◆]:')
        self.pal_bend_radius = QDoubleSpinBox()
        self.pal_bend_radius.setRange(0.5, 500.0)
        self.pal_bend_radius.setSingleStep(1.0)
        self.pal_bend_radius.setDecimals(1)
        self.pal_bend_radius.setValue(15.0)
        self.pal_bend_radius.setToolTip('Circular fillet centreline radius (drag Lime diamond handle on map)')
        self.pal_bend_radius.valueChanged.connect(self._on_palette_changed)
        self.pal_bend_form.addRow(self.pal_bend_radius_lbl, self.pal_bend_radius)

        self.pal_bend_segs_lbl = QLabel('Bend Segments [Teal ■]:')
        self.pal_bend_segs = QSpinBox()
        self.pal_bend_segs.setRange(1, 64)
        self.pal_bend_segs.setSingleStep(1)
        self.pal_bend_segs.setValue(8)
        self.pal_bend_segs.setToolTip('Number of straight segments in the filleted bend (drag Teal box handle outward/inward on map)')
        self.pal_bend_segs.valueChanged.connect(self._on_palette_changed)
        self.pal_bend_form.addRow(self.pal_bend_segs_lbl, self.pal_bend_segs)

        self.pal_bend_lead_lbl = QLabel('Leading Tangent (m) [Green ●]:')
        self.pal_bend_lead = QDoubleSpinBox()
        self.pal_bend_lead.setRange(0.0, 500.0)
        self.pal_bend_lead.setSingleStep(1.0)
        self.pal_bend_lead.setDecimals(1)
        self.pal_bend_lead.setValue(10.0)
        self.pal_bend_lead.setToolTip('Straight leading tangent length into bend on Corridor A (drag Green handle on map)')
        self.pal_bend_lead.valueChanged.connect(self._on_palette_changed)
        self.pal_bend_form.addRow(self.pal_bend_lead_lbl, self.pal_bend_lead)

        self.pal_bend_trail_lbl = QLabel('Trailing Tangent (m) [Pink ●]:')
        self.pal_bend_trail = QDoubleSpinBox()
        self.pal_bend_trail.setRange(0.0, 500.0)
        self.pal_bend_trail.setSingleStep(1.0)
        self.pal_bend_trail.setDecimals(1)
        self.pal_bend_trail.setValue(10.0)
        self.pal_bend_trail.setToolTip('Straight trailing tangent length out of bend on Corridor B (drag Pink handle on map)')
        self.pal_bend_trail.valueChanged.connect(self._on_palette_changed)
        self.pal_bend_form.addRow(self.pal_bend_trail_lbl, self.pal_bend_trail)
        pal_v.addWidget(self.pal_bend_group)

        # Layby Geometry group (Start/End Main Bay, Independent Start/End Linear Tapers, Main Width)
        self.pal_layby_group = QGroupBox('Layby Geometry (Handles on Map)')
        self.pal_layby_group.setStyleSheet(
            'QGroupBox { border: 1px solid #10B981; border-radius: 4px; margin-top: 8px; padding-top: 6px; font-weight: bold; } '
            'QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; color: #34D399; }'
        )
        self.pal_layby_form = QFormLayout(self.pal_layby_group)
        self.pal_layby_form.setContentsMargins(8, 6, 8, 6)
        self.pal_layby_form.setSpacing(4)

        self.pal_layby_taper_s_lbl = QLabel('Start Taper (m) [Lime ◆]:')
        self.pal_layby_taper_s = QDoubleSpinBox()
        self.pal_layby_taper_s.setRange(0.0, 150.0)
        self.pal_layby_taper_s.setSingleStep(1.0)
        self.pal_layby_taper_s.setDecimals(1)
        self.pal_layby_taper_s.setValue(12.0)
        self.pal_layby_taper_s.setToolTip('Start taper length (drag Lime diamond on map; 0.0 m = crisp 90° square cap end)')
        self.pal_layby_taper_s.valueChanged.connect(self._on_palette_changed)
        self.pal_layby_form.addRow(self.pal_layby_taper_s_lbl, self.pal_layby_taper_s)

        self.pal_layby_taper_e_lbl = QLabel('End Taper (m) [Rose ◆]:')
        self.pal_layby_taper_e = QDoubleSpinBox()
        self.pal_layby_taper_e.setRange(0.0, 150.0)
        self.pal_layby_taper_e.setSingleStep(1.0)
        self.pal_layby_taper_e.setDecimals(1)
        self.pal_layby_taper_e.setValue(12.0)
        self.pal_layby_taper_e.setToolTip('End taper length (drag Rose diamond on map; 0.0 m = crisp 90° square cap end)')
        self.pal_layby_taper_e.valueChanged.connect(self._on_palette_changed)
        self.pal_layby_form.addRow(self.pal_layby_taper_e_lbl, self.pal_layby_taper_e)

        self.pal_layby_len_lbl = QLabel('Main Bay [Green ● / Pink ●]:')
        self.pal_layby_len_val = QLabel('Click start & end on map')
        self.pal_layby_len_val.setWordWrap(True)
        self.pal_layby_len_val.setStyleSheet('color: #6EE7B7; font-weight: bold; font-size: 11px;')
        self.pal_layby_form.addRow(self.pal_layby_len_lbl, self.pal_layby_len_val)
        pal_v.addWidget(self.pal_layby_group)

        self.palette_form = QFormLayout()

        self.pal_taper_lbl = QLabel('Taper Length (m):')
        self.pal_taper_l = QDoubleSpinBox()
        self.pal_taper_l.setRange(2.0, 150.0)
        self.pal_taper_l.setSingleStep(2.0)
        self.pal_taper_l.setDecimals(1)
        self.pal_taper_l.setValue(18.0)
        self.pal_taper_l.valueChanged.connect(self._on_palette_changed)
        self.palette_form.addRow(self.pal_taper_lbl, self.pal_taper_l)

        self.pal_outer_lbl = QLabel('Outer Radius (m):')
        self.pal_outer_r = QDoubleSpinBox()
        self.pal_outer_r.setRange(4.0, 200.0)
        self.pal_outer_r.setSingleStep(1.0)
        self.pal_outer_r.setDecimals(1)
        self.pal_outer_r.setValue(18.0)
        self.pal_outer_r.valueChanged.connect(self._on_palette_changed)
        self.palette_form.addRow(self.pal_outer_lbl, self.pal_outer_r)

        self.pal_extra_w_lbl = QLabel('Carriageway / Extra Width (m):')
        self.pal_extra_w = QDoubleSpinBox()
        self.pal_extra_w.setRange(0.5, 60.0)
        self.pal_extra_w.setSingleStep(0.5)
        self.pal_extra_w.setDecimals(1)
        self.pal_extra_w.setValue(8.0)
        self.pal_extra_w.valueChanged.connect(self._on_palette_changed)
        self.palette_form.addRow(self.pal_extra_w_lbl, self.pal_extra_w)

        self.pal_auto_widths_lbl = QLabel('Auto Taper Widths:')
        self.pal_auto_widths_val = QLabel('Auto from source corridors')
        self.pal_auto_widths_val.setWordWrap(True)
        self.pal_auto_widths_val.setStyleSheet('color: #C4B5FD; font-weight: bold; font-size: 11px;')
        self.palette_form.addRow(self.pal_auto_widths_lbl, self.pal_auto_widths_val)

        self.pal_island_lbl = QLabel('Central Island Terrain:')
        self.pal_island_surf = QComboBox()
        for label, code in _ISLAND_SURFACE_ITEMS:
            self.pal_island_surf.addItem(label, code)
        self.pal_island_surf.currentIndexChanged.connect(self._on_palette_changed)
        self.palette_form.addRow(self.pal_island_lbl, self.pal_island_surf)

        # Standard corridor / polygon attributes
        self.pal_width_lbl = QLabel('Corridor Width (m):')
        self.pal_width = QDoubleSpinBox()
        self.pal_width.setRange(0.5, 250.0)
        self.pal_width.setSingleStep(0.5)
        self.pal_width.setDecimals(1)
        self.pal_width.setValue(14.0)
        self.pal_width.valueChanged.connect(self._on_palette_changed)
        self.palette_form.addRow(self.pal_width_lbl, self.pal_width)

        self.pal_gap_lbl = QLabel('Tramline Sample Gap (m):')
        self.pal_gap = QDoubleSpinBox()
        self.pal_gap.setRange(1.0, 200.0)
        self.pal_gap.setSingleStep(1.0)
        self.pal_gap.setDecimals(1)
        self.pal_gap.setValue(12.0)
        self.pal_gap.valueChanged.connect(self._on_palette_changed)
        self.palette_form.addRow(self.pal_gap_lbl, self.pal_gap)

        self.pal_density_lbl = QLabel('Polygon Grid Density (m):')
        self.pal_density = QDoubleSpinBox()
        self.pal_density.setRange(0.5, 100.0)
        self.pal_density.setSingleStep(1.0)
        self.pal_density.setDecimals(1)
        self.pal_density.setValue(10.0)
        self.pal_density.valueChanged.connect(self._on_palette_changed)
        self.palette_form.addRow(self.pal_density_lbl, self.pal_density)

        self.pal_rot_lbl = QLabel('Polygon Grid Rotation (deg):')
        self.pal_rot = QDoubleSpinBox()
        self.pal_rot.setRange(0.0, 180.0)
        self.pal_rot.setSingleStep(5.0)
        self.pal_rot.setDecimals(1)
        self.pal_rot.setValue(0.0)
        self.pal_rot.valueChanged.connect(self._on_palette_changed)
        self.palette_form.addRow(self.pal_rot_lbl, self.pal_rot)

        self.pal_zrule = QComboBox()
        for label, code in _Z_RULE_ITEMS:
            self.pal_zrule.addItem(label, code)
        self.pal_zrule.currentIndexChanged.connect(self._on_palette_zrule_changed)
        self.palette_form.addRow('Z-Sample Rule:', self.pal_zrule)

        self.pal_fixedz_lbl = QLabel('Fixed Z Elevation (m):')
        self.pal_fixedz = QDoubleSpinBox()
        self.pal_fixedz.setRange(-500.0, 9000.0)
        self.pal_fixedz.setDecimals(2)
        self.pal_fixedz.setValue(100.0)
        self.pal_fixedz.valueChanged.connect(self._on_palette_changed)
        self.palette_form.addRow(self.pal_fixedz_lbl, self.pal_fixedz)

        pal_v.addLayout(self.palette_form)
        root.addWidget(self.palette_group)
        root.addStretch()
        return tab

    # ------------------------------------------------------------------
    # TAB 2: DEDICATED BUILD & EXPORT PANE
    # ------------------------------------------------------------------
    def _build_export_tab(self):
        tab = QWidget()
        root = QVBoxLayout(tab)
        root.setSpacing(10)

        ras_group = QGroupBox('1. Terrain & Aerial Layers')
        ras_form = QFormLayout(ras_group)
        self.dtm_combo = QgsMapLayerComboBox()
        self.dtm_combo.setFilters(QgsMapLayerProxyModel.RasterLayer)
        self.dtm_combo.setAllowEmptyLayer(True)
        self.dtm_combo.layerChanged.connect(self.refresh_detected_crs)
        self.dtm_combo.layerChanged.connect(self._on_layer_binding_changed)
        ras_form.addRow('Bare-Earth DTM:', self.dtm_combo)

        self.dsm_combo = QgsMapLayerComboBox()
        self.dsm_combo.setFilters(QgsMapLayerProxyModel.RasterLayer)
        self.dsm_combo.setAllowEmptyLayer(True)
        self.dsm_combo.layerChanged.connect(self.refresh_detected_crs)
        self.dsm_combo.layerChanged.connect(self._on_layer_binding_changed)
        ras_form.addRow('Surface DSM:', self.dsm_combo)

        self.aerial_combo = QgsMapLayerComboBox()
        self.aerial_combo.setFilters(QgsMapLayerProxyModel.RasterLayer)
        self.aerial_combo.setAllowEmptyLayer(True)
        self.aerial_combo.layerChanged.connect(self.refresh_detected_crs)
        self.aerial_combo.layerChanged.connect(self._on_layer_binding_changed)
        ras_form.addRow('Aerial (GeoTIFF/XYZ/WMS):', self.aerial_combo)
        root.addWidget(ras_group)

        crs_group = QGroupBox('2. Confirmed GeoTIFF CRS')
        crs_v = QVBoxLayout(crs_group)
        self.crs_status = QLabel('Select DTM, DSM, and Aerial layers.')
        self.crs_status.setWordWrap(True)
        crs_v.addWidget(self.crs_status)

        self.crs_widget = QgsProjectionSelectionWidget()
        self.crs_widget.crsChanged.connect(self._on_crs_changed)
        crs_v.addWidget(self.crs_widget)

        self.crs_confirm = QCheckBox(
            'Confirm exported OBJ uses this exact GeoTIFF CRS (no origin shift).'
        )
        self.crs_confirm.setChecked(False)
        self.crs_confirm.toggled.connect(self._update_export_enabled)
        crs_v.addWidget(self.crs_confirm)
        root.addWidget(crs_group)

        out_group = QGroupBox('3. Texture & Wavefront OBJ Output')
        out_form = QFormLayout(out_group)

        self.tex_size_combo = QComboBox()
        self.tex_size_combo.addItems(['2048 px', '4096 px', '8192 px'])
        self.tex_size_combo.setCurrentIndex(1)
        out_form.addRow('Aerial Texture Size:', self.tex_size_combo)

        self.tex_fmt_combo = QComboBox()
        self.tex_fmt_combo.addItems(['PNG', 'JPEG'])
        self.tex_fmt_combo.setCurrentIndex(0)
        out_form.addRow('Aerial Format:', self.tex_fmt_combo)

        self.bake_style_combo = QComboBox()
        self.bake_style_combo.addItem('None (Aerial Texture Only)', 'none')
        self.bake_style_combo.addItem('Design Colours (Styled Corridors & Polygons)', 'design')
        self.bake_style_combo.addItem('ByCorridorType (Flat Type Colours)', 'by_corridor_type')
        self.bake_style_combo.setCurrentIndex(0)
        self.bake_style_combo.setToolTip(
            'Choose whether to bake corridors, junctions & polygons onto the aerial texture using full design colours or flat ByCorridorType colours (configured in Settings) at Road transparency.'
        )
        out_form.addRow('Bake Style:', self.bake_style_combo)

        self.aerial_greyscale_check = QCheckBox('Greyscale aerial mapping (keeps feature/corridor colours)')
        self.aerial_greyscale_check.setChecked(False)
        self.aerial_greyscale_check.setToolTip(
            'Convert the aerial base imagery to greyscale without altering the paint colour or style of corridors, junctions, or polygons.'
        )
        out_form.addRow('Aerial Style:', self.aerial_greyscale_check)

        bright_row = QHBoxLayout()
        self.aerial_bright_slider = QSlider(_QT_HORIZONTAL)
        self.aerial_bright_slider.setRange(-100, 100)
        self.aerial_bright_slider.setSingleStep(5)
        self.aerial_bright_slider.setValue(0)
        self.aerial_bright_spin = QSpinBox()
        self.aerial_bright_spin.setRange(-100, 100)
        self.aerial_bright_spin.setSingleStep(5)
        self.aerial_bright_spin.setSuffix(' %')
        self.aerial_bright_spin.setValue(0)
        self.aerial_bright_slider.valueChanged.connect(self.aerial_bright_spin.setValue)
        self.aerial_bright_spin.valueChanged.connect(self.aerial_bright_slider.setValue)
        self.aerial_bright_slider.setToolTip(
            'Adjust aerial base mapping brightness (-100% darker to +100% brighter, 0% unchanged) without altering baked corridor/feature paint colours.'
        )
        self.aerial_bright_spin.setToolTip(self.aerial_bright_slider.toolTip())
        bright_row.addWidget(self.aerial_bright_slider, 1)
        bright_row.addWidget(self.aerial_bright_spin)
        out_form.addRow('Aerial Brightness:', bright_row)

        transp_row = QHBoxLayout()
        self.aerial_transp_slider = QSlider(_QT_HORIZONTAL)
        self.aerial_transp_slider.setRange(0, 100)
        self.aerial_transp_slider.setSingleStep(5)
        self.aerial_transp_slider.setValue(0)
        self.aerial_transp_spin = QSpinBox()
        self.aerial_transp_spin.setRange(0, 100)
        self.aerial_transp_spin.setSingleStep(5)
        self.aerial_transp_spin.setSuffix(' %')
        self.aerial_transp_spin.setValue(0)
        self.aerial_transp_slider.valueChanged.connect(self.aerial_transp_spin.setValue)
        self.aerial_transp_spin.valueChanged.connect(self.aerial_transp_slider.setValue)
        self.aerial_transp_slider.setToolTip(
            'Fade the aerial base mapping (0% = full aerial, 100% = fully transparent aerial) without changing baked corridor/feature paint opacity.'
        )
        self.aerial_transp_spin.setToolTip(self.aerial_transp_slider.toolTip())
        transp_row.addWidget(self.aerial_transp_slider, 1)
        transp_row.addWidget(self.aerial_transp_spin)
        out_form.addRow('Aerial Transparency:', transp_row)

        self.obj_picker = QgsFileWidget()
        self.obj_picker.setStorageMode(_SAVE_FILE_MODE)
        self.obj_picker.setFilter('Wavefront OBJ (*.obj)')
        out_form.addRow('Output OBJ:', self.obj_picker)

        self.export_dxf_check = QCheckBox('Export companion 3D Breaklines (.dxf) alongside OBJ')
        self.export_dxf_check.setChecked(True)
        out_form.addRow(self.export_dxf_check)

        dxf_col_row = QHBoxLayout()
        self.dxf_color_btn = QPushButton(self._dxf_breakline_color)
        self.dxf_color_btn.setToolTip('Pick colour for exported 3D DXF breaklines (mapped to AutoCAD ACI & QGIS style)')
        self.dxf_color_btn.clicked.connect(self._pick_dxf_breakline_color)
        self._refresh_dxf_color_button()
        dxf_col_row.addWidget(self.dxf_color_btn, 1)
        self.dxf_auto_color_check = QCheckBox('Auto by type')
        self.dxf_auto_color_check.setChecked(False)
        self.dxf_auto_color_check.toggled.connect(self._refresh_dxf_color_button)
        dxf_col_row.addWidget(self.dxf_auto_color_check)
        out_form.addRow('Breakline Colour:', dxf_col_row)

        self.dxf_width_spin = QDoubleSpinBox()
        self.dxf_width_spin.setRange(0.05, 10.0)
        self.dxf_width_spin.setSingleStep(0.05)
        self.dxf_width_spin.setDecimals(2)
        self.dxf_width_spin.setValue(0.35)
        self.dxf_width_spin.setSuffix(' mm/u')
        out_form.addRow('Breakline Linewidth:', self.dxf_width_spin)

        self.dxf_load_qgis_check = QCheckBox('Load exported DXF into QGIS with breakline style')
        self.dxf_load_qgis_check.setChecked(True)
        out_form.addRow(self.dxf_load_qgis_check)
        root.addWidget(out_group)

        self.progress = QProgressBar()
        self.progress.setRange(0, 100)
        root.addWidget(self.progress)

        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(110)
        root.addWidget(self.log)

        self.export_btn = QPushButton('Build Mesh & Export CRS OBJ')
        self.export_btn.setStyleSheet(
            'QPushButton { font-weight: bold; padding: 8px 12px; background-color: #D97706; color: #FFFFFF; border-radius: 4px; }'
            'QPushButton:disabled { background-color: #475569; color: #94A3B8; }'
        )
        self.export_btn.clicked.connect(self._run_export)
        root.addWidget(self.export_btn)

        self.export_dxf_btn = QPushButton('Export 3D Breaklines DXF Only...')
        self.export_dxf_btn.setToolTip('Generate cleaned 3D corridor, junction, roundabout & island breaklines as an AutoCAD 3D DXF in the confirmed CRS')
        self.export_dxf_btn.setStyleSheet(
            'QPushButton { font-weight: bold; padding: 7px 12px; border: 1px solid #0EA5E9; color: #38BDF8; border-radius: 4px; }'
            'QPushButton:hover { background-color: #0284C7; color: #FFFFFF; }'
            'QPushButton:disabled { border-color: #475569; color: #94A3B8; }'
        )
        self.export_dxf_btn.clicked.connect(self._run_dxf_only_export)
        root.addWidget(self.export_dxf_btn)
        root.addStretch()
        self._update_export_enabled()
        return tab

    # ------------------------------------------------------------------
    # TAB 3: SETTINGS / UNDER-THE-BONNET VARIABLES
    # ------------------------------------------------------------------
    def _build_settings_tab(self):
        tab = QWidget()
        root = QVBoxLayout(tab)
        root.setSpacing(10)

        mesh_group = QGroupBox('Curvature-Filtered Constrained TIN Kernel')
        mesh_form = QFormLayout(mesh_group)

        self.ext_combo = QComboBox()
        self.ext_combo.addItems(['dsm', 'dtm'])
        self.ext_combo.setCurrentIndex(1)
        mesh_form.addRow('Exterior Surface:', self.ext_combo)

        self.curv_spin = QDoubleSpinBox()
        self.curv_spin.setRange(0.02, 20.0)
        self.curv_spin.setDecimals(2)
        self.curv_spin.setValue(0.45)
        mesh_form.addRow('Curvature Planar Deviation (m):', self.curv_spin)

        self.max_cell_spin = QDoubleSpinBox()
        self.max_cell_spin.setRange(2.0, 250.0)
        self.max_cell_spin.setValue(25.0)
        mesh_form.addRow('Coarse Max Cell (Planar Slope):', self.max_cell_spin)

        self.min_cell_spin = QDoubleSpinBox()
        self.min_cell_spin.setRange(0.25, 50.0)
        self.min_cell_spin.setValue(3.0)
        mesh_form.addRow('Fine Min Cell (Outcrops):', self.min_cell_spin)
        root.addWidget(mesh_group)

        junc_group = QGroupBox('Junction, Roundabout & Layby Kernel')
        junc_form = QFormLayout(junc_group)

        self.auto_junc_check = QCheckBox('Auto-detect unauthored same-type junctions at build time')
        self.auto_junc_check.setChecked(True)
        junc_form.addRow(self.auto_junc_check)

        self.junc_snap_spin = QDoubleSpinBox()
        self.junc_snap_spin.setRange(0.25, 2.50)
        self.junc_snap_spin.setSingleStep(0.05)
        self.junc_snap_spin.setDecimals(2)
        self.junc_snap_spin.setValue(0.75)
        junc_form.addRow('Snap Tolerance Multiplier:', self.junc_snap_spin)

        self.junc_fillet_spin = QDoubleSpinBox()
        self.junc_fillet_spin.setRange(1.0, 60.0)
        self.junc_fillet_spin.setSingleStep(1.0)
        self.junc_fillet_spin.setDecimals(1)
        self.junc_fillet_spin.setValue(8.0)
        junc_form.addRow('Default Fillet Radius (m):', self.junc_fillet_spin)

        self.junc_fseg_spin = QSpinBox()
        self.junc_fseg_spin.setRange(3, 16)
        self.junc_fseg_spin.setValue(6)
        junc_form.addRow('Fillet Curve Segments:', self.junc_fseg_spin)

        self.junc_rseg_spin = QSpinBox()
        self.junc_rseg_spin.setRange(12, 64)
        self.junc_rseg_spin.setValue(24)
        junc_form.addRow('Roundabout Ring Segments:', self.junc_rseg_spin)

        self.junc_weld_spin = QDoubleSpinBox()
        self.junc_weld_spin.setRange(0.0, 2.0)
        self.junc_weld_spin.setSingleStep(0.05)
        self.junc_weld_spin.setDecimals(2)
        self.junc_weld_spin.setValue(0.35)
        junc_form.addRow('Join Vertex Weld Tolerance (m):', self.junc_weld_spin)
        root.addWidget(junc_group)

        obj_group = QGroupBox('Export Coordinate System, Units & Metadata')
        obj_form = QFormLayout(obj_group)

        export_std_lbl = QLabel(
            'Federated World Z-Up Standard (No Origin Shift): '
            'OBJ = Z-Up Centimeters (100x CRS m) · '
            'DXF2000 (AC1015) = Z-Up Meters ($INSUNITS=6). '
            'Both files drop in federated at exact CRS coordinates in Navisworks.'
        )
        export_std_lbl.setWordWrap(True)
        export_std_lbl.setStyleSheet('font-weight: bold; font-size: 11px; color: #38BDF8;')
        obj_form.addRow(export_std_lbl)

        self.prj_check = QCheckBox('Write .prj (WKT) & .crs.json sidecars')
        self.prj_check.setChecked(True)
        obj_form.addRow(self.prj_check)

        self.dxf_center_check = QCheckBox('Include route-alignment centrelines in 3D DXF breaklines')
        self.dxf_center_check.setChecked(False)
        obj_form.addRow(self.dxf_center_check)
        root.addWidget(obj_group)

        type_col_group = QGroupBox('Corridor Type Colours (ByCorridorType Bake & Auto Breaklines)')
        type_col_form = QFormLayout(type_col_group)
        type_col_hint = QLabel(
            'Click a button to pick the flat colour used by ByCorridorType texture baking and Auto-by-type 3D DXF breaklines. '
            'Each button displays its Hex, CSS colour name, and CSS rgb() reference.'
        )
        type_col_hint.setWordWrap(True)
        type_col_hint.setStyleSheet('font-size: 10px; color: #94A3B8;')
        type_col_form.addRow(type_col_hint)

        self._type_color_btns = {}
        type_display_order = (
            ('road', 'Road'),
            ('footpath', 'Footpath'),
            ('water', 'Water'),
            ('rail', 'Rail'),
            ('utility', 'Utility'),
            ('common_area', 'Common Area'),
        )
        for tkey, tlabel in type_display_order:
            btn = QPushButton()
            btn.clicked.connect(lambda _checked=False, k=tkey: self._pick_type_color(k))
            self._type_color_btns[tkey] = btn
            self._refresh_type_color_button(tkey)
            type_col_form.addRow(f'{tlabel}:', btn)

        reset_type_cols_btn = QPushButton('Reset Type Colours to Defaults')
        reset_type_cols_btn.clicked.connect(self._reset_type_colors)
        type_col_form.addRow('', reset_type_cols_btn)
        root.addWidget(type_col_group)

        jig_group = QGroupBox('Live Drawing Jig Preview')
        jig_v = QVBoxLayout(jig_group)

        self.jig_width_check = QCheckBox('Show live map-unit corridor width band while drawing')
        self.jig_width_check.setChecked(True)
        self.jig_width_check.toggled.connect(self._on_jig_settings_changed)
        jig_v.addWidget(self.jig_width_check)

        self.jig_rungs_check = QCheckBox('Show tramline sample-gap cross-ticks while drawing')
        self.jig_rungs_check.setChecked(True)
        self.jig_rungs_check.toggled.connect(self._on_jig_settings_changed)
        jig_v.addWidget(self.jig_rungs_check)

        self.jig_snap_check = QCheckBox('Use QGIS project snapping while placing vertices')
        self.jig_snap_check.setChecked(True)
        self.jig_snap_check.toggled.connect(self._on_jig_settings_changed)
        jig_v.addWidget(self.jig_snap_check)
        root.addWidget(jig_group)

        root.addStretch()
        return tab

    # ------------------------------------------------------------------
    # TAB 4: OVERFLOW (LAYERS, GEOPACKAGE CREATION & FIELD OVERRIDES)
    # ------------------------------------------------------------------
    def _build_overflow_tab(self):
        tab = QWidget()
        root = QVBoxLayout(tab)
        root.setSpacing(10)

        # Active Vector Layer Binding
        layer_group = QGroupBox('Active Corridor, Polygon & Connection Layers')
        layer_form = QFormLayout(layer_group)

        self.line_layer_combo = QgsMapLayerComboBox()
        self.line_layer_combo.setFilters(QgsMapLayerProxyModel.LineLayer)
        self.line_layer_combo.setAllowEmptyLayer(True)
        self.line_layer_combo.layerChanged.connect(self._on_layer_binding_changed)
        layer_form.addRow('Corridor LineStrings:', self.line_layer_combo)

        self.poly_layer_combo = QgsMapLayerComboBox()
        self.poly_layer_combo.setFilters(QgsMapLayerProxyModel.PolygonLayer)
        self.poly_layer_combo.setAllowEmptyLayer(True)
        self.poly_layer_combo.setLayer(None)
        self.poly_layer_combo.layerChanged.connect(self._on_layer_binding_changed)
        layer_form.addRow('Common-Area Polygons:', self.poly_layer_combo)

        self.junc_layer_combo = QgsMapLayerComboBox()
        self.junc_layer_combo.setFilters(QgsMapLayerProxyModel.PolygonLayer)
        self.junc_layer_combo.setAllowEmptyLayer(True)
        self.junc_layer_combo.setLayer(None)
        self.junc_layer_combo.layerChanged.connect(self._on_layer_binding_changed)
        layer_form.addRow('Connections / Junctions:', self.junc_layer_combo)

        self.add_missing_check = QCheckBox('Append missing attribute fields automatically')
        self.add_missing_check.setChecked(True)
        layer_form.addRow(self.add_missing_check)

        self.reconnect_layers_btn = QPushButton('Reconnect Project Layers & Upgrade Legacy Elements')
        self.reconnect_layers_btn.setStyleSheet(
            'QPushButton { font-weight: bold; padding: 6px 10px; background-color: #0284C7; color: #FFFFFF; border-radius: 4px; }'
            'QPushButton:hover { background-color: #0369A1; }'
        )
        self.reconnect_layers_btn.clicked.connect(lambda: self.reconnect_project_layers(silent=False))
        layer_form.addRow(self.reconnect_layers_btn)

        self.style_existing_btn = QPushButton('Apply Map-Unit Categorized QGIS Styling')
        self.style_existing_btn.clicked.connect(self._style_existing_layers)
        layer_form.addRow(self.style_existing_btn)
        root.addWidget(layer_group)

        # Manual GeoPackage Creation
        gpkg_group = QGroupBox('Create New Styled GeoPackage')
        gpkg_form = QFormLayout(gpkg_group)
        self.gpkg_picker = QgsFileWidget()
        self.gpkg_picker.setStorageMode(_SAVE_FILE_MODE)
        self.gpkg_picker.setFilter('GeoPackage (*.gpkg)')
        self.gpkg_picker.setFilePath(suggest_default_gpkg_path('terramesh_corridors.gpkg'))
        gpkg_form.addRow('GeoPackage File:', self.gpkg_picker)

        self.create_gpkg_btn = QPushButton('Create & Style Corridor + Polygon + Connection Layers')
        self.create_gpkg_btn.clicked.connect(self._create_gpkg_layers)
        gpkg_form.addRow(self.create_gpkg_btn)
        root.addWidget(gpkg_group)

        # Custom Column Name Mapping
        fields_group = QGroupBox('Custom Attribute Column Mapping (Legacy Layers)')
        fields_form = QFormLayout(fields_group)
        self.f_type = QLineEdit('corridor_type')
        self.f_width = QLineEdit('width_m')
        self.f_gap = QLineEdit('sample_gap_m')
        self.f_zrule = QLineEdit('z_rule')
        self.f_fixedz = QLineEdit('fixed_z')
        self.f_dens = QLineEdit('grid_density_m')
        self.f_rot = QLineEdit('grid_rotation_deg')
        self.f_blend = QLineEdit('blend_width_m')
        fields_form.addRow('Type Field:', self.f_type)
        fields_form.addRow('Width (m) Field:', self.f_width)
        fields_form.addRow('Sample Gap (m) Field:', self.f_gap)
        fields_form.addRow('Z-Rule Field:', self.f_zrule)
        fields_form.addRow('Fixed Z Field:', self.f_fixedz)
        fields_form.addRow('Polygon Grid Density Field:', self.f_dens)
        fields_form.addRow('Polygon Grid Rotation Field:', self.f_rot)
        fields_form.addRow('Legacy Blend Field:', self.f_blend)
        root.addWidget(fields_group)

        root.addStretch()
        return tab

    # ------------------------------------------------------------------
    # ATTRIBUTES PALETTE & LIVE RUBBERBAND COORDINATION
    # ------------------------------------------------------------------
    def _field_map(self):
        return {
            'type': self.f_type.text().strip() or 'corridor_type',
            'width': self.f_width.text().strip() or 'width_m',
            'sample_gap': self.f_gap.text().strip() or 'sample_gap_m',
            'z_rule': self.f_zrule.text().strip() or 'z_rule',
            'fixed_z': self.f_fixedz.text().strip() or 'fixed_z',
            'grid_density': self.f_dens.text().strip() or 'grid_density_m',
            'grid_rotation': self.f_rot.text().strip() or 'grid_rotation_deg',
            'blend_width': self.f_blend.text().strip() or 'blend_width_m',
        }

    def _current_zrule_code(self) -> str:
        idx = self.pal_zrule.currentIndex()
        data = self.pal_zrule.itemData(idx)
        return str(data or 'dtm')

    def _set_zrule_code(self, code: str):
        norm = (code or 'dtm').strip().lower()
        for idx in range(self.pal_zrule.count()):
            if self.pal_zrule.itemData(idx) == norm:
                self.pal_zrule.setCurrentIndex(idx)
                return
        self.pal_zrule.setCurrentIndex(0)

    def _current_jkind_code(self) -> str:
        idx = self.pal_jkind.currentIndex()
        data = self.pal_jkind.itemData(idx)
        return str(data or 'junction')

    def _set_jkind_code(self, code: str):
        norm = (code or 'junction').strip().lower()
        for idx in range(self.pal_jkind.count()):
            if self.pal_jkind.itemData(idx) == norm:
                self.pal_jkind.setCurrentIndex(idx)
                return
        self.pal_jkind.setCurrentIndex(0)

    def _current_island_surf(self) -> str:
        idx = self.pal_island_surf.currentIndex()
        data = self.pal_island_surf.itemData(idx)
        return str(data or 'dsm')

    def _set_island_surf(self, code: str):
        norm = (code or 'dsm').strip().lower()
        for idx in range(self.pal_island_surf.count()):
            if self.pal_island_surf.itemData(idx) == norm:
                self.pal_island_surf.setCurrentIndex(idx)
                return
        self.pal_island_surf.setCurrentIndex(0)

    def _set_type_combo_key(self, key: str):
        norm = (key or 'road').strip().lower()
        for idx in range(self.pal_type.count()):
            if self.pal_type.itemData(idx) == norm:
                self.pal_type.setCurrentIndex(idx)
                return

    def _is_connection_context(self) -> bool:
        return bool(
            self._active_conn_card is not None
            or self._mode in ('placing_junction', 'placing_roundabout', 'placing_layby')
            or (self._mode == 'editing' and self._editing_is_connection)
        )

    def _update_palette_field_visibility(self):
        is_conn = self._is_connection_context()
        is_poly = self._active_is_polygon and not is_conn
        is_fixed_z = self._current_zrule_code() == 'fixed_z'
        jkind = self._current_jkind_code()

        self.pal_width_lbl.setVisible(not is_poly and not is_conn)
        self.pal_width.setVisible(not is_poly and not is_conn)
        self.pal_gap_lbl.setVisible(not is_poly and not is_conn)
        self.pal_gap.setVisible(not is_poly and not is_conn)

        self.pal_density_lbl.setVisible(is_poly)
        self.pal_density.setVisible(is_poly)
        self.pal_rot_lbl.setVisible(is_poly)
        self.pal_rot.setVisible(is_poly)

        self.pal_jkind_lbl.setVisible(is_conn)
        self.pal_jkind.setVisible(is_conn)

        show_fillet = is_conn and jkind in ('junction', 'slip_lane', 'roundabout_slip', 'dual_roundabout_slip', 'roundabout_arm', 'roundabout')
        show_slip_w = is_conn and jkind in ('roundabout_slip', 'dual_roundabout_slip')
        show_slip_w_r = is_conn and jkind == 'dual_roundabout_slip'
        show_bend = is_conn and jkind == 'corridor_bend'
        show_layby = is_conn and jkind == 'layby'
        show_taper = is_conn and jkind == 'slip_lane'
        show_outer = is_conn and jkind == 'roundabout'
        show_extra_w = is_conn and jkind not in ('taper_connector', 'corridor_bend')
        show_auto_w = is_conn and jkind in ('taper_connector', 'corridor_bend')
        show_island = is_conn and jkind in ('roundabout', 'dual_roundabout_slip')

        self.pal_lhs_group.setVisible(show_fillet or show_slip_w)
        self.pal_rhs_group.setVisible(show_fillet or show_slip_w_r)
        self.pal_bend_group.setVisible(show_bend)
        self.pal_layby_group.setVisible(show_layby)
        self.pal_fillet_l_lbl.setVisible(show_fillet)
        self.pal_fillet_l.setVisible(show_fillet)
        self.pal_fillet_r_lbl.setVisible(show_fillet)
        self.pal_fillet_r.setVisible(show_fillet)
        self.pal_slip_w_lbl.setVisible(show_slip_w)
        self.pal_slip_w.setVisible(show_slip_w)
        self.pal_slip_w_r_lbl.setVisible(show_slip_w_r)
        self.pal_slip_w_r.setVisible(show_slip_w_r)
        self.pal_taper_lbl.setVisible(show_taper)
        self.pal_taper_l.setVisible(show_taper)
        self.pal_outer_lbl.setVisible(show_outer)
        self.pal_outer_r.setVisible(show_outer)
        self.pal_extra_w_lbl.setVisible(show_extra_w)
        self.pal_extra_w.setVisible(show_extra_w)
        self.pal_auto_widths_lbl.setVisible(show_auto_w)
        self.pal_auto_widths_val.setVisible(show_auto_w)
        self.pal_island_lbl.setVisible(show_island)
        self.pal_island_surf.setVisible(show_island)

        if jkind == 'roundabout':
            self.pal_lhs_group.setTitle('Left Hand Side')
            self.pal_rhs_group.setTitle('Right Hand Side')
            self.pal_fillet_l_lbl.setText('Fillet (m):')
            self.pal_fillet_r_lbl.setText('Fillet (m):')
            self.pal_extra_w_lbl.setText('Carriageway Ring Width (m):')
            self.pal_extra_w.setEnabled(True)
            self.pal_island_lbl.setText('Central Island Terrain:')
        elif jkind == 'layby':
            self.pal_extra_w_lbl.setText('Layby Main Width (m) [Teal ■]:')
            self.pal_extra_w.setEnabled(True)
        elif jkind == 'roundabout_arm':
            self.pal_lhs_group.setTitle('Left Hand Side')
            self.pal_rhs_group.setTitle('Right Hand Side')
            self.pal_fillet_l_lbl.setText('Fillet (m):')
            self.pal_fillet_r_lbl.setText('Fillet (m):')
            self.pal_extra_w_lbl.setText('Arm Width (m):')
            self.pal_extra_w.setEnabled(True)
        elif jkind == 'dual_roundabout_slip':
            self.pal_lhs_group.setTitle('Left Hand Side (Green)')
            self.pal_rhs_group.setTitle('Right Hand Side (Pink)')
            self.pal_fillet_l_lbl.setText('Fillet (m) [Lime ◆]:')
            self.pal_slip_w_lbl.setText('Slip Width (m) [Teal ■]:')
            self.pal_fillet_r_lbl.setText('Fillet (m) [Rose ◆]:')
            self.pal_slip_w_r_lbl.setText('Slip Width (m) [Violet ■]:')
            self.pal_extra_w_lbl.setText('Branch Width (Adopted, m):')
            self.pal_extra_w.setEnabled(False)
            self.pal_island_lbl.setText('Splitter Island Terrain:')
        elif jkind == 'roundabout_slip':
            self.pal_lhs_group.setTitle('Left Hand Side (Green)')
            self.pal_rhs_group.setTitle('Right Hand Side')
            self.pal_fillet_l_lbl.setText('Fillet (m) [Lime ◆]:')
            self.pal_slip_w_lbl.setText('Approach Slip Width (m) [Teal ■]:')
            self.pal_fillet_r_lbl.setText('Fillet (m) [Rose ◆]:')
            self.pal_extra_w_lbl.setText('Branch Width (Adopted, m):')
            self.pal_extra_w.setEnabled(False)
        else:
            self.pal_lhs_group.setTitle('Left Hand Side')
            self.pal_rhs_group.setTitle('Right Hand Side')
            self.pal_fillet_l_lbl.setText('Fillet (m) [Lime ◆]:')
            self.pal_fillet_r_lbl.setText('Fillet (m) [Rose ◆]:')
            self.pal_extra_w_lbl.setText('Branch Width (Adopted, m):')
            self.pal_extra_w.setEnabled(False)

        self.pal_fixedz_lbl.setVisible(is_fixed_z)
        self.pal_fixedz.setVisible(is_fixed_z)

    def _select_category_card(self, key: str, apply_defaults: bool = True):
        cat = _CATEGORY_BY_KEY.get(key)
        if cat is None:
            return
        _k, label, _fill, _acc, def_w, _st, def_zr, def_gd, def_gap = cat
        self._active_type = key
        self._active_conn_card = None
        if self._mode != 'editing':
            self._active_is_polygon = (key == 'common_area')

        for ck, btn in self._type_buttons.items():
            btn.blockSignals(True)
            btn.setChecked(ck == key)
            btn.blockSignals(False)
        for ck, btn in self._conn_buttons.items():
            btn.blockSignals(True)
            btn.setChecked(False)
            btn.blockSignals(False)

        self._syncing_palette = True
        try:
            self._set_type_combo_key(key)
            if apply_defaults:
                self.pal_width.setValue(def_w)
                self.pal_gap.setValue(def_gap)
                self.pal_density.setValue(def_gd)
                self._set_zrule_code(def_zr)
        finally:
            self._syncing_palette = False

        self._update_palette_field_visibility()
        kind_lbl = 'Polygon' if self._active_is_polygon else 'Corridor'
        self.start_draw_btn.setText(f'Draw {label} {kind_lbl}')

    def _on_conn_card_clicked(self, c_key: str):
        if self._mode in ('drawing', 'placing_junction', 'placing_roundabout', 'placing_layby'):
            self._cancel_active_action()
        self._active_conn_card = c_key
        for ck, btn in self._type_buttons.items():
            btn.blockSignals(True)
            btn.setChecked(False)
            btn.blockSignals(False)
        for ck, btn in self._conn_buttons.items():
            btn.blockSignals(True)
            btn.setChecked(ck == c_key)
            btn.blockSignals(False)

        self._syncing_palette = True
        try:
            self._set_jkind_code(c_key)
            if c_key == 'roundabout':
                self.pal_outer_r.setValue(18.0)
                self.pal_extra_w.setValue(8.0)
                self.pal_fillet_l.setValue(6.0)
                self.pal_fillet_r.setValue(6.0)
                self._set_zrule_code('dtm')
                self.start_draw_btn.setText('Place Roundabout')
            elif c_key == 'layby':
                self.pal_extra_w.setValue(3.5)
                self.pal_taper_l.setValue(12.0)
                self.pal_layby_taper_s.setValue(12.0)
                self.pal_layby_taper_e.setValue(12.0)
                self.pal_layby_len_val.setText('Click start & end on map')
                self._set_zrule_code('blend')
                self.start_draw_btn.setText('Place Layby on Corridor')
            elif c_key == 'taper_connector':
                self._set_zrule_code('blend')
                self.pal_auto_widths_val.setText('Auto from source corridors')
                self.start_draw_btn.setText('Select 2 Corridors -> Tapered Connector')
            elif c_key == 'corridor_bend':
                self.pal_bend_radius.setValue(max(5.0, float(self.junc_fillet_spin.value())))
                self.pal_bend_segs.setValue(max(4, int(self.junc_fseg_spin.value())))
                self.pal_bend_lead.setValue(10.0)
                self.pal_bend_trail.setValue(10.0)
                self._set_zrule_code('blend')
                self.pal_auto_widths_val.setText('Auto uniform taper from parent widths')
                self.start_draw_btn.setText('Select 2 Corridors -> Filleted Bend')
            else:
                def_f = self.junc_fillet_spin.value()
                self.pal_fillet_l.setValue(def_f)
                self.pal_fillet_r.setValue(def_f)
                self.pal_slip_w.setValue(6.0)
                self.pal_slip_w_r.setValue(6.0)
                self.pal_taper_l.setValue(18.0)
                self.pal_extra_w.setValue(10.0)
                self._set_zrule_code('blend')
                self.start_draw_btn.setText('Select 2 Elements -> Junction / Slip')
        finally:
            self._syncing_palette = False

        self._update_palette_field_visibility()
        self._update_draw_ui_state()

    def _on_type_card_clicked(self, key: str):
        if self._mode in ('placing_junction', 'placing_roundabout', 'placing_layby'):
            self._cancel_active_action()
        if self._mode == 'drawing':
            target_poly = (key == 'common_area')
            if target_poly != self._active_is_polygon and self._draw_tool.point_count() > 0:
                QMessageBox.information(
                    self,
                    'Finish Current Element First',
                    'Commit or Cancel your current shape before switching between Line Corridors and Polygons.',
                )
                for ck, btn in self._type_buttons.items():
                    btn.blockSignals(True)
                    btn.setChecked(ck == self._active_type)
                    btn.blockSignals(False)
                return
            self._select_category_card(key, apply_defaults=True)
            self._push_live_style_to_draw_tool()
        elif self._mode == 'editing':
            self._active_type = key
            self._syncing_palette = True
            try:
                self._set_type_combo_key(key)
            finally:
                self._syncing_palette = False
            self._editing_dirty = True
            if self._editing_live_corridor_tool:
                self._corridor_edit_tool.update_live_style(corridor_type=key)
            elif self._editing_live_roundabout_tool:
                self._roundabout_tool.update_live_style(corridor_type=key)
            self._update_draw_ui_state()
        else:
            self._select_category_card(key, apply_defaults=True)

    def _on_palette_type_changed(self):
        if self._syncing_palette:
            return
        key = self.pal_type.itemData(self.pal_type.currentIndex())
        if not key:
            return
        if self._is_connection_context():
            self._active_type = str(key)
            self._on_palette_changed()
        else:
            self._on_type_card_clicked(str(key))

    def _on_palette_jkind_changed(self):
        if self._syncing_palette:
            return
        self._update_palette_field_visibility()
        self._on_palette_changed()

    def _on_palette_zrule_changed(self):
        self._update_palette_field_visibility()
        self._on_palette_changed()

    def _on_corridor_width_wheel(self, width_m: float):
        self._syncing_palette = True
        try:
            self.pal_width.setValue(float(width_m))
        finally:
            self._syncing_palette = False
        if self._mode == 'editing' and self._editing_live_corridor_tool:
            self._editing_dirty = True
        self._update_draw_ui_state(
            status_override=f'Corridor Width: {float(width_m):.1f} m (Alt + MouseWheel)'
        )

    def _on_draw_snap_preview(self, width_m: float, snap_label: str):
        self._syncing_palette = True
        try:
            self.pal_width.setValue(float(width_m))
        finally:
            self._syncing_palette = False
        if snap_label:
            self._update_draw_ui_state(
                status_override=(
                    f'Snapped to {snap_label} · Adopted width: {float(width_m):.1f} m '
                    f'(Alt+Scroll to override) · Left-click to place start'
                )
            )
        else:
            self._update_draw_ui_state()

    def _on_corridor_vertex_changed(self):
        if self._mode == 'editing' and self._editing_live_corridor_tool:
            self._editing_dirty = True
        self._update_draw_ui_state()

    def _on_corridor_edit_reselect(self, map_pt):
        if self._mode == 'editing' and self._editing_live_corridor_tool and not self._editing_dirty:
            self._select_tool.pick_at_map_point(map_pt)

    def _on_corridor_extend_mode_changed(self, _end_name: str):
        self._update_draw_ui_state()

    def _on_toggle_split_corridor(self):
        if self._mode == 'editing' and self._editing_live_corridor_tool and not self._active_is_polygon:
            self._corridor_edit_tool.set_split_mode(self.split_corridor_btn.isChecked())
        else:
            self.split_corridor_btn.setChecked(False)

    def _on_corridor_split_mode_changed(self, active: bool):
        self.split_corridor_btn.blockSignals(True)
        self.split_corridor_btn.setChecked(bool(active))
        self.split_corridor_btn.blockSignals(False)
        self._update_draw_ui_state()

    def _on_corridor_split_requested(self, pts_a, pts_b, trim_m: float):
        if (
            self._mode != 'editing'
            or not self._editing_live_corridor_tool
            or self._active_is_polygon
            or self._editing_layer is None
            or self._editing_fid is None
        ):
            return
        if not pts_a or len(pts_a) < 2 or not pts_b or len(pts_b) < 2:
            return
        layer = self._editing_layer
        orig_fid = int(self._editing_fid)
        try:
            geom_a = QgsGeometry.fromPolylineXY(list(pts_a))
            geom_b = QgsGeometry.fromPolylineXY(list(pts_b))
            attrs = self._collect_palette_attributes()
            update_existing_feature_attributes(layer, orig_fid, attrs, new_geometry=geom_a)
            new_fid = commit_new_feature(layer, geom_b, attrs)
            self._editing_dirty = False
            self._corridor_edit_tool.load_feature(
                layer=layer,
                fid=orig_fid,
                geom=geom_a,
                is_polygon=False,
                corridor_type=self._active_type,
                width_m=self.pal_width.value(),
                sample_gap_m=self.pal_gap.value(),
                show_width_band=self.jig_width_check.isChecked(),
                show_rungs=self.jig_rungs_check.isChecked(),
                use_snapping=self.jig_snap_check.isChecked(),
                width_step=self.pal_width.singleStep(),
                width_min=self.pal_width.minimum(),
                width_max=self.pal_width.maximum(),
                grid_density_m=self.pal_density.value(),
                grid_rotation_deg=self.pal_rot.value(),
            )
            self.iface.mapCanvas().refresh()
            st = (
                f'Split corridor #{orig_fid} into #{orig_fid} & #{new_fid} '
                f'(trimmed {float(trim_m):.1f} m back on each side) — ready to edit or connect.'
            )
            self._update_draw_ui_state(status_override=st)
        except Exception as exc:
            QMessageBox.critical(self, 'Split Corridor Failed', str(exc))
            self._update_draw_ui_state()

    def _on_roundabout_radius_dragged(self, radius_m: float):
        self._syncing_palette = True
        try:
            self.pal_outer_r.setValue(float(radius_m))
        finally:
            self._syncing_palette = False
        if self._mode == 'editing' and self._editing_live_roundabout_tool:
            self._editing_dirty = True
        r_out = self._roundabout_tool.current_outer_radius()
        w_ring = self._roundabout_tool.current_width()
        r_in = self._roundabout_tool.current_inner_radius()
        self._update_draw_ui_state(
            status_override=f'Roundabout Jig · Outer R: {r_out:.1f} m · Width: {w_ring:.1f} m · Inner R: {r_in:.1f} m · Click Commit / Save to close'
        )

    def _on_roundabout_width_dragged(self, width_m: float):
        self._syncing_palette = True
        try:
            self.pal_extra_w.setValue(float(width_m))
        finally:
            self._syncing_palette = False
        if self._mode == 'editing' and self._editing_live_roundabout_tool:
            self._editing_dirty = True
        r_out = self._roundabout_tool.current_outer_radius()
        w_ring = self._roundabout_tool.current_width()
        r_in = self._roundabout_tool.current_inner_radius()
        self._update_draw_ui_state(
            status_override=f'Roundabout Jig · Outer R: {r_out:.1f} m · Width: {w_ring:.1f} m · Inner R: {r_in:.1f} m · Click Commit / Save to close'
        )

    def _on_junction_width_adopted(self, width_m: float):
        w = max(1.5, min(30.0, float(width_m)))
        jkind = self._current_jkind_code()
        self._syncing_palette = True
        try:
            self.pal_extra_w.setValue(w)
            if jkind == 'dual_roundabout_slip':
                def_s = max(3.5, round(w * 0.65, 1))
                self.pal_slip_w.setValue(def_s)
                self.pal_slip_w_r.setValue(def_s)
            elif jkind == 'roundabout_slip':
                self.pal_slip_w.setValue(w)
                self.pal_slip_w_r.setValue(max(3.5, round(w * 0.65, 1)))
        finally:
            self._syncing_palette = False
        self._junction_tool.update_live_style(
            slip_width_m=self.pal_slip_w.value(),
            slip_width_right_m=self.pal_slip_w_r.value(),
        )

    def _on_junction_pair_type_changed(self, pair_type: str):
        cur = self._current_jkind_code()
        bw = max(1.5, min(30.0, float(self.pal_extra_w.value())))
        self._syncing_palette = True
        try:
            if pair_type == 'roundabout_pair':
                if cur not in ('roundabout_slip', 'dual_roundabout_slip'):
                    self._set_jkind_code('roundabout_slip')
                    self.pal_slip_w.setValue(bw)
                    self.pal_slip_w_r.setValue(max(3.5, round(bw * 0.65, 1)))
            elif pair_type == 'corridor_pair':
                if cur not in ('junction', 'slip_lane', 'taper_connector', 'corridor_bend'):
                    self._set_jkind_code('junction')
        finally:
            self._syncing_palette = False
        self._junction_tool.update_live_style(
            junction_kind=self._current_jkind_code(),
            slip_width_m=self.pal_slip_w.value(),
            slip_width_right_m=self.pal_slip_w_r.value(),
        )
        self._update_palette_field_visibility()
        self._update_draw_ui_state()

    def _on_junction_params_dragged(self, fl: float, fr: float, sw_l: float, sw_r: float):
        self._syncing_palette = True
        try:
            self.pal_fillet_l.setValue(float(fl))
            self.pal_fillet_r.setValue(float(fr))
            self.pal_slip_w.setValue(float(sw_l))
            self.pal_slip_w_r.setValue(float(sw_r))
        finally:
            self._syncing_palette = False
        if self._mode == 'editing' and self._editing_live_junction_tool:
            self._editing_dirty = True
        jkind = self._current_jkind_code()
        if jkind == 'dual_roundabout_slip':
            st = f'Left: Fillet {fl:.1f}m / Width {sw_l:.1f}m · Right: Fillet {fr:.1f}m / Width {sw_r:.1f}m · Click Commit / Save'
        elif jkind == 'roundabout_slip':
            st = f'Left Fillet {fl:.1f}m · Right Fillet {fr:.1f}m · Slip Width {sw_l:.1f}m · Click Commit / Save'
        else:
            st = f'Left Fillet {fl:.1f}m · Right Fillet {fr:.1f}m · Click Commit / Save'
        self._update_draw_ui_state(status_override=st)

    def _on_bend_params_dragged(self, radius_m: float, segs: int, lead_m: float, trail_m: float):
        self._syncing_palette = True
        try:
            self.pal_bend_radius.setValue(float(radius_m))
            self.pal_bend_segs.setValue(int(segs))
            self.pal_bend_lead.setValue(float(lead_m))
            self.pal_bend_trail.setValue(float(trail_m))
        finally:
            self._syncing_palette = False
        if self._mode == 'editing' and self._editing_live_junction_tool:
            self._editing_dirty = True
        st = f'Bend · Fillet R {radius_m:.1f}m · {int(segs)} segs · Lead {lead_m:.1f}m · Trail {trail_m:.1f}m · Click Commit / Save'
        self._update_draw_ui_state(status_override=st)

    def _on_layby_params_dragged(self, extra_w: float, width_s: float, width_e: float, taper_s: float, taper_e: float, main_len: float):
        self._syncing_palette = True
        try:
            self.pal_extra_w.setValue(float(extra_w))
            self.pal_layby_taper_s.setValue(float(taper_s))
            self.pal_layby_taper_e.setValue(float(taper_e))
            self.pal_taper_l.setValue(max(2.0, 0.5 * (float(taper_s) + float(taper_e))))
        finally:
            self._syncing_palette = False
        ts_txt = '0.0m (Square Cap)' if taper_s < 0.25 else f'{taper_s:.1f}m'
        te_txt = '0.0m (Square Cap)' if taper_e < 0.25 else f'{taper_e:.1f}m'
        w_txt = f'{width_s:.1f}->{width_e:.1f}m' if abs(float(width_s) - float(width_e)) > 0.05 else f'{extra_w:.1f}m'
        self.pal_layby_len_val.setText(f'{main_len:.1f} m · W {w_txt} · Start {ts_txt} · End {te_txt}')
        if self._mode == 'editing' and self._editing_live_layby_tool:
            self._editing_dirty = True
        st = (
            f'Layby · Main {main_len:.1f}m · Width {w_txt} · '
            f'Start Taper {ts_txt} · End Taper {te_txt} · Click Commit / Save'
        )
        self._update_draw_ui_state(status_override=st)

    def _on_swap_host_branch(self):
        if self._junction_tool.can_swap():
            if self._junction_tool.swap_host_and_branch():
                if self._mode == 'editing' and self._editing_live_junction_tool:
                    self._editing_dirty = True
                self._update_draw_ui_state()

    def _on_conn_tool_state_changed(self):
        if (
            self._mode == 'editing'
            and (self._editing_live_junction_tool or self._editing_live_roundabout_tool or self._editing_live_layby_tool)
            and not self._syncing_palette
        ):
            self._editing_dirty = True
        self._update_draw_ui_state()

    def _on_palette_changed(self):
        if self._syncing_palette:
            return
        if self._mode == 'drawing':
            self._push_live_style_to_draw_tool()
        elif self._mode == 'placing_roundabout':
            self._roundabout_tool.update_live_style(
                corridor_type=self._active_type,
                outer_radius_m=self.pal_outer_r.value(),
                carriageway_width_m=self.pal_extra_w.value(),
                arc_segments=self.junc_rseg_spin.value(),
            )
        elif self._mode == 'placing_layby':
            self._layby_tool.update_live_style(
                extra_width_m=self.pal_extra_w.value(),
                taper_start_m=self.pal_layby_taper_s.value(),
                taper_end_m=self.pal_layby_taper_e.value(),
            )
        elif self._mode == 'placing_junction':
            fl = self.pal_fillet_l.value()
            fr = self.pal_fillet_r.value()
            self._junction_tool.update_live_style(
                junction_kind=self._current_jkind_code(),
                fillet_radius_m=0.5 * (fl + fr),
                fillet_left_m=fl,
                fillet_right_m=fr,
                slip_width_m=self.pal_slip_w.value(),
                slip_width_right_m=self.pal_slip_w_r.value(),
                taper_length_m=self.pal_taper_l.value(),
                branch_width_m=self.pal_extra_w.value(),
                arc_segments=self.junc_fseg_spin.value(),
                bend_radius_m=self.pal_bend_radius.value(),
                bend_segments=self.pal_bend_segs.value(),
                lead_tangent_m=self.pal_bend_lead.value(),
                trail_tangent_m=self.pal_bend_trail.value(),
            )
        elif self._mode == 'editing':
            self._editing_dirty = True
            if self._editing_live_junction_tool:
                fl = self.pal_fillet_l.value()
                fr = self.pal_fillet_r.value()
                self._junction_tool.update_live_style(
                    junction_kind=self._current_jkind_code(),
                    fillet_radius_m=0.5 * (fl + fr),
                    fillet_left_m=fl,
                    fillet_right_m=fr,
                    slip_width_m=self.pal_slip_w.value(),
                    slip_width_right_m=self.pal_slip_w_r.value(),
                    taper_length_m=self.pal_taper_l.value(),
                    arc_segments=self.junc_fseg_spin.value(),
                    bend_radius_m=self.pal_bend_radius.value(),
                    bend_segments=self.pal_bend_segs.value(),
                    lead_tangent_m=self.pal_bend_lead.value(),
                    trail_tangent_m=self.pal_bend_trail.value(),
                )
            elif self._editing_live_roundabout_tool:
                self._roundabout_tool.update_live_style(
                    corridor_type=self._active_type,
                    outer_radius_m=self.pal_outer_r.value(),
                    carriageway_width_m=self.pal_extra_w.value(),
                    arc_segments=self.junc_rseg_spin.value(),
                )
            elif self._editing_live_layby_tool:
                self._layby_tool.update_live_style(
                    extra_width_m=self.pal_extra_w.value(),
                    taper_start_m=self.pal_layby_taper_s.value(),
                    taper_end_m=self.pal_layby_taper_e.value(),
                )
            elif self._editing_live_corridor_tool:
                self._corridor_edit_tool.update_live_style(
                    corridor_type=self._active_type,
                    width_m=self.pal_width.value(),
                    sample_gap_m=self.pal_gap.value(),
                    show_width_band=self.jig_width_check.isChecked(),
                    show_rungs=self.jig_rungs_check.isChecked(),
                    use_snapping=self.jig_snap_check.isChecked(),
                    grid_density_m=self.pal_density.value(),
                    grid_rotation_deg=self.pal_rot.value(),
                )
            self._update_draw_ui_state()

    def _on_jig_settings_changed(self):
        if self._mode == 'drawing':
            self._push_live_style_to_draw_tool()
        elif self._mode == 'editing' and self._editing_live_corridor_tool:
            self._corridor_edit_tool.update_live_style(
                corridor_type=self._active_type,
                width_m=self.pal_width.value(),
                sample_gap_m=self.pal_gap.value(),
                show_width_band=self.jig_width_check.isChecked(),
                show_rungs=self.jig_rungs_check.isChecked(),
                use_snapping=self.jig_snap_check.isChecked(),
                grid_density_m=self.pal_density.value(),
                grid_rotation_deg=self.pal_rot.value(),
            )

    def _push_live_style_to_draw_tool(self):
        self._draw_tool.update_live_style(
            corridor_type=self._active_type,
            width_m=self.pal_width.value(),
            sample_gap_m=self.pal_gap.value(),
            show_width_band=self.jig_width_check.isChecked(),
            show_rungs=self.jig_rungs_check.isChecked(),
            use_snapping=self.jig_snap_check.isChecked(),
            grid_density_m=self.pal_density.value(),
            grid_rotation_deg=self.pal_rot.value(),
        )

    def _collect_palette_attributes(self) -> dict:
        fm = self._field_map()
        return {
            'label': self.pal_label.text().strip(),
            fm['type']: self._active_type,
            fm['width']: float(self.pal_width.value()),
            fm['sample_gap']: float(self.pal_gap.value()),
            fm['z_rule']: self._current_zrule_code(),
            fm['fixed_z']: float(self.pal_fixedz.value()),
            fm['grid_density']: float(self.pal_density.value()),
            fm['grid_rotation']: float(self.pal_rot.value()),
            fm['blend_width']: 0.0,
        }

    def _collect_connection_attributes(self, meta: dict, ctype_override: str = None, jkind_override: str = None) -> dict:
        fm = self._field_map()
        jkind = jkind_override or self._current_jkind_code()
        if jkind == 'roundabout':
            arc_seg = self.junc_rseg_spin.value()
        elif jkind == 'corridor_bend':
            arc_seg = self.pal_bend_segs.value()
        else:
            arc_seg = self.junc_fseg_spin.value()
        fl = float(self.pal_fillet_l.value())
        fr = float(self.pal_fillet_r.value())
        sw = float(self.pal_slip_w.value())
        sw_r = float(self.pal_slip_w_r.value())
        stem_l = float((meta or {}).get('stem_length_m', 0.0))
        fillet_r_val = float(self.pal_bend_radius.value()) if jkind == 'corridor_bend' else 0.5 * (fl + fr)
        if jkind == 'corridor_bend':
            lead_t_val = float((meta or {}).get('lead_tangent_m', self.pal_bend_lead.value()))
            trail_t_val = float((meta or {}).get('trail_tangent_m', self.pal_bend_trail.value()))
            taper_l_val = float(self.pal_taper_l.value())
        elif jkind == 'layby':
            lb_ts = float((meta or {}).get('taper_start_m', self.pal_layby_taper_s.value()))
            lb_te = float((meta or {}).get('taper_end_m', self.pal_layby_taper_e.value()))
            lb_ts = 0.0 if lb_ts < 0.25 else lb_ts
            lb_te = 0.0 if lb_te < 0.25 else lb_te
            lead_t_val = lb_ts
            trail_t_val = lb_te
            taper_l_val = 0.5 * (lb_ts + lb_te)
        else:
            lead_t_val = 0.0
            trail_t_val = 0.0
            taper_l_val = float(self.pal_taper_l.value())
        return {
            'label': self.pal_label.text().strip() or jkind.replace('_', ' ').title(),
            'junction_kind': jkind,
            fm['type']: (ctype_override or self._active_type or 'road'),
            'fillet_radius_m': fillet_r_val,
            'fillet_left_m': fl,
            'fillet_right_m': fr,
            'slip_width_m': sw,
            'slip_width_right_m': sw_r,
            'stem_length_m': stem_l,
            'taper_length_m': taper_l_val,
            'lead_tangent_m': lead_t_val,
            'trail_tangent_m': trail_t_val,
            'extra_width_m': float(self.pal_extra_w.value()),
            'outer_radius_m': float(self.pal_outer_r.value()) if jkind == 'roundabout' else 0.0,
            'arc_segments': int(arc_seg),
            fm['z_rule']: self._current_zrule_code(),
            fm['fixed_z']: float(self.pal_fixedz.value()),
            'island_surface': self._current_island_surf(),
            'anchor_meta': json.dumps(meta or {}),
        }

    # ------------------------------------------------------------------
    # SELF-CONTAINED DRAW / CONNECTION / AUTO-DETECT / SELECT / COMMIT
    # ------------------------------------------------------------------
    def _ensure_target_layer_or_prompt(self, is_poly: bool, want_junction: bool = False):
        if want_junction:
            j_lyr = self.junc_layer_combo.currentLayer()
            if j_lyr is not None and j_lyr.isValid():
                ensure_junction_schema_fields(j_lyr)
                return j_lyr
            crs = self.crs_widget.crs()
            if not crs.isValid():
                crs = self.iface.mapCanvas().mapSettings().destinationCrs()
            fallback = self.gpkg_picker.filePath().strip() or suggest_default_gpkg_path('terramesh_corridors.gpkg')
            try:
                j_lyr = ensure_junction_layer(self.line_layer_combo.currentLayer(), crs, fallback_gpkg_path=fallback, iface=self.iface)
                self.junc_layer_combo.setLayer(j_lyr)
                return j_lyr
            except Exception as exc:
                QMessageBox.critical(self, 'Connections Layer Error', str(exc))
                return None

        target = self.poly_layer_combo.currentLayer() if is_poly else self.line_layer_combo.currentLayer()
        if target is not None and target.isValid():
            return target

        crs = self.crs_widget.crs()
        if not crs.isValid():
            crs = self.iface.mapCanvas().mapSettings().destinationCrs()
        crs_desc = f'{crs.authid()} — {crs.description()}' if crs.isValid() else 'Active QGIS Map CRS'
        default_path = self.gpkg_picker.filePath().strip() or suggest_default_gpkg_path('terramesh_corridors.gpkg')

        dlg = _QuickLayerSetupDialog(default_path, crs_desc, parent=self)
        res = dlg.exec() if hasattr(dlg, 'exec') else dlg.exec_()
        if res != _DIALOG_ACCEPTED:
            return None

        if dlg.choice == 'overflow':
            self.tabs.setCurrentIndex(3)
            return None

        path = dlg.selected_path()
        if not path:
            return None
        try:
            line_l, poly_l, junc_l = create_styled_geopackage_layers(path, crs, iface=self.iface)
            self.gpkg_picker.setFilePath(path)
            self.line_layer_combo.setLayer(line_l)
            self.poly_layer_combo.setLayer(poly_l)
            self.junc_layer_combo.setLayer(junc_l)
            return poly_l if is_poly else line_l
        except Exception as exc:
            QMessageBox.critical(self, 'Layer Setup Error', str(exc))
            return None

    def _begin_drawing(self):
        if self._mode == 'editing' and self._editing_dirty:
            self._cancel_active_action()

        if self._active_conn_card is not None:
            self._begin_connection_placement(self._active_conn_card)
            return

        target = self._ensure_target_layer_or_prompt(self._active_is_polygon)
        if target is None:
            return

        canvas = self.iface.mapCanvas()
        curr = canvas.mapTool()
        if curr not in self._all_custom_tools():
            self._prev_map_tool = curr

        self._select_tool.clear_highlight()
        self._corridor_edit_tool.reset_state()
        self._editing_layer = None
        self._editing_fid = None
        self._editing_dirty = False
        self._editing_is_connection = False
        self._editing_live_junction_tool = False
        self._editing_live_roundabout_tool = False
        self._editing_live_layby_tool = False
        self._editing_live_corridor_tool = False
        self._mode = 'drawing'

        fm = self._field_map()
        self._draw_tool.configure(
            layer=target,
            is_polygon=self._active_is_polygon,
            corridor_type=self._active_type,
            width_m=self.pal_width.value(),
            sample_gap_m=self.pal_gap.value(),
            show_width_band=self.jig_width_check.isChecked(),
            show_rungs=self.jig_rungs_check.isChecked(),
            use_snapping=self.jig_snap_check.isChecked(),
            width_step=self.pal_width.singleStep(),
            width_min=self.pal_width.minimum(),
            width_max=self.pal_width.maximum(),
            junction_layer=self.junc_layer_combo.currentLayer(),
            type_field=fm['type'],
            width_field=fm['width'],
            grid_density_m=self.pal_density.value(),
            grid_rotation_deg=self.pal_rot.value(),
        )
        self._switching_tool = True
        try:
            canvas.setMapTool(self._draw_tool)
        finally:
            self._switching_tool = False
        self._update_draw_ui_state()

    def _begin_connection_placement(self, c_key: str):
        corr_l = self.line_layer_combo.currentLayer()
        existing_j = self.junc_layer_combo.currentLayer()
        if c_key == 'layby' and (corr_l is None or not corr_l.isValid()):
            QMessageBox.information(
                self,
                'Corridor Layer Needed',
                'Draw at least one corridor LineString first before snapping a Layby to it.',
            )
            return
        if c_key in ('taper_connector', 'corridor_bend') and (corr_l is None or not corr_l.isValid()):
            label_c = 'Corridor Bend' if c_key == 'corridor_bend' else 'Tapered Connector'
            QMessageBox.information(
                self,
                'Corridor Layer Needed',
                f'Draw at least two corridor LineStrings first before placing a {label_c}.',
            )
            return
        if c_key == 'junction' and (corr_l is None or not corr_l.isValid()) and (existing_j is None or not existing_j.isValid()):
            QMessageBox.information(
                self,
                'Corridor or Roundabout Needed',
                'Draw at least one corridor LineString or Roundabout first before placing a Junction or Roundabout Arm.',
            )
            return

        j_lyr = self._ensure_target_layer_or_prompt(False, want_junction=True)
        if j_lyr is None:
            return

        canvas = self.iface.mapCanvas()
        curr = canvas.mapTool()
        if curr not in self._all_custom_tools():
            self._prev_map_tool = curr

        self._select_tool.clear_highlight()
        self._corridor_edit_tool.reset_state()
        self._editing_layer = None
        self._editing_fid = None
        self._editing_dirty = False
        self._editing_is_connection = False
        self._editing_live_junction_tool = False
        self._editing_live_roundabout_tool = False
        self._editing_live_layby_tool = False
        self._editing_live_corridor_tool = False
        fm = self._field_map()

        if c_key == 'roundabout':
            self._mode = 'placing_roundabout'
            self._roundabout_tool.configure(
                layer=j_lyr,
                corridor_type=self._active_type,
                outer_radius_m=self.pal_outer_r.value(),
                carriageway_width_m=self.pal_extra_w.value(),
                arc_segments=self.junc_rseg_spin.value(),
            )
            tool = self._roundabout_tool
        elif c_key == 'layby':
            self._mode = 'placing_layby'
            self._layby_tool.configure(
                layer=j_lyr,
                corridor_layer=corr_l,
                type_field=fm['type'],
                width_field=fm['width'],
                extra_width_m=self.pal_extra_w.value(),
                taper_length_m=0.5 * (self.pal_layby_taper_s.value() + self.pal_layby_taper_e.value()),
                taper_start_m=self.pal_layby_taper_s.value(),
                taper_end_m=self.pal_layby_taper_e.value(),
            )
            tool = self._layby_tool
        else:
            self._mode = 'placing_junction'
            fl = self.pal_fillet_l.value()
            fr = self.pal_fillet_r.value()
            self._junction_tool.configure(
                layer=j_lyr,
                corridor_layer=corr_l,
                junction_kind=self._current_jkind_code(),
                type_field=fm['type'],
                width_field=fm['width'],
                sample_gap_field=fm['sample_gap'],
                fillet_radius_m=0.5 * (fl + fr),
                fillet_left_m=fl,
                fillet_right_m=fr,
                slip_width_m=self.pal_slip_w.value(),
                slip_width_right_m=self.pal_slip_w_r.value(),
                taper_length_m=self.pal_taper_l.value(),
                branch_width_m=self.pal_extra_w.value(),
                arc_segments=self.junc_fseg_spin.value(),
                bend_radius_m=self.pal_bend_radius.value(),
                bend_segments=self.pal_bend_segs.value(),
                lead_tangent_m=None,
                trail_tangent_m=None,
            )
            tool = self._junction_tool

        self._switching_tool = True
        try:
            canvas.setMapTool(tool)
        finally:
            self._switching_tool = False
        self._update_draw_ui_state()

    def _auto_detect_junctions(self):
        corr_l = self.line_layer_combo.currentLayer()
        if corr_l is None or not corr_l.isValid():
            QMessageBox.information(
                self,
                'No Corridor Layer',
                'Draw or bind a Corridor LineStrings layer before running Auto-Detect Junctions.',
            )
            return

        j_lyr = self._ensure_target_layer_or_prompt(False, want_junction=True)
        if j_lyr is None:
            return

        fm = self._field_map()
        j_crs = j_lyr.crs()
        src_crs = corr_l.crs()
        xf = (
            QgsCoordinateTransform(src_crs, j_crs, QgsProject.instance())
            if src_crs.isValid() and j_crs.isValid() and src_crs != j_crs
            else None
        )

        corridors = []
        for feat in corr_l.getFeatures():
            g = QgsGeometry(feat.geometry())
            if g.isNull() or g.isEmpty() or g.type() != QgsWkbTypes.LineGeometry:
                continue
            if xf is not None:
                g.transform(xf)
            names = set(feat.fields().names())
            c_type = str(feat[fm['type']]).strip().lower() if fm['type'] in names and feat[fm['type']] else 'road'
            try:
                w_val = float(feat[fm['width']]) if fm['width'] in names and feat[fm['width']] is not None else 12.0
            except Exception:
                w_val = 12.0
            parts = g.asMultiPolyline() if g.isMultipart() else [g.asPolyline()]
            for p_idx, part in enumerate(parts):
                pts = [(p.x(), p.y()) for p in part]
                if len(pts) >= 2:
                    corridors.append({
                        'id': f'{feat.id()}_{p_idx}',
                        'corridor_type': c_type,
                        'width_m': max(0.5, w_val),
                        'pts': pts,
                    })

        detected = detect_same_type_junctions(
            corridors,
            snap_multiplier=float(self.junc_snap_spin.value()),
            default_fillet_radius_m=float(self.junc_fillet_spin.value()),
            default_taper_length_m=max(12.0, float(self.junc_fillet_spin.value()) * 2.2),
            default_arc_segments=int(self.junc_fseg_spin.value()),
        )
        try:
            added, kept = replace_auto_detected_junctions(
                j_lyr,
                detected,
                type_field=fm['type'],
                z_rule_field=fm['z_rule'],
                fixed_z_field=fm['fixed_z'],
            )
            self.iface.mapCanvas().refresh()
            msg = f'Auto-detected {added} same-type junction/slip-lane(s) (preserved {kept} manual/edited connection(s)).'
            self._update_draw_ui_state(status_override=msg)
            QMessageBox.information(self, 'Junction Auto-Detection Complete', msg)
        except Exception as exc:
            QMessageBox.critical(self, 'Auto-Detect Failed', str(exc))

    def _toggle_select_mode(self, checked: bool):
        canvas = self.iface.mapCanvas()
        if not checked:
            self._cancel_active_action()
            return

        line_l = self.line_layer_combo.currentLayer()
        poly_l = self.poly_layer_combo.currentLayer()
        junc_l = self.junc_layer_combo.currentLayer()
        if line_l is None and poly_l is None and junc_l is None:
            self.select_edit_btn.setChecked(False)
            QMessageBox.information(
                self,
                'No Layers Bound',
                'Create styled layers or bind existing corridor/polygon/connection layers first.',
            )
            return

        curr = canvas.mapTool()
        if curr not in self._all_custom_tools():
            self._prev_map_tool = curr

        self._draw_tool.reset_points()
        self._corridor_edit_tool.reset_state()
        self._roundabout_tool.reset_state()
        self._layby_tool.reset_state()
        self._junction_tool.reset_state()
        self._editing_layer = None
        self._editing_fid = None
        self._editing_dirty = False
        self._editing_is_connection = False
        self._editing_live_junction_tool = False
        self._editing_live_roundabout_tool = False
        self._editing_live_layby_tool = False
        self._editing_live_corridor_tool = False
        self._editing_anchor_meta = {}
        self._mode = 'selecting'
        self._select_tool.set_target_layers(line_l, poly_l, junc_l)
        self._switching_tool = True
        try:
            canvas.setMapTool(self._select_tool)
        finally:
            self._switching_tool = False
        self._update_draw_ui_state()

    def _on_feature_picked(self, layer, fid: int):
        feat = layer.getFeature(int(fid))
        if not feat.isValid():
            return

        fm = self._field_map()
        names = set(feat.fields().names())

        def _f_str(col, default):
            if col not in names or feat[col] is None or str(feat[col]).strip() == '':
                return default
            return str(feat[col]).strip()

        def _f_flt(col, default):
            if col not in names or feat[col] is None or str(feat[col]).strip() == '':
                return float(default)
            try:
                return float(feat[col])
            except Exception:
                return float(default)

        _valid_conn_kinds = {
            'junction',
            'slip_lane',
            'roundabout',
            'roundabout_arm',
            'roundabout_slip',
            'dual_roundabout_slip',
            'layby',
            'taper_connector',
            'corridor_bend',
        }
        is_poly = layer.geometryType() == QgsWkbTypes.PolygonGeometry
        raw_type_val = _f_str(fm['type'], '').lower()
        raw_jk_val = _f_str('junction_kind', '').lower() if 'junction_kind' in names else ''
        poly_l_cur = self.poly_layer_combo.currentLayer()
        junc_l_cur = self.junc_layer_combo.currentLayer()

        # Strictly disassociate Common-Area Polygons from Junction / Connection editing:
        #   - Any feature typed 'common_area' is ALWAYS edited as a Common-Area Polygon.
        #   - Any feature on the dedicated Common-Area Polygons layer (when distinct from Connections)
        #     is NEVER treated as a junction/connection.
        #   - Even on a mixed polygon layer, only features with an explicit valid junction_kind
        #     (and non-common_area type) open as connections.
        if raw_type_val == 'common_area':
            is_conn = False
        elif poly_l_cur is not None and layer == poly_l_cur and (junc_l_cur is None or poly_l_cur != junc_l_cur):
            is_conn = False
        elif raw_jk_val in _valid_conn_kinds:
            is_conn = True
        else:
            is_conn = False

        c_type = raw_type_val if raw_type_val else ('common_area' if (is_poly and not is_conn) else 'road')
        if c_type not in _CATEGORY_BY_KEY:
            c_type = 'common_area' if (is_poly and not is_conn) else 'road'

        self._mode = 'editing'
        self._active_is_polygon = is_poly and not is_conn
        self._active_conn_card = None
        self._editing_layer = layer
        self._editing_fid = int(fid)
        self._editing_dirty = False
        self._editing_is_connection = is_conn
        self._editing_live_junction_tool = False
        self._editing_anchor_meta = parse_anchor_meta(feat['anchor_meta'] if 'anchor_meta' in names else '')

        # On-the-fly legacy promotion safety net when clicking an un-migrated connection feature
        promoted_jk = None
        if is_conn and c_type != 'common_area' and raw_jk_val in _valid_conn_kinds:
            raw_jk = raw_jk_val
            needs_promo = (
                (raw_jk == 'roundabout' and ('cx' not in self._editing_anchor_meta or 'cy' not in self._editing_anchor_meta))
                or (
                    raw_jk not in ('roundabout', 'layby')
                    and str(self._editing_anchor_meta.get('solver_version', '')) != '4.0'
                )
            )
            if needs_promo:
                changed_p, new_jk_p, _attr_p, new_meta_p = promote_single_junction_feature(
                    layer, feat, self.line_layer_combo.currentLayer(), fm
                )
                if changed_p:
                    self._editing_anchor_meta = new_meta_p
                    promoted_jk = new_jk_p

        self._syncing_palette = True
        try:
            self._active_type = c_type
            self._set_type_combo_key(c_type)
            self.pal_label.setText(_f_str('label', ''))
            if is_conn:
                jk = promoted_jk or _f_str('junction_kind', 'junction').lower()
                self._set_jkind_code(jk)
                f_base = _f_flt('fillet_radius_m', 8.0)
                fl = _f_flt('fillet_left_m', float(self._editing_anchor_meta.get('fillet_left_m', f_base)))
                fr = _f_flt('fillet_right_m', float(self._editing_anchor_meta.get('fillet_right_m', f_base)))
                sw = _f_flt('slip_width_m', float(self._editing_anchor_meta.get('slip_width_m', 6.0)))
                sw_r = _f_flt('slip_width_right_m', float(self._editing_anchor_meta.get('slip_width_right_m', sw)))
                self.pal_fillet_l.setValue(fl)
                self.pal_fillet_r.setValue(fr)
                self.pal_slip_w.setValue(sw)
                self.pal_slip_w_r.setValue(sw_r)
                self.pal_taper_l.setValue(_f_flt('taper_length_m', 18.0))
                raw_lb_t = max(0.0, _f_flt('taper_length_m', 12.0))
                lb_ts = max(0.0, float(self._editing_anchor_meta['taper_start_m'])) if 'taper_start_m' in self._editing_anchor_meta else raw_lb_t
                lb_te = max(0.0, float(self._editing_anchor_meta['taper_end_m'])) if 'taper_end_m' in self._editing_anchor_meta else raw_lb_t
                self.pal_layby_taper_s.setValue(lb_ts)
                self.pal_layby_taper_e.setValue(lb_te)
                self.pal_bend_radius.setValue(_f_flt('fillet_radius_m', float(self._editing_anchor_meta.get('fillet_radius_m', 15.0))))
                self.pal_bend_segs.setValue(max(1, min(64, int(round(_f_flt('arc_segments', float(self._editing_anchor_meta.get('bend_segments', 8))))))))
                self.pal_bend_lead.setValue(_f_flt('lead_tangent_m', float(self._editing_anchor_meta.get('lead_tangent_m', 10.0))))
                self.pal_bend_trail.setValue(_f_flt('trail_tangent_m', float(self._editing_anchor_meta.get('trail_tangent_m', 10.0))))
                self.pal_outer_r.setValue(_f_flt('outer_radius_m', float(self._editing_anchor_meta.get('outer_radius_m', 18.0))))
                self.pal_extra_w.setValue(_f_flt('extra_width_m', float(self._editing_anchor_meta.get('carriageway_width_m', 8.0))))
                self._set_island_surf(_f_str('island_surface', 'dsm'))
                self._set_zrule_code(_f_str(fm['z_rule'], 'blend'))
            else:
                self._select_category_card(c_type, apply_defaults=False)
                self.pal_width.setValue(_f_flt(fm['width'], 14.0))
                self.pal_gap.setValue(_f_flt(fm['sample_gap'], 12.0))
                self.pal_density.setValue(_f_flt(fm['grid_density'], 10.0))
                self.pal_rot.setValue(_f_flt(fm['grid_rotation'], 0.0))
                self._set_zrule_code(_f_str(fm['z_rule'], 'dtm'))
            self.pal_fixedz.setValue(_f_flt(fm['fixed_z'], 100.0))
        finally:
            self._syncing_palette = False

        # Reset live sub-editors before activating the appropriate interactive jig for the picked feature
        self._editing_live_junction_tool = False
        self._editing_live_roundabout_tool = False
        self._editing_live_layby_tool = False
        self._editing_live_corridor_tool = False
        self._junction_tool.reset_state()
        self._roundabout_tool.reset_state()
        self._layby_tool.reset_state()
        self._corridor_edit_tool.reset_state()

        # 1) v4.0 pair junctions, tapered connectors, corridor bends & roundabout slips -> live handle jig
        if is_conn and (
            self._editing_anchor_meta.get('solver_version') == '4.0'
            or self._current_jkind_code() in ('roundabout_slip', 'dual_roundabout_slip', 'taper_connector', 'corridor_bend')
        ):
            self._syncing_palette = True
            try:
                loaded = self._junction_tool.load_existing_for_edit(
                    layer=layer,
                    corridor_layer=self.line_layer_combo.currentLayer(),
                    meta=self._editing_anchor_meta,
                    junction_kind=self._current_jkind_code(),
                    type_field=fm['type'],
                    width_field=fm['width'],
                    sample_gap_field=fm['sample_gap'],
                    fillet_left_m=self.pal_fillet_l.value(),
                    fillet_right_m=self.pal_fillet_r.value(),
                    slip_width_m=self.pal_slip_w.value(),
                    slip_width_right_m=self.pal_slip_w_r.value(),
                    taper_length_m=self.pal_taper_l.value(),
                    bend_radius_m=self.pal_bend_radius.value(),
                    bend_segments=self.pal_bend_segs.value(),
                    lead_tangent_m=self.pal_bend_lead.value(),
                    trail_tangent_m=self.pal_bend_trail.value(),
                    editing_fid=int(feat.id()),
                )
            finally:
                self._syncing_palette = False
            if loaded:
                self._editing_live_junction_tool = True
                self._select_tool.clear_highlight()
                self._switching_tool = True
                try:
                    self.iface.mapCanvas().setMapTool(self._junction_tool)
                finally:
                    self._switching_tool = False

        # 2) Roundabouts -> live 3-handle Roundabout Jig (Center / Outer Radius / Carriageway Width)
        elif is_conn and self._current_jkind_code() == 'roundabout':
            meta = self._editing_anchor_meta or {}
            geom = feat.geometry()
            if 'cx' in meta and 'cy' in meta:
                rcx, rcy = float(meta['cx']), float(meta['cy'])
            else:
                bb = geom.boundingBox()
                rcx, rcy = float(bb.center().x()), float(bb.center().y())
            loaded_rb = self._roundabout_tool.load_existing_for_edit(
                layer=layer,
                cx=rcx,
                cy=rcy,
                outer_radius_m=self.pal_outer_r.value(),
                carriageway_width_m=self.pal_extra_w.value(),
                corridor_type=self._active_type,
                arc_segments=self.junc_rseg_spin.value(),
            )
            if loaded_rb:
                self._editing_live_roundabout_tool = True
                self._select_tool.clear_highlight()
                self._switching_tool = True
                try:
                    self.iface.mapCanvas().setMapTool(self._roundabout_tool)
                finally:
                    self._switching_tool = False

        # 2b) Laybys -> live 5-handle Sculpting Jig (Start/End Main Bay, Start/End Tapers, Main Width)
        elif is_conn and self._current_jkind_code() == 'layby':
            geom_lb = feat.geometry()
            in_pt = None
            try:
                pos_g = geom_lb.pointOnSurface()
                if pos_g and not pos_g.isNull() and not pos_g.isEmpty():
                    p_in = pos_g.asPoint()
                    in_pt = (float(p_in.x()), float(p_in.y()))
            except Exception:
                in_pt = None
            loaded_lb = self._layby_tool.load_existing_for_edit(
                layer=layer,
                corridor_layer=self.line_layer_combo.currentLayer(),
                meta=self._editing_anchor_meta,
                type_field=fm['type'],
                width_field=fm['width'],
                extra_width_m=self.pal_extra_w.value(),
                taper_length_m=0.5 * (self.pal_layby_taper_s.value() + self.pal_layby_taper_e.value()),
                taper_start_m=self.pal_layby_taper_s.value(),
                taper_end_m=self.pal_layby_taper_e.value(),
                corridor_type=self._active_type,
                interior_pt=in_pt,
                editing_fid=int(feat.id()),
            )
            if loaded_lb:
                self._editing_live_layby_tool = True
                self._syncing_palette = True
                try:
                    self.pal_layby_taper_s.setValue(self._layby_tool.current_taper_start())
                    self.pal_layby_taper_e.setValue(self._layby_tool.current_taper_end())
                finally:
                    self._syncing_palette = False
                ts_v = self._layby_tool.current_taper_start()
                te_v = self._layby_tool.current_taper_end()
                ts_t = '0.0m (Square Cap)' if ts_v < 0.25 else f'{ts_v:.1f}m'
                te_t = '0.0m (Square Cap)' if te_v < 0.25 else f'{te_v:.1f}m'
                self.pal_layby_len_val.setText(f'{self._layby_tool.current_main_length():.1f} m · Start {ts_t} · End {te_t}')
                self._select_tool.clear_highlight()
                self._switching_tool = True
                try:
                    self.iface.mapCanvas().setMapTool(self._layby_tool)
                finally:
                    self._switching_tool = False

        # 3) Corridors & Common-Area Polygons -> direct live Vertex & Width Editor (no QGIS edit mode!)
        elif not is_conn:
            loaded_corr = self._corridor_edit_tool.load_feature(
                layer=layer,
                fid=int(fid),
                geom=feat.geometry(),
                is_polygon=is_poly,
                corridor_type=self._active_type,
                width_m=self.pal_width.value(),
                sample_gap_m=self.pal_gap.value(),
                show_width_band=self.jig_width_check.isChecked(),
                show_rungs=self.jig_rungs_check.isChecked(),
                use_snapping=self.jig_snap_check.isChecked(),
                width_step=self.pal_width.singleStep(),
                width_min=self.pal_width.minimum(),
                width_max=self.pal_width.maximum(),
                grid_density_m=self.pal_density.value(),
                grid_rotation_deg=self.pal_rot.value(),
            )
            if loaded_corr:
                self._editing_live_corridor_tool = True
                self._select_tool.clear_highlight()
                self._switching_tool = True
                try:
                    self.iface.mapCanvas().setMapTool(self._corridor_edit_tool)
                finally:
                    self._switching_tool = False

        self._update_palette_field_visibility()
        self._update_draw_ui_state()

    def _on_empty_select_click(self):
        if self._mode == 'editing':
            self._editing_layer = None
            self._editing_fid = None
            self._editing_dirty = False
            self._editing_is_connection = False
            self._editing_live_junction_tool = False
            self._editing_live_roundabout_tool = False
            self._editing_live_layby_tool = False
            self._editing_live_corridor_tool = False
            self._editing_anchor_meta = {}
            self._junction_tool.reset_state()
            self._roundabout_tool.reset_state()
            self._layby_tool.reset_state()
            self._corridor_edit_tool.reset_state()
            self._mode = 'selecting'
            self._switching_tool = True
            try:
                self.iface.mapCanvas().setMapTool(self._select_tool)
            finally:
                self._switching_tool = False
            self._update_palette_field_visibility()
            self._update_draw_ui_state()

    def _on_draw_points_changed(self, _count: int):
        self._update_draw_ui_state()

    def _undo_last_draw_point(self):
        if self._mode == 'drawing':
            self._draw_tool.undo_last_point()
        elif self._mode == 'editing' and self._editing_live_corridor_tool:
            self._corridor_edit_tool.undo_last_edit()

    def _persist_modified_branch_corridor(self, ref_layer) -> bool:
        """If the user dragged any Orange corridor-end handle, write the updated endpoint(s) back to the parent corridor layer."""
        updates = self._junction_tool.modified_corridor_updates()
        if not updates:
            return False
        corr_lyr = self.line_layer_combo.currentLayer()
        if corr_lyr is None:
            self._junction_tool.clear_branch_modified()
            return False
        any_saved = False
        for corr_fid, new_pts in updates:
            if len(new_pts) < 2:
                continue
            qgs_pts = [QgsPointXY(float(p[0]), float(p[1])) for p in new_pts]
            corr_geom = QgsGeometry.fromPolylineXY(qgs_pts)
            if ref_layer is not None:
                src_crs = ref_layer.crs()
                dst_crs = corr_lyr.crs()
                if src_crs.isValid() and dst_crs.isValid() and src_crs != dst_crs:
                    try:
                        corr_geom.transform(QgsCoordinateTransform(src_crs, dst_crs, QgsProject.instance()))
                    except Exception:
                        pass
            update_existing_feature_attributes(corr_lyr, int(corr_fid), {}, new_geometry=corr_geom)
            # Keep cached corridor list inside the junction tool in sync for subsequent picks
            for c in getattr(self._junction_tool, '_corridors', []) or []:
                if int(c.get('fid', -1)) == int(corr_fid):
                    c['pts'] = [tuple(p) for p in new_pts]
                    break
            any_saved = True
        self._junction_tool.clear_branch_modified()
        return any_saved

    def _commit_active_action(self):
        if self._mode == 'drawing':
            geom = self._draw_tool.build_layer_geometry()
            if geom is None:
                return
            target = self.poly_layer_combo.currentLayer() if self._active_is_polygon else self.line_layer_combo.currentLayer()
            if target is None:
                return
            status_msg = ''
            try:
                attrs = self._collect_palette_attributes()
                new_fid = commit_new_feature(target, geom, attrs)
                self._draw_tool.reset_points()
                self.iface.mapCanvas().refresh()
                status_msg = (
                    f'Saved new {self._active_type} (#{new_fid}) to {target.name()}. Click map to draw another, or press Esc.'
                )
            except Exception as exc:
                QMessageBox.critical(self, 'Commit Failed', str(exc))
            self._update_draw_ui_state(status_override=status_msg)

        elif self._mode in ('placing_roundabout', 'placing_layby', 'placing_junction'):
            j_lyr = self.junc_layer_combo.currentLayer()
            if j_lyr is None:
                return
            tool = (
                self._roundabout_tool if self._mode == 'placing_roundabout'
                else (self._layby_tool if self._mode == 'placing_layby' else self._junction_tool)
            )
            geom, meta = tool.build_layer_geometry_and_meta()
            if geom is None:
                return
            ctype_ov = (
                self._layby_tool.parent_corridor_type() if self._mode == 'placing_layby'
                else (self._junction_tool.main_corridor_type() if self._mode == 'placing_junction' else self._active_type)
            )
            jkind_ov = (
                self._junction_tool.effective_junction_kind()
                if self._mode == 'placing_junction'
                else None
            )
            status_msg = ''
            try:
                attrs = self._collect_connection_attributes(meta, ctype_override=ctype_ov, jkind_override=jkind_ov)
                new_fid = commit_new_feature(j_lyr, geom, attrs)
                branch_updated = False
                if self._mode == 'placing_junction':
                    branch_updated = self._persist_modified_branch_corridor(j_lyr)
                tool.reset_state()
                self.iface.mapCanvas().refresh()
                if self._mode == 'placing_roundabout':
                    status_msg = f"Saved new roundabout (#{new_fid}) to {j_lyr.name()}. Click map to place another roundabout, or Esc."
                elif branch_updated:
                    status_msg = f"Saved new {attrs['junction_kind']} (#{new_fid}) & updated parent corridor endpoint. Select another pair, or Esc."
                else:
                    status_msg = f"Saved new {attrs['junction_kind']} (#{new_fid}) to {j_lyr.name()}. Select another pair to place another, or Esc."
            except Exception as exc:
                QMessageBox.critical(self, 'Commit Connection Failed', str(exc))
            self._update_draw_ui_state(status_override=status_msg)

        elif self._mode == 'editing' and self._editing_layer is not None and self._editing_fid is not None:
            status_msg = ''
            try:
                if self._editing_is_connection:
                    ensure_junction_schema_fields(self._editing_layer)
                    if self._editing_live_junction_tool and self._junction_tool.can_commit():
                        new_geom, meta = self._junction_tool.build_layer_geometry_and_meta()
                        jkind_ov = self._junction_tool.effective_junction_kind()
                        attrs = self._collect_connection_attributes(
                            meta,
                            ctype_override=self._junction_tool.main_corridor_type(),
                            jkind_override=jkind_ov,
                        )
                        update_existing_feature_attributes(
                            self._editing_layer, self._editing_fid, attrs, new_geometry=new_geom
                        )
                        self._persist_modified_branch_corridor(self._editing_layer)
                        self._editing_anchor_meta = meta
                    elif self._editing_live_roundabout_tool and self._roundabout_tool.can_commit():
                        new_geom, meta = self._roundabout_tool.build_layer_geometry_and_meta()
                        attrs = self._collect_connection_attributes(
                            meta,
                            ctype_override=self._active_type,
                            jkind_override='roundabout',
                        )
                        update_existing_feature_attributes(
                            self._editing_layer, self._editing_fid, attrs, new_geometry=new_geom
                        )
                        self._editing_anchor_meta = meta
                    elif self._editing_live_layby_tool and self._layby_tool.can_commit():
                        new_geom, meta = self._layby_tool.build_layer_geometry_and_meta()
                        attrs = self._collect_connection_attributes(
                            meta,
                            ctype_override=self._layby_tool.parent_corridor_type() or self._active_type,
                            jkind_override='layby',
                        )
                        update_existing_feature_attributes(
                            self._editing_layer, self._editing_fid, attrs, new_geometry=new_geom
                        )
                        self._editing_anchor_meta = meta
                    else:
                        meta = dict(self._editing_anchor_meta or {})
                        meta['auto_generated'] = False
                        jkind = self._current_jkind_code()
                        fl = float(self.pal_fillet_l.value())
                        fr = float(self.pal_fillet_r.value())
                        sw = float(self.pal_slip_w.value())
                        sw_r = float(self.pal_slip_w_r.value())
                        stem_l = float(meta.get('stem_length_m', 0.0))
                        meta['fillet_left_m'] = fl
                        meta['fillet_right_m'] = fr
                        meta['slip_width_m'] = sw
                        meta['slip_width_right_m'] = sw_r
                        if jkind == 'layby':
                            lb_ts = float(self.pal_layby_taper_s.value())
                            lb_te = float(self.pal_layby_taper_e.value())
                            lb_ts = 0.0 if lb_ts < 0.25 else lb_ts
                            lb_te = 0.0 if lb_te < 0.25 else lb_te
                            meta['taper_start_m'] = lb_ts
                            meta['taper_end_m'] = lb_te
                        if jkind == 'roundabout':
                            arc_seg = self.junc_rseg_spin.value()
                        elif jkind == 'corridor_bend':
                            arc_seg = self.pal_bend_segs.value()
                        else:
                            arc_seg = self.junc_fseg_spin.value()
                        f_rad_arg = float(self.pal_bend_radius.value()) if jkind == 'corridor_bend' else 0.5 * (fl + fr)
                        lead_arg = (
                            float(self.pal_bend_lead.value()) if jkind == 'corridor_bend'
                            else (float(meta.get('taper_start_m', 12.0)) if jkind == 'layby' else None)
                        )
                        trail_arg = (
                            float(self.pal_bend_trail.value()) if jkind == 'corridor_bend'
                            else (float(meta.get('taper_end_m', 12.0)) if jkind == 'layby' else None)
                        )
                        taper_arg = (
                            0.5 * (float(meta.get('taper_start_m', 12.0)) + float(meta.get('taper_end_m', 12.0)))
                            if jkind == 'layby'
                            else float(self.pal_taper_l.value())
                        )
                        regen = regenerate_connection_geometry_from_meta(
                            junction_kind=jkind,
                            meta=meta,
                            fillet_radius_m=f_rad_arg,
                            taper_length_m=taper_arg,
                            extra_width_m=float(self.pal_extra_w.value()),
                            outer_radius_m=float(self.pal_outer_r.value()),
                            arc_segments=int(arc_seg),
                            fillet_left_m=fl,
                            fillet_right_m=fr,
                            stem_length_m=stem_l,
                            slip_width_m=sw,
                            slip_width_right_m=sw_r,
                            lead_tangent_m=lead_arg,
                            trail_tangent_m=trail_arg,
                        )
                        new_geom = None
                        if regen and regen.get('outer_ring'):
                            rings = [[QgsPointXY(float(p[0]), float(p[1])) for p in regen['outer_ring']]]
                            for hr in regen.get('holes') or []:
                                rings.append([QgsPointXY(float(p[0]), float(p[1])) for p in hr])
                            new_geom = QgsGeometry.fromPolygonXY(rings)
                        attrs = self._collect_connection_attributes(meta, ctype_override=self._active_type)
                        update_existing_feature_attributes(
                            self._editing_layer, self._editing_fid, attrs, new_geometry=new_geom
                        )
                        self._editing_anchor_meta = meta
                        if new_geom is not None:
                            self._select_tool.highlight_feature(self._editing_layer, new_geom)
                else:
                    attrs = self._collect_palette_attributes()
                    new_geom = (
                        self._corridor_edit_tool.build_layer_geometry()
                        if self._editing_live_corridor_tool
                        else None
                    )
                    update_existing_feature_attributes(
                        self._editing_layer, self._editing_fid, attrs, new_geometry=new_geom
                    )
                    if self._editing_live_corridor_tool:
                        self._corridor_edit_tool.mark_saved()
                self._editing_dirty = False
                self.iface.mapCanvas().refresh()
                status_msg = f'Saved changes to feature #{self._editing_fid} on {self._editing_layer.name()}.'
            except Exception as exc:
                QMessageBox.critical(self, 'Save Failed', str(exc))
            self._update_draw_ui_state(status_override=status_msg)

    def _delete_selected_feature(self):
        """Delete the currently selected element from its GeoPackage/vector layer after confirmation."""
        if self._mode != 'editing' or self._editing_layer is None or self._editing_fid is None:
            return
        lyr = self._editing_layer
        fid = int(self._editing_fid)
        lbl = self.pal_label.text().strip()
        if self._editing_is_connection:
            kind_txt = self._current_jkind_code().replace('_', ' ').title()
        else:
            cat = _CATEGORY_BY_KEY.get(self._active_type)
            kind_txt = cat[1] if cat else self._active_type.title()
        lbl_part = f" ('{lbl}')" if lbl else ''
        msg = (
            f"Delete {kind_txt} #{fid}{lbl_part} from layer '{lyr.name()}'?\n\n"
            'This permanently removes the feature from the layer and cannot be undone.'
        )
        ans = QMessageBox.question(
            self,
            'Confirm Delete Element',
            msg,
            _MSG_YES | _MSG_NO,
            _MSG_NO,
        )
        if ans != _MSG_YES:
            return

        try:
            delete_existing_feature(lyr, fid)
        except Exception as exc:
            QMessageBox.critical(self, 'Delete Failed', str(exc))
            return

        # Clear active editors and stay cleanly in Select / Edit mode for the next pick
        self._switching_tool = True
        try:
            self._corridor_edit_tool.reset_state()
            self._roundabout_tool.reset_state()
            self._layby_tool.reset_state()
            self._junction_tool.reset_state()
            self._select_tool.clear_highlight()
            try:
                lyr.removeSelection()
            except Exception:
                pass
            line_l = self.line_layer_combo.currentLayer()
            poly_l = self.poly_layer_combo.currentLayer()
            junc_l = self.junc_layer_combo.currentLayer()
            if line_l is not None or poly_l is not None or junc_l is not None:
                self._select_tool.set_target_layers(line_l, poly_l, junc_l)
                self.iface.mapCanvas().setMapTool(self._select_tool)
                self._mode = 'selecting'
            else:
                self._mode = 'idle'
        finally:
            self._switching_tool = False

        self._editing_layer = None
        self._editing_fid = None
        self._editing_dirty = False
        self._editing_is_connection = False
        self._editing_live_junction_tool = False
        self._editing_live_roundabout_tool = False
        self._editing_live_layby_tool = False
        self._editing_live_corridor_tool = False
        self._editing_anchor_meta = {}
        self.iface.mapCanvas().refresh()
        self._update_palette_field_visibility()
        self._update_draw_ui_state(
            status_override=f"Deleted {kind_txt} #{fid}{lbl_part} from {lyr.name()}. Click another element or Esc."
        )

    def _cancel_active_action(self):
        canvas = self.iface.mapCanvas()
        self._switching_tool = True
        try:
            self._draw_tool.reset_points()
            self._corridor_edit_tool.reset_state()
            self._roundabout_tool.reset_state()
            self._layby_tool.reset_state()
            self._junction_tool.reset_state()
            self._select_tool.clear_highlight()
            for lyr in (
                self.line_layer_combo.currentLayer(),
                self.poly_layer_combo.currentLayer(),
                self.junc_layer_combo.currentLayer(),
            ):
                if lyr is not None:
                    lyr.removeSelection()
            curr = canvas.mapTool()
            if curr in self._all_custom_tools():
                if self._prev_map_tool is not None:
                    canvas.setMapTool(self._prev_map_tool)
                else:
                    canvas.unsetMapTool(curr)
        finally:
            self._switching_tool = False

        self._mode = 'idle'
        self._editing_layer = None
        self._editing_fid = None
        self._editing_dirty = False
        self._editing_is_connection = False
        self._editing_live_junction_tool = False
        self._editing_live_roundabout_tool = False
        self._editing_live_layby_tool = False
        self._editing_live_corridor_tool = False
        self._editing_anchor_meta = {}
        self._active_is_polygon = (self._active_type == 'common_area')
        self._update_palette_field_visibility()
        self._update_draw_ui_state()

    def _on_map_tool_external_deactivate(self):
        if self._switching_tool:
            return
        if self._mode in ('drawing', 'placing_junction', 'placing_roundabout', 'placing_layby', 'selecting') or (
            self._mode == 'editing'
            and (
                self._editing_live_junction_tool
                or self._editing_live_roundabout_tool
                or self._editing_live_layby_tool
                or self._editing_live_corridor_tool
            )
        ):
            self._draw_tool.reset_points()
            self._corridor_edit_tool.reset_state()
            self._roundabout_tool.reset_state()
            self._layby_tool.reset_state()
            self._junction_tool.reset_state()
            self._editing_live_junction_tool = False
            self._editing_live_roundabout_tool = False
            self._editing_live_layby_tool = False
            self._editing_live_corridor_tool = False
            self._mode = 'idle'
            self._update_draw_ui_state()

    def _update_draw_ui_state(self, status_override: str = ''):
        cat = _CATEGORY_BY_KEY.get(self._active_type)
        label = cat[1] if cat else self._active_type.title()

        self.select_edit_btn.blockSignals(True)
        self.select_edit_btn.setChecked(self._mode in ('selecting', 'editing'))
        self.select_edit_btn.blockSignals(False)

        can_delete = (
            self._mode == 'editing'
            and self._editing_layer is not None
            and self._editing_fid is not None
        )
        self.delete_btn.setEnabled(can_delete)

        show_swap = (
            self._mode == 'placing_junction'
            or (self._mode == 'editing' and self._editing_live_junction_tool)
        ) and self._junction_tool.can_swap()
        self.swap_pair_btn.setVisible(show_swap)
        self.swap_pair_btn.setEnabled(show_swap)

        show_split = (
            self._mode == 'editing'
            and self._editing_live_corridor_tool
            and not self._active_is_polygon
            and self._corridor_edit_tool.vertex_count() >= 2
        )
        self.split_corridor_btn.setVisible(show_split)
        self.split_corridor_btn.setEnabled(show_split)
        self.split_corridor_btn.blockSignals(True)
        self.split_corridor_btn.setChecked(show_split and self._corridor_edit_tool.is_splitting())
        self.split_corridor_btn.blockSignals(False)

        if self._mode == 'drawing':
            n_pts = self._draw_tool.point_count()
            can_save = self._draw_tool.can_commit()
            self.commit_btn.setEnabled(can_save)
            self.undo_pt_btn.setEnabled(n_pts > 0)
            self.cancel_btn.setEnabled(True)
            self.palette_mode_lbl.setText(f'Live Drawing: {label} ({n_pts} pts) — edits update rubberband immediately')
            w_hint = ' · Alt+Scroll width' if not self._active_is_polygon else ''
            if n_pts == 0 and not self._active_is_polygon:
                default_st = (
                    f'Drawing {label} (Width {self.pal_width.value():.1f} m) · '
                    f'Snaps to matching-type ends & squared-off layby caps (adopts width + parallel stub) · '
                    f'Alt+Scroll width · Left-click start · Esc cancel'
                )
            elif self._active_is_polygon:
                default_st = (
                    f'Drawing {label} ({n_pts} pts · Grid {self.pal_density.value():.1f}m @ {self.pal_rot.value():.0f}°) · '
                    f'Corner dots show grid spacing & rotation · Right-click or Commit to save · Backspace undo · Esc cancel'
                )
            else:
                default_st = (
                    f'Drawing {label} ({n_pts} pts) · Left-click add vertex{w_hint} · '
                    f'Right-click or Commit to save · Backspace undo · Esc cancel'
                )
            self.draw_status_lbl.setText(status_override or default_st)
        elif self._mode == 'placing_roundabout':
            can_save = self._roundabout_tool.can_commit()
            self.commit_btn.setEnabled(can_save)
            self.undo_pt_btn.setEnabled(False)
            self.cancel_btn.setEnabled(True)
            if can_save:
                r_out = self._roundabout_tool.current_outer_radius()
                w_ring = self._roundabout_tool.current_width()
                r_in = self._roundabout_tool.current_inner_radius()
                self.palette_mode_lbl.setText(
                    f'Roundabout Jig: Outer R {r_out:.1f}m · Width {w_ring:.1f}m · Inner R {r_in:.1f}m'
                )
                rb_st = 'Drag Green (Outer R), Pink (Width), or Cyan (Center) handles, then click Commit / Save to close · Esc cancel'
            else:
                self.palette_mode_lbl.setText('Place Roundabout Jig (DTM/DSM Central Island)')
                rb_st = 'Click map to place Roundabout Jig center (then drag Outer Radius, Width & Center handles and click Commit / Save).'
            self.draw_status_lbl.setText(status_override or rb_st)
        elif self._mode == 'placing_layby':
            can_save = self._layby_tool.can_commit()
            self.commit_btn.setEnabled(can_save)
            self.undo_pt_btn.setEnabled(False)
            self.cancel_btn.setEnabled(True)
            l_ph = self._layby_tool.phase()
            if l_ph == 'sculpting' and can_save:
                ml = self._layby_tool.current_main_length()
                ts_v = self._layby_tool.current_taper_start()
                te_v = self._layby_tool.current_taper_end()
                ts_t = '0.0m (Square Cap)' if ts_v < 0.25 else f'{ts_v:.1f}m'
                te_t = '0.0m (Square Cap)' if te_v < 0.25 else f'{te_v:.1f}m'
                self.pal_layby_len_val.setText(f'{ml:.1f} m · Start {ts_t} · End {te_t}')
                self.palette_mode_lbl.setText(f'Sculpting Layby ({ml:.1f} m · W {self.pal_extra_w.value():.1f} m)')
                lb_st = (
                    'Green ● Start · Pink ● End · Lime ◆ Start Taper · Rose ◆ End Taper (0m = square cap) · '
                    'Teal ■ Width · Right-click, Enter, or Commit / Save'
                )
            elif l_ph == 'awaiting_end':
                ml = self._layby_tool.current_main_length()
                self.pal_layby_len_val.setText(f'{ml:.1f} m (click to lock end)')
                self.palette_mode_lbl.setText('Step 2 / 3: Click Main Layby End Along Edge')
                lb_st = 'Move along joined Corridor/Bend/Taper/Junction kerb and Left-click to set Main Layby end (then drag 5 handles) · Esc cancel'
            else:
                self.pal_layby_len_val.setText('Click start & end on map')
                self.palette_mode_lbl.setText('Step 1 / 3: Anchor Layby Start & Side')
                lb_st = 'Click any Corridor, Bend, Taper, or Junction outer kerb to anchor the Layby start & side.'
            self.draw_status_lbl.setText(status_override or lb_st)
        elif self._mode == 'placing_junction':
            can_save = self._junction_tool.can_commit()
            self.commit_btn.setEnabled(can_save)
            self.undo_pt_btn.setEnabled(False)
            self.cancel_btn.setEnabled(True)
            ph = self._junction_tool.phase()
            pt = self._junction_tool.pair_type()
            eff_k = self._junction_tool.effective_junction_kind()
            cur_k = self._current_jkind_code()
            if ph == 'awaiting_first':
                if cur_k == 'taper_connector':
                    self.palette_mode_lbl.setText('Step 1 / 3: Select 1st Corridor for Tapered Connector')
                    default_st = 'Click the 1st existing Corridor on the map (highlights Amber).'
                    self.pal_auto_widths_val.setText('Auto from source corridors')
                elif cur_k == 'corridor_bend':
                    self.palette_mode_lbl.setText('Step 1 / 3: Select 1st Corridor (Leading) for Bend')
                    default_st = 'Click the 1st existing Corridor on the map (highlights Amber).'
                    self.pal_auto_widths_val.setText('Auto uniform taper from parent widths')
                else:
                    self.palette_mode_lbl.setText('Step 1 / 3: Select 1st Element (Corridor, Bend, Taper, Layby, Junction, or Roundabout)')
                    default_st = 'Click an existing Corridor, Bend, Taper, Layby, Junction, or Roundabout on the map (highlights Amber).'
            elif ph == 'awaiting_second':
                if cur_k == 'taper_connector':
                    self.palette_mode_lbl.setText('Step 2 / 3: Select 2nd Same-Type Corridor to Join')
                    default_st = 'Click the 2nd existing same-type Corridor to connect (highlights Cyan).'
                elif cur_k == 'corridor_bend':
                    self.palette_mode_lbl.setText('Step 2 / 3: Select 2nd Same-Type Corridor (Trailing) for Bend')
                    default_st = 'Click the 2nd existing same-type Corridor to connect with a filleted bend (highlights Cyan).'
                else:
                    self.palette_mode_lbl.setText('Step 2 / 3: Select 2nd Element (Same Type, or Footpath onto Road)')
                    default_st = 'Click the 2nd existing same-type Element — or Footpath onto Road — (Corridor, Bend, Taper, Layby, Junction, or Roundabout; highlights Cyan).'
            else:
                bw = self._junction_tool.adopted_branch_width()
                if eff_k == 'taper_connector':
                    wa, wb = self._junction_tool.adopted_connector_widths()
                    sol = self._junction_tool.last_solution() or {}
                    span_m = float(sol.get('length_m', 0.0))
                    self.pal_auto_widths_val.setText(f'{wa:.1f} m -> {wb:.1f} m (Linear · {span_m:.1f} m)')
                    self.palette_mode_lbl.setText(f'Step 3 / 3: Tapered Connector ({wa:.1f}m -> {wb:.1f}m)')
                    default_st = 'Linear edge-to-edge & centre-to-centre join · Drag either Orange handle to adjust corridor ends · Commit / Save.'
                elif eff_k == 'corridor_bend':
                    wa, wb = self._junction_tool.adopted_connector_widths()
                    sol = self._junction_tool.last_solution() or {}
                    r_m = float(sol.get('fillet_radius_m', self.pal_bend_radius.value()))
                    n_s = int(sol.get('bend_segments', self.pal_bend_segs.value()))
                    ang_d = abs(float(sol.get('deflection_deg', 0.0)))
                    self.pal_auto_widths_val.setText(f'{wa:.1f} m -> {wb:.1f} m (R {r_m:.1f}m · {n_s} segs · {ang_d:.0f}°)')
                    self.palette_mode_lbl.setText(f'Step 3 / 3: Corridor Bend ({wa:.1f}m -> {wb:.1f}m)')
                    default_st = 'Green ● Lead tangent · Pink ● Trail tangent · Lime ◆ Fillet R · Teal ■ Segments · Commit / Save.'
                elif pt == 'roundabout_pair' and eff_k == 'dual_roundabout_slip':
                    self.palette_mode_lbl.setText(f'Step 3 / 3: Dual Roundabout Slip (Branch {bw:.1f}m)')
                    default_st = 'Left: Green rim · Lime ◆ fillet · Teal ■ width | Right: Pink rim · Rose ◆ fillet · Violet ■ width | Orange: move slip & corridor end · Commit / Save.'
                elif pt == 'roundabout_pair':
                    self.palette_mode_lbl.setText(f'Step 3 / 3: Roundabout Slip (Branch {bw:.1f}m)')
                    default_st = 'Drag Green rim · Lime/Rose ◆ fillets · Teal ■ width · Orange branch end (moves corridor end), then Commit / Save.'
                else:
                    self.palette_mode_lbl.setText(f'Step 3 / 3: Pair Corridor Junction (Adopted Width {bw:.1f}m)')
                    default_st = 'Green ● slide along joined Host edge · Lime/Rose ◆ fillets · Orange ● tee-end (moves branch corridor end) · Commit / Save.'
            self.draw_status_lbl.setText(status_override or default_st)
        elif self._mode == 'selecting':
            self.commit_btn.setEnabled(False)
            self.undo_pt_btn.setEnabled(False)
            self.cancel_btn.setEnabled(True)
            self.palette_mode_lbl.setText('Select Mode — Click any corridor, polygon, or connection on the map')
            self.draw_status_lbl.setText(
                status_override or 'Click any corridor, polygon, roundabout, or junction to edit its vertices, handles & attributes directly.'
            )
        elif self._mode == 'editing':
            self.commit_btn.setEnabled(self._editing_dirty)
            self.undo_pt_btn.setEnabled(self._editing_live_corridor_tool and self._corridor_edit_tool.can_undo())
            self.cancel_btn.setEnabled(True)
            dirty_note = ' (unsaved edits)' if self._editing_dirty else ' (saved)'
            kind_txt = self._current_jkind_code().replace('_', ' ').title() if self._editing_is_connection else label
            self.palette_mode_lbl.setText(f'Editing Feature #{self._editing_fid}: {kind_txt}{dirty_note}')
            if self._editing_live_junction_tool:
                eff_ed = self._junction_tool.effective_junction_kind()
                if eff_ed == 'taper_connector':
                    wa, wb = self._junction_tool.adopted_connector_widths()
                    sol = self._junction_tool.last_solution() or {}
                    span_m = float(sol.get('length_m', 0.0))
                    self.pal_auto_widths_val.setText(f'{wa:.1f} m -> {wb:.1f} m (Linear · {span_m:.1f} m)')
                    default_ed = 'Linear edge-to-edge & centre-to-centre join · Drag either Orange handle to move corridor end · Commit / Save.'
                elif eff_ed == 'corridor_bend':
                    wa, wb = self._junction_tool.adopted_connector_widths()
                    sol = self._junction_tool.last_solution() or {}
                    r_m = float(sol.get('fillet_radius_m', self.pal_bend_radius.value()))
                    n_s = int(sol.get('bend_segments', self.pal_bend_segs.value()))
                    ang_d = abs(float(sol.get('deflection_deg', 0.0)))
                    self.pal_auto_widths_val.setText(f'{wa:.1f} m -> {wb:.1f} m (R {r_m:.1f}m · {n_s} segs · {ang_d:.0f}°)')
                    default_ed = 'Green ● Lead tangent · Pink ● Trail tangent · Lime ◆ Fillet R · Teal ■ Segments · Commit / Save.'
                else:
                    default_ed = 'Drag Green/Pink rim · Lime/Rose ◆ fillets · Teal/Violet ■ widths · Orange branch end (moves corridor end) · Commit / Save.'
            elif self._editing_live_roundabout_tool:
                default_ed = 'Drag Green (Outer R), Pink (Width), or Cyan (Center) handles on map, then click Commit / Save.'
            elif self._editing_live_layby_tool:
                ml = self._layby_tool.current_main_length()
                ts_v = self._layby_tool.current_taper_start()
                te_v = self._layby_tool.current_taper_end()
                ts_t = '0.0m (Square Cap)' if ts_v < 0.25 else f'{ts_v:.1f}m'
                te_t = '0.0m (Square Cap)' if te_v < 0.25 else f'{te_v:.1f}m'
                self.pal_layby_len_val.setText(f'{ml:.1f} m · Start {ts_t} · End {te_t}')
                default_ed = (
                    'Green ● Start · Pink ● End · Lime ◆ Start Taper · Rose ◆ End Taper (0m = square cap) · '
                    'Teal ■ Width · Commit / Save.'
                )
            elif self._editing_live_corridor_tool:
                vc = self._corridor_edit_tool.vertex_count()
                if self._active_is_polygon:
                    default_ed = (
                        f'Polygon Vertex Edit ({vc} pts · Grid {self.pal_density.value():.1f}m @ {self.pal_rot.value():.0f}°) · '
                        f'Corner dots preview grid · Drag orange vertices · Drag cyan midpoints to insert · Right-click vertex to delete · Commit / Save'
                    )
                elif self._corridor_edit_tool.is_splitting():
                    default_ed = (
                        f'Split Corridor Jig-Cut ({vc} pts) · Hover over mid-section to position cut line · '
                        f'Left-click to split & trim ends back · Right-click / Esc cancel'
                    )
                elif self._corridor_edit_tool.is_extending():
                    ext_end = self._corridor_edit_tool.extend_end()
                    default_ed = (
                        f'Continuing Corridor from {ext_end} cap ({vc} pts) · '
                        f'Left-click add vertex · Backspace undo · Right-click / Double-click / Esc finish extending · Commit / Save'
                    )
                else:
                    default_ed = (
                        f'Corridor Vertex Edit ({vc} pts) · Click green "+" cap handle to continue · '
                        f'Use Split Corridor for jig-cut · Drag vertices/midpoints · Alt+Scroll width · Commit / Save'
                    )
            else:
                default_ed = 'Modify attributes below and click Commit / Save (connections regenerate geometry automatically).'
            self.draw_status_lbl.setText(status_override or default_ed)
        else:
            self.commit_btn.setEnabled(False)
            self.undo_pt_btn.setEnabled(False)
            self.cancel_btn.setEnabled(False)
            if self._active_conn_card is not None:
                c_title = self._active_conn_card.replace('_', ' ').title()
                self.palette_mode_lbl.setText(f'Ready: Place {c_title}')
                self.draw_status_lbl.setText(
                    status_override or f'Click above to place a {c_title} directly over the aerial map.'
                )
            else:
                self.palette_mode_lbl.setText(f'Ready: New {label} Defaults')
                self.draw_status_lbl.setText(
                    status_override or 'Pick an element or connection type and click Draw, or click Auto-Detect / Select.'
                )

    # ------------------------------------------------------------------
    # PROJECT RECONNECTION, SCHEMA MIGRATION & OVERFLOW LAYER MANAGEMENT
    # ------------------------------------------------------------------
    def _on_layer_binding_changed(self, _layer=None):
        if self._reconnecting_layers:
            return
        save_project_layer_bindings(
            line_layer=self.line_layer_combo.currentLayer(),
            poly_layer=self.poly_layer_combo.currentLayer(),
            junc_layer=self.junc_layer_combo.currentLayer(),
            dtm_layer=self.dtm_combo.currentLayer(),
            dsm_layer=self.dsm_combo.currentLayer(),
            aerial_layer=self.aerial_combo.currentLayer(),
        )

    def _on_project_cleared(self):
        if self._mode != 'idle':
            self._cancel_active_action()

    def _on_project_read(self, *_args):
        self.reconnect_project_layers(silent=True)

    def reconnect_project_layers(self, silent: bool = True) -> dict:
        """
        Auto-discover and bind existing TerraMesh vector layers & rasters in the active
        .qgz project, non-destructively append missing columns (preserving existing QGIS
        styling), and spatially promote pre-v4.0 legacy junctions into live editable jigs.
        """
        fm = self._field_map()
        found = discover_terramesh_project_layers(QgsProject.instance(), field_map=fm)

        self._reconnecting_layers = True
        try:
            if found['line'] is not None:
                self.line_layer_combo.setLayer(found['line'])
            if found['poly'] is not None:
                self.poly_layer_combo.setLayer(found['poly'])
            if found['junc'] is not None:
                self.junc_layer_combo.setLayer(found['junc'])
            elif (
                self.junc_layer_combo.currentLayer() is not None
                and self.junc_layer_combo.currentLayer() == self.poly_layer_combo.currentLayer()
            ):
                self.junc_layer_combo.setLayer(None)
            if found['dtm'] is not None:
                self.dtm_combo.setLayer(found['dtm'])
            if found['dsm'] is not None:
                self.dsm_combo.setLayer(found['dsm'])
            if found['aerial'] is not None:
                self.aerial_combo.setLayer(found['aerial'])
        finally:
            self._reconnecting_layers = False

        line_l = self.line_layer_combo.currentLayer()
        poly_l = self.poly_layer_combo.currentLayer()
        junc_l = self.junc_layer_combo.currentLayer()
        if junc_l is not None and poly_l is not None and junc_l == poly_l:
            junc_l = None
            self._reconnecting_layers = True
            try:
                self.junc_layer_combo.setLayer(None)
            finally:
                self._reconnecting_layers = False

        added_cols = 0
        if self.add_missing_check.isChecked():
            for vl in (line_l, poly_l):
                if vl is not None and vl.isValid():
                    try:
                        added_cols += len(
                            ensure_vector_schema_fields(
                                vl,
                                type_field=fm['type'],
                                width_field=fm['width'],
                                sample_gap_field=fm['sample_gap'],
                                z_rule_field=fm['z_rule'],
                                fixed_z_field=fm['fixed_z'],
                                grid_density_field=fm['grid_density'],
                                grid_rotation_field=fm['grid_rotation'],
                                blend_width_field=fm['blend_width'],
                            )
                        )
                    except Exception:
                        pass
            if junc_l is not None and junc_l.isValid():
                try:
                    added_cols += len(ensure_junction_schema_fields(junc_l))
                except Exception:
                    pass

        mig_stats = {'upgraded_junctions': 0, 'upgraded_roundabouts': 0, 'unmatched_legacy': 0}
        if junc_l is not None and junc_l.isValid():
            try:
                mig_stats = upgrade_legacy_junction_features(junc_l, line_l, field_map=fm)
            except Exception:
                pass

        save_project_layer_bindings(
            line_layer=line_l,
            poly_layer=poly_l,
            junc_layer=junc_l,
            dtm_layer=self.dtm_combo.currentLayer(),
            dsm_layer=self.dsm_combo.currentLayer(),
            aerial_layer=self.aerial_combo.currentLayer(),
        )
        try:
            self.gpkg_picker.setFilePath(suggest_default_gpkg_path('terramesh_corridors.gpkg'))
        except Exception:
            pass
        self.refresh_detected_crs()

        connected_vecs = [l.name() for l in (line_l, poly_l, junc_l) if l is not None]
        connected_ras = [
            f'{tag}: {l.name()}'
            for tag, l in (
                ('DTM', self.dtm_combo.currentLayer()),
                ('DSM', self.dsm_combo.currentLayer()),
                ('Aerial', self.aerial_combo.currentLayer()),
            )
            if l is not None
        ]
        n_up_j = mig_stats.get('upgraded_junctions', 0)
        n_up_rb = mig_stats.get('upgraded_roundabouts', 0)
        n_unmatched = mig_stats.get('unmatched_legacy', 0)

        parts = []
        if connected_vecs:
            parts.append(f'Reconnected {len(connected_vecs)} layer(s)')
        if added_cols > 0:
            parts.append(f'added {added_cols} schema column(s)')
        if n_up_j > 0:
            parts.append(f'promoted {n_up_j} legacy junction(s) to live jigs')
        if n_up_rb > 0:
            parts.append(f'recovered {n_up_rb} roundabout(s)')
        status_note = ' · '.join(parts) if parts else ''
        self._update_draw_ui_state(status_override=status_note)

        if not silent:
            if not connected_vecs and not connected_ras:
                QMessageBox.information(
                    self,
                    'No Existing TerraMesh Layers Found',
                    'No existing TerraMesh corridor, polygon, or connection layers were detected in this project yet.\n\n'
                    'You can click Draw to auto-create a new GeoPackage, or select custom layers manually in Tab 4 (Overflow).',
                )
            else:
                lines = []
                if connected_vecs:
                    lines.append('Connected Vector Layers: ' + ', '.join(connected_vecs))
                if connected_ras:
                    lines.append('Connected Rasters: ' + ', '.join(connected_ras))
                if added_cols > 0:
                    lines.append(f'Schema Upgraded: Appended {added_cols} missing column(s) (existing QGIS styling preserved).')
                if n_up_j > 0 or n_up_rb > 0:
                    lines.append(f'Legacy Migration: Promoted {n_up_j} junction(s) and {n_up_rb} roundabout(s) into live draggable jigs.')
                if n_unmatched > 0:
                    lines.append(f'Legacy Fallback: {n_unmatched} orphaned legacy junction(s) kept on attribute-edit fallback solver.')
                QMessageBox.information(self, 'TerraMesh Project Reconnected', '\n'.join(lines))

        return {
            'connected_vectors': connected_vecs,
            'connected_rasters': connected_ras,
            'added_columns': added_cols,
            'migration': mig_stats,
        }

    def _create_gpkg_layers(self):
        path = self.gpkg_picker.filePath().strip()
        crs = self.crs_widget.crs()
        if not crs.isValid():
            crs = self.iface.mapCanvas().mapSettings().destinationCrs()
        if not path:
            QMessageBox.warning(self, 'Missing Path', 'Choose a destination .gpkg path first.')
            return
        try:
            line_l, poly_l, junc_l = create_styled_geopackage_layers(path, crs, iface=self.iface)
            self.line_layer_combo.setLayer(line_l)
            self.poly_layer_combo.setLayer(poly_l)
            self.junc_layer_combo.setLayer(junc_l)
            QMessageBox.information(
                self,
                'Layers Created',
                f'Created & styled TerraMesh Corridors, Common Areas, and Connections in {crs.authid()}.',
            )
        except Exception as exc:
            QMessageBox.critical(self, 'Layer Creation Error', str(exc))

    def _style_existing_layers(self):
        fm = self._field_map()
        styled = []
        for lyr in (self.line_layer_combo.currentLayer(), self.poly_layer_combo.currentLayer()):
            if lyr is None:
                continue
            ensure_fields_and_style_existing_layer(
                lyr,
                type_field=fm['type'],
                width_field=fm['width'],
                sample_gap_field=fm['sample_gap'],
                z_rule_field=fm['z_rule'],
                fixed_z_field=fm['fixed_z'],
                grid_density_field=fm['grid_density'],
                grid_rotation_field=fm['grid_rotation'],
                blend_width_field=fm['blend_width'],
                add_missing_fields=self.add_missing_check.isChecked(),
                iface=self.iface,
            )
            styled.append(lyr.name())
        j_lyr = self.junc_layer_combo.currentLayer()
        if j_lyr is not None:
            ensure_junction_schema_fields(j_lyr)
            apply_junction_style(j_lyr, type_field=fm['type'], iface=self.iface)
            styled.append(j_lyr.name())
        if styled:
            QMessageBox.information(
                self,
                'Symbology Applied',
                'Applied map-unit categorized TerraMesh styling to: ' + ', '.join(styled),
            )
        else:
            QMessageBox.warning(self, 'No Vector Layer', 'Select at least one LineString, Polygon, or Connection layer.')

    def refresh_detected_crs(self):
        dtm = self.dtm_combo.currentLayer()
        dsm = self.dsm_combo.currentLayer()
        aerial = self.aerial_combo.currentLayer()
        priority = 'dtm_geotiff'
        primary = dtm if priority == 'dtm_geotiff' else (dsm if priority == 'dsm_geotiff' else aerial)
        primary = primary or dtm or dsm or aerial

        if primary and primary.crs().isValid():
            self.crs_widget.blockSignals(True)
            self.crs_widget.setCrs(primary.crs())
            self.crs_widget.blockSignals(False)

        parts = []
        ids = set()
        aerial_is_online = False
        for tag, lyr in (('DTM', dtm), ('DSM', dsm), ('Aerial', aerial)):
            if lyr is not None:
                aid = lyr.crs().authid() or 'Unknown'
                prov = (lyr.providerType() or '').lower()
                if tag == 'Aerial' and prov and prov != 'gdal':
                    aerial_is_online = True
                    parts.append(f'{tag} [{prov.upper()}]: {aid}')
                else:
                    parts.append(f'{tag}: {aid}')
                if aid != 'Unknown':
                    ids.add(aid)
        if len(ids) > 1:
            extra = ' Online aerial tiles will render & reproject via QGIS Map Renderer.' if aerial_is_online else ''
            self.crs_status.setText(
                'CRS mismatch (' + ' | '.join(parts) + '). Will reproject into confirmed CRS.' + extra
            )
        elif parts:
            self.crs_status.setText('Detected GeoTIFF CRS — ' + ' | '.join(parts))
        self._update_export_enabled()

    def _on_crs_changed(self):
        if True:
            self.crs_confirm.setChecked(False)
        self._update_export_enabled()

    def _update_export_enabled(self):
        ok = bool(self.crs_widget.crs().isValid() and self.crs_confirm.isChecked())
        self.export_btn.setEnabled(ok)
        self.export_dxf_btn.setEnabled(ok)

    def _run_export(self):
        dtm = self.dtm_combo.currentLayer()
        dsm = self.dsm_combo.currentLayer()
        aerial = self.aerial_combo.currentLayer()
        out_obj = self.obj_picker.filePath().strip()
        if not dtm or not dsm or not aerial:
            QMessageBox.warning(self, 'Missing Rasters', 'Select DTM, DSM, and Aerial raster layers.')
            return
        if not out_obj:
            QMessageBox.warning(self, 'Missing Output', 'Choose an output .obj file path.')
            return
        if not out_obj.lower().endswith('.obj'):
            out_obj += '.obj'

        target_crs = self.crs_widget.crs()
        self.log.clear()
        self.progress.setValue(0)
        fb = _DockFeedback(self.progress, self.log)

        try:
            self.export_btn.setEnabled(False)
            self.export_dxf_btn.setEnabled(False)
            tex_max = (2048, 4096, 8192)[self.tex_size_combo.currentIndex()]
            bake_style = str(self.bake_style_combo.currentData() or 'none')
            mesh_data = build_adaptive_curvature_mesh(
                dtm_layer=dtm,
                dsm_layer=dsm,
                corridor_layer=self.line_layer_combo.currentLayer(),
                polygon_layer=self.poly_layer_combo.currentLayer(),
                aerial_layer=aerial,
                target_crs=target_crs,
                field_map=self._field_map(),
                exterior_surface=self.ext_combo.currentText(),
                curvature_threshold=self.curv_spin.value(),
                max_cell_size=self.max_cell_spin.value(),
                min_cell_size=self.min_cell_spin.value(),
                texture_max_size=tex_max,
                texture_format=self.tex_fmt_combo.currentText(),
                output_obj_path=out_obj,
                feedback=fb,
                bake_corridors=(bake_style != 'none'),
                bake_style=bake_style,
                aerial_greyscale=self.aerial_greyscale_check.isChecked(),
                aerial_brightness=float(self.aerial_bright_spin.value()),
                aerial_transparency=float(self.aerial_transp_spin.value()),
                type_colors=dict(self._type_colors),
                junction_layer=self.junc_layer_combo.currentLayer(),
                auto_detect_junctions=self.auto_junc_check.isChecked(),
                junction_snap_multiplier=self.junc_snap_spin.value(),
                default_fillet_radius=self.junc_fillet_spin.value(),
                default_fillet_segments=self.junc_fseg_spin.value(),
                default_roundabout_segments=self.junc_rseg_spin.value(),
                join_weld_tolerance_m=self.junc_weld_spin.value(),
            )
            res = write_adaptive_crs_obj_bundle(
                mesh_data=mesh_data,
                output_obj_path=out_obj,
                write_prj_sidecar=self.prj_check.isChecked(),
                feedback=fb,
            )
            dxf_note = ''
            if self.export_dxf_check.isChecked():
                dxf_path = f'{os.path.splitext(out_obj)[0]}_breaklines.dxf'
                auto_by_type = self.dxf_auto_color_check.isChecked()
                bl_col = '' if auto_by_type else self._dxf_breakline_color
                bl_w = float(self.dxf_width_spin.value())
                dxf_res = write_3d_breaklines_dxf(
                    breaklines=mesh_data.get('breaklines') or [],
                    output_dxf_path=dxf_path,
                    target_crs=target_crs,
                    include_centerlines=self.dxf_center_check.isChecked(),
                    breakline_color=bl_col,
                    breakline_width=bl_w,
                    stitch_tol_xy=max(0.35, float(self.junc_weld_spin.value())),
                    feedback=fb,
                    type_colors=dict(self._type_colors),
                )
                if self.dxf_load_qgis_check.isChecked():
                    self._load_styled_dxf_layer(
                        dxf_res['dxf_path'],
                        target_crs,
                        bl_col or self._dxf_breakline_color,
                        bl_w,
                        auto_by_type=auto_by_type,
                        type_colors=dict(self._type_colors),
                    )
                dxf_note = f"\n3D Breaklines DXF: {dxf_res['dxf_path']} ({dxf_res['polyline_count']:,} joined 3D polylines)"
            QMessageBox.information(
                self,
                'Constrained TIN OBJ Exported',
                f"Exported in {target_crs.authid()}:\n"
                f"Vertices: {res['vertex_count']:,} | Watertight Triangles: {res['face_count']:,}\n"
                f"Output: {res['obj_path']}{dxf_note}",
            )
        except Exception as exc:
            fb.reportError(str(exc), fatalError=True)
            QMessageBox.critical(self, 'Export Failed', str(exc))
        finally:
            self._update_export_enabled()

    def _pick_type_color(self, type_key: str):
        cur_hex = self._type_colors.get(type_key, DEFAULT_TYPE_BAKE_COLORS.get(type_key, '#475569'))
        chosen = QColorDialog.getColor(QColor(cur_hex), self, f'Select {type_key.replace("_", " ").title()} Colour')
        if chosen.isValid():
            self._type_colors[type_key] = chosen.name().upper()
            self._refresh_type_color_button(type_key)

    def _refresh_type_color_button(self, type_key: str):
        btn = self._type_color_btns.get(type_key)
        if btn is None:
            return
        hx = self._type_colors.get(type_key, DEFAULT_TYPE_BAKE_COLORS.get(type_key, '#475569')).upper()
        fg = contrast_text_hex(hx)
        label_txt = format_css_color_label(hx)
        btn.setText(label_txt)
        btn.setToolTip(
            f'Corridor type "{type_key}" colour\n{label_txt}\n'
            f'Used for ByCorridorType texture baking and Auto-by-type 3D DXF breaklines.'
        )
        btn.setStyleSheet(
            f'QPushButton {{ background-color: {hx}; color: {fg}; '
            f'font-weight: bold; font-size: 10px; padding: 4px 8px; '
            f'border: 1px solid #334155; border-radius: 3px; text-align: left; }}'
        )

    def _reset_type_colors(self):
        self._type_colors = dict(DEFAULT_TYPE_BAKE_COLORS)
        for tkey in list(self._type_color_btns.keys()):
            self._refresh_type_color_button(tkey)

    def _pick_dxf_breakline_color(self):
        cur = QColor(self._dxf_breakline_color)
        chosen = QColorDialog.getColor(cur, self, 'Select 3D Breakline Colour')
        if chosen.isValid():
            self._dxf_breakline_color = chosen.name().upper()
            if self.dxf_auto_color_check.isChecked():
                self.dxf_auto_color_check.setChecked(False)
            self._refresh_dxf_color_button()

    def _refresh_dxf_color_button(self):
        auto_on = hasattr(self, 'dxf_auto_color_check') and self.dxf_auto_color_check.isChecked()
        self.dxf_color_btn.setEnabled(not auto_on)
        if auto_on:
            self.dxf_color_btn.setText('Auto (ByCorridorType Colours)')
            self.dxf_color_btn.setToolTip(
                'Uses the Corridor Type Colours defined in Tab 3 (Settings) for each breakline corridor type.'
            )
            self.dxf_color_btn.setStyleSheet('QPushButton { padding: 4px 8px; border-radius: 3px; color: #94A3B8; }')
        else:
            hx = self._dxf_breakline_color.upper()
            fg = contrast_text_hex(hx)
            lbl = format_css_color_label(hx)
            self.dxf_color_btn.setText(lbl)
            self.dxf_color_btn.setToolTip(f'Uniform 3D DXF breakline colour: {lbl}')
            self.dxf_color_btn.setStyleSheet(
                f'QPushButton {{ background-color: {hx}; color: {fg}; '
                f'font-weight: bold; font-size: 10px; padding: 4px 8px; border: 1px solid #334155; border-radius: 3px; }}'
            )

    def _infer_type_from_dxf_layer_name(self, layer_name: str) -> str:
        up = str(layer_name or '').strip().upper()
        for key in ('common_area', 'footpath', 'utility', 'water', 'rail', 'road'):
            if key.upper() in up:
                return key
        return 'road'

    def _load_styled_dxf_layer(
        self,
        dxf_path: str,
        target_crs,
        color_hex: str,
        width_mm: float,
        auto_by_type: bool = False,
        type_colors: dict = None,
    ):
        try:
            lyr_name = f'Breaklines ({os.path.basename(dxf_path)})'
            proj = QgsProject.instance()
            for existing in proj.mapLayersByName(lyr_name):
                proj.removeMapLayer(existing.id())
            vlyr = QgsVectorLayer(dxf_path, lyr_name, 'ogr')
            if not vlyr.isValid():
                return
            if target_crs is not None and target_crs.isValid():
                vlyr.setCrs(target_crs)
            w_str = f'{max(0.05, float(width_mm)):.2f}'
            layer_field_idx = vlyr.fields().indexOf('Layer')
            if auto_by_type and layer_field_idx >= 0:
                palette = dict(DEFAULT_TYPE_BAKE_COLORS)
                if isinstance(type_colors, dict):
                    for k, v in type_colors.items():
                        if k and v and str(v).strip():
                            palette[str(k).strip().lower()] = str(v).strip()
                layer_vals = set()
                try:
                    for val in vlyr.uniqueValues(layer_field_idx):
                        if val is not None and str(val).strip():
                            layer_vals.add(str(val).strip())
                except Exception:
                    pass
                for k in ('road', 'footpath', 'water', 'rail', 'utility', 'common_area'):
                    ku = k.upper()
                    layer_vals.add(f'{ku}_EDGE')
                    layer_vals.add(f'{ku}_CENTER')
                    layer_vals.add(f'POLYGON_{ku}_EDGE')
                layer_vals.add('ISLAND_KERB')
                categories = []
                for lv in sorted(layer_vals):
                    ctype = self._infer_type_from_dxf_layer_name(lv)
                    hx = palette.get(ctype, palette.get('road', '#475569'))
                    is_center = lv.upper().endswith('_CENTER')
                    sym = QgsLineSymbol.createSimple({
                        'color': hx,
                        'width': w_str,
                        'width_unit': 'MM',
                        'line_style': 'dash' if is_center else 'solid',
                        'capstyle': 'round',
                        'joinstyle': 'round',
                    })
                    categories.append(QgsRendererCategory(lv, sym, lv))
                fb_sym = QgsLineSymbol.createSimple({
                    'color': palette.get('road', '#475569'),
                    'width': w_str,
                    'width_unit': 'MM',
                    'capstyle': 'round',
                    'joinstyle': 'round',
                })
                categories.append(QgsRendererCategory('', fb_sym, 'Other'))
                vlyr.setRenderer(QgsCategorizedSymbolRenderer('Layer', categories))
            else:
                sym = QgsLineSymbol.createSimple({
                    'color': color_hex or '#FF5500',
                    'width': w_str,
                    'width_unit': 'MM',
                    'capstyle': 'round',
                    'joinstyle': 'round',
                })
                vlyr.setRenderer(QgsSingleSymbolRenderer(sym))
            proj.addMapLayer(vlyr)
            vlyr.triggerRepaint()
        except Exception:
            pass

    def _run_dxf_only_export(self):
        dtm = self.dtm_combo.currentLayer()
        dsm = self.dsm_combo.currentLayer()
        if not dtm or not dsm:
            QMessageBox.warning(self, 'Missing Terrain Rasters', 'Select DTM and DSM raster layers to sample 3D breakline elevations.')
            return

        obj_hint = self.obj_picker.filePath().strip()
        default_dxf = f'{os.path.splitext(obj_hint)[0]}_breaklines.dxf' if obj_hint else 'terramesh_breaklines.dxf'
        dxf_path, _flt = QFileDialog.getSaveFileName(
            self,
            'Export 3D Breaklines DXF',
            default_dxf,
            'AutoCAD DXF (*.dxf)',
        )
        if not dxf_path:
            return
        if not dxf_path.lower().endswith('.dxf'):
            dxf_path += '.dxf'

        target_crs = self.crs_widget.crs()
        self.log.clear()
        self.progress.setValue(0)
        fb = _DockFeedback(self.progress, self.log)

        try:
            self.export_btn.setEnabled(False)
            self.export_dxf_btn.setEnabled(False)
            bl_data = build_adaptive_curvature_mesh(
                dtm_layer=dtm,
                dsm_layer=dsm,
                corridor_layer=self.line_layer_combo.currentLayer(),
                polygon_layer=self.poly_layer_combo.currentLayer(),
                aerial_layer=None,
                target_crs=target_crs,
                field_map=self._field_map(),
                exterior_surface=self.ext_combo.currentText(),
                curvature_threshold=self.curv_spin.value(),
                max_cell_size=self.max_cell_spin.value(),
                min_cell_size=self.min_cell_spin.value(),
                texture_max_size=2048,
                texture_format='PNG',
                output_obj_path='',
                feedback=fb,
                bake_corridors=False,
                junction_layer=self.junc_layer_combo.currentLayer(),
                auto_detect_junctions=self.auto_junc_check.isChecked(),
                junction_snap_multiplier=self.junc_snap_spin.value(),
                default_fillet_radius=self.junc_fillet_spin.value(),
                default_fillet_segments=self.junc_fseg_spin.value(),
                default_roundabout_segments=self.junc_rseg_spin.value(),
                join_weld_tolerance_m=self.junc_weld_spin.value(),
                breaklines_only=True,
            )
            auto_by_type = self.dxf_auto_color_check.isChecked()
            bl_col = '' if auto_by_type else self._dxf_breakline_color
            bl_w = float(self.dxf_width_spin.value())
            dxf_res = write_3d_breaklines_dxf(
                breaklines=bl_data.get('breaklines') or [],
                output_dxf_path=dxf_path,
                target_crs=target_crs,
                include_centerlines=self.dxf_center_check.isChecked(),
                breakline_color=bl_col,
                breakline_width=bl_w,
                stitch_tol_xy=max(0.35, float(self.junc_weld_spin.value())),
                feedback=fb,
                type_colors=dict(self._type_colors),
            )
            if self.dxf_load_qgis_check.isChecked():
                self._load_styled_dxf_layer(
                    dxf_res['dxf_path'],
                    target_crs,
                    bl_col or self._dxf_breakline_color,
                    bl_w,
                    auto_by_type=auto_by_type,
                    type_colors=dict(self._type_colors),
                )
            fb.setProgress(100)
            QMessageBox.information(
                self,
                '3D Breaklines DXF Exported',
                f"Exported Continuous 3D Breaklines DXF in {target_crs.authid()}:\n"
                f"Joined 3D Polylines: {dxf_res['polyline_count']:,} | Vertices: {dxf_res['vertex_count']:,}\n"
                f"Style: Colour={bl_col or 'Auto (ByCorridorType)'} | Linewidth={bl_w:.2f}\n"
                f"Layers: {', '.join(dxf_res['layers'])}\n"
                f"Output: {dxf_res['dxf_path']}",
            )
        except Exception as exc:
            fb.reportError(str(exc), fatalError=True)
            QMessageBox.critical(self, 'DXF Export Failed', str(exc))
        finally:
            self._update_export_enabled()
