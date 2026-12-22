# -*- coding: utf-8 -*-
"""
Interactive PyQGIS Map Tools for TerraMesh v3.1:
  1. TerraMeshDrawTool: Live map-unit corridor width rubberband jig (with optional
     sample-gap cross-ticks) and live polygon fill preview. Updates immediately when
     the user edits Width, Corridor Type, or Sample Gap in the Attributes Palette
     mid-draw. Supports QGIS snapping, Backspace undo, Right-click/Double-click/Enter
     commit, and Esc cancel.
  2. TerraMeshSelectTool: Click any existing corridor or polygon on the aerial map
     to highlight it and load its attributes into the dock's Attributes Palette for
     instant editing and saving.
"""

import math
from qgis.PyQt.QtCore import QEvent, QObject, Qt, pyqtSignal
from qgis.PyQt.QtGui import QColor, QCursor
try:
    from qgis.PyQt.QtWidgets import QApplication
except Exception:
    QApplication = None
from qgis.core import (
    Qgis,
    QgsCoordinateTransform,
    QgsFeatureRequest,
    QgsGeometry,
    QgsPointXY,
    QgsProject,
    QgsRectangle,
    QgsWkbTypes,
)
from qgis.gui import QgsMapTool, QgsRubberBand

from .junction_solver import (
    _closest_corridor_endpoints,
    _composite_width_and_edge_at_station,
    _kerb_edge_at_station,
    _pair_types_compatible,
    _polyline_vertex_stations,
    _sample_circle_arc_pts,
    build_composite_host_chain,
    build_junction_apron,
    build_kerb_boundary_graph,
    build_layby_footprint,
    build_layby_footprint_on_kerb,
    build_roundabout_arm_apron,
    build_roundabout_rings,
    clip_polyline_ends,
    detect_pair_roles,
    map_kerb_interval_to_members,
    parse_anchor_meta,
    polyline_length,
    polyline_point_and_tangent_at_station,
    project_point_onto_polyline,
    resolve_station_on_composite_chain,
    select_kerb_chain_for_host_and_branch,
    select_nearest_kerb_chain_for_point,
    snap_junction_stem_target,
    solve_corridor_bend,
    solve_corridor_pair_junction,
    solve_corridor_pair_junction_on_kerb,
    solve_roundabout_dual_slip,
    solve_roundabout_single_slip,
    solve_tapered_connector,
    topological_sort_connection_items,
)
from .styles import CORRIDOR_CATEGORIES, DEFAULT_CORRIDOR_WIDTHS

_STYLE_BY_KEY = {row[0]: (row[2], row[3]) for row in CORRIDOR_CATEGORIES}

_POLY_GEOM = Qgis.GeometryType.Polygon if hasattr(Qgis, 'GeometryType') else QgsWkbTypes.PolygonGeometry
_LINE_GEOM = Qgis.GeometryType.Line if hasattr(Qgis, 'GeometryType') else QgsWkbTypes.LineGeometry
_POINT_GEOM = Qgis.GeometryType.Point if hasattr(Qgis, 'GeometryType') else QgsWkbTypes.PointGeometry

_LEFT_BTN = Qt.MouseButton.LeftButton if hasattr(Qt, 'MouseButton') else Qt.LeftButton
_RIGHT_BTN = Qt.MouseButton.RightButton if hasattr(Qt, 'MouseButton') else Qt.RightButton
_KEY_ESC = Qt.Key.Key_Escape if hasattr(Qt, 'Key') else Qt.Key_Escape
_KEY_BACKSPACE = Qt.Key.Key_Backspace if hasattr(Qt, 'Key') else Qt.Key_Backspace
_KEY_DELETE = Qt.Key.Key_Delete if hasattr(Qt, 'Key') else Qt.Key_Delete
_KEY_RETURN = Qt.Key.Key_Return if hasattr(Qt, 'Key') else Qt.Key_Return
_KEY_ENTER = Qt.Key.Key_Enter if hasattr(Qt, 'Key') else Qt.Key_Enter
_KEY_Z = Qt.Key.Key_Z if hasattr(Qt, 'Key') else Qt.Key_Z
_ALT_MOD = Qt.KeyboardModifier.AltModifier if hasattr(Qt, 'KeyboardModifier') else Qt.AltModifier
_CTRL_MOD = Qt.KeyboardModifier.ControlModifier if hasattr(Qt, 'KeyboardModifier') else Qt.ControlModifier
_SHIFT_MOD = Qt.KeyboardModifier.ShiftModifier if hasattr(Qt, 'KeyboardModifier') else Qt.ShiftModifier
_EVENT_WHEEL = QEvent.Type.Wheel if hasattr(QEvent, 'Type') else QEvent.Wheel
_CROSS_CURSOR = Qt.CursorShape.CrossCursor if hasattr(Qt, 'CursorShape') else Qt.CrossCursor
_POINTING_CURSOR = Qt.CursorShape.PointingHandCursor if hasattr(Qt, 'CursorShape') else Qt.PointingHandCursor
_OPEN_HAND_CURSOR = Qt.CursorShape.OpenHandCursor if hasattr(Qt, 'CursorShape') else Qt.OpenHandCursor
_CLOSED_HAND_CURSOR = Qt.CursorShape.ClosedHandCursor if hasattr(Qt, 'CursorShape') else Qt.ClosedHandCursor
_SIZE_ALL_CURSOR = Qt.CursorShape.SizeAllCursor if hasattr(Qt, 'CursorShape') else Qt.SizeAllCursor
_DOT_LINE = Qt.PenStyle.DotLine if hasattr(Qt, 'PenStyle') else Qt.DotLine
_DASH_LINE = Qt.PenStyle.DashLine if hasattr(Qt, 'PenStyle') else Qt.DashLine
_ICON_CIRCLE = (
    QgsRubberBand.IconType.ICON_CIRCLE
    if hasattr(QgsRubberBand, 'IconType')
    else QgsRubberBand.ICON_CIRCLE
)


def _is_alt_modifier_active(event) -> bool:
    try:
        if bool(event.modifiers() & _ALT_MOD):
            return True
    except Exception:
        pass
    if QApplication is not None:
        try:
            if bool(QApplication.keyboardModifiers() & _ALT_MOD):
                return True
        except Exception:
            pass
    return False


def _extract_wheel_delta(event) -> int:
    """
    Read scroll delta across Qt5/Qt6 & Windows/macOS/Linux.
    Note: Windows & Linux Qt often remap Alt+VerticalWheel to angleDelta().x().
    """
    try:
        ad = event.angleDelta()
        if ad.y() != 0:
            return int(ad.y())
        if ad.x() != 0:
            return int(ad.x())
    except Exception:
        pass
    try:
        pd = event.pixelDelta()
        if pd.y() != 0:
            return int(pd.y())
        if pd.x() != 0:
            return int(pd.x())
    except Exception:
        pass
    try:
        return int(event.delta())
    except Exception:
        return 0


class _AltWheelEventFilter(QObject):
    """
    Event filter installed directly on QgsMapCanvas.viewport() (and QgsMapCanvas)
    while drawing or editing corridors so Alt+MouseWheel reliably adjusts corridor
    width BEFORE QgsMapCanvas can intercept the wheel event to zoom the map.
    """

    def __init__(self, tool):
        super().__init__(None)
        self._tool = tool
        self._targets = []

    def install(self, canvas):
        self.uninstall()
        if canvas is None:
            return
        target = None
        try:
            target = canvas.viewport()
        except Exception:
            target = None
        if target is None:
            target = canvas
        if target is not None:
            try:
                target.installEventFilter(self)
                self._targets.append(target)
            except Exception:
                pass

    def uninstall(self):
        for tgt in list(self._targets):
            try:
                tgt.removeEventFilter(self)
            except Exception:
                pass
        self._targets = []

    def eventFilter(self, obj, event):
        try:
            if event is not None and event.type() == _EVENT_WHEEL:
                if self._tool._try_handle_alt_wheel(event):
                    return True
        except Exception:
            pass
        return False


def _resample_preview_pts(pts: list, gap_m: float) -> list:
    if len(pts) < 2:
        return list(pts)
    gap = max(0.5, float(gap_m))
    out = [(float(pts[0][0]), float(pts[0][1]))]
    for i in range(len(pts) - 1):
        ax, ay = out[-1]
        bx, by = float(pts[i + 1][0]), float(pts[i + 1][1])
        seg_len = math.hypot(bx - ax, by - ay)
        if seg_len < 1e-6:
            continue
        if seg_len > gap * 1.001:
            steps = min(120, max(2, int(math.ceil(seg_len / gap))))
            for s in range(1, steps):
                t = float(s) / float(steps)
                out.append((ax + (bx - ax) * t, ay + (by - ay) * t))
        out.append((bx, by))
    return out


def _build_corridor_ribbon_and_rungs(pts: list, width_m: float, sample_gap_m: float) -> tuple:
    """
    Build a closed corridor preview polygon (left tramline + reversed right tramline)
    and optional cross-section rungs in layer CRS map units.
    """
    if len(pts) < 2:
        return [], []

    center_pts = _resample_preview_pts(pts, sample_gap_m)
    if len(center_pts) < 2:
        return [], []

    half_w = max(0.25, float(width_m) * 0.5)
    n = len(center_pts)
    left_pts = []
    right_pts = []

    def _left_normal(ax, ay, bx, by):
        dx = bx - ax
        dy = by - ay
        length = math.hypot(dx, dy)
        if length < 1e-9:
            return 0.0, 1.0
        return -dy / length, dx / length

    for i in range(n):
        cx, cy = center_pts[i]
        if i == 0:
            nx, ny = _left_normal(cx, cy, center_pts[1][0], center_pts[1][1])
            scale = half_w
        elif i == n - 1:
            nx, ny = _left_normal(center_pts[n - 2][0], center_pts[n - 2][1], cx, cy)
            scale = half_w
        else:
            n0x, n0y = _left_normal(center_pts[i - 1][0], center_pts[i - 1][1], cx, cy)
            n1x, n1y = _left_normal(cx, cy, center_pts[i + 1][0], center_pts[i + 1][1])
            bx = n0x + n1x
            by = n0y + n1y
            blen = math.hypot(bx, by)
            if blen < 1e-6:
                nx, ny = n0x, n0y
                scale = half_w
            else:
                nx, ny = bx / blen, by / blen
                denom = max(0.42, n0x * nx + n0y * ny)
                scale = min(half_w * 2.2, half_w / denom)

        left_pts.append(QgsPointXY(cx + nx * scale, cy + ny * scale))
        right_pts.append(QgsPointXY(cx - nx * scale, cy - ny * scale))

    ring = left_pts + list(reversed(right_pts))
    if ring:
        ring.append(ring[0])
    rungs = [[left_pts[i], right_pts[i]] for i in range(n)]
    return ring, rungs


def _compute_polygon_corner_grid_indicator(
    ring_xy: list,
    density_m: float,
    rotation_deg: float,
    max_pts: int = 16,
) -> tuple:
    """
    Compute a compact indicative patch of rotated grid points anchored in one
    corner of a common-area polygon (plus short grid connector lines between
    adjacent corner sample points) to visually describe grid size and rotation.
    Uses the exact same rotated (u, v) lattice basis as _build_rotated_polygon_grid.
    Returns (points_qgs: list[QgsPointXY], grid_lines: list[list[QgsPointXY]]).
    """
    if not ring_xy or len(ring_xy) < 3:
        return [], []
    ext = [(float(p[0]), float(p[1])) for p in ring_xy]
    if len(ext) > 1 and math.hypot(ext[0][0] - ext[-1][0], ext[0][1] - ext[-1][1]) < 1e-6:
        ext = ext[:-1]
    if len(ext) < 3:
        return [], []

    def _pt_in_ring(px: float, py: float, poly: list) -> bool:
        inside = False
        n_p = len(poly)
        j = n_p - 1
        for i in range(n_p):
            xi, yi = poly[i]
            xj, yj = poly[j]
            if ((yi > py) != (yj > py)) and (px < (xj - xi) * (py - yi) / (yj - yi + 1e-18) + xi):
                inside = not inside
            j = i
        return inside

    step = max(0.5, float(density_m))
    theta = math.radians(float(rotation_deg) % 180.0)
    cos_t = math.cos(theta)
    sin_t = math.sin(theta)
    cx = sum(p[0] for p in ext) / float(len(ext))
    cy = sum(p[1] for p in ext) / float(len(ext))

    def _to_uv(wx: float, wy: float) -> tuple:
        dx = wx - cx
        dy = wy - cy
        return (dx * cos_t + dy * sin_t, -dx * sin_t + dy * cos_t)

    def _to_xy(u_val: float, v_val: float) -> tuple:
        return (cx + u_val * cos_t - v_val * sin_t, cy + u_val * sin_t + v_val * cos_t)

    # Order polygon corners from bottom-left (min x + y) so the patch anchors cleanly in one corner
    corners_sorted = sorted(ext, key=lambda p: (p[0] + p[1], p[1], p[0]))
    anchor_candidates = list(corners_sorted)
    if _pt_in_ring(cx, cy, ext):
        anchor_candidates.append((cx, cy))

    found_cells = {}
    anchor_ref = corners_sorted[0]
    for cand_pt in anchor_candidates:
        ua, va = _to_uv(cand_pt[0], cand_pt[1])
        iu0 = int(round(ua / step))
        iv0 = int(round(va / step))
        local_cells = {}
        for di in range(-4, 5):
            for dj in range(-4, 5):
                iu = iu0 + di
                iv = iv0 + dj
                wx, wy = _to_xy(float(iu) * step, float(iv) * step)
                if _pt_in_ring(wx, wy, ext):
                    local_cells[(iu, iv)] = (wx, wy)
        if local_cells:
            found_cells = local_cells
            anchor_ref = cand_pt
            break

    if not found_cells:
        # Polygon is smaller than 1 grid step: show a single interior orientation cross
        ref_x, ref_y = (cx, cy) if _pt_in_ring(cx, cy, ext) else ext[0]
        xs = [p[0] for p in ext]
        ys = [p[1] for p in ext]
        span = max(0.5, min(max(xs) - min(xs), max(ys) - min(ys)))
        arm = min(step * 0.5, span * 0.28)
        if arm > 1e-3:
            p0 = QgsPointXY(ref_x, ref_y)
            pu = QgsPointXY(ref_x + arm * cos_t, ref_y + arm * sin_t)
            pv = QgsPointXY(ref_x - arm * sin_t, ref_y + arm * cos_t)
            return [p0], [[p0, pu], [p0, pv]]
        return [], []

    # Keep the closest max_pts points to the chosen corner so they form a tight indicative corner cluster
    ranked = sorted(
        found_cells.items(),
        key=lambda kv: (
            math.hypot(kv[1][0] - anchor_ref[0], kv[1][1] - anchor_ref[1]),
            kv[0][0] + kv[0][1],
        ),
    )[:max(1, int(max_pts))]
    kept = dict(ranked)
    pts_qgs = [QgsPointXY(xy[0], xy[1]) for _idx, xy in ranked]

    # Connect immediate (+u) and (+v) grid neighbors inside the corner cluster to visually show spacing & rotation
    grid_lines = []
    for (iu, iv), xy in kept.items():
        if (iu + 1, iv) in kept:
            nx, ny = kept[(iu + 1, iv)]
            grid_lines.append([QgsPointXY(xy[0], xy[1]), QgsPointXY(nx, ny)])
        if (iu, iv + 1) in kept:
            nx, ny = kept[(iu, iv + 1)]
            grid_lines.append([QgsPointXY(xy[0], xy[1]), QgsPointXY(nx, ny)])

    return pts_qgs, grid_lines


class TerraMeshDrawTool(QgsMapTool):
    """
    Live map-unit rubberband authoring tool for corridor LineStrings and common-area Polygons.
    Before placing the first corridor vertex, displays a crosshair + circular dotted width
    marker (adjusted live via Alt+MouseWheel) and snaps within 25 px to any matching-type
    corridor, feature endpoint, or squared-off layby cap while adopting its width.
    """

    pointsChanged = pyqtSignal(int)
    widthWheelChanged = pyqtSignal(float)
    snapPreviewChanged = pyqtSignal(float, str)
    commitRequested = pyqtSignal()
    cancelRequested = pyqtSignal()
    toolDeactivated = pyqtSignal()

    def __init__(self, canvas):
        super().__init__(canvas)
        self.canvas = canvas
        self.setCursor(_CROSS_CURSOR)

        self._layer = None
        self._junction_layer = None
        self._type_field = 'corridor_type'
        self._width_field = 'width_m'
        self._is_polygon = False
        self._corridor_type = 'road'
        self._width_m = 14.0
        self._user_width_m = 14.0
        self._width_min = 0.5
        self._width_max = 250.0
        self._width_step = 0.5
        self._sample_gap_m = 12.0
        self._grid_density_m = 10.0
        self._grid_rotation_deg = 0.0
        self._show_width_band = True
        self._show_rungs = True
        self._use_snapping = True
        self._snap_px_tol = 25.0

        self._layer_points = []
        self._hover_layer_pt = None
        self._snap_candidates = []
        self._snap_target = None
        self._snap_width_overridden = False
        self._layby_cap_anchor = None
        self._is_active = False
        self._wheel_filter = _AltWheelEventFilter(self)

        self._fill_rb = QgsRubberBand(canvas, _POLY_GEOM)
        self._fill_rb.setWidth(2)

        self._rung_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._rung_rb.setWidth(1)

        self._line_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._line_rb.setWidth(2)

        self._vertex_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._vertex_rb.setIconSize(7)

        self._init_circle_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._init_circle_rb.setWidth(2)
        self._init_circle_rb.setLineStyle(_DOT_LINE)

        self._snap_ring_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._snap_ring_rb.setIcon(_ICON_CIRCLE)
        self._snap_ring_rb.setIconSize(11)
        self._snap_ring_rb.setWidth(2)

        self._layby_stub_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._layby_stub_rb.setWidth(3)

        self._grid_axes_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._grid_axes_rb.setWidth(1)
        self._grid_axes_rb.setLineStyle(_DOT_LINE)

        self._grid_pts_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._grid_pts_rb.setIcon(_ICON_CIRCLE)
        self._grid_pts_rb.setIconSize(6)
        self._grid_pts_rb.setWidth(2)

        self._apply_colors()

    def configure(
        self,
        layer,
        is_polygon: bool,
        corridor_type: str,
        width_m: float,
        sample_gap_m: float,
        show_width_band: bool = True,
        show_rungs: bool = True,
        use_snapping: bool = True,
        width_step: float = 0.5,
        width_min: float = 0.5,
        width_max: float = 250.0,
        junction_layer=None,
        type_field: str = 'corridor_type',
        width_field: str = 'width_m',
        grid_density_m: float = 10.0,
        grid_rotation_deg: float = 0.0,
    ):
        self._layer = layer
        self._junction_layer = junction_layer
        self._type_field = type_field or 'corridor_type'
        self._width_field = width_field or 'width_m'
        self._is_polygon = bool(is_polygon)
        self._corridor_type = corridor_type or 'road'
        self._width_min = max(0.1, float(width_min))
        self._width_max = max(self._width_min, float(width_max))
        self._width_step = max(0.1, float(width_step))
        self._width_m = max(self._width_min, min(self._width_max, float(width_m)))
        self._user_width_m = self._width_m
        self._sample_gap_m = max(0.5, float(sample_gap_m))
        self._grid_density_m = max(0.5, float(grid_density_m))
        self._grid_rotation_deg = float(grid_rotation_deg) % 180.0
        self._show_width_band = bool(show_width_band)
        self._show_rungs = bool(show_rungs)
        self._use_snapping = bool(use_snapping)
        self._layer_points = []
        self._hover_layer_pt = None
        self._snap_target = None
        self._snap_width_overridden = False
        self._layby_cap_anchor = None
        self._refresh_snap_candidates()
        self._apply_colors()
        self._clear_rubberbands()
        if self._is_active and not self._is_polygon:
            self._seed_initial_hover_from_cursor()
        self.pointsChanged.emit(0)

    def update_live_style(
        self,
        corridor_type: str = None,
        width_m: float = None,
        sample_gap_m: float = None,
        show_width_band: bool = None,
        show_rungs: bool = None,
        use_snapping: bool = None,
        grid_density_m: float = None,
        grid_rotation_deg: float = None,
    ):
        type_changed = False
        if corridor_type is not None:
            if corridor_type != self._corridor_type:
                type_changed = True
            self._corridor_type = corridor_type
        if width_m is not None:
            w_clamped = max(self._width_min, min(self._width_max, float(width_m)))
            self._width_m = w_clamped
            self._user_width_m = w_clamped
            if self._snap_target is not None:
                self._snap_width_overridden = True
        if sample_gap_m is not None:
            self._sample_gap_m = max(0.5, float(sample_gap_m))
        if grid_density_m is not None:
            self._grid_density_m = max(0.5, float(grid_density_m))
        if grid_rotation_deg is not None:
            self._grid_rotation_deg = float(grid_rotation_deg) % 180.0
        if show_width_band is not None:
            self._show_width_band = bool(show_width_band)
        if show_rungs is not None:
            self._show_rungs = bool(show_rungs)
        if use_snapping is not None:
            self._use_snapping = bool(use_snapping)
        if type_changed:
            self._snap_target = None
            self._snap_width_overridden = False
            self._refresh_snap_candidates()
        self._apply_colors()
        self._refresh_rubberbands()

    def _apply_colors(self):
        fill_hex, accent_hex = _STYLE_BY_KEY.get(self._corridor_type, ('#475569', '#F59E0B'))
        fill_col = QColor(fill_hex)
        fill_col.setAlpha(115)
        stroke_col = QColor(accent_hex)
        stroke_col.setAlpha(235)
        rung_col = QColor(accent_hex)
        rung_col.setAlpha(155)
        snap_col = QColor('#22D3EE')
        snap_col.setAlpha(245)
        grid_line_col = QColor(accent_hex)
        grid_line_col.setAlpha(165)

        self._fill_rb.setFillColor(fill_col)
        self._fill_rb.setStrokeColor(stroke_col)
        self._line_rb.setColor(stroke_col)
        self._rung_rb.setColor(rung_col)
        self._vertex_rb.setColor(stroke_col)
        self._init_circle_rb.setColor(snap_col if self._snap_target is not None else stroke_col)
        self._snap_ring_rb.setColor(snap_col)
        self._layby_stub_rb.setColor(snap_col)
        self._grid_axes_rb.setColor(grid_line_col)
        self._grid_pts_rb.setColor(stroke_col)

    def _clear_rubberbands(self):
        self._fill_rb.reset(_POLY_GEOM)
        self._rung_rb.reset(_LINE_GEOM)
        self._line_rb.reset(_LINE_GEOM)
        self._vertex_rb.reset(_POINT_GEOM)
        self._init_circle_rb.reset(_LINE_GEOM)
        self._snap_ring_rb.reset(_POINT_GEOM)
        self._layby_stub_rb.reset(_LINE_GEOM)
        self._grid_axes_rb.reset(_LINE_GEOM)
        self._grid_pts_rb.reset(_POINT_GEOM)

    def cleanup(self):
        self._wheel_filter.uninstall()
        self._clear_rubberbands()
        for rb in (
            self._fill_rb,
            self._rung_rb,
            self._line_rb,
            self._vertex_rb,
            self._init_circle_rb,
            self._snap_ring_rb,
            self._layby_stub_rb,
            self._grid_axes_rb,
            self._grid_pts_rb,
        ):
            try:
                self.canvas.scene().removeItem(rb)
            except Exception:
                pass

    def _xform_canvas_to_layer(self):
        if self._layer is None:
            return None
        c_crs = self.canvas.mapSettings().destinationCrs()
        l_crs = self._layer.crs()
        if not c_crs.isValid() or not l_crs.isValid() or c_crs == l_crs:
            return None
        return QgsCoordinateTransform(c_crs, l_crs, QgsProject.instance())

    def _xform_layer_to_canvas(self):
        if self._layer is None:
            return None
        c_crs = self.canvas.mapSettings().destinationCrs()
        l_crs = self._layer.crs()
        if not c_crs.isValid() or not l_crs.isValid() or c_crs == l_crs:
            return None
        return QgsCoordinateTransform(l_crs, c_crs, QgsProject.instance())

    def _refresh_snap_candidates(self):
        """
        Collect matching-type corridor endpoints and feature endpoints (bends, tapers,
        junctions, slips, laybys) in self._layer CRS for 25 px initial-point snapping
        and automatic width adoption.
        """
        self._snap_candidates = []
        if self._is_polygon or self._layer is None or not self._layer.isValid():
            return

        target_type = (self._corridor_type or 'road').strip().lower()
        def_w = float(DEFAULT_CORRIDOR_WIDTHS.get(target_type, self._user_width_m))

        def _safe_float(feat, field_name, fallback):
            try:
                if field_name and feat.fields().indexOf(field_name) >= 0:
                    val = feat[field_name]
                    if val is not None and str(val).strip() != '':
                        return float(val)
            except Exception:
                pass
            return float(fallback)

        def _safe_type(feat):
            for fn in (self._type_field, 'corridor_type'):
                try:
                    if fn and feat.fields().indexOf(fn) >= 0:
                        val = feat[fn]
                        if val is not None and str(val).strip() != '':
                            return str(val).strip().lower()
                except Exception:
                    pass
            return 'road'

        def _clamp_w(w_val):
            return round(max(self._width_min, min(self._width_max, float(w_val))), 1)

        # 1) Matching-type corridor endpoints from the active corridor layer
        try:
            for feat in self._layer.getFeatures():
                if _safe_type(feat) != target_type:
                    continue
                geom = feat.geometry()
                if geom is None or geom.isEmpty():
                    continue
                w = _clamp_w(_safe_float(feat, self._width_field, def_w))
                parts = geom.asMultiPolyline() if geom.isMultipart() else [geom.asPolyline()]
                for part in parts:
                    if len(part) >= 2:
                        self._snap_candidates.append({
                            'pt': QgsPointXY(float(part[0].x()), float(part[0].y())),
                            'width_m': w,
                            'label': f'{target_type.replace("_", " ").title()} end',
                            'priority': 0,
                        })
                        self._snap_candidates.append({
                            'pt': QgsPointXY(float(part[-1].x()), float(part[-1].y())),
                            'width_m': w,
                            'label': f'{target_type.replace("_", " ").title()} end',
                            'priority': 0,
                        })
        except Exception:
            pass

        # 2) Matching-type feature endpoints from the connections / junctions layer
        j_lyr = self._junction_layer
        if j_lyr is not None and j_lyr.isValid():
            j_xf = None
            try:
                j_crs = j_lyr.crs()
                l_crs = self._layer.crs()
                if j_crs.isValid() and l_crs.isValid() and j_crs != l_crs:
                    j_xf = QgsCoordinateTransform(j_crs, l_crs, QgsProject.instance())
            except Exception:
                j_xf = None

            def _to_layer_xy(px, py):
                pt = QgsPointXY(float(px), float(py))
                if j_xf is not None:
                    try:
                        return j_xf.transform(pt)
                    except Exception:
                        return pt
                return pt

            try:
                f_names = j_lyr.fields().names()
                has_meta = 'anchor_meta' in f_names
                has_jkind = 'junction_kind' in f_names
                for jf in j_lyr.getFeatures():
                    if _safe_type(jf) != target_type:
                        continue
                    jkind = str(jf['junction_kind'] or '').strip().lower() if has_jkind else ''
                    meta = parse_anchor_meta(jf['anchor_meta'] if has_meta else '')
                    if jkind in ('corridor_bend', 'taper_connector'):
                        cpts = meta.get('center_pts') or []
                        if len(cpts) >= 2:
                            wa = _clamp_w(meta.get('width_a_m', meta.get('host_width_m', def_w)))
                            wb = _clamp_w(meta.get('width_b_m', meta.get('branch_width_m', wa)))
                            lbl = 'Bend end' if jkind == 'corridor_bend' else 'Taper end'
                            self._snap_candidates.append({
                                'pt': _to_layer_xy(cpts[0][0], cpts[0][1]),
                                'width_m': wa,
                                'label': lbl,
                                'priority': 1,
                            })
                            self._snap_candidates.append({
                                'pt': _to_layer_xy(cpts[-1][0], cpts[-1][1]),
                                'width_m': wb,
                                'label': lbl,
                                'priority': 1,
                            })
                    elif jkind in (
                        'junction',
                        't_junction',
                        'y_junction',
                        'crossroads',
                        'slip_lane',
                        'roundabout_arm',
                        'roundabout_slip',
                        'dual_roundabout_slip',
                    ):
                        bw = _clamp_w(
                            meta.get('branch_width_m', _safe_float(jf, 'extra_width_m', def_w))
                        )
                        cap = meta.get('cap_center')
                        if isinstance(cap, (list, tuple)) and len(cap) >= 2:
                            self._snap_candidates.append({
                                'pt': _to_layer_xy(cap[0], cap[1]),
                                'width_m': bw,
                                'label': f'{jkind.replace("_", " ").title()} end',
                                'priority': 1,
                            })
                    elif jkind == 'layby':
                        def _to_layer_dir(ox, oy, dx_j, dy_j):
                            p0_l = _to_layer_xy(ox, oy)
                            p1_l = _to_layer_xy(ox + dx_j, oy + dy_j)
                            vx_l = float(p1_l.x()) - float(p0_l.x())
                            vy_l = float(p1_l.y()) - float(p0_l.y())
                            vl = math.hypot(vx_l, vy_l)
                            if vl <= 1e-9:
                                return None
                            return (vx_l / vl, vy_l / vl)

                        def _fallback_square_cap_from_geom(end_tag: str, w_est: float):
                            g_lb = jf.geometry()
                            if g_lb is None or g_lb.isNull() or g_lb.isEmpty():
                                return None, None, w_est
                            polys = g_lb.asMultiPolygon() if g_lb.isMultipart() else [g_lb.asPolygon()]
                            if not polys or not polys[0] or not polys[0][0]:
                                return None, None, w_est
                            ring_pts = [(float(rp.x()), float(rp.y())) for rp in polys[0][0]]
                            if len(ring_pts) < 4:
                                return None, None, w_est
                            ref_pt = meta.get('bay_start_pt') if end_tag == 'start' else meta.get('bay_end_pt')
                            opp_pt = meta.get('bay_end_pt') if end_tag == 'start' else meta.get('bay_start_pt')
                            if not (isinstance(ref_pt, (list, tuple)) and len(ref_pt) >= 2):
                                return None, None, w_est
                            rx, ry = float(ref_pt[0]), float(ref_pt[1])
                            best_edge = None
                            best_score = float('inf')
                            for ei in range(len(ring_pts) - 1):
                                a0 = ring_pts[ei]
                                a1 = ring_pts[ei + 1]
                                d0 = math.hypot(a0[0] - rx, a0[1] - ry)
                                d1 = math.hypot(a1[0] - rx, a1[1] - ry)
                                el = math.hypot(a1[0] - a0[0], a1[1] - a0[1])
                                if min(d0, d1) <= max(1.0, w_est * 0.5) and abs(el - w_est) <= max(0.8, w_est * 0.35):
                                    sc = min(d0, d1) + abs(el - w_est)
                                    if sc < best_score:
                                        best_score = sc
                                        best_edge = (a0, a1, el)
                            if best_edge is None:
                                return None, None, w_est
                            a0, a1, el = best_edge
                            mid_c = (0.5 * (a0[0] + a1[0]), 0.5 * (a0[1] + a1[1]))
                            tx_c = -(a1[1] - a0[1]) / max(1e-6, el)
                            ty_c = (a1[0] - a0[0]) / max(1e-6, el)
                            if isinstance(opp_pt, (list, tuple)) and len(opp_pt) >= 2:
                                ox_v = rx - float(opp_pt[0])
                                oy_v = ry - float(opp_pt[1])
                                if tx_c * ox_v + ty_c * oy_v < 0.0:
                                    tx_c, ty_c = -tx_c, -ty_c
                            return mid_c, (tx_c, ty_c), el

                        raw_lb_t = max(0.0, _safe_float(jf, 'taper_length_m', 12.0))
                        raw_lb_w = max(0.5, _safe_float(jf, 'extra_width_m', 3.5))
                        for end_tag, sq_key, t_key, mid_key, dir_key, w_key, cap_w_key in (
                            ('start', 'square_start', 'taper_start_m', 'cap_start_mid_pt', 'cap_start_out_dir', 'width_start_m', 'cap_start_width_m'),
                            ('end', 'square_end', 'taper_end_m', 'cap_end_mid_pt', 'cap_end_out_dir', 'width_end_m', 'cap_end_width_m'),
                        ):
                            t_val = float(meta[t_key]) if t_key in meta else raw_lb_t
                            is_sq = bool(meta.get(sq_key, False)) or (t_val < 0.25)
                            if not is_sq:
                                continue
                            lb_w_end = max(
                                0.5,
                                float(meta.get(cap_w_key) or 0.0)
                                or float(meta.get(w_key, meta.get('extra_width_m', raw_lb_w))),
                            )
                            cap_mid = meta.get(mid_key)
                            cap_dir = meta.get(dir_key)
                            if not (isinstance(cap_mid, (list, tuple)) and len(cap_mid) >= 2) or not (isinstance(cap_dir, (list, tuple)) and len(cap_dir) >= 2):
                                fb_mid, fb_dir, fb_w = _fallback_square_cap_from_geom(end_tag, lb_w_end)
                                if not (isinstance(cap_mid, (list, tuple)) and len(cap_mid) >= 2):
                                    cap_mid = fb_mid
                                if not (isinstance(cap_dir, (list, tuple)) and len(cap_dir) >= 2):
                                    cap_dir = fb_dir
                                if fb_w and fb_w >= 0.5 and float(meta.get(cap_w_key) or 0.0) <= 0.0:
                                    lb_w_end = fb_w
                            if not (isinstance(cap_mid, (list, tuple)) and len(cap_mid) >= 2):
                                continue
                            dir_l = (
                                _to_layer_dir(float(cap_mid[0]), float(cap_mid[1]), float(cap_dir[0]), float(cap_dir[1]))
                                if (isinstance(cap_dir, (list, tuple)) and len(cap_dir) >= 2)
                                else None
                            )
                            self._snap_candidates.append({
                                'pt': _to_layer_xy(cap_mid[0], cap_mid[1]),
                                'width_m': _clamp_w(lb_w_end),
                                'label': 'Layby square cap',
                                'priority': 1,
                                'layby_cap_dir': dir_l,
                                'layby_cap_width_m': float(lb_w_end),
                            })
            except Exception:
                pass

    def _find_initial_endpoint_snap(self, pixel_pos):
        """Return closest matching-type endpoint candidate within 25 screen pixels, or None."""
        if self._is_polygon or not self._snap_candidates or pixel_pos is None:
            return None
        px0, py0 = float(pixel_pos.x()), float(pixel_pos.y())
        xf_to_canvas = self._xform_layer_to_canvas()
        best = None
        best_d = float('inf')
        for cand in self._snap_candidates:
            c_pt = cand['pt']
            if xf_to_canvas is not None:
                try:
                    c_pt = xf_to_canvas.transform(c_pt)
                except Exception:
                    pass
            try:
                scr = self.toCanvasCoordinates(c_pt)
            except Exception:
                continue
            d_px = math.hypot(float(scr.x()) - px0, float(scr.y()) - py0)
            if d_px <= self._snap_px_tol:
                if best is None or d_px < best_d - 1.5 or (
                    abs(d_px - best_d) <= 1.5 and cand['priority'] < best['priority']
                ):
                    best = cand
                    best_d = d_px
        return best

    def _pixel_to_layer_point(self, pixel_pos) -> QgsPointXY:
        map_pt = self.toMapCoordinates(pixel_pos)
        if self._use_snapping:
            try:
                snap = self.canvas.snappingUtils().snapToMap(pixel_pos)
                if snap.isValid():
                    map_pt = snap.point()
            except Exception:
                pass
        xf = self._xform_canvas_to_layer()
        if xf is not None:
            try:
                return xf.transform(map_pt)
            except Exception:
                return map_pt
        return map_pt

    def _event_to_layer_point(self, event) -> QgsPointXY:
        return self._pixel_to_layer_point(event.pos())

    def _update_initial_hover_from_pixel(self, pixel_pos):
        if self._is_polygon or self._layer_points or pixel_pos is None:
            return
        hit = self._find_initial_endpoint_snap(pixel_pos)
        if hit is not None:
            same_hit = (
                self._snap_target is not None
                and abs(self._snap_target['pt'].x() - hit['pt'].x()) < 1e-6
                and abs(self._snap_target['pt'].y() - hit['pt'].y()) < 1e-6
            )
            self._snap_target = hit
            self._hover_layer_pt = QgsPointXY(float(hit['pt'].x()), float(hit['pt'].y()))
            if not same_hit:
                self._snap_width_overridden = False
            if not self._snap_width_overridden:
                adopted_w = round(
                    max(self._width_min, min(self._width_max, float(hit['width_m']))),
                    1,
                )
                if abs(adopted_w - self._width_m) > 1e-6 or not same_hit:
                    self._width_m = adopted_w
                    self.snapPreviewChanged.emit(self._width_m, hit['label'])
            self._apply_colors()
        else:
            was_snapped = self._snap_target is not None
            self._snap_target = None
            self._snap_width_overridden = False
            self._hover_layer_pt = self._pixel_to_layer_point(pixel_pos)
            if was_snapped:
                self._width_m = self._user_width_m
                self._apply_colors()
                self.snapPreviewChanged.emit(self._width_m, '')

    def _seed_initial_hover_from_cursor(self):
        if self._is_polygon or self._layer_points:
            return
        try:
            vp = self.canvas.viewport() if hasattr(self.canvas, 'viewport') else self.canvas
            local_pos = vp.mapFromGlobal(QCursor.pos())
            if vp.rect().contains(local_pos):
                self._update_initial_hover_from_pixel(local_pos)
                self._refresh_rubberbands()
                return
        except Exception:
            pass
        try:
            last_xy = self.canvas.mouseLastXY()
            if last_xy is not None:
                self._update_initial_hover_from_pixel(last_xy)
                self._refresh_rubberbands()
        except Exception:
            pass

    def _geom_to_canvas(self, geom: QgsGeometry) -> QgsGeometry:
        xf = self._xform_layer_to_canvas()
        if xf is not None and geom and not geom.isEmpty():
            g = QgsGeometry(geom)
            try:
                g.transform(xf)
                return g
            except Exception:
                return geom
        return geom

    def point_count(self) -> int:
        return len(self._layer_points)

    def can_commit(self) -> bool:
        if self._is_polygon:
            return len(self._layer_points) >= 3
        if self._layby_cap_anchor is not None:
            return len(self._layer_points) >= 3
        return len(self._layer_points) >= 2

    def build_layer_geometry(self):
        if not self.can_commit():
            return None
        if self._is_polygon:
            ring = list(self._layer_points)
            if ring[0] != ring[-1]:
                ring.append(ring[0])
            return QgsGeometry.fromPolygonXY([ring])
        return QgsGeometry.fromPolylineXY(list(self._layer_points))

    def undo_last_point(self):
        if self._layer_points:
            if self._layby_cap_anchor is not None and len(self._layer_points) <= 2:
                self._layer_points = []
                self._layby_cap_anchor = None
            else:
                self._layer_points.pop()
            if not self._layer_points and not self._is_polygon:
                self._seed_initial_hover_from_cursor()
            self._refresh_rubberbands()
            self.pointsChanged.emit(len(self._layer_points))

    def reset_points(self):
        self._layer_points = []
        self._hover_layer_pt = None
        self._snap_target = None
        self._snap_width_overridden = False
        self._layby_cap_anchor = None
        self._refresh_snap_candidates()
        self._apply_colors()
        self._clear_rubberbands()
        if self._is_active and not self._is_polygon:
            self._seed_initial_hover_from_cursor()
        self.pointsChanged.emit(0)

    def _refresh_rubberbands(self):
        self._clear_rubberbands()
        if not self._layer_points and self._hover_layer_pt is None:
            return

        # Pre-first-point corridor width cursor: circular dotted marker (diameter = width_m)
        if not self._layer_points and not self._is_polygon:
            if self._hover_layer_pt is not None:
                cx = float(self._hover_layer_pt.x())
                cy = float(self._hover_layer_pt.y())
                r = max(0.25, float(self._width_m) * 0.5)
                steps = 48
                circ_pts = [
                    QgsPointXY(
                        cx + r * math.cos(2.0 * math.pi * float(k) / float(steps)),
                        cy + r * math.sin(2.0 * math.pi * float(k) / float(steps)),
                    )
                    for k in range(steps + 1)
                ]
                circ_g = QgsGeometry.fromPolylineXY(circ_pts)
                self._init_circle_rb.setToGeometry(self._geom_to_canvas(circ_g), None)
                if self._snap_target is not None:
                    snap_g = QgsGeometry.fromPointXY(QgsPointXY(cx, cy))
                    self._snap_ring_rb.setToGeometry(self._geom_to_canvas(snap_g), None)
                    cap_dir = self._snap_target.get('layby_cap_dir')
                    if cap_dir is not None:
                        ext_len = max(1.0, min(4.0, float(self._width_m) * 0.5))
                        p_ext = QgsPointXY(cx + cap_dir[0] * ext_len, cy + cap_dir[1] * ext_len)
                        stub_g = QgsGeometry.fromPolylineXY([QgsPointXY(cx, cy), p_ext])
                        self._layby_stub_rb.setToGeometry(self._geom_to_canvas(stub_g), None)
            return

        # Vertex dots for placed points
        if self._layer_points:
            v_geom = QgsGeometry.fromMultiPointXY(list(self._layer_points))
            self._vertex_rb.setToGeometry(self._geom_to_canvas(v_geom), None)

        preview_pts = list(self._layer_points)
        if self._hover_layer_pt is not None:
            if not preview_pts or preview_pts[-1].distance(self._hover_layer_pt) > 1e-6:
                preview_pts.append(self._hover_layer_pt)

        if len(preview_pts) < 2:
            return

        if self._is_polygon:
            if len(preview_pts) >= 3:
                ring = list(preview_pts) + [preview_pts[0]]
                poly_g = QgsGeometry.fromPolygonXY([ring])
                self._fill_rb.setToGeometry(self._geom_to_canvas(poly_g), None)
                grid_pts, grid_lines = _compute_polygon_corner_grid_indicator(
                    [(p.x(), p.y()) for p in preview_pts],
                    self._grid_density_m,
                    self._grid_rotation_deg,
                )
                if grid_lines:
                    self._grid_axes_rb.setToGeometry(
                        self._geom_to_canvas(QgsGeometry.fromMultiPolylineXY(grid_lines)), None
                    )
                if grid_pts:
                    self._grid_pts_rb.setToGeometry(
                        self._geom_to_canvas(QgsGeometry.fromMultiPointXY(grid_pts)), None
                    )
            line_g = QgsGeometry.fromPolylineXY(preview_pts)
            self._line_rb.setToGeometry(self._geom_to_canvas(line_g), None)
        else:
            line_g = QgsGeometry.fromPolylineXY(preview_pts)
            self._line_rb.setToGeometry(self._geom_to_canvas(line_g), None)
            if self._show_width_band:
                raw_xy = [(p.x(), p.y()) for p in preview_pts]
                ring, rungs = _build_corridor_ribbon_and_rungs(
                    raw_xy, self._width_m, self._sample_gap_m
                )
                if len(ring) >= 4:
                    rib_g = QgsGeometry.fromPolygonXY([ring])
                    self._fill_rb.setToGeometry(self._geom_to_canvas(rib_g), None)
                if self._show_rungs and rungs and len(rungs) <= 250:
                    rung_g = QgsGeometry.fromMultiPolylineXY(rungs)
                    self._rung_rb.setToGeometry(self._geom_to_canvas(rung_g), None)

    def activate(self):
        super().activate()
        self._is_active = True
        self._wheel_filter.install(self.canvas)
        if not self._is_polygon and not self._layer_points:
            self._refresh_snap_candidates()
            self._seed_initial_hover_from_cursor()

    def deactivate(self):
        was_active = self._is_active
        self._is_active = False
        self._wheel_filter.uninstall()
        self._hover_layer_pt = None
        self._snap_target = None
        self._snap_width_overridden = False
        self._layby_cap_anchor = None
        self._clear_rubberbands()
        super().deactivate()
        if was_active:
            self.toolDeactivated.emit()

    def canvasMoveEvent(self, event):
        if not self._layer_points:
            if self._is_polygon:
                return
            self._update_initial_hover_from_pixel(event.pos())
            self._refresh_rubberbands()
            return
        self._hover_layer_pt = self._event_to_layer_point(event)
        self._refresh_rubberbands()

    def canvasReleaseEvent(self, event):
        btn = event.button()
        if btn == _LEFT_BTN:
            if not self._layer_points and not self._is_polygon:
                self._update_initial_hover_from_pixel(event.pos())
                pt = (
                    QgsPointXY(float(self._hover_layer_pt.x()), float(self._hover_layer_pt.y()))
                    if self._hover_layer_pt is not None
                    else self._event_to_layer_point(event)
                )
                snapped_cap_dir = None
                if self._snap_target is not None:
                    self._user_width_m = self._width_m
                    snapped_cap_dir = self._snap_target.get('layby_cap_dir')
                    self._snap_target = None
                    self._snap_width_overridden = False
                    self._apply_colors()
                self._layer_points.append(pt)
                if snapped_cap_dir is not None:
                    ext_len = max(1.0, min(4.0, float(self._width_m) * 0.5))
                    ext_pt = QgsPointXY(
                        float(pt.x()) + float(snapped_cap_dir[0]) * ext_len,
                        float(pt.y()) + float(snapped_cap_dir[1]) * ext_len,
                    )
                    self._layer_points.append(ext_pt)
                    self._layby_cap_anchor = {
                        'pt': QgsPointXY(pt.x(), pt.y()),
                        'dir': (float(snapped_cap_dir[0]), float(snapped_cap_dir[1])),
                        'ext_len': float(ext_len),
                        'width_m': float(self._width_m),
                    }
                    self._hover_layer_pt = ext_pt
                else:
                    self._layby_cap_anchor = None
                    self._hover_layer_pt = pt
                self._refresh_rubberbands()
                self.pointsChanged.emit(len(self._layer_points))
                return
            pt = self._event_to_layer_point(event)
            if self._layer_points:
                # Ignore accidental zero-distance duplicate clicks
                tol = max(1e-6, self.canvas.mapUnitsPerPixel() * 1.5)
                if self._layer_points[-1].distance(pt) < tol * 0.25:
                    return
            self._layer_points.append(pt)
            self._hover_layer_pt = pt
            self._refresh_rubberbands()
            self.pointsChanged.emit(len(self._layer_points))
        elif btn == _RIGHT_BTN:
            if self.can_commit():
                self.commitRequested.emit()
            else:
                self.cancelRequested.emit()

    def canvasDoubleClickEvent(self, event):
        if event.button() == _LEFT_BTN:
            if self.can_commit():
                self.commitRequested.emit()

    def _try_handle_alt_wheel(self, event) -> bool:
        if self._is_polygon or not _is_alt_modifier_active(event):
            return False
        dy = _extract_wheel_delta(event)
        if dy != 0:
            notches = max(1, int(round(abs(dy) / 120.0)))
            step_dir = 1.0 if dy > 0 else -1.0
            new_w = round(
                max(
                    self._width_min,
                    min(self._width_max, self._width_m + step_dir * notches * self._width_step),
                ),
                1,
            )
            if abs(new_w - self._width_m) > 1e-6:
                self._width_m = new_w
                self._user_width_m = new_w
                if self._snap_target is not None:
                    self._snap_width_overridden = True
                self._refresh_rubberbands()
                self.widthWheelChanged.emit(self._width_m)
        event.accept()
        return True

    def wheelEvent(self, event):
        if self._try_handle_alt_wheel(event):
            return
        event.ignore()

    def keyPressEvent(self, event):
        key = event.key()
        if key == _KEY_ESC:
            self.cancelRequested.emit()
        elif key in (_KEY_BACKSPACE, _KEY_DELETE):
            self.undo_last_point()
        elif key in (_KEY_RETURN, _KEY_ENTER):
            if self.can_commit():
                self.commitRequested.emit()


class TerraMeshSelectTool(QgsMapTool):
    """
    Click-to-select map tool for picking an existing corridor or polygon feature
    directly on the aerial map canvas to edit its attributes in the dock palette.
    """

    featurePicked = pyqtSignal(object, int)
    emptyClicked = pyqtSignal()
    cancelRequested = pyqtSignal()
    toolDeactivated = pyqtSignal()

    def __init__(self, canvas):
        super().__init__(canvas)
        self.canvas = canvas
        self.setCursor(_POINTING_CURSOR)
        self._layers = []
        self._is_active = False
        self._highlight_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._highlight_rb.setWidth(3)
        self._highlight_rb.setColor(QColor('#F59E0B'))
        fill_c = QColor('#F59E0B')
        fill_c.setAlpha(60)
        self._highlight_rb.setFillColor(fill_c)

    def set_target_layers(self, line_layer, poly_layer=None, junction_layer=None):
        if isinstance(line_layer, (list, tuple, set)):
            candidates = list(line_layer)
        else:
            candidates = [junction_layer, line_layer, poly_layer]
        self._layers = [
            lyr for lyr in candidates
            if lyr is not None and lyr.isValid()
        ]

    def highlight_feature(self, layer, geom: QgsGeometry):
        if geom is None or geom.isEmpty():
            self.clear_highlight()
            return
        g_type = _POLY_GEOM if layer.geometryType() == QgsWkbTypes.PolygonGeometry else _LINE_GEOM
        self._highlight_rb.reset(g_type)
        g = QgsGeometry(geom)
        c_crs = self.canvas.mapSettings().destinationCrs()
        l_crs = layer.crs()
        if c_crs.isValid() and l_crs.isValid() and c_crs != l_crs:
            try:
                g.transform(QgsCoordinateTransform(l_crs, c_crs, QgsProject.instance()))
            except Exception:
                pass
        self._highlight_rb.setToGeometry(g, None)

    def clear_highlight(self):
        self._highlight_rb.reset(_LINE_GEOM)

    def cleanup(self):
        self.clear_highlight()
        try:
            self.canvas.scene().removeItem(self._highlight_rb)
        except Exception:
            pass

    def activate(self):
        super().activate()
        self._is_active = True

    def deactivate(self):
        was_active = self._is_active
        self._is_active = False
        super().deactivate()
        if was_active:
            self.toolDeactivated.emit()

    def canvasReleaseEvent(self, event):
        if event.button() != _LEFT_BTN:
            return
        self.pick_at_map_point(self.toMapCoordinates(event.pos()))

    def pick_at_map_point(self, click_map: QgsPointXY):
        tol_map = max(0.5, self.canvas.mapUnitsPerPixel() * 12.0)
        c_crs = self.canvas.mapSettings().destinationCrs()
        # Use generous search padding on projected maps so clicking anywhere on a wide corridor strip selects it
        search_pad = max(tol_map, 20.0) if (c_crs.isValid() and not c_crs.isGeographic()) else tol_map

        best_layer = None
        best_feat = None
        best_dist = float('inf')

        for lyr in self._layers:
            if not lyr or not lyr.isValid():
                continue
            pt_layer = click_map
            rect_map = QgsRectangle(
                click_map.x() - search_pad,
                click_map.y() - search_pad,
                click_map.x() + search_pad,
                click_map.y() + search_pad,
            )
            search_rect = rect_map
            l_crs = lyr.crs()
            if c_crs.isValid() and l_crs.isValid() and c_crs != l_crs:
                try:
                    xf = QgsCoordinateTransform(c_crs, l_crs, QgsProject.instance())
                    pt_layer = xf.transform(click_map)
                    search_rect = xf.transformBoundingBox(rect_map)
                except Exception:
                    pass

            tol_layer = max(search_rect.width(), search_rect.height()) * 0.5
            is_poly = lyr.geometryType() == QgsWkbTypes.PolygonGeometry
            pt_geom = QgsGeometry.fromPointXY(pt_layer)
            req = QgsFeatureRequest().setFilterRect(search_rect)
            for feat in lyr.getFeatures(req):
                g = feat.geometry()
                if g is None or g.isEmpty():
                    continue
                d = g.distance(pt_geom)
                # For line corridors, allow hits anywhere inside half corridor width or screen tolerance
                max_hit = tol_map if (c_crs == l_crs or not l_crs.isValid()) else tol_layer
                if not is_poly:
                    try:
                        w_val = feat['width_m']
                        if w_val is not None:
                            max_hit = max(max_hit, float(w_val) * 0.55)
                    except Exception:
                        pass
                if d <= max_hit and d < best_dist:
                    best_dist = d
                    best_layer = lyr
                    best_feat = feat

        if best_layer is not None and best_feat is not None:
            for lyr in self._layers:
                lyr.removeSelection()
            best_layer.selectByIds([best_feat.id()])
            self.highlight_feature(best_layer, best_feat.geometry())
            self.featurePicked.emit(best_layer, int(best_feat.id()))
        else:
            self.clear_highlight()
            self.emptyClicked.emit()

    def keyPressEvent(self, event):
        if event.key() == _KEY_ESC:
            self.cancelRequested.emit()


def _compute_corridor_split_jig(pts_xy: list, click_x: float, click_y: float, width_m: float):
    """
    Compute a perpendicular 'jig-cut' split along the mid-section of a corridor polyline
    and trim both newly created ends back slightly so they form a clean working gap.

    Returns dict {
        'station': float,
        'trim_m': float,
        'cut_line': [QgsPointXY, QgsPointXY],
        'cap_a': [QgsPointXY, QgsPointXY],
        'cap_b': [QgsPointXY, QgsPointXY],
        'pts_a': [QgsPointXY, ...],
        'pts_b': [QgsPointXY, ...],
        'dist_to_cl': float,
    } or None if the corridor is too short to split cleanly.
    """
    if not pts_xy or len(pts_xy) < 2:
        return None
    tot = polyline_length(pts_xy)
    w = max(0.5, float(width_m))
    trim_m = min(2.0, max(0.5, 0.25 * w))
    trim_m = min(trim_m, tot * 0.14)
    min_half_len = max(1.0, min(2.5, tot * 0.12))
    min_margin = trim_m + min_half_len
    if tot <= 2.0 * min_margin + 0.15:
        return None

    proj = project_point_onto_polyline(pts_xy, float(click_x), float(click_y))
    s_cut = max(min_margin, min(tot - min_margin, float(proj['station'])))
    cx, cy, tx, ty = polyline_point_and_tangent_at_station(pts_xy, s_cut)
    nx, ny = -ty, tx
    cut_half = max(w * 0.72, 2.0)

    raw_a = clip_polyline_ends(pts_xy, 0.0, max(0.0, tot - (s_cut - trim_m)))
    raw_b = clip_polyline_ends(pts_xy, max(0.0, s_cut + trim_m), 0.0)
    if not raw_a or len(raw_a) < 2 or not raw_b or len(raw_b) < 2:
        return None

    ax, ay, atx, aty = polyline_point_and_tangent_at_station(pts_xy, max(0.0, s_cut - trim_m))
    bx, by, btx, bty = polyline_point_and_tangent_at_station(pts_xy, min(tot, s_cut + trim_m))
    anx, any_ = -aty, atx
    bnx, bny = -bty, btx
    hw = 0.5 * w

    return {
        'station': float(s_cut),
        'trim_m': float(trim_m),
        'dist_to_cl': float(proj['dist']),
        'cut_line': [
            QgsPointXY(cx - nx * cut_half, cy - ny * cut_half),
            QgsPointXY(cx + nx * cut_half, cy + ny * cut_half),
        ],
        'cap_a': [
            QgsPointXY(ax - anx * hw, ay - any_ * hw),
            QgsPointXY(ax + anx * hw, ay + any_ * hw),
        ],
        'cap_b': [
            QgsPointXY(bx - bnx * hw, by - bny * hw),
            QgsPointXY(bx + bnx * hw, by + bny * hw),
        ],
        'pts_a': [QgsPointXY(float(p[0]), float(p[1])) for p in raw_a],
        'pts_b': [QgsPointXY(float(p[0]), float(p[1])) for p in raw_b],
    }


class TerraMeshCorridorEditTool(QgsMapTool):
    """
    Direct in-plugin vertex & width editing jig for existing Corridor LineStrings
    (and Common-Area Polygons) — no need to toggle QGIS native layer editing mode.
      - Drag orange vertex handles to move vertices (live corridor width preview)
      - Click or drag cyan midpoint handles to insert a new vertex on any segment
      - Click either green '+' handle just outside the start/end corridor cap to
        continue drawing the corridor interactively (Right-click / Double-click / Esc finishes)
      - Toggle 'Split Corridor' to hover a perpendicular jig-cut line over any mid-section
        and click to split into 2 trimmed-back corridors
      - Right-click any vertex handle (or select + Delete/Backspace) to remove a vertex
      - Ctrl + Left-click on map to extend a corridor from its nearest endpoint
      - Hold Alt + MouseWheel to spin corridor width live (same step/range as spinner)
      - Finalizes strictly via Commit / Save button (never auto-commits on release)
    """

    geometryChanged = pyqtSignal()
    widthWheelChanged = pyqtSignal(float)
    extendModeChanged = pyqtSignal(str)
    splitModeChanged = pyqtSignal(bool)
    splitRequested = pyqtSignal(object, object, float)
    reselectRequested = pyqtSignal(object)
    cancelRequested = pyqtSignal()
    toolDeactivated = pyqtSignal()

    def __init__(self, canvas):
        super().__init__(canvas)
        self.canvas = canvas
        self.setCursor(_CROSS_CURSOR)

        self._layer = None
        self._fid = None
        self._is_polygon = False
        self._corridor_type = 'road'
        self._width_m = 14.0
        self._width_min = 0.5
        self._width_max = 250.0
        self._width_step = 0.5
        self._sample_gap_m = 12.0
        self._grid_density_m = 10.0
        self._grid_rotation_deg = 0.0
        self._show_width_band = True
        self._show_rungs = True
        self._use_snapping = True

        self._layer_points = []
        self._undo_stack = []
        self._dirty = False
        self._drag_idx = None
        self._selected_idx = None
        self._extend_end = None  # None | 'start' | 'end'
        self._extend_hover_pt = None
        self._hover_plus_end = None
        self._split_mode = False
        self._split_preview = None
        self._is_active = False
        self._wheel_filter = _AltWheelEventFilter(self)

        self._fill_rb = QgsRubberBand(canvas, _POLY_GEOM)
        self._fill_rb.setWidth(2)

        self._rung_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._rung_rb.setWidth(1)

        self._line_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._line_rb.setWidth(2)

        self._grid_axes_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._grid_axes_rb.setWidth(1)
        self._grid_axes_rb.setLineStyle(_DOT_LINE)

        self._grid_pts_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._grid_pts_rb.setIcon(_ICON_CIRCLE)
        self._grid_pts_rb.setIconSize(6)
        self._grid_pts_rb.setWidth(2)

        self._mid_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._mid_rb.setIconSize(8)
        self._mid_rb.setColor(QColor('#06B6D4'))

        self._vertex_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._vertex_rb.setIconSize(11)
        self._vertex_rb.setColor(QColor('#F59E0B'))

        self._active_v_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._active_v_rb.setIconSize(14)
        self._active_v_rb.setColor(QColor('#10B981'))

        # Crisp '+' continue-drawing handles placed just outside each corridor end cap
        self._plus_badge_rb = QgsRubberBand(canvas, _POLY_GEOM)
        self._plus_badge_rb.setWidth(2)
        p_fill = QColor('#10B981')
        p_fill.setAlpha(235)
        self._plus_badge_rb.setFillColor(p_fill)
        self._plus_badge_rb.setStrokeColor(QColor('#FFFFFF'))

        self._plus_hover_badge_rb = QgsRubberBand(canvas, _POLY_GEOM)
        self._plus_hover_badge_rb.setWidth(2)
        ph_fill = QColor('#059669')
        ph_fill.setAlpha(250)
        self._plus_hover_badge_rb.setFillColor(ph_fill)
        self._plus_hover_badge_rb.setStrokeColor(QColor('#FEF08A'))

        self._plus_cross_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._plus_cross_rb.setWidth(2)
        self._plus_cross_rb.setColor(QColor('#FFFFFF'))

        # Split-corridor perpendicular jig-cut line + trimmed-back end cap indicators
        self._split_cut_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._split_cut_rb.setWidth(3)
        self._split_cut_rb.setLineStyle(_DASH_LINE)
        self._split_cut_rb.setColor(QColor('#EF4444'))

        self._split_caps_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._split_caps_rb.setWidth(3)
        self._split_caps_rb.setColor(QColor('#FBBF24'))

        self._extents_connected = False
        try:
            self.canvas.extentsChanged.connect(self._on_canvas_extents_changed)
            self._extents_connected = True
        except Exception:
            pass

        self._apply_colors()

    def _on_canvas_extents_changed(self):
        if self._is_active and not self._is_polygon and len(self._layer_points) >= 2:
            self._refresh_rubberbands()

    def is_extending(self) -> bool:
        return self._extend_end is not None

    def extend_end(self) -> str:
        return str(self._extend_end or '')

    def extending_end(self) -> str:
        return self.extend_end()

    def is_splitting(self) -> bool:
        return bool(self._split_mode)

    def set_split_mode(self, enabled: bool):
        want = bool(enabled) and (not self._is_polygon) and len(self._layer_points) >= 2
        if want and self._extend_end is not None:
            self._exit_extend_mode()
        if want == self._split_mode and not want:
            return
        self._split_mode = want
        self._split_preview = None
        self.setCursor(_CROSS_CURSOR)
        self._refresh_rubberbands()
        self.splitModeChanged.emit(self._split_mode)

    def _exit_extend_mode(self):
        if self._extend_end is not None:
            self._extend_end = None
            self._extend_hover_pt = None
            self.setCursor(_CROSS_CURSOR)
            self._refresh_rubberbands()
            self.extendModeChanged.emit('')

    def load_feature(
        self,
        layer,
        fid: int,
        geom: QgsGeometry,
        is_polygon: bool = False,
        corridor_type: str = 'road',
        width_m: float = 14.0,
        sample_gap_m: float = 12.0,
        show_width_band: bool = True,
        show_rungs: bool = True,
        use_snapping: bool = True,
        width_step: float = 0.5,
        width_min: float = 0.5,
        width_max: float = 250.0,
        grid_density_m: float = 10.0,
        grid_rotation_deg: float = 0.0,
    ) -> bool:
        if layer is None or geom is None or geom.isNull() or geom.isEmpty():
            return False

        pts = []
        if is_polygon:
            polys = geom.asMultiPolygon() if geom.isMultipart() else [geom.asPolygon()]
            if polys and polys[0] and polys[0][0]:
                ring = list(polys[0][0])
                if len(ring) > 1 and ring[0].distance(ring[-1]) < 1e-6:
                    ring = ring[:-1]
                pts = [QgsPointXY(p.x(), p.y()) for p in ring]
        else:
            lines = geom.asMultiPolyline() if geom.isMultipart() else [geom.asPolyline()]
            if lines and lines[0]:
                pts = [QgsPointXY(p.x(), p.y()) for p in lines[0]]

        min_pts = 3 if is_polygon else 2
        if len(pts) < min_pts:
            return False

        self._layer = layer
        self._fid = int(fid)
        self._is_polygon = bool(is_polygon)
        self._corridor_type = corridor_type or 'road'
        self._width_min = max(0.1, float(width_min))
        self._width_max = max(self._width_min, float(width_max))
        self._width_step = max(0.1, float(width_step))
        self._width_m = max(self._width_min, min(self._width_max, float(width_m)))
        self._sample_gap_m = max(0.5, float(sample_gap_m))
        self._grid_density_m = max(0.5, float(grid_density_m))
        self._grid_rotation_deg = float(grid_rotation_deg) % 180.0
        self._show_width_band = bool(show_width_band)
        self._show_rungs = bool(show_rungs)
        self._use_snapping = bool(use_snapping)

        self._layer_points = pts
        self._undo_stack = []
        self._dirty = False
        self._drag_idx = None
        self._selected_idx = None
        self._extend_end = None
        self._extend_hover_pt = None
        self._hover_plus_end = None
        self._split_mode = False
        self._split_preview = None
        self._apply_colors()
        self._refresh_rubberbands()
        return True

    def update_live_style(
        self,
        corridor_type: str = None,
        width_m: float = None,
        sample_gap_m: float = None,
        show_width_band: bool = None,
        show_rungs: bool = None,
        use_snapping: bool = None,
        grid_density_m: float = None,
        grid_rotation_deg: float = None,
    ):
        if corridor_type is not None:
            self._corridor_type = corridor_type
        if width_m is not None:
            self._width_m = max(self._width_min, min(self._width_max, float(width_m)))
        if sample_gap_m is not None:
            self._sample_gap_m = max(0.5, float(sample_gap_m))
        if grid_density_m is not None:
            self._grid_density_m = max(0.5, float(grid_density_m))
        if grid_rotation_deg is not None:
            self._grid_rotation_deg = float(grid_rotation_deg) % 180.0
        if show_width_band is not None:
            self._show_width_band = bool(show_width_band)
        if show_rungs is not None:
            self._show_rungs = bool(show_rungs)
        if use_snapping is not None:
            self._use_snapping = bool(use_snapping)
        self._apply_colors()
        self._refresh_rubberbands()

    def _apply_colors(self):
        fill_hex, accent_hex = _STYLE_BY_KEY.get(self._corridor_type, ('#475569', '#F59E0B'))
        fill_col = QColor(fill_hex)
        fill_col.setAlpha(120)
        stroke_col = QColor(accent_hex)
        stroke_col.setAlpha(245)
        rung_col = QColor(accent_hex)
        rung_col.setAlpha(155)
        grid_line_col = QColor(accent_hex)
        grid_line_col.setAlpha(170)
        self._fill_rb.setFillColor(fill_col)
        self._fill_rb.setStrokeColor(stroke_col)
        self._line_rb.setColor(stroke_col)
        self._rung_rb.setColor(rung_col)
        self._grid_axes_rb.setColor(grid_line_col)
        self._grid_pts_rb.setColor(stroke_col)

    def _clear_rubberbands(self):
        self._fill_rb.reset(_POLY_GEOM)
        self._rung_rb.reset(_LINE_GEOM)
        self._line_rb.reset(_LINE_GEOM)
        self._grid_axes_rb.reset(_LINE_GEOM)
        self._grid_pts_rb.reset(_POINT_GEOM)
        self._mid_rb.reset(_POINT_GEOM)
        self._vertex_rb.reset(_POINT_GEOM)
        self._active_v_rb.reset(_POINT_GEOM)
        self._plus_badge_rb.reset(_POLY_GEOM)
        self._plus_hover_badge_rb.reset(_POLY_GEOM)
        self._plus_cross_rb.reset(_LINE_GEOM)
        self._split_cut_rb.reset(_LINE_GEOM)
        self._split_caps_rb.reset(_LINE_GEOM)

    def reset_state(self):
        self._layer = None
        self._fid = None
        self._layer_points = []
        self._undo_stack = []
        self._dirty = False
        self._drag_idx = None
        self._selected_idx = None
        self._extend_end = None
        self._extend_hover_pt = None
        self._hover_plus_end = None
        self._split_mode = False
        self._split_preview = None
        self._clear_rubberbands()

    def cleanup(self):
        self._wheel_filter.uninstall()
        if self._extents_connected:
            try:
                self.canvas.extentsChanged.disconnect(self._on_canvas_extents_changed)
            except Exception:
                pass
            self._extents_connected = False
        self._clear_rubberbands()
        for rb in (
            self._fill_rb,
            self._rung_rb,
            self._line_rb,
            self._grid_axes_rb,
            self._grid_pts_rb,
            self._mid_rb,
            self._vertex_rb,
            self._active_v_rb,
            self._plus_badge_rb,
            self._plus_hover_badge_rb,
            self._plus_cross_rb,
            self._split_cut_rb,
            self._split_caps_rb,
        ):
            try:
                self.canvas.scene().removeItem(rb)
            except Exception:
                pass

    def _xform_canvas_to_layer(self):
        if self._layer is None:
            return None
        c_crs = self.canvas.mapSettings().destinationCrs()
        l_crs = self._layer.crs()
        if not c_crs.isValid() or not l_crs.isValid() or c_crs == l_crs:
            return None
        return QgsCoordinateTransform(c_crs, l_crs, QgsProject.instance())

    def _xform_layer_to_canvas(self):
        if self._layer is None:
            return None
        c_crs = self.canvas.mapSettings().destinationCrs()
        l_crs = self._layer.crs()
        if not c_crs.isValid() or not l_crs.isValid() or c_crs == l_crs:
            return None
        return QgsCoordinateTransform(l_crs, c_crs, QgsProject.instance())

    def _event_to_layer_point(self, event, allow_snap: bool = True) -> QgsPointXY:
        map_pt = self.toMapCoordinates(event.pos())
        if allow_snap and self._use_snapping:
            try:
                snap = self.canvas.snappingUtils().snapToMap(event.pos())
                if snap.isValid():
                    map_pt = snap.point()
            except Exception:
                pass
        xf = self._xform_canvas_to_layer()
        if xf is not None:
            try:
                return xf.transform(map_pt)
            except Exception:
                return map_pt
        return map_pt

    def _layer_pt_to_canvas(self, pt: QgsPointXY) -> QgsPointXY:
        xf = self._xform_layer_to_canvas()
        if xf is not None:
            try:
                return xf.transform(pt)
            except Exception:
                return pt
        return pt

    def _geom_to_canvas(self, geom: QgsGeometry) -> QgsGeometry:
        xf = self._xform_layer_to_canvas()
        if xf is not None and geom and not geom.isEmpty():
            g = QgsGeometry(geom)
            try:
                g.transform(xf)
                return g
            except Exception:
                return geom
        return geom

    def vertex_count(self) -> int:
        return len(self._layer_points)

    def can_undo(self) -> bool:
        return len(self._undo_stack) > 0

    def has_changes(self) -> bool:
        return bool(self._dirty)

    def mark_saved(self):
        self._dirty = False

    def _push_undo(self):
        snap = [QgsPointXY(p.x(), p.y()) for p in self._layer_points]
        self._undo_stack.append(snap)
        if len(self._undo_stack) > 50:
            self._undo_stack.pop(0)

    def undo_last_edit(self) -> bool:
        if not self._undo_stack:
            return False
        self._layer_points = self._undo_stack.pop()
        self._drag_idx = None
        if self._selected_idx is not None and self._selected_idx >= len(self._layer_points):
            self._selected_idx = None
        self._dirty = True
        self._refresh_rubberbands()
        self.geometryChanged.emit()
        return True

    def delete_vertex(self, idx: int) -> bool:
        min_pts = 3 if self._is_polygon else 2
        if idx is None or idx < 0 or idx >= len(self._layer_points):
            return False
        if len(self._layer_points) <= min_pts:
            return False
        self._push_undo()
        self._layer_points.pop(idx)
        self._drag_idx = None
        self._selected_idx = min(idx, len(self._layer_points) - 1) if self._layer_points else None
        self._dirty = True
        self._refresh_rubberbands()
        self.geometryChanged.emit()
        return True

    def build_layer_geometry(self):
        min_pts = 3 if self._is_polygon else 2
        if len(self._layer_points) < min_pts:
            return None
        if self._is_polygon:
            ring = [QgsPointXY(p.x(), p.y()) for p in self._layer_points]
            ring.append(QgsPointXY(ring[0].x(), ring[0].y()))
            return QgsGeometry.fromPolygonXY([ring])
        return QgsGeometry.fromPolylineXY([QgsPointXY(p.x(), p.y()) for p in self._layer_points])

    def _segment_midpoints(self) -> list:
        n = len(self._layer_points)
        if n < 2:
            return []
        mids = []
        seg_count = n if self._is_polygon else (n - 1)
        for i in range(seg_count):
            a = self._layer_points[i]
            b = self._layer_points[(i + 1) % n]
            mids.append(QgsPointXY(0.5 * (a.x() + b.x()), 0.5 * (a.y() + b.y())))
        return mids

    def _plus_handle_canvas_positions(self) -> dict:
        """
        Return {'start': QgsPointXY, 'end': QgsPointXY} in CANVAS CRS positioned just
        outside the start and end caps of the corridor along their outward tangents.
        """
        if self._is_polygon or len(self._layer_points) < 2 or self._extend_end is not None or self._split_mode:
            return {}
        mupp = max(1e-6, float(self.canvas.mapUnitsPerPixel()))
        offset_c = max(mupp * 26.0, float(self._width_m) * 0.25)
        out = {}

        def _cap_out_pt(p_end, p_prev):
            ce = self._layer_pt_to_canvas(p_end)
            cp = self._layer_pt_to_canvas(p_prev)
            dx = float(ce.x()) - float(cp.x())
            dy = float(ce.y()) - float(cp.y())
            dl = math.hypot(dx, dy)
            if dl <= 1e-9:
                return None
            return QgsPointXY(float(ce.x()) + (dx / dl) * offset_c, float(ce.y()) + (dy / dl) * offset_c)

        p_start = _cap_out_pt(self._layer_points[0], self._layer_points[1])
        p_end = _cap_out_pt(self._layer_points[-1], self._layer_points[-2])
        if p_start is not None:
            out['start'] = p_start
        if p_end is not None:
            out['end'] = p_end
        return out

    def _hit_test(self, event) -> tuple:
        if not self._layer_points:
            return None, None
        ev_pos = event.pos()
        m2p = self.canvas.getCoordinateTransform()

        # Check '+' end-extend handles first so clicking just outside the cap is effortless
        plus_map = self._plus_handle_canvas_positions()
        best_p = None
        best_pd = 16.0
        for end_key, cpt in plus_map.items():
            scr = m2p.transform(cpt)
            d = math.hypot(scr.x() - ev_pos.x(), scr.y() - ev_pos.y())
            if d <= best_pd:
                best_pd = d
                best_p = end_key
        if best_p is not None:
            return 'plus', best_p

        best_v = None
        best_vd = 15.0
        for idx, pt in enumerate(self._layer_points):
            scr = m2p.transform(self._layer_pt_to_canvas(pt))
            d = math.hypot(scr.x() - ev_pos.x(), scr.y() - ev_pos.y())
            if d <= best_vd:
                best_vd = d
                best_v = idx
        if best_v is not None:
            return 'vertex', best_v

        best_m = None
        best_md = 12.0
        for idx, mpt in enumerate(self._segment_midpoints()):
            scr = m2p.transform(self._layer_pt_to_canvas(mpt))
            d = math.hypot(scr.x() - ev_pos.x(), scr.y() - ev_pos.y())
            if d <= best_md:
                best_md = d
                best_m = idx
        if best_m is not None:
            return 'mid', best_m
        return None, None

    def _refresh_rubberbands(self):
        self._clear_rubberbands()
        pts = self._layer_points
        if len(pts) < 2:
            return

        if self._is_polygon:
            if len(pts) >= 3:
                ring = list(pts) + [pts[0]]
                self._fill_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPolygonXY([ring])), None)
                self._line_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPolylineXY(ring)), None)
                grid_pts, grid_lines = _compute_polygon_corner_grid_indicator(
                    [(p.x(), p.y()) for p in pts],
                    self._grid_density_m,
                    self._grid_rotation_deg,
                )
                if grid_lines:
                    self._grid_axes_rb.setToGeometry(
                        self._geom_to_canvas(QgsGeometry.fromMultiPolylineXY(grid_lines)), None
                    )
                if grid_pts:
                    self._grid_pts_rb.setToGeometry(
                        self._geom_to_canvas(QgsGeometry.fromMultiPointXY(grid_pts)), None
                    )
        else:
            if self._split_mode and self._split_preview is not None:
                sp = self._split_preview
                pts_a = sp['pts_a']
                pts_b = sp['pts_b']
                self._line_rb.setToGeometry(
                    self._geom_to_canvas(QgsGeometry.fromMultiPolylineXY([pts_a, pts_b])), None
                )
                if self._show_width_band:
                    ring_a, rungs_a = _build_corridor_ribbon_and_rungs(
                        [(p.x(), p.y()) for p in pts_a], self._width_m, self._sample_gap_m
                    )
                    ring_b, rungs_b = _build_corridor_ribbon_and_rungs(
                        [(p.x(), p.y()) for p in pts_b], self._width_m, self._sample_gap_m
                    )
                    polys_ab = []
                    if len(ring_a) >= 4:
                        polys_ab.append([ring_a])
                    if len(ring_b) >= 4:
                        polys_ab.append([ring_b])
                    if polys_ab:
                        self._fill_rb.setToGeometry(
                            self._geom_to_canvas(QgsGeometry.fromMultiPolygonXY(polys_ab)), None
                        )
                    all_rungs = (rungs_a or []) + (rungs_b or [])
                    if self._show_rungs and all_rungs and len(all_rungs) <= 250:
                        self._rung_rb.setToGeometry(
                            self._geom_to_canvas(QgsGeometry.fromMultiPolylineXY(all_rungs)), None
                        )
                self._split_cut_rb.setToGeometry(
                    self._geom_to_canvas(QgsGeometry.fromPolylineXY(sp['cut_line'])), None
                )
                self._split_caps_rb.setToGeometry(
                    self._geom_to_canvas(QgsGeometry.fromMultiPolylineXY([sp['cap_a'], sp['cap_b']])), None
                )
            else:
                preview_pts = list(pts)
                if self._extend_end is not None and self._extend_hover_pt is not None:
                    if self._extend_end == 'start':
                        if preview_pts[0].distance(self._extend_hover_pt) > 1e-6:
                            preview_pts = [self._extend_hover_pt] + preview_pts
                    else:
                        if preview_pts[-1].distance(self._extend_hover_pt) > 1e-6:
                            preview_pts = preview_pts + [self._extend_hover_pt]

                self._line_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPolylineXY(preview_pts)), None)
                if self._show_width_band:
                    raw_xy = [(p.x(), p.y()) for p in preview_pts]
                    ring, rungs = _build_corridor_ribbon_and_rungs(raw_xy, self._width_m, self._sample_gap_m)
                    if len(ring) >= 4:
                        self._fill_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPolygonXY([ring])), None)
                    if self._show_rungs and rungs and len(rungs) <= 250:
                        self._rung_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromMultiPolylineXY(rungs)), None)

            # Render crisp '+' handles just outside start & end caps when not actively extending or splitting
            plus_map = self._plus_handle_canvas_positions()
            if plus_map:
                mupp = max(1e-6, float(self.canvas.mapUnitsPerPixel()))
                badge_polys = []
                hover_polys = []
                cross_lines = []
                for end_key, cpt in plus_map.items():
                    is_hov = (end_key == self._hover_plus_end)
                    rad_c = mupp * (11.5 if is_hov else 9.5)
                    arm_c = mupp * (5.5 if is_hov else 4.5)
                    cx_p, cy_p = float(cpt.x()), float(cpt.y())
                    n_circ = 16
                    circ = [
                        QgsPointXY(
                            cx_p + rad_c * math.cos(2.0 * math.pi * k / float(n_circ)),
                            cy_p + rad_c * math.sin(2.0 * math.pi * k / float(n_circ)),
                        )
                        for k in range(n_circ + 1)
                    ]
                    if is_hov:
                        hover_polys.append([circ])
                    else:
                        badge_polys.append([circ])
                    cross_lines.append([QgsPointXY(cx_p - arm_c, cy_p), QgsPointXY(cx_p + arm_c, cy_p)])
                    cross_lines.append([QgsPointXY(cx_p, cy_p - arm_c), QgsPointXY(cx_p, cy_p + arm_c)])
                if badge_polys:
                    self._plus_badge_rb.setToGeometry(QgsGeometry.fromMultiPolygonXY(badge_polys), None)
                if hover_polys:
                    self._plus_hover_badge_rb.setToGeometry(QgsGeometry.fromMultiPolygonXY(hover_polys), None)
                if cross_lines:
                    self._plus_cross_rb.setToGeometry(QgsGeometry.fromMultiPolylineXY(cross_lines), None)

        mids = self._segment_midpoints()
        if mids and self._extend_end is None and not self._split_mode:
            self._mid_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromMultiPointXY(mids)), None)
        if not self._split_mode:
            self._vertex_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromMultiPointXY(list(pts))), None)
            hi = self._drag_idx if self._drag_idx is not None else self._selected_idx
            if self._extend_end is not None:
                hi = 0 if self._extend_end == 'start' else (len(pts) - 1)
            if hi is not None and 0 <= hi < len(pts):
                self._active_v_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPointXY(pts[hi])), None)

    def activate(self):
        super().activate()
        self._is_active = True
        self._wheel_filter.install(self.canvas)
        if self._layer_points:
            self._refresh_rubberbands()

    def deactivate(self):
        was_active = self._is_active
        self._is_active = False
        self._wheel_filter.uninstall()
        self._drag_idx = None
        self._extend_end = None
        self._extend_hover_pt = None
        self._hover_plus_end = None
        self._split_mode = False
        self._split_preview = None
        self._clear_rubberbands()
        super().deactivate()
        if was_active:
            self.toolDeactivated.emit()

    def canvasPressEvent(self, event):
        btn = event.button()

        # Active Split Corridor jig-cut mode
        if self._split_mode:
            if btn == _LEFT_BTN:
                pt = self._event_to_layer_point(event, allow_snap=False)
                raw_xy = [(p.x(), p.y()) for p in self._layer_points]
                sp = _compute_corridor_split_jig(raw_xy, pt.x(), pt.y(), self._width_m)
                mupp = max(1e-6, float(self.canvas.mapUnitsPerPixel()))
                max_hit = max(mupp * 28.0, float(self._width_m) * 1.15)
                if sp is not None and sp['dist_to_cl'] <= max_hit:
                    pts_a = sp['pts_a']
                    pts_b = sp['pts_b']
                    trim_m = sp['trim_m']
                    self._split_mode = False
                    self._split_preview = None
                    self.setCursor(_CROSS_CURSOR)
                    self.splitModeChanged.emit(False)
                    self.splitRequested.emit(pts_a, pts_b, trim_m)
                return
            if btn == _RIGHT_BTN:
                self.set_split_mode(False)
                return
            return

        # Active '+' continue-drawing mode
        if self._extend_end is not None:
            if btn == _LEFT_BTN:
                allow_snap = not bool(event.modifiers() & _SHIFT_MOD)
                pt = self._event_to_layer_point(event, allow_snap=allow_snap)
                ref_pt = self._layer_points[0] if self._extend_end == 'start' else self._layer_points[-1]
                tol = max(1e-6, self.canvas.mapUnitsPerPixel() * 1.5)
                if ref_pt.distance(pt) < tol * 0.25:
                    return
                self._push_undo()
                if self._extend_end == 'start':
                    self._layer_points.insert(0, pt)
                    self._selected_idx = 0
                else:
                    self._layer_points.append(pt)
                    self._selected_idx = len(self._layer_points) - 1
                self._extend_hover_pt = pt
                self._dirty = True
                self._refresh_rubberbands()
                self.geometryChanged.emit()
                return
            if btn == _RIGHT_BTN:
                self._exit_extend_mode()
                return
            return

        kind, idx = self._hit_test(event)

        if btn == _LEFT_BTN:
            if kind == 'plus':
                self._extend_end = str(idx)
                self._hover_plus_end = None
                self._selected_idx = 0 if self._extend_end == 'start' else (len(self._layer_points) - 1)
                self._extend_hover_pt = self._event_to_layer_point(event, allow_snap=True)
                self.setCursor(_CROSS_CURSOR)
                self._refresh_rubberbands()
                self.extendModeChanged.emit(self._extend_end)
                return
            if kind == 'vertex':
                self._push_undo()
                self._drag_idx = idx
                self._selected_idx = idx
                self.setCursor(_CLOSED_HAND_CURSOR)
                self._refresh_rubberbands()
                return
            if kind == 'mid':
                self._push_undo()
                mids = self._segment_midpoints()
                ins_idx = idx + 1
                self._layer_points.insert(ins_idx, mids[idx])
                self._drag_idx = ins_idx
                self._selected_idx = ins_idx
                self._dirty = True
                self.setCursor(_CLOSED_HAND_CURSOR)
                self._refresh_rubberbands()
                self.geometryChanged.emit()
                return
            if bool(event.modifiers() & _CTRL_MOD) and not self._is_polygon and len(self._layer_points) >= 2:
                allow_snap = not bool(event.modifiers() & _SHIFT_MOD)
                pt = self._event_to_layer_point(event, allow_snap=allow_snap)
                d_start = pt.distance(self._layer_points[0])
                d_end = pt.distance(self._layer_points[-1])
                self._push_undo()
                if d_start < d_end:
                    self._layer_points.insert(0, pt)
                    self._selected_idx = 0
                else:
                    self._layer_points.append(pt)
                    self._selected_idx = len(self._layer_points) - 1
                self._dirty = True
                self._refresh_rubberbands()
                self.geometryChanged.emit()
                return
            # Clicking outside handles when clean allows seamlessly switching to another feature
            if not self._dirty:
                self.reselectRequested.emit(self.toMapCoordinates(event.pos()))
        elif btn == _RIGHT_BTN:
            if kind == 'vertex':
                self.delete_vertex(idx)

    def canvasMoveEvent(self, event):
        if self._split_mode:
            pt = self._event_to_layer_point(event, allow_snap=False)
            raw_xy = [(p.x(), p.y()) for p in self._layer_points]
            sp = _compute_corridor_split_jig(raw_xy, pt.x(), pt.y(), self._width_m)
            mupp = max(1e-6, float(self.canvas.mapUnitsPerPixel()))
            max_hit = max(mupp * 28.0, float(self._width_m) * 1.15)
            if sp is not None and sp['dist_to_cl'] <= max_hit:
                self._split_preview = sp
                self.setCursor(_POINTING_CURSOR)
            else:
                self._split_preview = None
                self.setCursor(_CROSS_CURSOR)
            self._refresh_rubberbands()
            return
        if self._extend_end is not None:
            allow_snap = not bool(event.modifiers() & _SHIFT_MOD)
            self._extend_hover_pt = self._event_to_layer_point(event, allow_snap=allow_snap)
            self.setCursor(_CROSS_CURSOR)
            self._refresh_rubberbands()
            return
        if self._drag_idx is not None and 0 <= self._drag_idx < len(self._layer_points):
            allow_snap = not bool(event.modifiers() & _SHIFT_MOD)
            pt = self._event_to_layer_point(event, allow_snap=allow_snap)
            self._layer_points[self._drag_idx] = pt
            self._dirty = True
            self._refresh_rubberbands()
            return
        kind, idx = self._hit_test(event)
        prev_hov = self._hover_plus_end
        self._hover_plus_end = str(idx) if kind == 'plus' else None
        if self._hover_plus_end != prev_hov:
            self._refresh_rubberbands()
        if kind == 'plus':
            self.setCursor(_POINTING_CURSOR)
        elif kind is not None:
            self.setCursor(_OPEN_HAND_CURSOR)
        else:
            self.setCursor(_CROSS_CURSOR)

    def canvasReleaseEvent(self, event):
        if self._drag_idx is not None:
            self._drag_idx = None
            self.setCursor(_OPEN_HAND_CURSOR)
            self._refresh_rubberbands()
            self.geometryChanged.emit()

    def canvasDoubleClickEvent(self, event):
        if event.button() == _LEFT_BTN and self._extend_end is not None:
            self._exit_extend_mode()

    def _try_handle_alt_wheel(self, event) -> bool:
        if self._is_polygon or not _is_alt_modifier_active(event):
            return False
        dy = _extract_wheel_delta(event)
        if dy != 0:
            notches = max(1, int(round(abs(dy) / 120.0)))
            step_dir = 1.0 if dy > 0 else -1.0
            new_w = round(
                max(
                    self._width_min,
                    min(self._width_max, self._width_m + step_dir * notches * self._width_step),
                ),
                1,
            )
            if abs(new_w - self._width_m) > 1e-6:
                self._width_m = new_w
                self._dirty = True
                self._refresh_rubberbands()
                self.widthWheelChanged.emit(self._width_m)
        event.accept()
        return True

    def wheelEvent(self, event):
        if self._try_handle_alt_wheel(event):
            return
        event.ignore()

    def keyPressEvent(self, event):
        key = event.key()
        if self._split_mode:
            if key == _KEY_ESC:
                self.set_split_mode(False)
                return
            return
        if self._extend_end is not None:
            if key in (_KEY_ESC, _KEY_RETURN, _KEY_ENTER):
                self._exit_extend_mode()
                return
            if key in (_KEY_DELETE, _KEY_BACKSPACE):
                self.undo_last_edit()
                return
            if key == _KEY_Z and bool(event.modifiers() & _CTRL_MOD):
                self.undo_last_edit()
                return
            return
        if key == _KEY_ESC:
            self.cancelRequested.emit()
        elif key in (_KEY_DELETE, _KEY_BACKSPACE) and self._selected_idx is not None:
            self.delete_vertex(self._selected_idx)
        elif key == _KEY_Z and bool(event.modifiers() & _CTRL_MOD):
            self.undo_last_edit()


def _ring_to_qgs_pts(ring: list) -> list:
    return [QgsPointXY(float(p[0]), float(p[1])) for p in ring]


def _extract_corridor_records(
    corridor_layer,
    target_crs,
    type_field='corridor_type',
    width_field='width_m',
    sample_gap_field='sample_gap_m',
) -> list:
    """Read LineString corridor features transformed into target_crs for live tool snapping & pair junctions."""
    if corridor_layer is None or not corridor_layer.isValid():
        return []
    src_crs = corridor_layer.crs()
    xf = (
        QgsCoordinateTransform(src_crs, target_crs, QgsProject.instance())
        if target_crs is not None and target_crs.isValid() and src_crs.isValid() and src_crs != target_crs
        else None
    )
    recs = []
    for feat in corridor_layer.getFeatures():
        g = QgsGeometry(feat.geometry())
        if g.isNull() or g.isEmpty() or g.type() != QgsWkbTypes.LineGeometry:
            continue
        if xf is not None:
            try:
                g.transform(xf)
            except Exception:
                pass
        names = set(feat.fields().names())
        c_type = str(feat[type_field]).strip().lower() if type_field in names and feat[type_field] else 'road'
        try:
            w_val = float(feat[width_field]) if width_field in names and feat[width_field] is not None else 12.0
        except Exception:
            w_val = 12.0
        try:
            gap_val = float(feat[sample_gap_field]) if sample_gap_field in names and feat[sample_gap_field] is not None else 12.0
        except Exception:
            gap_val = 12.0
        parts = g.asMultiPolyline() if g.isMultipart() else [g.asPolyline()]
        for p_idx, part in enumerate(parts):
            pts = [(p.x(), p.y()) for p in part]
            if len(pts) >= 2:
                recs.append({
                    'kind': 'corridor',
                    'id': f'{feat.id()}_{p_idx}',
                    'fid': int(feat.id()),
                    'corridor_type': c_type,
                    'width_m': max(0.5, w_val),
                    'sample_gap_m': max(1.0, gap_val),
                    'pts': pts,
                })
    return recs


def _extract_roundabout_records(junction_layer, target_crs, type_field='corridor_type') -> list:
    """Read authored Roundabout features from junction_layer so JunctionTool can snap onto curved rings."""
    if junction_layer is None or not junction_layer.isValid():
        return []
    src_crs = junction_layer.crs()
    xf = (
        QgsCoordinateTransform(src_crs, target_crs, QgsProject.instance())
        if target_crs is not None and target_crs.isValid() and src_crs.isValid() and src_crs != target_crs
        else None
    )
    rbs = []
    for feat in junction_layer.getFeatures():
        names = set(feat.fields().names())
        j_kind = str(feat['junction_kind']).strip().lower() if 'junction_kind' in names and feat['junction_kind'] else ''
        if j_kind != 'roundabout':
            continue
        g = QgsGeometry(feat.geometry())
        if g.isNull() or g.isEmpty():
            continue
        if xf is not None:
            try:
                g.transform(xf)
            except Exception:
                pass
        meta = parse_anchor_meta(feat['anchor_meta'] if 'anchor_meta' in names else '')
        c_type = str(feat[type_field]).strip().lower() if type_field in names and feat[type_field] else 'road'
        if 'cx' in meta and 'cy' in meta and xf is None:
            cx, cy = float(meta['cx']), float(meta['cy'])
        else:
            bb = g.boundingBox()
            cx, cy = float(bb.center().x()), float(bb.center().y())
        try:
            r_out = float(feat['outer_radius_m']) if 'outer_radius_m' in names and feat['outer_radius_m'] else 0.0
        except Exception:
            r_out = 0.0
        if r_out <= 2.0:
            bb = g.boundingBox()
            r_out = max(4.0, 0.25 * (bb.width() + bb.height()))
        try:
            w_ring = float(feat['extra_width_m']) if 'extra_width_m' in names and feat['extra_width_m'] else max(3.0, r_out * 0.42)
        except Exception:
            w_ring = max(3.0, r_out * 0.42)
        r_in = max(1.5, r_out - max(2.0, min(r_out - 1.5, w_ring)))
        rbs.append({
            'kind': 'roundabout',
            'id': f'rb_{feat.id()}',
            'fid': int(feat.id()),
            'corridor_type': c_type,
            'cx': cx,
            'cy': cy,
            'outer_radius_m': r_out,
            'inner_radius_m': r_in,
        })
    return rbs


def _point_in_ring(px: float, py: float, ring: list) -> bool:
    """Fast 2D ray-casting point-in-polygon test for clicking wide bends or tapers."""
    if not ring or len(ring) < 3:
        return False
    inside = False
    n = len(ring)
    j = n - 1
    for i in range(n):
        xi, yi = float(ring[i][0]), float(ring[i][1])
        xj, yj = float(ring[j][0]), float(ring[j][1])
        if ((yi > py) != (yj > py)):
            denom = (yj - yi)
            if abs(denom) > 1e-12:
                x_int = (xj - xi) * (py - yi) / denom + xi
                if px < x_int:
                    inside = not inside
        j = i
    return inside


def _extract_connector_link_records(
    junction_layer,
    corridors: list,
    target_crs,
    type_field='corridor_type',
) -> list:
    """
    Read authored Corridor Bend and Tapered Connector features from junction_layer and resolve
    their live centerlines, variable widths, LHS/RHS road edges, and footprints in target_crs
    so JunctionTool and LaybyTool can chain across them or land directly on a Bend/Taper edge.
    """
    if junction_layer is None or not junction_layer.isValid():
        return []
    src_crs = junction_layer.crs()
    xf = (
        QgsCoordinateTransform(src_crs, target_crs, QgsProject.instance())
        if target_crs is not None and target_crs.isValid() and src_crs.isValid() and src_crs != target_crs
        else None
    )
    corr_by_id = {c['id']: c for c in (corridors or [])}
    corr_by_fid = {}
    for c in (corridors or []):
        cfid = c.get('fid')
        if cfid is not None and cfid not in corr_by_fid:
            corr_by_fid[cfid] = c

    def _xf_pts(pts):
        if not pts:
            return []
        if xf is None:
            return [(float(p[0]), float(p[1])) for p in pts]
        out = []
        for p in pts:
            try:
                tp = xf.transform(QgsPointXY(float(p[0]), float(p[1])))
                out.append((float(tp.x()), float(tp.y())))
            except Exception:
                out.append((float(p[0]), float(p[1])))
        return out

    links = []
    for feat in junction_layer.getFeatures():
        names = set(feat.fields().names())
        j_kind = str(feat['junction_kind']).strip().lower() if 'junction_kind' in names and feat['junction_kind'] else ''
        if j_kind not in ('corridor_bend', 'taper_connector'):
            continue
        meta = parse_anchor_meta(feat['anchor_meta'] if 'anchor_meta' in names else '')
        if not meta:
            continue
        c_type = str(feat[type_field]).strip().lower() if type_field in names and feat[type_field] else str(meta.get('corridor_type', 'road')).strip().lower()
        host_id = meta.get('host_id') or meta.get('main_id')
        host_fid = meta.get('host_fid')
        branch_id = meta.get('branch_id')
        branch_fid = meta.get('branch_fid')
        end_a = str(meta.get('host_end', meta.get('end_a', 'end')))
        end_b = str(meta.get('branch_end', meta.get('end_b', 'start')))

        ca = corr_by_id.get(host_id) or (corr_by_fid.get(host_fid) if host_fid is not None else None)
        cb = corr_by_id.get(branch_id) or (corr_by_fid.get(branch_fid) if branch_fid is not None else None)
        pts_a = ca['pts'] if ca is not None else _xf_pts(meta.get('host_pts'))
        pts_b = cb['pts'] if cb is not None else _xf_pts(meta.get('branch_pts'))
        if len(pts_a) < 2 or len(pts_b) < 2:
            continue
        wa = float(ca['width_m']) if ca is not None else float(meta.get('host_width_m', meta.get('width_a_m', 12.0)))
        wb = float(cb['width_m']) if cb is not None else float(meta.get('branch_width_m', meta.get('width_b_m', 12.0)))
        ga = float(ca.get('sample_gap_m', 12.0)) if ca is not None else float(meta.get('host_sample_gap_m', 12.0))
        gb = float(cb.get('sample_gap_m', 12.0)) if cb is not None else float(meta.get('branch_sample_gap_m', 12.0))

        sol = None
        if j_kind == 'corridor_bend':
            try:
                f_rad = float(feat['fillet_radius_m']) if 'fillet_radius_m' in names and feat['fillet_radius_m'] is not None else float(meta.get('fillet_radius_m', 15.0))
            except Exception:
                f_rad = float(meta.get('fillet_radius_m', 15.0))
            try:
                b_segs = int(meta.get('bend_segments', feat['arc_segments'] if 'arc_segments' in names and feat['arc_segments'] is not None else 8))
            except Exception:
                b_segs = 8
            sol = solve_corridor_bend(
                pts_a=pts_a,
                width_a_m=wa,
                end_a=end_a,
                pts_b=pts_b,
                width_b_m=wb,
                end_b=end_b,
                fillet_radius_m=max(0.5, f_rad),
                bend_segments=max(1, min(64, b_segs)),
                lead_tangent_m=float(meta['lead_tangent_m']) if meta.get('lead_tangent_m') is not None else None,
                trail_tangent_m=float(meta['trail_tangent_m']) if meta.get('trail_tangent_m') is not None else None,
                sample_gap_a_m=ga,
                sample_gap_b_m=gb,
            )
        else:
            sol = solve_tapered_connector(
                pts_a=pts_a,
                width_a_m=wa,
                end_a=end_a,
                pts_b=pts_b,
                width_b_m=wb,
                end_b=end_b,
                sample_gap_a_m=ga,
                sample_gap_b_m=gb,
            )
        if not sol or len(sol.get('center_pts') or []) < 2:
            continue
        c_pts = list(sol['center_pts'])
        l_pts = list(sol.get('lhs_pts') or [])
        r_pts = list(sol.get('rhs_pts') or [])
        widths = list(sol.get('widths') or [])
        if len(widths) != len(c_pts):
            if len(l_pts) == len(c_pts) and len(r_pts) == len(c_pts):
                widths = [max(0.5, math.hypot(lp[0] - rp[0], lp[1] - rp[1])) for lp, rp in zip(l_pts, r_pts)]
            else:
                st_c = _polyline_vertex_stations(c_pts)
                tot_c = max(1e-6, st_c[-1])
                widths = [wa + (wb - wa) * (sv / tot_c) for sv in st_c]
        avg_w = sum(widths) / max(1, len(widths))
        links.append({
            'kind': 'bend' if j_kind == 'corridor_bend' else 'taper',
            'id': f'conn_{feat.id()}',
            'fid': int(feat.id()),
            'corridor_type': c_type,
            'host_id': ca['id'] if ca is not None else host_id,
            'host_fid': ca['fid'] if ca is not None else host_fid,
            'host_end': end_a,
            'branch_id': cb['id'] if cb is not None else branch_id,
            'branch_fid': cb['fid'] if cb is not None else branch_fid,
            'branch_end': end_b,
            'width_a_m': wa,
            'width_b_m': wb,
            'width_m': avg_w,
            'sample_gap_m': 0.5 * (ga + gb),
            'pts': c_pts,
            'center_pts': c_pts,
            'widths': widths,
            'lhs_pts': l_pts,
            'rhs_pts': r_pts,
            'polygon_ring': list(sol.get('polygon_ring') or []),
        })
    return links


def _extract_resolved_network_features(
    junction_layer,
    corridors: list,
    links: list,
    target_crs,
    type_field: str = 'corridor_type',
    include_laybys: bool = True,
    exclude_fids=None,
) -> tuple:
    """
    Incrementally solve existing authored pair junctions (junction / slip_lane) and
    laybys from junction_layer in topological/fid order using the oriented kerb boundary
    graph so live map tools see exact continuous outer kerb boundaries (including laybys
    and neighbouring junctions) without mutating caller corridor records.
    Returns (solved_junctions, solved_laybys, work_corridors, work_links).
    """
    work_corrs = [
        dict(c, side_openings=[], clip_start=0.0, clip_end=0.0)
        for c in (corridors or [])
    ]
    work_links = [
        dict(lk, side_openings=[])
        for lk in (links or [])
    ]
    if junction_layer is None or not junction_layer.isValid():
        return [], [], work_corrs, work_links

    excl = set(int(x) for x in (exclude_fids or []) if x is not None)
    src_crs = junction_layer.crs()
    xf = (
        QgsCoordinateTransform(src_crs, target_crs, QgsProject.instance())
        if target_crs is not None and target_crs.isValid() and src_crs.isValid() and src_crs != target_crs
        else None
    )

    def _xf_pt(x, y):
        if xf is None:
            return (float(x), float(y))
        try:
            tp = xf.transform(QgsPointXY(float(x), float(y)))
            return (float(tp.x()), float(tp.y()))
        except Exception:
            return (float(x), float(y))

    def _xf_pts(pts):
        if not pts:
            return []
        return [_xf_pt(p[0], p[1]) for p in pts]

    def _sflt(feat, names, fname, default):
        if fname in names:
            v = feat[fname]
            if v is not None and str(v).strip() != '':
                try:
                    return float(v)
                except Exception:
                    pass
        return float(default)

    raw_items = []
    for feat in junction_layer.getFeatures():
        fid = int(feat.id())
        if fid in excl:
            continue
        names = set(feat.fields().names())
        j_kind = str(feat['junction_kind']).strip().lower() if 'junction_kind' in names and feat['junction_kind'] else ''
        meta = parse_anchor_meta(feat['anchor_meta'] if 'anchor_meta' in names else '')
        c_type = (
            str(feat[type_field]).strip().lower()
            if type_field in names and feat[type_field]
            else str(meta.get('corridor_type', 'road')).strip().lower()
        )
        if j_kind == 'layby':
            if not include_laybys:
                continue
            geom = feat.geometry()
            in_pt = None
            if geom and not geom.isEmpty():
                g_copy = QgsGeometry(geom)
                if xf is not None:
                    try:
                        g_copy.transform(xf)
                    except Exception:
                        pass
                try:
                    pg = g_copy.pointOnSurface()
                    if pg and not pg.isNull() and not pg.isEmpty():
                        p0 = pg.asPoint()
                        in_pt = (float(p0.x()), float(p0.y()))
                except Exception:
                    pass
            bs_r = meta.get('bay_start_pt')
            be_r = meta.get('bay_end_pt')
            bside_r = meta.get('bay_side_pt')
            raw_t = max(0.0, _sflt(feat, names, 'taper_length_m', 12.0))
            ts_v = max(0.0, float(meta['taper_start_m'])) if 'taper_start_m' in meta else raw_t
            te_v = max(0.0, float(meta['taper_end_m'])) if 'taper_end_m' in meta else raw_t
            ew_v = max(0.5, _sflt(feat, names, 'extra_width_m', 3.5))
            ws_v = max(0.5, float(meta['width_start_m'])) if 'width_start_m' in meta else ew_v
            we_v = max(0.5, float(meta['width_end_m'])) if 'width_end_m' in meta else ew_v
            raw_items.append({
                'item_kind': 'layby',
                'fid': fid,
                'depends_on_fids': meta.get('depends_on_fids') or [],
                'corridor_type': c_type,
                'kerb_mode': bool(meta.get('kerb_mode', False)),
                'parent_kind': str(meta.get('parent_kind', 'corridor')),
                'parent_id': meta.get('parent_id'),
                'parent_fid': meta.get('parent_fid'),
                'parent_width_m': float(meta.get('parent_width_m', DEFAULT_CORRIDOR_WIDTHS.get(c_type, 12.0))),
                'parent_pts': _xf_pts(meta.get('parent_pts')),
                'parent_kerb_pts': _xf_pts(meta.get('parent_kerb_pts')),
                's_bay_start': float(meta.get('s_bay_start', 0.0)),
                's_bay_end': float(meta.get('s_bay_end', 20.0)),
                'side_sign': float(meta.get('side_sign', 1.0)),
                'bay_start_pt': _xf_pt(bs_r[0], bs_r[1]) if (isinstance(bs_r, (list, tuple)) and len(bs_r) >= 2) else None,
                'bay_end_pt': _xf_pt(be_r[0], be_r[1]) if (isinstance(be_r, (list, tuple)) and len(be_r) >= 2) else None,
                'bay_side_pt': _xf_pt(bside_r[0], bside_r[1]) if (isinstance(bside_r, (list, tuple)) and len(bside_r) >= 2) else None,
                'interior_pt': in_pt,
                'extra_width_m': 0.5 * (ws_v + we_v),
                'width_start_m': ws_v,
                'width_end_m': we_v,
                'taper_start_m': ts_v,
                'taper_end_m': te_v,
            })
        elif meta.get('solver_version') == '4.0' and meta.get('pair_mode') == 'corridor_pair':
            lp_r = meta.get('landing_pt')
            fr = max(0.5, _sflt(feat, names, 'fillet_radius_m', 8.0))
            fl = max(0.5, _sflt(feat, names, 'fillet_left_m', float(meta.get('fillet_left_m', fr))))
            fr_s = max(0.5, _sflt(feat, names, 'fillet_right_m', float(meta.get('fillet_right_m', fr))))
            raw_items.append({
                'item_kind': 'junction',
                'fid': fid,
                'depends_on_fids': meta.get('depends_on_fids') or [],
                'junction_kind': 'slip_lane' if j_kind == 'slip_lane' else 'junction',
                'corridor_type': c_type,
                'host_corridor_type': str(meta.get('host_corridor_type', c_type)).strip().lower(),
                'kerb_mode': bool(meta.get('kerb_mode', False)),
                'host_kind': str(meta.get('host_kind', 'corridor')),
                'host_id': meta.get('host_id') or meta.get('main_id'),
                'host_fid': meta.get('host_fid'),
                'host_width_m': float(meta.get('host_width_m', meta.get('main_width_m', 12.0))),
                'host_pts': _xf_pts(meta.get('host_pts')),
                'branch_id': meta.get('branch_id'),
                'branch_fid': meta.get('branch_fid'),
                'branch_end': str(meta.get('branch_end', 'start')),
                'branch_width_m': float(meta.get('branch_width_m', _sflt(feat, names, 'extra_width_m', 8.0))),
                'branch_sample_gap_m': float(meta.get('branch_sample_gap_m', 12.0)),
                'branch_pts': _xf_pts(meta.get('branch_pts')),
                'landing_station': meta.get('landing_station'),
                'landing_pt': _xf_pt(lp_r[0], lp_r[1]) if (isinstance(lp_r, (list, tuple)) and len(lp_r) >= 2) else None,
                'fillet_left_m': fl,
                'fillet_right_m': fr_s,
            })

    ordered_items = topological_sort_connection_items(raw_items)
    corr_by_id = {c['id']: c for c in work_corrs}
    corr_by_fid = {c['fid']: c for c in work_corrs if c.get('fid') is not None}
    link_by_id = {lk['id']: lk for lk in work_links}
    link_by_fid = {lk['fid']: lk for lk in work_links if lk.get('fid') is not None}

    solved_junctions = []
    solved_laybys = []
    junc_by_id = {}
    junc_by_fid = {}
    layby_by_id = {}
    layby_by_fid = {}

    def _apply_kerb_openings(members_list, s_lo_v, s_hi_v):
        for ov in map_kerb_interval_to_members(members_list, s_lo_v, s_hi_v):
            pk = ov['piece_kind']
            if pk == 'corridor':
                mc = corr_by_id.get(ov['id'])
                if mc is not None:
                    mc['side_openings'].append((ov['local_lo'], ov['local_hi'], ov['side_sign']))
            elif pk in ('bend', 'taper'):
                ml = link_by_id.get(ov['id'])
                if ml is not None:
                    ml['side_openings'].append((ov['local_lo'], ov['local_hi'], ov['side_sign']))
            elif pk == 'junction_lhs':
                mj = junc_by_id.get(ov['id']) or junc_by_fid.get(ov['fid'])
                if mj is not None:
                    mj['lhs_openings'].append((ov['local_lo'], ov['local_hi']))
            elif pk == 'junction_rhs':
                mj = junc_by_id.get(ov['id']) or junc_by_fid.get(ov['fid'])
                if mj is not None:
                    mj['rhs_openings'].append((ov['local_lo'], ov['local_hi']))
            elif pk == 'layby':
                mlb = layby_by_id.get(ov['id']) or layby_by_fid.get(ov['fid'])
                if mlb is not None:
                    mlb['outer_openings'].append((ov['local_lo'], ov['local_hi']))

    for it in ordered_items:
        ct = it['corridor_type']
        if it['item_kind'] == 'layby':
            k_chains = build_kerb_boundary_graph(
                work_corrs,
                work_links,
                solved_junctions,
                laybys=[],
                corridor_type=ct,
                include_laybys=False,
            )
            ref_side = it.get('bay_side_pt') or it.get('interior_pt')
            ref_a = it.get('bay_start_pt')
            ref_b = it.get('bay_end_pt')
            if (ref_a is None or ref_b is None or ref_side is None) and it.get('parent_pts') and len(it['parent_pts']) >= 2:
                p0_pts = it['parent_pts']
                pw = float(it.get('parent_width_m', 12.0))
                sgn = 1.0 if float(it.get('side_sign', 1.0)) >= 0.0 else -1.0
                eax, eay, *_ = _composite_width_and_edge_at_station(p0_pts, it['s_bay_start'], pw, sgn)
                ebx, eby, *_ = _composite_width_and_edge_at_station(p0_pts, it['s_bay_end'], pw, sgn)
                if ref_a is None:
                    ref_a = (eax, eay)
                if ref_b is None:
                    ref_b = (ebx, eby)
                if ref_side is None:
                    emx, emy, _cx, _cy, etx, ety, _hw = _composite_width_and_edge_at_station(
                        p0_pts, 0.5 * (it['s_bay_start'] + it['s_bay_end']), pw, sgn
                    )
                    ref_side = (emx + sgn * (-ety) * 1.5, emy + sgn * etx * 1.5)
            if ref_side is None:
                continue
            k_ch, _pr = select_nearest_kerb_chain_for_point(k_chains, ref_side[0], ref_side[1], corridor_type=ct)
            if not k_ch or len(k_ch.get('edge_pts') or []) < 2:
                continue
            e_pts = k_ch['edge_pts']
            sa = float(project_point_onto_polyline(e_pts, ref_a[0], ref_a[1])['station']) if ref_a is not None else it['s_bay_start']
            sb = float(project_point_onto_polyline(e_pts, ref_b[0], ref_b[1])['station']) if ref_b is not None else it['s_bay_end']
            ts_v, te_v = it['taper_start_m'], it['taper_end_m']
            ws_v, we_v = it['width_start_m'], it['width_end_m']
            if sa > sb:
                sa, sb = sb, sa
                ts_v, te_v = te_v, ts_v
                ws_v, we_v = we_v, ws_v
            lb_sol = build_layby_footprint_on_kerb(
                kerb_chain=k_ch,
                s_bay_start=sa,
                s_bay_end=sb,
                extra_width_m=0.5 * (ws_v + we_v),
                taper_start_m=ts_v,
                taper_end_m=te_v,
                width_start_m=ws_v,
                width_end_m=we_v,
            )
            if not lb_sol or not lb_sol.get('outer_boundary_pts'):
                continue
            _apply_kerb_openings(k_ch['members'], lb_sol['s_taper_start'], lb_sol['s_taper_end'])
            lb_rec = {
                'kind': 'layby',
                'id': f"layby_{it['fid']}",
                'fid': it['fid'],
                'corridor_type': ct,
                'width_m': float(k_ch.get('avg_width_m', it['parent_width_m'])),
                'parent_width_m': float(k_ch.get('avg_width_m', it['parent_width_m'])),
                'pts': list(lb_sol['outer_boundary_pts']),
                'center_pts': list(lb_sol['center_pts']),
                'outer_boundary_pts': list(lb_sol['outer_boundary_pts']),
                'outer_boundary_center_pts': list(lb_sol['outer_boundary_center_pts']),
                'inner_edge': list(lb_sol['inner_edge']),
                'outer_edge': list(lb_sol['outer_edge']),
                'polygon_ring': list(lb_sol['polygon_ring']),
                'outer_openings': [],
            }
            solved_laybys.append(lb_rec)
            layby_by_id[lb_rec['id']] = lb_rec
            layby_by_fid[lb_rec['fid']] = lb_rec

        elif it['item_kind'] == 'junction':
            br_c = corr_by_id.get(it.get('branch_id')) or corr_by_fid.get(it.get('branch_fid'))
            b_pts = br_c['pts'] if br_c is not None else it.get('branch_pts')
            if not b_pts or len(b_pts) < 2:
                continue
            bw = float(br_c['width_m']) if br_c is not None else float(it['branch_width_m'])
            bgap = float(br_c.get('sample_gap_m', 12.0)) if br_c is not None else float(it['branch_sample_gap_m'])
            h_kind = it.get('host_kind', 'corridor')
            h_elem = None
            if h_kind == 'layby':
                h_elem = layby_by_id.get(it.get('host_id')) or layby_by_fid.get(it.get('host_fid'))
            elif h_kind == 'junction':
                h_elem = junc_by_id.get(it.get('host_id')) or junc_by_fid.get(it.get('host_fid'))
            elif h_kind in ('bend', 'taper') or str(it.get('host_id', '')).startswith('conn_'):
                h_elem = link_by_id.get(it.get('host_id')) or link_by_fid.get(it.get('host_fid'))
            if h_elem is None:
                h_elem = corr_by_id.get(it.get('host_id')) or corr_by_fid.get(it.get('host_fid'))
            if h_elem is None:
                h_elem = (
                    link_by_id.get(it.get('host_id'))
                    or layby_by_id.get(it.get('host_id'))
                    or junc_by_id.get(it.get('host_id'))
                )
            host_ct = (
                str(h_elem.get('corridor_type')).strip().lower()
                if (h_elem is not None and h_elem.get('corridor_type'))
                else str(it.get('host_corridor_type', ct)).strip().lower()
            )
            excl_c = {br_c['id']} if br_c is not None else ({it['branch_id']} if it.get('branch_id') else set())
            k_chains = build_kerb_boundary_graph(
                work_corrs,
                work_links,
                solved_junctions,
                solved_laybys,
                corridor_type=host_ct,
                include_laybys=True,
                exclude_corridor_ids=excl_c,
            )
            pref_pt = it.get('landing_pt')
            if pref_pt is None and it.get('landing_station') is not None and it.get('host_pts') and len(it['host_pts']) >= 2:
                lx, ly, _, _ = polyline_point_and_tangent_at_station(it['host_pts'], float(it['landing_station']))
                pref_pt = (lx, ly)
            br_stub = br_c if br_c is not None else {'pts': b_pts}
            k_ch = (
                select_kerb_chain_for_host_and_branch(k_chains, h_elem, br_stub, it['branch_end'], preferred_pt=pref_pt)
                if h_elem is not None
                else (select_nearest_kerb_chain_for_point(k_chains, pref_pt[0], pref_pt[1], corridor_type=host_ct)[0] if pref_pt is not None else {})
            )
            if not k_ch or len(k_ch.get('edge_pts') or []) < 2:
                continue
            land_st = (
                float(project_point_onto_polyline(k_ch['edge_pts'], pref_pt[0], pref_pt[1])['station'])
                if pref_pt is not None
                else None
            )
            j_sol = solve_corridor_pair_junction_on_kerb(
                kerb_chain=k_ch,
                branch_pts=b_pts,
                branch_width_m=bw,
                branch_end=it['branch_end'],
                landing_station=land_st,
                fillet_left_m=it['fillet_left_m'],
                fillet_right_m=it['fillet_right_m'],
                branch_sample_gap_m=bgap,
                junction_kind=it['junction_kind'],
            )
            if not j_sol or not j_sol.get('polygon_ring'):
                continue
            # Preserve closed road kerb boundary for cross-type junctions (e.g. footpath onto road)
            if host_ct == ct:
                _apply_kerb_openings(k_ch['members'], j_sol['host_s_lo'], j_sol['host_s_hi'])
            if br_c is not None:
                req_clip = max(0.0, float(j_sol.get('branch_clip_dist', 0.0)))
                b_tot = polyline_length(br_c['pts'])
                if req_clip > 1e-3 and req_clip < b_tot - 0.5:
                    if it['branch_end'] == 'start':
                        br_c['clip_start'] = max(float(br_c.get('clip_start', 0.0)), req_clip)
                    else:
                        br_c['clip_end'] = max(float(br_c.get('clip_end', 0.0)), req_clip)
            j_rec = {
                'kind': 'junction',
                'id': f"junc_{it['fid']}",
                'fid': it['fid'],
                'corridor_type': ct,
                'branch_id': br_c['id'] if br_c is not None else it.get('branch_id'),
                'branch_width_m': bw,
                'width_m': bw,
                'pts': list(j_sol['center_pts']),
                'center_pts': list(j_sol['center_pts']),
                'lhs_pts': list(j_sol['lhs_pts']),
                'rhs_pts': list(j_sol['rhs_pts']),
                'polygon_ring': list(j_sol['polygon_ring']),
                'lhs_openings': [],
                'rhs_openings': [],
            }
            solved_junctions.append(j_rec)
            junc_by_id[j_rec['id']] = j_rec
            junc_by_fid[j_rec['fid']] = j_rec

    return solved_junctions, solved_laybys, work_corrs, work_links


class TerraMeshRoundaboutTool(QgsMapTool):
    """
    Interactive Roundabout Jig with dedicated drag handles and strict Commit-only closing:
      1. Left-click map to place the roundabout center and enter Jig mode (moving the mouse
         does NOT scale the roundabout unless dragging a handle).
      2. Drag interactive handles on the jig:
           - Cyan Center handle      -> reposition the roundabout center
           - Green Outer-Rim handle  -> drag Outer Radius (or grab anywhere along outer rim)
           - Pink Inner-Rim handle   -> drag Carriageway Width / inner island edge
      3. Two-way live sync with the Attributes Palette (Outer Radius & Carriageway Width).
      4. Finalizes strictly via the dock Commit / Save button (clicks/double-clicks never commit).
    """

    stateChanged = pyqtSignal()
    radiusDragged = pyqtSignal(float)
    widthDragged = pyqtSignal(float)
    cancelRequested = pyqtSignal()
    toolDeactivated = pyqtSignal()

    def __init__(self, canvas):
        super().__init__(canvas)
        self.canvas = canvas
        self.setCursor(_CROSS_CURSOR)
        self._layer = None
        self._corridor_type = 'road'
        self._outer_radius_m = 18.0
        self._carriageway_width_m = 8.0
        self._arc_segments = 24
        self._center_pt = None
        self._hover_pt = None
        self._phase = 'awaiting_center'
        self._outer_handle_ang = 0.0
        self._width_handle_ang = math.pi
        self._dragging_handle = None
        self._is_active = False

        self._ring_rb = QgsRubberBand(canvas, _POLY_GEOM)
        self._ring_rb.setWidth(2)
        self._spokes_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._spokes_rb.setWidth(1)

        self._guide_outer_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._guide_outer_rb.setWidth(2)
        self._guide_outer_rb.setColor(QColor('#10B981'))

        self._guide_width_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._guide_width_rb.setWidth(2)
        self._guide_width_rb.setColor(QColor('#EC4899'))

        self._center_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._center_rb.setIconSize(11)
        self._center_rb.setColor(QColor('#38BDF8'))

        self._outer_handle_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._outer_handle_rb.setIconSize(13)
        self._outer_handle_rb.setColor(QColor('#10B981'))

        self._width_handle_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._width_handle_rb.setIconSize(13)
        self._width_handle_rb.setColor(QColor('#EC4899'))

        self._apply_colors()

    def configure(self, layer, corridor_type='road', outer_radius_m=18.0, carriageway_width_m=8.0, arc_segments=24):
        self._layer = layer
        self._corridor_type = corridor_type or 'road'
        self._outer_radius_m = max(4.0, min(200.0, float(outer_radius_m)))
        self._carriageway_width_m = max(2.0, min(max(2.0, self._outer_radius_m - 1.5), float(carriageway_width_m)))
        self._arc_segments = max(12, int(arc_segments))
        self._center_pt = None
        self._hover_pt = None
        self._phase = 'awaiting_center'
        self._outer_handle_ang = 0.0
        self._width_handle_ang = math.pi
        self._dragging_handle = None
        self.setCursor(_CROSS_CURSOR)
        self._apply_colors()
        self._clear_rubberbands()
        self.stateChanged.emit()

    def load_existing_for_edit(
        self,
        layer,
        cx: float,
        cy: float,
        outer_radius_m: float,
        carriageway_width_m: float,
        corridor_type: str = 'road',
        arc_segments: int = 24,
    ) -> bool:
        self._layer = layer
        self._corridor_type = corridor_type or 'road'
        self._outer_radius_m = max(4.0, min(200.0, float(outer_radius_m)))
        self._carriageway_width_m = max(2.0, min(max(2.0, self._outer_radius_m - 1.5), float(carriageway_width_m)))
        self._arc_segments = max(12, int(arc_segments))
        self._center_pt = QgsPointXY(float(cx), float(cy))
        self._hover_pt = None
        self._phase = 'sculpting'
        self._outer_handle_ang = 0.0
        self._width_handle_ang = math.pi
        self._dragging_handle = None
        self.setCursor(_CROSS_CURSOR)
        self._apply_colors()
        self._refresh_rubberbands()
        return True

    def update_live_style(self, corridor_type=None, outer_radius_m=None, carriageway_width_m=None, arc_segments=None):
        if corridor_type is not None:
            self._corridor_type = corridor_type
        if outer_radius_m is not None:
            self._outer_radius_m = max(4.0, min(200.0, float(outer_radius_m)))
        if carriageway_width_m is not None:
            self._carriageway_width_m = max(2.0, min(max(2.0, self._outer_radius_m - 1.5), float(carriageway_width_m)))
        else:
            self._carriageway_width_m = max(2.0, min(max(2.0, self._outer_radius_m - 1.5), self._carriageway_width_m))
        if arc_segments is not None:
            self._arc_segments = max(12, int(arc_segments))
        self._apply_colors()
        self._refresh_rubberbands()

    def phase(self) -> str:
        return self._phase

    def current_outer_radius(self) -> float:
        return float(self._outer_radius_m)

    def current_width(self) -> float:
        return float(self._carriageway_width_m)

    def current_inner_radius(self) -> float:
        return max(1.5, float(self._outer_radius_m) - float(self._carriageway_width_m))

    def _apply_colors(self):
        fill_hex, accent_hex = _STYLE_BY_KEY.get(self._corridor_type, ('#475569', '#F59E0B'))
        fc = QColor(fill_hex)
        fc.setAlpha(125)
        sc = QColor(accent_hex)
        sc.setAlpha(235)
        sp = QColor(accent_hex)
        sp.setAlpha(135)
        self._ring_rb.setFillColor(fc)
        self._ring_rb.setStrokeColor(sc)
        self._spokes_rb.setColor(sp)

    def _clear_rubberbands(self):
        self._ring_rb.reset(_POLY_GEOM)
        self._spokes_rb.reset(_LINE_GEOM)
        self._guide_outer_rb.reset(_LINE_GEOM)
        self._guide_width_rb.reset(_LINE_GEOM)
        self._center_rb.reset(_POINT_GEOM)
        self._outer_handle_rb.reset(_POINT_GEOM)
        self._width_handle_rb.reset(_POINT_GEOM)

    def cleanup(self):
        self._clear_rubberbands()
        for rb in (
            self._ring_rb,
            self._spokes_rb,
            self._guide_outer_rb,
            self._guide_width_rb,
            self._center_rb,
            self._outer_handle_rb,
            self._width_handle_rb,
        ):
            try:
                self.canvas.scene().removeItem(rb)
            except Exception:
                pass

    def _to_layer_pt(self, event) -> QgsPointXY:
        pt = self.toMapCoordinates(event.pos())
        if self._layer is not None:
            c_crs = self.canvas.mapSettings().destinationCrs()
            l_crs = self._layer.crs()
            if c_crs.isValid() and l_crs.isValid() and c_crs != l_crs:
                try:
                    return QgsCoordinateTransform(c_crs, l_crs, QgsProject.instance()).transform(pt)
                except Exception:
                    pass
        return pt

    def _layer_pt_to_canvas(self, x: float, y: float) -> QgsPointXY:
        pt = QgsPointXY(float(x), float(y))
        if self._layer is not None:
            c_crs = self.canvas.mapSettings().destinationCrs()
            l_crs = self._layer.crs()
            if c_crs.isValid() and l_crs.isValid() and c_crs != l_crs:
                try:
                    return QgsCoordinateTransform(l_crs, c_crs, QgsProject.instance()).transform(pt)
                except Exception:
                    pass
        return pt

    def _geom_to_canvas(self, geom: QgsGeometry) -> QgsGeometry:
        if self._layer is not None and geom and not geom.isEmpty():
            c_crs = self.canvas.mapSettings().destinationCrs()
            l_crs = self._layer.crs()
            if c_crs.isValid() and l_crs.isValid() and c_crs != l_crs:
                g = QgsGeometry(geom)
                try:
                    g.transform(QgsCoordinateTransform(l_crs, c_crs, QgsProject.instance()))
                    return g
                except Exception:
                    pass
        return geom

    def can_commit(self) -> bool:
        return self._phase == 'sculpting' and self._center_pt is not None

    def reset_state(self):
        self._center_pt = None
        self._hover_pt = None
        self._phase = 'awaiting_center'
        self._dragging_handle = None
        self._outer_handle_ang = 0.0
        self._width_handle_ang = math.pi
        self.setCursor(_CROSS_CURSOR)
        self._clear_rubberbands()
        self.stateChanged.emit()

    def build_layer_geometry_and_meta(self) -> tuple:
        if not self.can_commit():
            return None, {}
        cx, cy = self._center_pt.x(), self._center_pt.y()
        rb = build_roundabout_rings(cx, cy, self._outer_radius_m, self._carriageway_width_m, self._arc_segments)
        poly = QgsGeometry.fromPolygonXY([_ring_to_qgs_pts(rb['outer_ring']), _ring_to_qgs_pts(rb['inner_ring'])])
        meta = {
            'auto_generated': False,
            'cx': cx,
            'cy': cy,
            'outer_radius_m': rb['outer_radius_m'],
            'inner_radius_m': rb['inner_radius_m'],
            'carriageway_width_m': rb['carriageway_width_m'],
        }
        return poly, meta

    def _handle_positions(self):
        if self._center_pt is None:
            return None, None, None
        cx, cy = self._center_pt.x(), self._center_pt.y()
        r_out = self._outer_radius_m
        r_in = self.current_inner_radius()
        p_out = (cx + r_out * math.cos(self._outer_handle_ang), cy + r_out * math.sin(self._outer_handle_ang))
        p_in = (cx + r_in * math.cos(self._width_handle_ang), cy + r_in * math.sin(self._width_handle_ang))
        return (cx, cy), p_out, p_in

    def _hit_test_handle(self, event):
        if self._phase != 'sculpting' or self._center_pt is None:
            return None
        ev_pos = event.pos()
        m2p = self.canvas.getCoordinateTransform()
        p_ctr, p_out, p_in = self._handle_positions()

        def _px_dist(xy):
            scr = m2p.transform(self._layer_pt_to_canvas(xy[0], xy[1]))
            return math.hypot(scr.x() - ev_pos.x(), scr.y() - ev_pos.y())

        # Direct handle hit-test first (18 px radius for effortless grabbing)
        dc = _px_dist(p_ctr)
        do = _px_dist(p_out)
        dw = _px_dist(p_in)
        best = min((dc, 'center'), (do, 'outer'), (dw, 'width'), key=lambda item: item[0])
        if best[0] <= 18.0:
            return best[1]

        # Also allow grabbing anywhere along the outer or inner rim within 10 px
        pt = self._to_layer_pt(event)
        d_rad = math.hypot(pt.x() - p_ctr[0], pt.y() - p_ctr[1])
        mupp = max(1e-6, self.canvas.mapUnitsPerPixel())
        rim_tol = 10.0 * mupp
        r_out = self._outer_radius_m
        r_in = self.current_inner_radius()
        err_out = abs(d_rad - r_out)
        err_in = abs(d_rad - r_in)
        if err_out <= rim_tol and err_out <= err_in:
            return 'outer'
        if err_in <= rim_tol:
            return 'width'
        return None

    def _refresh_rubberbands(self):
        self._clear_rubberbands()
        ref = self._center_pt if self._phase == 'sculpting' else self._hover_pt
        if ref is None:
            return
        cx, cy = ref.x(), ref.y()
        rb = build_roundabout_rings(cx, cy, self._outer_radius_m, self._carriageway_width_m, self._arc_segments)
        poly = QgsGeometry.fromPolygonXY([_ring_to_qgs_pts(rb['outer_ring']), _ring_to_qgs_pts(rb['inner_ring'])])
        self._ring_rb.setToGeometry(self._geom_to_canvas(poly), None)
        spokes_g = QgsGeometry.fromMultiPolylineXY([[QgsPointXY(a[0], a[1]), QgsPointXY(b[0], b[1])] for a, b in rb['spokes']])
        self._spokes_rb.setToGeometry(self._geom_to_canvas(spokes_g), None)
        self._center_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPointXY(ref)), None)

        if self._phase == 'sculpting' and self._center_pt is not None:
            p_ctr, p_out, p_in = self._handle_positions()
            r_out = rb['outer_radius_m']
            p_w_outer = (
                cx + r_out * math.cos(self._width_handle_ang),
                cy + r_out * math.sin(self._width_handle_ang),
            )
            self._guide_outer_rb.setToGeometry(
                self._geom_to_canvas(QgsGeometry.fromPolylineXY([QgsPointXY(*p_ctr), QgsPointXY(*p_out)])),
                None,
            )
            self._guide_width_rb.setToGeometry(
                self._geom_to_canvas(QgsGeometry.fromPolylineXY([QgsPointXY(*p_w_outer), QgsPointXY(*p_in)])),
                None,
            )
            self._outer_handle_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPointXY(QgsPointXY(*p_out))), None)
            self._width_handle_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPointXY(QgsPointXY(*p_in))), None)

    def activate(self):
        super().activate()
        self._is_active = True

    def deactivate(self):
        was = self._is_active
        self._is_active = False
        self._dragging_handle = None
        self._clear_rubberbands()
        super().deactivate()
        if was:
            self.toolDeactivated.emit()

    def canvasPressEvent(self, event):
        if event.button() != _LEFT_BTN:
            return
        pt = self._to_layer_pt(event)
        if self._phase == 'awaiting_center':
            self._center_pt = pt
            self._phase = 'sculpting'
            self._dragging_handle = None
            self._refresh_rubberbands()
            self.stateChanged.emit()
            return
        if self._phase == 'sculpting':
            hit = self._hit_test_handle(event)
            if hit is not None:
                self._dragging_handle = hit
                if hit == 'outer':
                    self._outer_handle_ang = math.atan2(pt.y() - self._center_pt.y(), pt.x() - self._center_pt.x())
                elif hit == 'width':
                    self._width_handle_ang = math.atan2(pt.y() - self._center_pt.y(), pt.x() - self._center_pt.x())
                self.setCursor(_SIZE_ALL_CURSOR if hit == 'center' else _CLOSED_HAND_CURSOR)

    def canvasMoveEvent(self, event):
        pt = self._to_layer_pt(event)
        self._hover_pt = pt
        if self._phase == 'awaiting_center':
            self._refresh_rubberbands()
            return

        if self._dragging_handle is None:
            hit = self._hit_test_handle(event)
            if hit == 'center':
                self.setCursor(_SIZE_ALL_CURSOR)
            elif hit in ('outer', 'width'):
                self.setCursor(_OPEN_HAND_CURSOR)
            else:
                self.setCursor(_CROSS_CURSOR)
            return

        if self._dragging_handle == 'center':
            self._center_pt = pt
            self._refresh_rubberbands()
            return

        dx = pt.x() - self._center_pt.x()
        dy = pt.y() - self._center_pt.y()
        dist = math.hypot(dx, dy)
        ang = math.atan2(dy, dx) if dist > 1e-6 else 0.0

        if self._dragging_handle == 'outer':
            self._outer_handle_ang = ang
            new_r = round(max(4.0, min(200.0, dist)), 1)
            self._outer_radius_m = new_r
            max_w = max(2.0, round(new_r - 1.5, 1))
            if self._carriageway_width_m > max_w:
                self._carriageway_width_m = max_w
                self.widthDragged.emit(self._carriageway_width_m)
            self.radiusDragged.emit(self._outer_radius_m)
            self._refresh_rubberbands()
        elif self._dragging_handle == 'width':
            self._width_handle_ang = ang
            r_in = max(1.5, min(self._outer_radius_m - 2.0, dist))
            new_w = round(max(2.0, min(60.0, self._outer_radius_m - r_in)), 1)
            self._carriageway_width_m = new_w
            self.widthDragged.emit(self._carriageway_width_m)
            self._refresh_rubberbands()

    def canvasReleaseEvent(self, event):
        # Strictly ends handle dragging — NEVER auto-commits! Requires Commit / Save button.
        if self._dragging_handle is not None:
            self._dragging_handle = None
            self.setCursor(_CROSS_CURSOR)
            self._refresh_rubberbands()
            self.stateChanged.emit()

    def canvasDoubleClickEvent(self, event):
        # Strictly disabled — roundabouts finalize ONLY via the dock Commit / Save button!
        pass

    def keyPressEvent(self, event):
        if event.key() == _KEY_ESC:
            self.cancelRequested.emit()


class TerraMeshLaybyTool(QgsMapTool):
    """
    Interactive Parent-Snapping Layby / Passing Bay Jig with 7 live drag handles:
      1. Click 1 & Click 2 along either side of an existing corridor / bend / taper / junction kerb
         to establish the main layby span and enter live Sculpting mode.
      2. Drag any of the 7 interactive handles (both on new placement & when editing existing laybys):
           - Green Circle  (●) : Start of main layby along parent alignment
           - Pink Circle   (●) : End of main layby along parent alignment
           - Lime Diamond  (◆) : Start taper length along road edge (drag near 0 m -> square cap end)
           - Rose Diamond  (◆) : End taper length along road edge (drag near 0 m -> square cap end)
           - Sky Box       (■) : Independent Start main layby width outward from road edge
           - Violet Box    (■) : Independent End main layby width outward from road edge
           - Teal Box      (■) : Centre main layby width (shifts BOTH start & end widths together!)
      3. Two-way live sync with the Attributes Palette; commit via Commit / Save button, Enter, or Right-Click.
    """

    stateChanged = pyqtSignal()
    paramsDragged = pyqtSignal(float, float, float, float, float, float)
    commitRequested = pyqtSignal()
    cancelRequested = pyqtSignal()
    toolDeactivated = pyqtSignal()

    def __init__(self, canvas):
        super().__init__(canvas)
        self.canvas = canvas
        self.setCursor(_CROSS_CURSOR)
        self._layer = None
        self._corridors = []
        self._links = []
        self._pair_junctions = []
        self._kerb_chains = []
        self._kerb_chain = None
        self._editing_fid = None
        self._parent = None
        self._parent_chain = None
        self._s_start = None
        self._s_end = None
        self._side_sign = 1.0
        self._extra_width_m = 3.5
        self._width_start_m = 3.5
        self._width_end_m = 3.5
        self._drag_center_width_start = None
        self._taper_start_m = 12.0
        self._taper_end_m = 12.0
        self._corridor_type = 'road'
        self._phase = 'awaiting_start'  # 'awaiting_start' | 'awaiting_end' | 'sculpting'
        self._dragging_handle = None
        self._edit_mode = False
        self._is_active = False

        self._host_hl_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._host_hl_rb.setWidth(3)
        self._host_hl_rb.setColor(QColor('#F59E0B'))

        self._bay_rb = QgsRubberBand(canvas, _POLY_GEOM)
        self._bay_rb.setWidth(2)

        self._guide_ts_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._guide_ts_rb.setWidth(2)
        self._guide_ts_rb.setColor(QColor('#84CC16'))

        self._guide_te_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._guide_te_rb.setWidth(2)
        self._guide_te_rb.setColor(QColor('#FB7185'))

        self._guide_w_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._guide_w_rb.setWidth(2)
        self._guide_w_rb.setColor(QColor('#14B8A6'))

        self._guide_ws_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._guide_ws_rb.setWidth(2)
        self._guide_ws_rb.setColor(QColor('#0EA5E9'))

        self._guide_we_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._guide_we_rb.setWidth(2)
        self._guide_we_rb.setColor(QColor('#A855F7'))

        def _apply_icon(rb, *icon_names):
            icon_enum = getattr(QgsRubberBand, 'IconType', QgsRubberBand)
            for icon_name in icon_names:
                ico = getattr(icon_enum, icon_name, None)
                if ico is not None:
                    try:
                        rb.setIcon(ico)
                        return icon_name
                    except Exception:
                        pass
            return ''

        def _style_bold_grip(rb, fill_hex: str, size_px: int, *icon_names: str):
            used = _apply_icon(rb, *icon_names)
            rb.setIconSize(size_px)
            if used in ('ICON_FULL_BOX', 'ICON_FULL_DIAMOND'):
                rb.setWidth(3)
                try:
                    rb.setFillColor(QColor(fill_hex))
                    rb.setStrokeColor(QColor('#FFFFFF'))
                except Exception:
                    rb.setColor(QColor(fill_hex))
            else:
                rb.setWidth(4)
                rb.setColor(QColor(fill_hex))

        # Main bay start/end station handles (midway across start/end transverse edge)
        self._handle_start_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._handle_start_rb.setIconSize(14)
        self._handle_start_rb.setWidth(3)
        self._handle_start_rb.setColor(QColor('#10B981'))
        _apply_icon(self._handle_start_rb, 'ICON_CIRCLE')

        self._handle_end_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._handle_end_rb.setIconSize(14)
        self._handle_end_rb.setWidth(3)
        self._handle_end_rb.setColor(QColor('#EC4899'))
        _apply_icon(self._handle_end_rb, 'ICON_CIRCLE')

        # Taper length diamond handles (Lime = Start Taper, Rose = End Taper)
        self._handle_ts_rb = QgsRubberBand(canvas, _POINT_GEOM)
        _style_bold_grip(self._handle_ts_rb, '#84CC16', 15, 'ICON_FULL_DIAMOND', 'ICON_DIAMOND')

        self._handle_te_rb = QgsRubberBand(canvas, _POINT_GEOM)
        _style_bold_grip(self._handle_te_rb, '#FB7185', 15, 'ICON_FULL_DIAMOND', 'ICON_DIAMOND')

        # Layby width box handles (Sky = Start Width, Violet = End Width, Teal = Centre Width acting on both)
        self._handle_ws_rb = QgsRubberBand(canvas, _POINT_GEOM)
        _style_bold_grip(self._handle_ws_rb, '#0EA5E9', 15, 'ICON_FULL_BOX', 'ICON_BOX')

        self._handle_we_rb = QgsRubberBand(canvas, _POINT_GEOM)
        _style_bold_grip(self._handle_we_rb, '#A855F7', 15, 'ICON_FULL_BOX', 'ICON_BOX')

        self._handle_w_rb = QgsRubberBand(canvas, _POINT_GEOM)
        _style_bold_grip(self._handle_w_rb, '#14B8A6', 15, 'ICON_FULL_BOX', 'ICON_BOX')

        self._apply_colors()

    def _rebuild_network_kerbs(self, layer, corridor_layer, type_field, width_field, exclude_fids=None):
        target_crs = layer.crs() if layer is not None else self.canvas.mapSettings().destinationCrs()
        self._corridors = _extract_corridor_records(
            corridor_layer,
            target_crs,
            type_field=type_field,
            width_field=width_field,
        )
        self._links = _extract_connector_link_records(
            layer,
            self._corridors,
            target_crs,
            type_field=type_field,
        )
        p_juncs, _p_lbs, net_corrs, net_links = _extract_resolved_network_features(
            layer,
            self._corridors,
            self._links,
            target_crs,
            type_field=type_field,
            include_laybys=False,
            exclude_fids=exclude_fids,
        )
        self._pair_junctions = p_juncs
        self._kerb_chains = build_kerb_boundary_graph(
            net_corrs,
            net_links,
            p_juncs,
            laybys=[],
            include_laybys=False,
        )

    def configure(
        self,
        layer,
        corridor_layer,
        type_field='corridor_type',
        width_field='width_m',
        extra_width_m=3.5,
        taper_length_m=12.0,
        taper_start_m=None,
        taper_end_m=None,
        width_start_m=None,
        width_end_m=None,
    ):
        self._layer = layer
        self._editing_fid = None
        self._rebuild_network_kerbs(layer, corridor_layer, type_field, width_field, exclude_fids=None)
        self._parent = None
        self._parent_chain = None
        self._kerb_chain = None
        self._s_start = None
        self._s_end = None
        self._side_sign = 1.0
        ws = max(0.5, min(40.0, float(width_start_m if width_start_m is not None else extra_width_m)))
        we = max(0.5, min(40.0, float(width_end_m if width_end_m is not None else extra_width_m)))
        self._width_start_m = round(ws, 1)
        self._width_end_m = round(we, 1)
        self._extra_width_m = round(0.5 * (self._width_start_m + self._width_end_m), 1)
        self._drag_center_width_start = None
        ts = float(taper_start_m) if taper_start_m is not None else float(taper_length_m)
        te = float(taper_end_m) if taper_end_m is not None else float(taper_length_m)
        self._taper_start_m = 0.0 if ts < 0.25 else max(0.0, ts)
        self._taper_end_m = 0.0 if te < 0.25 else max(0.0, te)
        self._phase = 'awaiting_start'
        self._dragging_handle = None
        self._edit_mode = False
        self.setCursor(_CROSS_CURSOR)
        self._apply_colors()
        self._clear_rubberbands()
        self.stateChanged.emit()

    def load_existing_for_edit(
        self,
        layer,
        corridor_layer,
        meta: dict,
        type_field='corridor_type',
        width_field='width_m',
        extra_width_m=3.5,
        taper_length_m=12.0,
        taper_start_m=None,
        taper_end_m=None,
        width_start_m=None,
        width_end_m=None,
        corridor_type='road',
        interior_pt=None,
        editing_fid=None,
    ) -> bool:
        self._layer = layer
        self._editing_fid = int(editing_fid) if editing_fid is not None else None
        excl_fids = {self._editing_fid} if self._editing_fid is not None else None
        self._rebuild_network_kerbs(layer, corridor_layer, type_field, width_field, exclude_fids=excl_fids)
        meta = dict(meta or {})
        self._corridor_type = str(corridor_type or 'road').strip().lower()
        ws = float(width_start_m) if width_start_m is not None else float(meta.get('width_start_m', extra_width_m))
        we = float(width_end_m) if width_end_m is not None else float(meta.get('width_end_m', extra_width_m))
        self._width_start_m = round(max(0.5, min(40.0, ws)), 1)
        self._width_end_m = round(max(0.5, min(40.0, we)), 1)
        self._extra_width_m = round(0.5 * (self._width_start_m + self._width_end_m), 1)
        self._drag_center_width_start = None
        ts = float(taper_start_m) if taper_start_m is not None else float(meta.get('taper_start_m', taper_length_m))
        te = float(taper_end_m) if taper_end_m is not None else float(meta.get('taper_end_m', taper_length_m))
        self._taper_start_m = 0.0 if ts < 0.25 else max(0.0, ts)
        self._taper_end_m = 0.0 if te < 0.25 else max(0.0, te)

        # Primary v4.6/v4.7 path: resolve directly onto live continuous kerb boundary chain (wraps around junctions!)
        ref_a = meta.get('bay_start_pt')
        ref_b = meta.get('bay_end_pt')
        ref_side = meta.get('bay_side_pt') or interior_pt
        orig_pts = meta.get('parent_pts')
        if (ref_a is None or ref_b is None or ref_side is None) and orig_pts and len(orig_pts) >= 2:
            pw = float(meta.get('parent_width_m', 12.0))
            sgn = 1.0 if float(meta.get('side_sign', 1.0)) >= 0.0 else -1.0
            s0_m = float(meta.get('s_bay_start', 0.0))
            s1_m = float(meta.get('s_bay_end', 20.0))
            eax, eay, *_ = _composite_width_and_edge_at_station(orig_pts, s0_m, pw, sgn)
            ebx, eby, *_ = _composite_width_and_edge_at_station(orig_pts, s1_m, pw, sgn)
            if ref_a is None:
                ref_a = (eax, eay)
            if ref_b is None:
                ref_b = (ebx, eby)
            if ref_side is None:
                emx, emy, _cx, _cy, etx, ety, _hw = _composite_width_and_edge_at_station(
                    orig_pts, 0.5 * (s0_m + s1_m), pw, sgn
                )
                ref_side = (emx + sgn * (-ety) * 1.5, emy + sgn * etx * 1.5)

        if self._kerb_chains and ref_side is not None:
            k_ch, _pr_s = select_nearest_kerb_chain_for_point(
                self._kerb_chains,
                float(ref_side[0]),
                float(ref_side[1]),
                corridor_type=self._corridor_type,
            )
            if k_ch and len(k_ch.get('edge_pts') or []) >= 2:
                e_pts = k_ch['edge_pts']
                tot_k = polyline_length(e_pts)
                if ref_a is not None and ref_b is not None:
                    sa = float(project_point_onto_polyline(e_pts, float(ref_a[0]), float(ref_a[1]))['station'])
                    sb = float(project_point_onto_polyline(e_pts, float(ref_b[0]), float(ref_b[1]))['station'])
                else:
                    sa = max(0.0, min(tot_k, float(meta.get('s_bay_start', 0.0))))
                    sb = max(0.0, min(tot_k, float(meta.get('s_bay_end', 20.0))))
                if sa > sb:
                    sa, sb = sb, sa
                    self._taper_start_m, self._taper_end_m = self._taper_end_m, self._taper_start_m
                    self._width_start_m, self._width_end_m = self._width_end_m, self._width_start_m
                self._kerb_chain = k_ch
                self._parent_chain = None
                self._parent = self._parent_stub_for_kerb_chain(k_ch, 0.5 * (sa + sb))
                self._s_start = sa
                self._s_end = sb
                self._side_sign = 1.0
                self._phase = 'sculpting'
                self._dragging_handle = None
                self._edit_mode = True
                self.setCursor(_CROSS_CURSOR)
                self._apply_colors()
                self._refresh_rubberbands()
                return True

        # Fallback: saved kerb points or legacy single/composite parent chain
        if meta.get('kerb_mode') and meta.get('parent_kerb_pts') and len(meta['parent_kerb_pts']) >= 2:
            k_pts = [tuple(p) for p in meta['parent_kerb_pts']]
            kc_pts = [tuple(p) for p in (meta.get('parent_kerb_center_pts') or k_pts)]
            k_ch = {
                'edge_pts': k_pts,
                'center_pts': kc_pts,
                'widths': [float(meta.get('parent_width_m', 12.0))] * len(k_pts),
                'total_len': polyline_length(k_pts),
                'avg_width_m': float(meta.get('parent_width_m', 12.0)),
                'members': meta.get('parent_chain_members') or [],
                'is_closed': False,
                'corridor_type': self._corridor_type,
            }
            self._kerb_chain = k_ch
            self._parent_chain = None
            self._parent = {
                'kind': str(meta.get('parent_kind', 'corridor')),
                'id': meta.get('parent_id', 'saved_parent'),
                'fid': meta.get('parent_fid', -1),
                'corridor_type': self._corridor_type,
                'width_m': float(meta.get('parent_width_m', 12.0)),
                'pts': kc_pts,
            }
            self._s_start = float(meta.get('s_bay_start', 0.0))
            self._s_end = float(meta.get('s_bay_end', 20.0))
            self._side_sign = 1.0
            self._phase = 'sculpting'
            self._dragging_handle = None
            self._edit_mode = True
            self.setCursor(_CROSS_CURSOR)
            self._apply_colors()
            self._refresh_rubberbands()
            return True

        p_seed = None
        p_kind = str(meta.get('parent_kind', 'corridor'))
        pid = meta.get('parent_id')
        pfid = meta.get('parent_fid')
        if p_kind in ('bend', 'taper') or str(pid or '').startswith('conn_'):
            p_seed = next((lk for lk in self._links if lk['id'] == pid or (pfid is not None and lk['fid'] == pfid)), None)
        if p_seed is None:
            p_seed = next((c for c in self._corridors if c['id'] == pid or (pfid is not None and c['fid'] == pfid)), None)
        if p_seed is None and orig_pts and len(orig_pts) >= 2:
            p_seed = {
                'kind': p_kind,
                'id': pid or 'saved_parent',
                'fid': pfid if pfid is not None else -1,
                'corridor_type': self._corridor_type,
                'width_m': float(meta.get('parent_width_m', 12.0)),
                'pts': [tuple(p) for p in orig_pts],
                'center_pts': [tuple(p) for p in orig_pts],
                'widths': meta.get('parent_widths'),
                'lhs_pts': [tuple(p) for p in meta['parent_lhs_pts']] if meta.get('parent_lhs_pts') else None,
                'rhs_pts': [tuple(p) for p in meta['parent_rhs_pts']] if meta.get('parent_rhs_pts') else None,
            }
        if p_seed is None:
            return False

        self._kerb_chain = None
        self._parent = p_seed
        chain = (
            build_composite_host_chain(p_seed, self._corridors, self._links)
            if p_seed.get('id') != 'saved_parent'
            else None
        )
        self._parent_chain = chain if chain and len(chain.get('center_pts') or []) >= 2 else None
        p_pts = self._active_parent_pts()
        if len(p_pts) < 2:
            return False

        tot = polyline_length(p_pts)
        sa = max(0.0, min(tot, float(meta.get('s_bay_start', 0.0))))
        sb = max(0.0, min(tot, float(meta.get('s_bay_end', 20.0))))
        if sa > sb:
            sa, sb = sb, sa
            self._taper_start_m, self._taper_end_m = self._taper_end_m, self._taper_start_m
            self._width_start_m, self._width_end_m = self._width_end_m, self._width_start_m
        self._s_start = sa
        self._s_end = sb
        self._side_sign = 1.0 if float(meta.get('side_sign', 1.0)) >= 0.0 else -1.0
        self._phase = 'sculpting'
        self._dragging_handle = None
        self._edit_mode = True
        self.setCursor(_CROSS_CURSOR)
        self._apply_colors()
        self._refresh_rubberbands()
        return True

    def _parent_stub_for_kerb_chain(self, k_ch: dict, station: float) -> dict:
        members = k_ch.get('members') or []
        chosen = None
        for m in members:
            if float(m['s_start']) - 1e-3 <= float(station) <= float(m['s_end']) + 1e-3:
                chosen = m
                break
        if chosen is None and members:
            chosen = members[0]
        if chosen is not None:
            pk = str(chosen.get('piece_kind', 'corridor'))
            norm_k = 'junction' if pk in ('junction_lhs', 'junction_rhs') else pk
            return {
                'kind': norm_k,
                'id': chosen.get('id', 'kerb_0'),
                'fid': chosen.get('fid', -1),
                'corridor_type': k_ch.get('corridor_type', 'road'),
                'width_m': float(k_ch.get('avg_width_m', 12.0)),
                'pts': list(k_ch.get('center_pts') or []),
            }
        return {
            'kind': 'corridor',
            'id': 'kerb_0',
            'fid': -1,
            'corridor_type': k_ch.get('corridor_type', 'road'),
            'width_m': float(k_ch.get('avg_width_m', 12.0)),
            'pts': list(k_ch.get('center_pts') or []),
        }

    def update_live_style(
        self,
        extra_width_m=None,
        taper_length_m=None,
        taper_start_m=None,
        taper_end_m=None,
        width_start_m=None,
        width_end_m=None,
    ):
        if width_start_m is not None or width_end_m is not None:
            if width_start_m is not None:
                self._width_start_m = round(max(0.5, min(40.0, float(width_start_m))), 1)
            if width_end_m is not None:
                self._width_end_m = round(max(0.5, min(40.0, float(width_end_m))), 1)
            self._extra_width_m = round(0.5 * (self._width_start_m + self._width_end_m), 1)
        elif extra_width_m is not None:
            cur_mid = 0.5 * (self._width_start_m + self._width_end_m)
            delta = float(extra_width_m) - cur_mid
            self._width_start_m = round(max(0.5, min(40.0, self._width_start_m + delta)), 1)
            self._width_end_m = round(max(0.5, min(40.0, self._width_end_m + delta)), 1)
            self._extra_width_m = round(0.5 * (self._width_start_m + self._width_end_m), 1)
        if taper_start_m is not None:
            v = float(taper_start_m)
            self._taper_start_m = 0.0 if v < 0.25 else max(0.0, v)
        elif taper_length_m is not None:
            v = float(taper_length_m)
            self._taper_start_m = 0.0 if v < 0.25 else max(0.0, v)
        if taper_end_m is not None:
            v = float(taper_end_m)
            self._taper_end_m = 0.0 if v < 0.25 else max(0.0, v)
        elif taper_length_m is not None:
            v = float(taper_length_m)
            self._taper_end_m = 0.0 if v < 0.25 else max(0.0, v)
        self._apply_colors()
        self._refresh_rubberbands()

    def phase(self) -> str:
        return self._phase

    def current_taper_start(self) -> float:
        return float(self._taper_start_m)

    def current_taper_end(self) -> float:
        return float(self._taper_end_m)

    def current_width_start(self) -> float:
        return float(self._width_start_m)

    def current_width_end(self) -> float:
        return float(self._width_end_m)

    def current_extra_width(self) -> float:
        return float(self._extra_width_m)

    def current_main_length(self) -> float:
        if self._s_start is None or self._s_end is None:
            return 0.0
        return abs(float(self._s_end) - float(self._s_start))

    def _apply_colors(self):
        fill_hex, accent_hex = _STYLE_BY_KEY.get(self._corridor_type, ('#475569', '#F59E0B'))
        fc = QColor(fill_hex)
        fc.setAlpha(135)
        sc = QColor(accent_hex)
        sc.setAlpha(240)
        self._bay_rb.setFillColor(fc)
        self._bay_rb.setStrokeColor(sc)

    def _clear_rubberbands(self):
        self._host_hl_rb.reset(_LINE_GEOM)
        self._bay_rb.reset(_POLY_GEOM)
        self._guide_ts_rb.reset(_LINE_GEOM)
        self._guide_te_rb.reset(_LINE_GEOM)
        self._guide_w_rb.reset(_LINE_GEOM)
        self._guide_ws_rb.reset(_LINE_GEOM)
        self._guide_we_rb.reset(_LINE_GEOM)
        self._handle_start_rb.reset(_POINT_GEOM)
        self._handle_end_rb.reset(_POINT_GEOM)
        self._handle_ts_rb.reset(_POINT_GEOM)
        self._handle_te_rb.reset(_POINT_GEOM)
        self._handle_ws_rb.reset(_POINT_GEOM)
        self._handle_we_rb.reset(_POINT_GEOM)
        self._handle_w_rb.reset(_POINT_GEOM)

    def cleanup(self):
        self._clear_rubberbands()
        for rb in (
            self._host_hl_rb,
            self._bay_rb,
            self._guide_ts_rb,
            self._guide_te_rb,
            self._guide_w_rb,
            self._guide_ws_rb,
            self._guide_we_rb,
            self._handle_start_rb,
            self._handle_end_rb,
            self._handle_ts_rb,
            self._handle_te_rb,
            self._handle_ws_rb,
            self._handle_we_rb,
            self._handle_w_rb,
        ):
            try:
                self.canvas.scene().removeItem(rb)
            except Exception:
                pass

    def _to_layer_pt(self, event) -> QgsPointXY:
        pt = self.toMapCoordinates(event.pos())
        if self._layer is not None:
            c_crs = self.canvas.mapSettings().destinationCrs()
            l_crs = self._layer.crs()
            if c_crs.isValid() and l_crs.isValid() and c_crs != l_crs:
                try:
                    return QgsCoordinateTransform(c_crs, l_crs, QgsProject.instance()).transform(pt)
                except Exception:
                    pass
        return pt

    def _layer_pt_to_canvas(self, x: float, y: float) -> QgsPointXY:
        pt = QgsPointXY(float(x), float(y))
        if self._layer is not None:
            c_crs = self.canvas.mapSettings().destinationCrs()
            l_crs = self._layer.crs()
            if c_crs.isValid() and l_crs.isValid() and c_crs != l_crs:
                try:
                    return QgsCoordinateTransform(l_crs, c_crs, QgsProject.instance()).transform(pt)
                except Exception:
                    pass
        return pt

    def _geom_to_canvas(self, geom: QgsGeometry) -> QgsGeometry:
        if self._layer is not None and geom and not geom.isEmpty():
            c_crs = self.canvas.mapSettings().destinationCrs()
            l_crs = self._layer.crs()
            if c_crs.isValid() and l_crs.isValid() and c_crs != l_crs:
                g = QgsGeometry(geom)
                try:
                    g.transform(QgsCoordinateTransform(l_crs, c_crs, QgsProject.instance()))
                    return g
                except Exception:
                    pass
        return geom

    def _active_parent_pts(self):
        if self._kerb_chain and len(self._kerb_chain.get('edge_pts') or []) >= 2:
            return self._kerb_chain['edge_pts']
        if self._parent_chain and len(self._parent_chain.get('center_pts') or []) >= 2:
            return self._parent_chain['center_pts']
        if self._parent is not None:
            return self._parent.get('center_pts') or self._parent.get('pts') or []
        return []

    def _active_parent_geom_args(self):
        chain = self._parent_chain
        p_pts = self._active_parent_pts()
        p_w = chain['avg_width_m'] if chain else float(self._parent['width_m'])
        p_widths = chain['widths'] if chain else self._parent.get('widths')
        p_lhs = chain['lhs_pts'] if chain else self._parent.get('lhs_pts')
        p_rhs = chain['rhs_pts'] if chain else self._parent.get('rhs_pts')
        return p_pts, p_w, p_widths, p_lhs, p_rhs

    def _nearest_corridor(self, px, py):
        best = None
        best_proj = None
        best_d = float('inf')
        for c in self._corridors:
            proj = project_point_onto_polyline(c['pts'], px, py)
            if proj['dist'] < best_d:
                best_d = proj['dist']
                best = c
                best_proj = proj
        for lk in self._links:
            c_pts = lk.get('center_pts') or lk.get('pts') or []
            if len(c_pts) < 2:
                continue
            proj = project_point_onto_polyline(c_pts, px, py)
            in_poly = _point_in_ring(px, py, lk.get('polygon_ring') or [])
            eff_d = proj['dist'] * (0.85 if in_poly else 1.0)
            if eff_d < best_d:
                best_d = eff_d
                best = lk
                best_proj = proj
        return best, best_proj

    def can_commit(self) -> bool:
        return (self._kerb_chain is not None or self._parent is not None) and self._s_start is not None and self._s_end is not None

    def parent_corridor_type(self) -> str:
        return self._corridor_type

    def reset_state(self):
        self._parent = None
        self._parent_chain = None
        self._kerb_chain = None
        self._editing_fid = None
        self._s_start = None
        self._s_end = None
        self._phase = 'awaiting_start'
        self._dragging_handle = None
        self._drag_center_width_start = None
        self._edit_mode = False
        self.setCursor(_CROSS_CURSOR)
        self._clear_rubberbands()
        self.stateChanged.emit()

    def _solve_current(self) -> dict:
        if self._s_start is None:
            return {}
        sa = self._s_start
        sb = self._s_end if self._s_end is not None else sa + 15.0
        if self._kerb_chain is not None and len(self._kerb_chain.get('edge_pts') or []) >= 2:
            return build_layby_footprint_on_kerb(
                kerb_chain=self._kerb_chain,
                s_bay_start=sa,
                s_bay_end=sb,
                extra_width_m=self._extra_width_m,
                taper_length_m=0.5 * (self._taper_start_m + self._taper_end_m),
                taper_start_m=self._taper_start_m,
                taper_end_m=self._taper_end_m,
                width_start_m=self._width_start_m,
                width_end_m=self._width_end_m,
            )
        if self._parent is None:
            return {}
        p_pts, p_w, p_widths, p_lhs, p_rhs = self._active_parent_geom_args()
        if len(p_pts) < 2:
            return {}
        return build_layby_footprint(
            parent_pts=p_pts,
            parent_width_m=p_w,
            s_bay_start=sa,
            s_bay_end=sb,
            side_sign=self._side_sign,
            extra_width_m=self._extra_width_m,
            taper_length_m=0.5 * (self._taper_start_m + self._taper_end_m),
            parent_widths=p_widths,
            parent_lhs_pts=p_lhs,
            parent_rhs_pts=p_rhs,
            taper_start_m=self._taper_start_m,
            taper_end_m=self._taper_end_m,
            width_start_m=self._width_start_m,
            width_end_m=self._width_end_m,
        )

    def _handle_positions(self, lb: dict = None) -> dict:
        """Compute map-layer positions for all 7 interactive layby handles and their guides."""
        if lb is None:
            lb = self._solve_current()
        if not lb:
            return {}
        ws = float(lb.get('width_start_m', lb['extra_width_m']))
        we = float(lb.get('width_end_m', lb['extra_width_m']))
        ew = 0.5 * (ws + we)
        sa = lb['s_bay_start']
        sb = lb['s_bay_end']
        s_ts = lb['s_taper_start']
        s_te = lb['s_taper_end']
        s_mid = 0.5 * (sa + sb)

        if self._kerb_chain is not None and len(self._kerb_chain.get('edge_pts') or []) >= 2:
            k_ch = self._kerb_chain
            st_list = lb.get('sample_stations') or []
            out_e = lb.get('outer_edge') or []

            def _eval_k(st_val, w_loc):
                ex, ey, _cx, _cy, etx, ety, _hw = _kerb_edge_at_station(k_ch, st_val)
                enx, eny = -ety, etx
                out_pt = (ex + enx * w_loc, ey + eny * w_loc)
                if st_list and len(out_e) == len(st_list):
                    best_k = min(range(len(st_list)), key=lambda idx: abs(st_list[idx] - st_val))
                    if abs(st_list[best_k] - st_val) <= 0.15:
                        out_pt = out_e[best_k]
                return (ex, ey), out_pt, (enx, eny)

            in_sa, out_sa, n_sa = _eval_k(sa, ws)
            in_sb, out_sb, n_sb = _eval_k(sb, we)
            in_ts, _out_ts, _n_ts = _eval_k(s_ts, 0.0)
            in_te, _out_te, _n_te = _eval_k(s_te, 0.0)
            in_mid, _out_mid_est, n_mid = _eval_k(s_mid, ew)
            out_mid = (in_mid[0] + n_mid[0] * ew, in_mid[1] + n_mid[1] * ew)
            mid_sa = (0.5 * (in_sa[0] + out_sa[0]), 0.5 * (in_sa[1] + out_sa[1]))
            mid_sb = (0.5 * (in_sb[0] + out_sb[0]), 0.5 * (in_sb[1] + out_sb[1]))
            return {
                'bay_start': mid_sa,
                'bay_end': mid_sb,
                'taper_start': in_ts,
                'taper_end': in_te,
                'width_start': out_sa,
                'width_end': out_sb,
                'width': out_mid,
                'in_sa': in_sa,
                'in_sb': in_sb,
                'in_mid': in_mid,
                'n_sa': n_sa,
                'n_sb': n_sb,
                'n_mid': n_mid,
            }

        p_pts, p_w, p_widths, p_lhs, p_rhs = self._active_parent_geom_args()
        if len(p_pts) < 2:
            return {}
        sgn = lb['side_sign']

        def _eval(st_val, w_loc):
            ex, ey, _cx, _cy, etx, ety, _hw = _composite_width_and_edge_at_station(
                p_pts, st_val, p_w, sgn, widths=p_widths, lhs_pts=p_lhs, rhs_pts=p_rhs
            )
            enx, eny = sgn * (-ety), sgn * etx
            return (ex, ey), (ex + enx * w_loc, ey + eny * w_loc), (enx, eny)

        in_sa, out_sa, n_sa = _eval(sa, ws)
        in_sb, out_sb, n_sb = _eval(sb, we)
        in_ts, _out_ts, _n_ts = _eval(s_ts, 0.0)
        in_te, _out_te, _n_te = _eval(s_te, 0.0)
        in_mid, out_mid, n_mid = _eval(s_mid, ew)
        mid_sa = (0.5 * (in_sa[0] + out_sa[0]), 0.5 * (in_sa[1] + out_sa[1]))
        mid_sb = (0.5 * (in_sb[0] + out_sb[0]), 0.5 * (in_sb[1] + out_sb[1]))
        return {
            'bay_start': mid_sa,
            'bay_end': mid_sb,
            'taper_start': in_ts,
            'taper_end': in_te,
            'width_start': out_sa,
            'width_end': out_sb,
            'width': out_mid,
            'in_sa': in_sa,
            'in_sb': in_sb,
            'in_mid': in_mid,
            'n_sa': n_sa,
            'n_sb': n_sb,
            'n_mid': n_mid,
        }

    def _hit_test_handle(self, event):
        if self._phase != 'sculpting' or not self.can_commit():
            return None
        hp = self._handle_positions()
        if not hp:
            return None
        ev_pos = event.pos()
        m2p = self.canvas.getCoordinateTransform()

        def _px_dist(xy):
            scr = m2p.transform(self._layer_pt_to_canvas(xy[0], xy[1]))
            return math.hypot(scr.x() - ev_pos.x(), scr.y() - ev_pos.y())

        candidates = [
            (_px_dist(hp['width_start']), 0, 'width_start'),
            (_px_dist(hp['width_end']), 1, 'width_end'),
            (_px_dist(hp['width']), 2, 'width'),
            (_px_dist(hp['taper_start']), 3, 'taper_start'),
            (_px_dist(hp['taper_end']), 4, 'taper_end'),
            (_px_dist(hp['bay_start']), 5, 'bay_start'),
            (_px_dist(hp['bay_end']), 6, 'bay_end'),
        ]
        best_d, _prio, best_key = min(candidates, key=lambda item: (item[0], item[1]))
        return best_key if best_d <= 18.0 else None

    def build_layer_geometry_and_meta(self) -> tuple:
        if not self.can_commit():
            return None, {}
        lb = self._solve_current()
        if not lb or not lb.get('polygon_ring'):
            return None, {}
        poly = QgsGeometry.fromPolygonXY([_ring_to_qgs_pts(lb['polygon_ring'])])
        out_e = lb.get('outer_edge') or []
        side_pt = out_e[len(out_e) // 2] if out_e else None
        cap_s_mid = lb.get('cap_start_mid_pt')
        cap_e_mid = lb.get('cap_end_mid_pt')
        cap_s_dir = lb.get('cap_start_out_dir')
        cap_e_dir = lb.get('cap_end_out_dir')
        cap_s_in = lb.get('cap_start_inner_pt')
        cap_s_out = lb.get('cap_start_outer_pt')
        cap_e_in = lb.get('cap_end_inner_pt')
        cap_e_out = lb.get('cap_end_outer_pt')

        if self._kerb_chain is not None and len(self._kerb_chain.get('edge_pts') or []) >= 2:
            k_ch = self._kerb_chain
            sx0, sy0, *_ = _kerb_edge_at_station(k_ch, lb['s_bay_start'])
            sx1, sy1, *_ = _kerb_edge_at_station(k_ch, lb['s_bay_end'])
            ov_hits = map_kerb_interval_to_members(k_ch.get('members') or [], lb['s_taper_start'], lb['s_taper_end'])
            dep_fids = sorted({
                int(ov['fid'])
                for ov in ov_hits
                if ov.get('piece_kind') in ('junction_lhs', 'junction_rhs', 'layby')
                and ov.get('fid') is not None
                and int(ov['fid']) >= 0
            })
            p_stub = self._parent_stub_for_kerb_chain(k_ch, 0.5 * (lb['s_bay_start'] + lb['s_bay_end']))
            members_meta = [
                {
                    'piece_kind': m['piece_kind'],
                    'id': m['id'],
                    'fid': m['fid'],
                    's_start': m['s_start'],
                    's_end': m['s_end'],
                    'reversed': bool(m.get('reversed', False)),
                }
                for m in (k_ch.get('members') or [])
            ]
            meta = {
                'auto_generated': False,
                'kerb_mode': True,
                'parent_kind': str(p_stub.get('kind', 'corridor')),
                'parent_id': p_stub['id'],
                'parent_fid': p_stub['fid'],
                'parent_width_m': float(k_ch.get('avg_width_m', 12.0)),
                's_bay_start': lb['s_bay_start'],
                's_bay_end': lb['s_bay_end'],
                's_taper_start': lb['s_taper_start'],
                's_taper_end': lb['s_taper_end'],
                'taper_start_m': lb['taper_start_m'],
                'taper_end_m': lb['taper_end_m'],
                'extra_width_m': float(lb['extra_width_m']),
                'width_start_m': float(lb['width_start_m']),
                'width_end_m': float(lb['width_end_m']),
                'square_start': bool(lb.get('square_start', False)),
                'square_end': bool(lb.get('square_end', False)),
                'cap_start_mid_pt': [float(cap_s_mid[0]), float(cap_s_mid[1])] if cap_s_mid is not None else None,
                'cap_end_mid_pt': [float(cap_e_mid[0]), float(cap_e_mid[1])] if cap_e_mid is not None else None,
                'cap_start_out_dir': [float(cap_s_dir[0]), float(cap_s_dir[1])] if cap_s_dir is not None else None,
                'cap_end_out_dir': [float(cap_e_dir[0]), float(cap_e_dir[1])] if cap_e_dir is not None else None,
                'cap_start_inner_pt': [float(cap_s_in[0]), float(cap_s_in[1])] if cap_s_in is not None else None,
                'cap_start_outer_pt': [float(cap_s_out[0]), float(cap_s_out[1])] if cap_s_out is not None else None,
                'cap_end_inner_pt': [float(cap_e_in[0]), float(cap_e_in[1])] if cap_e_in is not None else None,
                'cap_end_outer_pt': [float(cap_e_out[0]), float(cap_e_out[1])] if cap_e_out is not None else None,
                'cap_start_width_m': float(lb.get('cap_start_width_m', 0.0)),
                'cap_end_width_m': float(lb.get('cap_end_width_m', 0.0)),
                'side_sign': 1.0,
                'bay_start_pt': [float(sx0), float(sy0)],
                'bay_end_pt': [float(sx1), float(sy1)],
                'bay_side_pt': [float(side_pt[0]), float(side_pt[1])] if side_pt is not None else None,
                'parent_kerb_pts': list(k_ch['edge_pts']),
                'parent_kerb_center_pts': list(k_ch['center_pts']),
                'parent_pts': list(k_ch['center_pts']),
                'parent_chain_members': members_meta,
                'depends_on_fids': dep_fids,
            }
            return poly, meta

        p_pts, p_w, p_widths, p_lhs, p_rhs = self._active_parent_geom_args()
        sx0, sy0, _, _ = polyline_point_and_tangent_at_station(p_pts, lb['s_bay_start'])
        sx1, sy1, _, _ = polyline_point_and_tangent_at_station(p_pts, lb['s_bay_end'])
        chain = self._parent_chain
        members_meta = [
            {
                'piece_kind': m['piece_kind'],
                'id': m['id'],
                'fid': m['fid'],
                's_start': m['s_start'],
                's_end': m['s_end'],
                'reversed': bool(m['reversed']),
            }
            for m in ((chain or {}).get('members') or [])
        ]
        meta = {
            'auto_generated': False,
            'parent_kind': str(self._parent.get('kind', 'corridor')),
            'parent_id': self._parent['id'],
            'parent_fid': self._parent['fid'],
            'parent_width_m': float(p_w),
            's_bay_start': lb['s_bay_start'],
            's_bay_end': lb['s_bay_end'],
            's_taper_start': lb['s_taper_start'],
            's_taper_end': lb['s_taper_end'],
            'taper_start_m': lb['taper_start_m'],
            'taper_end_m': lb['taper_end_m'],
            'extra_width_m': float(lb['extra_width_m']),
            'width_start_m': float(lb['width_start_m']),
            'width_end_m': float(lb['width_end_m']),
            'square_start': bool(lb.get('square_start', False)),
            'square_end': bool(lb.get('square_end', False)),
            'cap_start_mid_pt': [float(cap_s_mid[0]), float(cap_s_mid[1])] if cap_s_mid is not None else None,
            'cap_end_mid_pt': [float(cap_e_mid[0]), float(cap_e_mid[1])] if cap_e_mid is not None else None,
            'cap_start_out_dir': [float(cap_s_dir[0]), float(cap_s_dir[1])] if cap_s_dir is not None else None,
            'cap_end_out_dir': [float(cap_e_dir[0]), float(cap_e_dir[1])] if cap_e_dir is not None else None,
            'cap_start_inner_pt': [float(cap_s_in[0]), float(cap_s_in[1])] if cap_s_in is not None else None,
            'cap_start_outer_pt': [float(cap_s_out[0]), float(cap_s_out[1])] if cap_s_out is not None else None,
            'cap_end_inner_pt': [float(cap_e_in[0]), float(cap_e_in[1])] if cap_e_in is not None else None,
            'cap_end_outer_pt': [float(cap_e_out[0]), float(cap_e_out[1])] if cap_e_out is not None else None,
            'cap_start_width_m': float(lb.get('cap_start_width_m', 0.0)),
            'cap_end_width_m': float(lb.get('cap_end_width_m', 0.0)),
            'side_sign': lb['side_sign'],
            'bay_start_pt': [float(sx0), float(sy0)],
            'bay_end_pt': [float(sx1), float(sy1)],
            'bay_side_pt': [float(side_pt[0]), float(side_pt[1])] if side_pt is not None else None,
            'parent_pts': list(p_pts),
            'parent_widths': list(p_widths) if p_widths else None,
            'parent_lhs_pts': list(p_lhs) if p_lhs else None,
            'parent_rhs_pts': list(p_rhs) if p_rhs else None,
            'parent_chain_members': members_meta,
        }
        return poly, meta

    def _refresh_rubberbands(self):
        self._clear_rubberbands()
        if (self._kerb_chain is None and self._parent is None) or self._s_start is None:
            return
        p_pts = self._active_parent_pts()
        if len(p_pts) < 2:
            return
        self._host_hl_rb.setToGeometry(
            self._geom_to_canvas(QgsGeometry.fromPolylineXY(_ring_to_qgs_pts(p_pts))),
            None,
        )
        lb = self._solve_current()
        if not lb or not lb.get('polygon_ring'):
            return
        poly = QgsGeometry.fromPolygonXY([_ring_to_qgs_pts(lb['polygon_ring'])])
        self._bay_rb.setToGeometry(self._geom_to_canvas(poly), None)

        hp = self._handle_positions(lb)
        if not hp:
            return
        self._handle_start_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPointXY(QgsPointXY(*hp['bay_start']))), None)
        if self._phase == 'sculpting':
            self._handle_end_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPointXY(QgsPointXY(*hp['bay_end']))), None)
            self._handle_ts_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPointXY(QgsPointXY(*hp['taper_start']))), None)
            self._handle_te_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPointXY(QgsPointXY(*hp['taper_end']))), None)
            self._handle_ws_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPointXY(QgsPointXY(*hp['width_start']))), None)
            self._handle_we_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPointXY(QgsPointXY(*hp['width_end']))), None)
            self._handle_w_rb.setToGeometry(self._geom_to_canvas(QgsGeometry.fromPointXY(QgsPointXY(*hp['width']))), None)

            if math.hypot(hp['taper_start'][0] - hp['in_sa'][0], hp['taper_start'][1] - hp['in_sa'][1]) > 1e-3:
                self._guide_ts_rb.setToGeometry(
                    self._geom_to_canvas(QgsGeometry.fromPolylineXY([QgsPointXY(*hp['taper_start']), QgsPointXY(*hp['in_sa'])])),
                    None,
                )
            if math.hypot(hp['taper_end'][0] - hp['in_sb'][0], hp['taper_end'][1] - hp['in_sb'][1]) > 1e-3:
                self._guide_te_rb.setToGeometry(
                    self._geom_to_canvas(QgsGeometry.fromPolylineXY([QgsPointXY(*hp['in_sb']), QgsPointXY(*hp['taper_end'])])),
                    None,
                )
            self._guide_ws_rb.setToGeometry(
                self._geom_to_canvas(QgsGeometry.fromPolylineXY([QgsPointXY(*hp['in_sa']), QgsPointXY(*hp['width_start'])])),
                None,
            )
            self._guide_we_rb.setToGeometry(
                self._geom_to_canvas(QgsGeometry.fromPolylineXY([QgsPointXY(*hp['in_sb']), QgsPointXY(*hp['width_end'])])),
                None,
            )
            self._guide_w_rb.setToGeometry(
                self._geom_to_canvas(QgsGeometry.fromPolylineXY([QgsPointXY(*hp['in_mid']), QgsPointXY(*hp['width'])])),
                None,
            )

    def activate(self):
        super().activate()
        self._is_active = True

    def deactivate(self):
        was = self._is_active
        self._is_active = False
        self._dragging_handle = None
        self._drag_center_width_start = None
        self._clear_rubberbands()
        super().deactivate()
        if was:
            self.toolDeactivated.emit()

    def canvasPressEvent(self, event):
        if event.button() != _LEFT_BTN:
            return
        pt = self._to_layer_pt(event)
        if self._phase == 'awaiting_start':
            if self._kerb_chains:
                k_ch, k_proj = select_nearest_kerb_chain_for_point(self._kerb_chains, pt.x(), pt.y())
                if k_ch is not None and k_proj is not None:
                    self._kerb_chain = k_ch
                    self._parent_chain = None
                    self._corridor_type = k_ch.get('corridor_type', 'road')
                    self._parent = self._parent_stub_for_kerb_chain(k_ch, k_proj['station'])
                    tot = polyline_length(k_ch['edge_pts'])
                    st0 = float(k_proj['station'])
                    self._s_start = st0
                    self._s_end = min(tot, st0 + 15.0) if (st0 + 15.0 <= tot) else max(0.0, st0 - 15.0)
                    self._side_sign = 1.0
                    self._phase = 'awaiting_end'
                    self._apply_colors()
                    self._refresh_rubberbands()
                    self.stateChanged.emit()
                    return
            c, proj = self._nearest_corridor(pt.x(), pt.y())
            if c is None or proj is None:
                return
            self._kerb_chain = None
            self._parent = c
            self._corridor_type = c['corridor_type']
            chain = build_composite_host_chain(c, self._corridors, self._links)
            self._parent_chain = chain if chain and len(chain.get('center_pts') or []) >= 2 else None
            p_pts = self._active_parent_pts()
            c_proj = project_point_onto_polyline(p_pts, pt.x(), pt.y()) if len(p_pts) >= 2 else proj
            self._s_start = c_proj['station']
            self._s_end = c_proj['station'] + 15.0
            self._side_sign = c_proj['side_sign']
            self._phase = 'awaiting_end'
            self._apply_colors()
            self._refresh_rubberbands()
            self.stateChanged.emit()
            return
        if self._phase == 'awaiting_end':
            p_pts = self._active_parent_pts()
            if len(p_pts) < 2:
                return
            tot = polyline_length(p_pts)
            proj = project_point_onto_polyline(p_pts, pt.x(), pt.y())
            sa = float(self._s_start)
            sb = float(proj['station'])
            if sa > sb:
                sa, sb = sb, sa
                self._taper_start_m, self._taper_end_m = self._taper_end_m, self._taper_start_m
                self._width_start_m, self._width_end_m = self._width_end_m, self._width_start_m
            if sb - sa < 2.0:
                mid = 0.5 * (sa + sb)
                sa = max(0.0, mid - 2.0)
                sb = min(tot, mid + 2.0)
            self._s_start = sa
            self._s_end = sb
            self._phase = 'sculpting'
            self._dragging_handle = None
            self._drag_center_width_start = None
            self._refresh_rubberbands()
            self.paramsDragged.emit(
                self._extra_width_m,
                self._width_start_m,
                self._width_end_m,
                self._taper_start_m,
                self._taper_end_m,
                self.current_main_length(),
            )
            self.stateChanged.emit()
            return
        if self._phase == 'sculpting':
            hit = self._hit_test_handle(event)
            if hit is not None:
                self._dragging_handle = hit
                if hit == 'width':
                    self._drag_center_width_start = (
                        float(self._width_start_m),
                        float(self._width_end_m),
                        0.5 * (float(self._width_start_m) + float(self._width_end_m)),
                    )
                else:
                    self._drag_center_width_start = None
                self.setCursor(_CLOSED_HAND_CURSOR)

    def canvasMoveEvent(self, event):
        if (self._kerb_chain is None and self._parent is None) or self._s_start is None:
            return
        pt = self._to_layer_pt(event)
        p_pts = self._active_parent_pts()
        if len(p_pts) < 2:
            return

        if self._phase == 'awaiting_end':
            proj = project_point_onto_polyline(p_pts, pt.x(), pt.y())
            self._s_end = proj['station']
            self._refresh_rubberbands()
            return

        if self._phase == 'sculpting':
            if self._dragging_handle is None:
                hit = self._hit_test_handle(event)
                self.setCursor(_OPEN_HAND_CURSOR if hit is not None else _CROSS_CURSOR)
                return

            tot = polyline_length(p_pts)
            h = self._dragging_handle
            if h in ('bay_start', 'bay_end', 'taper_start', 'taper_end'):
                proj = project_point_onto_polyline(p_pts, pt.x(), pt.y())
                ps = max(0.0, min(tot, float(proj['station'])))
                if h == 'bay_start':
                    self._s_start = max(0.0, min(float(self._s_end) - 1.0, ps))
                    if self._taper_start_m > self._s_start:
                        self._taper_start_m = round(self._s_start, 1)
                elif h == 'bay_end':
                    self._s_end = min(tot, max(float(self._s_start) + 1.0, ps))
                    rem = max(0.0, tot - self._s_end)
                    if self._taper_end_m > rem:
                        self._taper_end_m = round(rem, 1)
                elif h == 'taper_start':
                    raw_t = max(0.0, float(self._s_start) - ps)
                    self._taper_start_m = 0.0 if raw_t < 0.25 else round(min(150.0, raw_t), 1)
                elif h == 'taper_end':
                    raw_t = max(0.0, ps - float(self._s_end))
                    self._taper_end_m = 0.0 if raw_t < 0.25 else round(min(150.0, raw_t), 1)
            elif h == 'width_start':
                hp = self._handle_positions()
                if hp:
                    in_sa = hp['in_sa']
                    nx, ny = hp['n_sa']
                    lat = (pt.x() - in_sa[0]) * nx + (pt.y() - in_sa[1]) * ny
                    self._width_start_m = round(max(0.5, min(40.0, lat)), 1)
                    self._extra_width_m = round(0.5 * (self._width_start_m + self._width_end_m), 1)
            elif h == 'width_end':
                hp = self._handle_positions()
                if hp:
                    in_sb = hp['in_sb']
                    nx, ny = hp['n_sb']
                    lat = (pt.x() - in_sb[0]) * nx + (pt.y() - in_sb[1]) * ny
                    self._width_end_m = round(max(0.5, min(40.0, lat)), 1)
                    self._extra_width_m = round(0.5 * (self._width_start_m + self._width_end_m), 1)
            elif h == 'width':
                hp = self._handle_positions()
                if hp:
                    in_mid = hp['in_mid']
                    nx, ny = hp['n_mid']
                    lat = (pt.x() - in_mid[0]) * nx + (pt.y() - in_mid[1]) * ny
                    if self._drag_center_width_start is not None:
                        ws0, we0, mid0 = self._drag_center_width_start
                        delta = lat - mid0
                        self._width_start_m = round(max(0.5, min(40.0, ws0 + delta)), 1)
                        self._width_end_m = round(max(0.5, min(40.0, we0 + delta)), 1)
                    else:
                        w_new = round(max(0.5, min(40.0, lat)), 1)
                        self._width_start_m = w_new
                        self._width_end_m = w_new
                    self._extra_width_m = round(0.5 * (self._width_start_m + self._width_end_m), 1)

            self._refresh_rubberbands()
            self.paramsDragged.emit(
                self._extra_width_m,
                self._width_start_m,
                self._width_end_m,
                self._taper_start_m,
                self._taper_end_m,
                self.current_main_length(),
            )

    def canvasReleaseEvent(self, event):
        if event.button() == _LEFT_BTN:
            if self._dragging_handle is not None:
                self._dragging_handle = None
                self._drag_center_width_start = None
                self.setCursor(_CROSS_CURSOR)
                self._refresh_rubberbands()
                self.stateChanged.emit()
        elif event.button() == _RIGHT_BTN:
            if self._phase == 'sculpting' and self.can_commit():
                self.commitRequested.emit()
            else:
                self.cancelRequested.emit()

    def canvasDoubleClickEvent(self, event):
        pass

    def keyPressEvent(self, event):
        k = event.key()
        if k == _KEY_ESC:
            self.cancelRequested.emit()
        elif k in (_KEY_RETURN, _KEY_ENTER) and self._phase == 'sculpting' and self.can_commit():
            self.commitRequested.emit()


class TerraMeshJunctionTool(QgsMapTool):
    """
    TerraMesh v4.0 Re-Imagined Pair-Selected Alignment-Driven Junction Tool:
      1. Select 2 existing elements (Corridor + Corridor, OR Roundabout + Corridor);
         both elements highlight on the map (Amber = Host, Cyan = Joining Branch).
      2. Auto-detects Host vs. Branch (with one-click Swap Host / Branch in dock).
      3. Adopts Branch corridor width automatically (or uses Slip Width in Dual Roundabout Slip mode).
      4. Shows live rubberband jig: flared outer polygon (+ splitter island hole in Dual Slip),
         dashed route-alignment centreline(s) at 0.5x branch sample gap, and draggable
         circular Landing Handle(s) locked to the Host corridor edge or Roundabout outer rim.
      5. STRICT COMMIT-ONLY FINALIZATION: double-click, right-click, Enter, and handle release
         NEVER commit; user finalizes ONLY by clicking Commit / Save in the dock!
    """

    stateChanged = pyqtSignal()
    widthAdopted = pyqtSignal(float)
    pairTypeChanged = pyqtSignal(str)
    paramsDragged = pyqtSignal(float, float, float, float)
    bendParamsDragged = pyqtSignal(float, int, float, float)
    cancelRequested = pyqtSignal()
    toolDeactivated = pyqtSignal()

    def __init__(self, canvas):
        super().__init__(canvas)
        self.canvas = canvas
        self.setCursor(_CROSS_CURSOR)
        self._layer = None
        self._corridors = []
        self._roundabouts = []
        self._links = []
        self._pair_junctions = []
        self._laybys = []
        self._net_corridors = []
        self._net_links = []
        self._editing_fid = None

        # Selection state: 'awaiting_first' | 'awaiting_second' | 'sculpting'
        self._phase = 'awaiting_first'
        self._first_elem = None
        self._host = None
        self._host_chain = None
        self._host_kerb_chain = None
        self._host_end = 'end'
        self._branch = None
        self._branch_end = 'start'
        self._pair_type = ''  # 'corridor_pair' | 'roundabout_pair'

        # Draggable handle parameters
        self._landing_station = None
        self._landing_angle_rad = None
        self._landing_angle_left_rad = None
        self._landing_angle_right_rad = None
        # None | 'primary' | 'left' | 'right' | 'branch_end' | 'conn_end_a' | 'conn_end_b'
        # | 'fillet_left' | 'fillet_right' | 'width_left' | 'width_right'
        # | 'bend_lead' | 'bend_trail' | 'bend_radius' | 'bend_segments'
        self._dragging_handle = None
        self._handle_l_pt = None
        self._handle_r_pt = None
        self._handle_branch_pt = None
        self._handle_a_pt = None
        self._handle_fl_pt = None
        self._handle_fr_pt = None
        self._handle_wl_pt = None
        self._handle_wr_pt = None
        self._drag_fillet_frame = None
        self._drag_fillet_start = None
        self._drag_outer_pts = None
        self._drag_bend_frame = None
        self._drag_bend_seg_start = None
        self._bend_orig_host_pts = None
        self._bend_orig_branch_pts = None
        self._host_pts_modified = False
        self._branch_pts_modified = False
        self._last_solution = None

        # Style / geometry params
        self._junction_kind = 'junction'
        self._corridor_type = 'road'
        self._fillet_left_m = 8.0
        self._fillet_right_m = 8.0
        self._slip_width_m = 6.0
        self._slip_width_right_m = 6.0
        self._taper_length_m = 18.0
        self._arc_segments = 6
        self._bend_radius_m = 15.0
        self._bend_segments = 8
        self._bend_lead_m = None
        self._bend_trail_m = None
        self._is_active = False

        # Dedicated highlights & live jig rubberbands
        self._host_hl_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._host_hl_rb.setWidth(4)
        self._host_hl_rb.setColor(QColor('#F59E0B'))

        self._branch_hl_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._branch_hl_rb.setWidth(4)
        self._branch_hl_rb.setColor(QColor('#06B6D4'))

        self._apron_rb = QgsRubberBand(canvas, _POLY_GEOM)
        self._apron_rb.setWidth(2)

        self._center_rb = QgsRubberBand(canvas, _LINE_GEOM)
        self._center_rb.setWidth(2)
        self._center_rb.setColor(QColor('#FDE047'))
        _dash_pen = Qt.PenStyle.DashLine if hasattr(Qt, 'PenStyle') else Qt.DashLine
        self._center_rb.setLineStyle(_dash_pen)

        def _apply_icon(rb, *icon_names: str) -> str:
            for icon_name in icon_names:
                ico = getattr(QgsRubberBand, icon_name, None)
                if ico is None:
                    ico = getattr(getattr(QgsRubberBand, 'IconType', None), icon_name, None)
                if ico is not None:
                    try:
                        rb.setIcon(ico)
                        return icon_name
                    except Exception:
                        pass
            return ''

        def _style_bold_grip(rb, fill_hex: str, size_px: int, *icon_names: str):
            used = _apply_icon(rb, *icon_names)
            rb.setIconSize(size_px)
            if used in ('ICON_FULL_BOX', 'ICON_FULL_DIAMOND'):
                rb.setWidth(3)
                try:
                    rb.setFillColor(QColor(fill_hex))
                    rb.setStrokeColor(QColor('#FFFFFF'))
                except Exception:
                    rb.setColor(QColor(fill_hex))
            else:
                rb.setWidth(4)
                rb.setColor(QColor(fill_hex))

        self._handle_l_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._handle_l_rb.setIconSize(13)
        self._handle_l_rb.setWidth(3)
        self._handle_l_rb.setColor(QColor('#10B981'))
        _apply_icon(self._handle_l_rb, 'ICON_CIRCLE')

        self._handle_r_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._handle_r_rb.setIconSize(13)
        self._handle_r_rb.setWidth(3)
        self._handle_r_rb.setColor(QColor('#EC4899'))
        _apply_icon(self._handle_r_rb, 'ICON_CIRCLE')

        self._handle_branch_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._handle_branch_rb.setIconSize(14)
        self._handle_branch_rb.setWidth(3)
        self._handle_branch_rb.setColor(QColor('#F97316'))
        _apply_icon(self._handle_branch_rb, 'ICON_CIRCLE')

        self._handle_branch_a_rb = QgsRubberBand(canvas, _POINT_GEOM)
        self._handle_branch_a_rb.setIconSize(14)
        self._handle_branch_a_rb.setWidth(3)
        self._handle_branch_a_rb.setColor(QColor('#F97316'))
        _apply_icon(self._handle_branch_a_rb, 'ICON_CIRCLE')

        # Left Hand Side: Bold Lime Diamond = Left Fillet (or Bend Radius), Bold Teal Box = Left Slip Width (or Bend Segments)
        self._handle_fl_rb = QgsRubberBand(canvas, _POINT_GEOM)
        _style_bold_grip(self._handle_fl_rb, '#84CC16', 15, 'ICON_FULL_DIAMOND', 'ICON_DIAMOND')

        self._handle_wl_rb = QgsRubberBand(canvas, _POINT_GEOM)
        _style_bold_grip(self._handle_wl_rb, '#14B8A6', 15, 'ICON_FULL_BOX', 'ICON_BOX')

        # Right Hand Side: Bold Rose Diamond = Right Fillet, Bold Violet Box = Right Slip Width
        self._handle_fr_rb = QgsRubberBand(canvas, _POINT_GEOM)
        _style_bold_grip(self._handle_fr_rb, '#FB7185', 15, 'ICON_FULL_DIAMOND', 'ICON_DIAMOND')

        self._handle_wr_rb = QgsRubberBand(canvas, _POINT_GEOM)
        _style_bold_grip(self._handle_wr_rb, '#A855F7', 15, 'ICON_FULL_BOX', 'ICON_BOX')

        self._apply_colors()

    def _refresh_network_features(
        self,
        layer,
        corridor_layer,
        type_field='corridor_type',
        width_field='width_m',
        sample_gap_field='sample_gap_m',
        exclude_fids=None,
    ):
        target_crs = layer.crs() if layer is not None else self.canvas.mapSettings().destinationCrs()
        self._corridors = _extract_corridor_records(
            corridor_layer,
            target_crs,
            type_field=type_field,
            width_field=width_field,
            sample_gap_field=sample_gap_field,
        )
        self._roundabouts = _extract_roundabout_records(layer, target_crs, type_field=type_field)
        self._links = _extract_connector_link_records(layer, self._corridors, target_crs, type_field=type_field)
        (
            self._pair_junctions,
            self._laybys,
            self._net_corridors,
            self._net_links,
        ) = _extract_resolved_network_features(
            layer,
            self._corridors,
            self._links,
            target_crs,
            type_field=type_field,
            include_laybys=True,
            exclude_fids=exclude_fids,
        )

    def configure(
        self,
        layer,
        corridor_layer,
        junction_kind='junction',
        type_field='corridor_type',
        width_field='width_m',
        sample_gap_field='sample_gap_m',
        fillet_radius_m=8.0,
        taper_length_m=18.0,
        branch_width_m=10.0,
        arc_segments=6,
        fillet_left_m=None,
        fillet_right_m=None,
        slip_width_m=6.0,
        slip_width_right_m=None,
        bend_radius_m=15.0,
        bend_segments=8,
        lead_tangent_m=None,
        trail_tangent_m=None,
        exclude_fids=None,
    ):
        self._layer = layer
        self._junction_kind = junction_kind or 'junction'
        self._editing_fid = None
        self._refresh_network_features(
            layer=layer,
            corridor_layer=corridor_layer,
            type_field=type_field,
            width_field=width_field,
            sample_gap_field=sample_gap_field,
            exclude_fids=exclude_fids,
        )
        self._fillet_left_m = max(0.5, float(fillet_left_m if fillet_left_m is not None else fillet_radius_m))
        self._fillet_right_m = max(0.5, float(fillet_right_m if fillet_right_m is not None else fillet_radius_m))
        self._slip_width_m = max(1.5, float(slip_width_m))
        self._slip_width_right_m = max(1.5, float(slip_width_right_m if slip_width_right_m is not None else slip_width_m))
        self._taper_length_m = max(2.0, float(taper_length_m))
        self._arc_segments = max(3, int(arc_segments))
        self._bend_radius_m = max(0.5, float(bend_radius_m))
        self._bend_segments = max(1, min(64, int(bend_segments)))
        self._bend_lead_m = None if lead_tangent_m is None else max(0.0, float(lead_tangent_m))
        self._bend_trail_m = None if trail_tangent_m is None else max(0.0, float(trail_tangent_m))
        self.reset_state()

    def _rebuild_host_chain(self, preferred_pt=None):
        if (
            self._pair_type != 'corridor_pair'
            or self._host is None
            or self._junction_kind in ('taper_connector', 'corridor_bend')
        ):
            self._host_chain = None
            self._host_kerb_chain = None
            return
        host_ctype = str(self._host.get('corridor_type', self._corridor_type)).strip().lower()
        excl_c = (
            {self._branch['id']}
            if self._branch is not None and self._branch.get('kind') == 'corridor'
            else None
        )
        excl_j = {self._editing_fid} if self._editing_fid is not None else None
        kerb_chains = build_kerb_boundary_graph(
            self._net_corridors if self._net_corridors else self._corridors,
            self._net_links if self._net_links else self._links,
            self._pair_junctions,
            self._laybys,
            corridor_type=host_ctype,
            include_laybys=True,
            exclude_corridor_ids=excl_c,
            exclude_junction_fids=excl_j,
        )
        k_ch = select_kerb_chain_for_host_and_branch(
            kerb_chains,
            self._host,
            self._branch,
            self._branch_end,
            preferred_pt=preferred_pt,
        )
        self._host_kerb_chain = k_ch if (k_ch and len(k_ch.get('edge_pts') or []) >= 2) else None
        if self._host.get('kind') in ('corridor', 'bend', 'taper'):
            chain = build_composite_host_chain(self._host, self._corridors, self._links, exclude_corridor_ids=excl_c)
            self._host_chain = chain if chain and len(chain.get('center_pts') or []) >= 2 else None
        else:
            self._host_chain = None

    def load_existing_for_edit(
        self,
        layer,
        corridor_layer,
        meta: dict,
        junction_kind: str,
        type_field='corridor_type',
        width_field='width_m',
        sample_gap_field='sample_gap_m',
        fillet_left_m=8.0,
        fillet_right_m=8.0,
        slip_width_m=6.0,
        slip_width_right_m=None,
        taper_length_m=18.0,
        bend_radius_m=15.0,
        bend_segments=8,
        lead_tangent_m=None,
        trail_tangent_m=None,
        editing_fid=None,
    ) -> bool:
        """
        Restore a committed v4.0/v4.6 junction's Host + Branch highlights and draggable landing handles
        for live interactive editing when clicked via Select / Edit.
        """
        excl_fids = {int(editing_fid)} if editing_fid is not None else None
        self.configure(
            layer=layer,
            corridor_layer=corridor_layer,
            junction_kind=junction_kind,
            type_field=type_field,
            width_field=width_field,
            sample_gap_field=sample_gap_field,
            fillet_left_m=fillet_left_m,
            fillet_right_m=fillet_right_m,
            slip_width_m=slip_width_m,
            slip_width_right_m=slip_width_right_m,
            taper_length_m=taper_length_m,
            bend_radius_m=bend_radius_m,
            bend_segments=bend_segments,
            lead_tangent_m=lead_tangent_m,
            trail_tangent_m=trail_tangent_m,
            exclude_fids=excl_fids,
        )
        self._editing_fid = int(editing_fid) if editing_fid is not None else None
        if not meta:
            return False

        corr_by_id = {c['id']: c for c in self._corridors}
        rb_by_fid = {r['fid']: r for r in self._roundabouts}

        branch = corr_by_id.get(meta.get('branch_id'))
        if branch is None and meta.get('branch_pts'):
            branch = {
                'kind': 'corridor',
                'id': meta.get('branch_id', 'branch_0'),
                'fid': meta.get('branch_fid', -1),
                'corridor_type': meta.get('corridor_type', 'road'),
                'width_m': float(meta.get('branch_width_m', 8.0)),
                'sample_gap_m': float(meta.get('branch_sample_gap_m', 12.0)),
                'pts': meta['branch_pts'],
            }

        pair_mode = meta.get('pair_mode') or ''
        if junction_kind in ('roundabout_slip', 'dual_roundabout_slip') or pair_mode in ('roundabout_slip', 'dual_roundabout_slip'):
            host = rb_by_fid.get(meta.get('rb_fid'))
            if host is None and 'rb_cx' in meta and 'rb_cy' in meta:
                r_o = float(meta.get('rb_outer_radius_m', 18.0))
                host = {
                    'kind': 'roundabout',
                    'id': f"rb_{meta.get('rb_fid', 0)}",
                    'fid': meta.get('rb_fid', -1),
                    'corridor_type': meta.get('host_corridor_type', meta.get('corridor_type', 'road')),
                    'cx': float(meta['rb_cx']),
                    'cy': float(meta['rb_cy']),
                    'outer_radius_m': r_o,
                    'inner_radius_m': float(meta.get('rb_inner_radius_m', r_o * 0.56)),
                }
            if host is None or branch is None:
                return False
            self._pair_type = 'roundabout_pair'
            self._host = host
            self._branch = branch
            self._branch_end = str(meta.get('branch_end', 'start'))
            self._corridor_type = branch['corridor_type']
            self._landing_angle_rad = meta.get('landing_angle_rad')
            self._landing_angle_left_rad = meta.get('landing_angle_left_rad')
            self._landing_angle_right_rad = meta.get('landing_angle_right_rad')
            self._phase = 'sculpting'
            self._apply_colors()
            self._refresh_rubberbands()
            self.stateChanged.emit()
            return True

        if junction_kind in ('taper_connector', 'corridor_bend') or pair_mode in ('taper_connector', 'corridor_bend'):
            eff_k = 'corridor_bend' if (junction_kind == 'corridor_bend' or pair_mode == 'corridor_bend') else 'taper_connector'
            host = corr_by_id.get(meta.get('host_id'))
            if host is None and meta.get('host_pts'):
                host = {
                    'kind': 'corridor',
                    'id': meta.get('host_id', 'host_0'),
                    'fid': meta.get('host_fid', -1),
                    'corridor_type': meta.get('corridor_type', 'road'),
                    'width_m': float(meta.get('host_width_m', meta.get('width_a_m', 12.0))),
                    'sample_gap_m': float(meta.get('host_sample_gap_m', 12.0)),
                    'pts': meta['host_pts'],
                }
            if host is None or branch is None:
                return False
            self._pair_type = 'corridor_pair'
            self._junction_kind = eff_k
            self._host = dict(host)
            self._branch = dict(branch)
            self._bend_orig_host_pts = [tuple(p) for p in self._host['pts']]
            self._bend_orig_branch_pts = [tuple(p) for p in self._branch['pts']]
            ea_saved = meta.get('host_end', meta.get('end_a'))
            eb_saved = meta.get('branch_end', meta.get('end_b'))
            if ea_saved in ('start', 'end') and eb_saved in ('start', 'end'):
                self._host_end = str(ea_saved)
                self._branch_end = str(eb_saved)
            else:
                self._host_end, self._branch_end = _closest_corridor_endpoints(host['pts'], branch['pts'])
            self._corridor_type = branch['corridor_type']
            self._phase = 'sculpting'
            self._apply_colors()
            self._refresh_rubberbands()
            self.stateChanged.emit()
            return True

        if pair_mode == 'corridor_pair':
            link_by_id = {lk['id']: lk for lk in self._links}
            link_by_fid = {lk['fid']: lk for lk in self._links}
            lb_by_id = {lb['id']: lb for lb in self._laybys}
            lb_by_fid = {lb['fid']: lb for lb in self._laybys}
            pj_by_id = {pj['id']: pj for pj in self._pair_junctions}
            pj_by_fid = {pj['fid']: pj for pj in self._pair_junctions}
            h_kind_meta = str(meta.get('host_kind', ''))
            h_id_meta = str(meta.get('host_id', ''))
            host = corr_by_id.get(meta.get('host_id'))
            if host is None:
                host = link_by_id.get(meta.get('host_id'))
            if host is None:
                host = lb_by_id.get(meta.get('host_id'))
            if host is None:
                host = pj_by_id.get(meta.get('host_id'))
            if host is None and meta.get('host_fid') is not None:
                hfid = meta.get('host_fid')
                if h_kind_meta in ('bend', 'taper') or h_id_meta.startswith('conn_'):
                    host = link_by_fid.get(hfid)
                elif h_kind_meta == 'layby' or h_id_meta.startswith('layby_'):
                    host = lb_by_fid.get(hfid)
                elif h_kind_meta == 'junction' or h_id_meta.startswith('junc_'):
                    host = pj_by_fid.get(hfid)
            if host is None and (meta.get('host_pts') or meta.get('host_kerb_pts')):
                h_kind = h_kind_meta or 'corridor'
                fb_pts = meta.get('host_pts') or meta.get('host_kerb_pts')
                host = {
                    'kind': h_kind,
                    'id': meta.get('host_id', 'host_0'),
                    'fid': meta.get('host_fid', -1),
                    'corridor_type': meta.get('host_corridor_type', meta.get('corridor_type', 'road')),
                    'width_m': float(meta.get('host_width_m', 12.0)),
                    'sample_gap_m': float(meta.get('host_sample_gap_m', 12.0)),
                    'pts': fb_pts,
                    'center_pts': fb_pts,
                    'outer_boundary_pts': meta.get('host_kerb_pts'),
                    'widths': meta.get('host_widths'),
                    'lhs_pts': meta.get('host_lhs_pts'),
                    'rhs_pts': meta.get('host_rhs_pts'),
                }
            if host is None or branch is None:
                return False
            self._pair_type = 'corridor_pair'
            self._host = host
            self._branch = branch
            self._branch_end = str(meta.get('branch_end', 'start'))
            if host.get('kind') == 'corridor':
                self._host_end, _ = _closest_corridor_endpoints(host['pts'], branch['pts'])
            else:
                self._host_end = 'end'
            self._corridor_type = branch['corridor_type']
            lpt_meta = meta.get('landing_pt')
            pref_pt = (float(lpt_meta[0]), float(lpt_meta[1])) if lpt_meta and len(lpt_meta) >= 2 else None
            self._rebuild_host_chain(preferred_pt=pref_pt)
            if self._host_kerb_chain is not None:
                ref_pt = pref_pt
                if ref_pt is None and meta.get('landing_station') is not None and meta.get('host_pts') and len(meta['host_pts']) >= 2:
                    rx, ry, _rtx, _rty = polyline_point_and_tangent_at_station(
                        meta['host_pts'], float(meta['landing_station'])
                    )
                    ref_pt = (rx, ry)
                if ref_pt is not None:
                    self._landing_station = float(
                        project_point_onto_polyline(self._host_kerb_chain['edge_pts'], ref_pt[0], ref_pt[1])['station']
                    )
                else:
                    self._landing_station = None
            elif self._host_chain is not None:
                self._landing_station = resolve_station_on_composite_chain(
                    self._host_chain,
                    saved_station=meta.get('landing_station'),
                    saved_pt=meta.get('landing_pt'),
                    saved_orig_pts=meta.get('host_pts'),
                    seed_elem=self._host,
                )
            else:
                self._landing_station = meta.get('landing_station')
            self._phase = 'sculpting'
            self._apply_colors()
            self._refresh_rubberbands()
            self.stateChanged.emit()
            return True

        return False

    def update_live_style(
        self,
        junction_kind=None,
        fillet_radius_m=None,
        taper_length_m=None,
        branch_width_m=None,
        arc_segments=None,
        fillet_left_m=None,
        fillet_right_m=None,
        slip_width_m=None,
        slip_width_right_m=None,
        bend_radius_m=None,
        bend_segments=None,
        lead_tangent_m=None,
        trail_tangent_m=None,
    ):
        prev_kind = self._junction_kind
        switched_to_bend = False
        if junction_kind is not None:
            self._junction_kind = junction_kind
            if (
                junction_kind in ('taper_connector', 'corridor_bend')
                and prev_kind != junction_kind
                and self._phase == 'sculpting'
                and self._pair_type == 'corridor_pair'
                and self._host is not None
                and self._branch is not None
            ):
                self._host_end, self._branch_end = _closest_corridor_endpoints(
                    self._host['pts'], self._branch['pts']
                )
                if junction_kind == 'corridor_bend':
                    self._bend_orig_host_pts = [tuple(p) for p in self._host['pts']]
                    self._bend_orig_branch_pts = [tuple(p) for p in self._branch['pts']]
                    self._bend_lead_m = None
                    self._bend_trail_m = None
                    switched_to_bend = True
        if fillet_radius_m is not None and fillet_left_m is None and fillet_right_m is None:
            self._fillet_left_m = max(0.5, float(fillet_radius_m))
            self._fillet_right_m = max(0.5, float(fillet_radius_m))
        if fillet_left_m is not None:
            self._fillet_left_m = max(0.5, float(fillet_left_m))
        if fillet_right_m is not None:
            self._fillet_right_m = max(0.5, float(fillet_right_m))
        if slip_width_m is not None:
            self._slip_width_m = max(1.5, float(slip_width_m))
        if slip_width_right_m is not None:
            self._slip_width_right_m = max(1.5, float(slip_width_right_m))
        if taper_length_m is not None:
            self._taper_length_m = max(2.0, float(taper_length_m))
        if arc_segments is not None:
            self._arc_segments = max(3, int(arc_segments))
        if bend_radius_m is not None:
            self._bend_radius_m = max(0.5, float(bend_radius_m))
        if bend_segments is not None:
            self._bend_segments = max(1, min(64, int(bend_segments)))
        if lead_tangent_m is not None and not switched_to_bend:
            self._bend_lead_m = max(0.0, float(lead_tangent_m))
        if trail_tangent_m is not None and not switched_to_bend:
            self._bend_trail_m = max(0.0, float(trail_tangent_m))
        if prev_kind != self._junction_kind and self._phase == 'sculpting' and self._pair_type == 'corridor_pair':
            self._rebuild_host_chain()
        self._apply_colors()
        self._refresh_rubberbands()
        if switched_to_bend and self._last_solution and self._last_solution.get('mode') == 'corridor_bend':
            self.bendParamsDragged.emit(
                float(self._bend_radius_m),
                int(self._bend_segments),
                float(self._bend_lead_m or 0.0),
                float(self._bend_trail_m or 0.0),
            )
        self.stateChanged.emit()

    def swap_host_and_branch(self) -> bool:
        """Swap Host and Joining Branch when two same-type corridors are selected."""
        if (
            self._phase != 'sculpting'
            or self._pair_type != 'corridor_pair'
            or self._host is None
            or self._branch is None
            or self._host.get('kind') in ('bend', 'taper', 'layby', 'junction')
            or str(self._host.get('corridor_type', '')).lower() != str(self._branch.get('corridor_type', '')).lower()
        ):
            return False
        new_host = self._branch
        new_branch = self._host
        self._host = new_host
        self._branch = new_branch
        b_pts = new_branch['pts']
        p0_init = project_point_onto_polyline(new_host['pts'], b_pts[0][0], b_pts[0][1])
        p1_init = project_point_onto_polyline(new_host['pts'], b_pts[-1][0], b_pts[-1][1])
        self._branch_end = 'start' if p0_init['dist'] <= p1_init['dist'] else 'end'
        self._rebuild_host_chain()
        b_end_pt = b_pts[0] if self._branch_end == 'start' else b_pts[-1]
        if self._host_kerb_chain is not None:
            self._landing_station = float(
                project_point_onto_polyline(self._host_kerb_chain['edge_pts'], b_end_pt[0], b_end_pt[1])['station']
            )
        else:
            h_pts = self._host_chain['center_pts'] if self._host_chain else new_host['pts']
            self._landing_station = float(project_point_onto_polyline(h_pts, b_end_pt[0], b_end_pt[1])['station'])
        self.widthAdopted.emit(float(self._branch['width_m']))
        self._refresh_rubberbands()
        self.stateChanged.emit()
        return True

    def _apply_colors(self):
        fill_hex, accent_hex = _STYLE_BY_KEY.get(self._corridor_type, ('#475569', '#F59E0B'))
        fc = QColor(fill_hex)
        fc.setAlpha(135)
        sc = QColor(accent_hex)
        sc.setAlpha(245)
        self._apron_rb.setFillColor(fc)
        self._apron_rb.setStrokeColor(sc)

    def _clear_rubberbands(self):
        self._host_hl_rb.reset(_LINE_GEOM)
        self._branch_hl_rb.reset(_LINE_GEOM)
        self._apron_rb.reset(_POLY_GEOM)
        self._center_rb.reset(_LINE_GEOM)
        self._handle_l_rb.reset(_POINT_GEOM)
        self._handle_r_rb.reset(_POINT_GEOM)
        self._handle_branch_rb.reset(_POINT_GEOM)
        self._handle_branch_a_rb.reset(_POINT_GEOM)
        self._handle_fl_rb.reset(_POINT_GEOM)
        self._handle_fr_rb.reset(_POINT_GEOM)
        self._handle_wl_rb.reset(_POINT_GEOM)
        self._handle_wr_rb.reset(_POINT_GEOM)

    def cleanup(self):
        self._clear_rubberbands()
        for rb in (
            self._host_hl_rb,
            self._branch_hl_rb,
            self._apron_rb,
            self._center_rb,
            self._handle_l_rb,
            self._handle_r_rb,
            self._handle_branch_rb,
            self._handle_branch_a_rb,
            self._handle_fl_rb,
            self._handle_fr_rb,
            self._handle_wl_rb,
            self._handle_wr_rb,
        ):
            try:
                self.canvas.scene().removeItem(rb)
            except Exception:
                pass

    def _to_layer_pt(self, event) -> QgsPointXY:
        pt = self.toMapCoordinates(event.pos())
        if self._layer is not None:
            c_crs = self.canvas.mapSettings().destinationCrs()
            l_crs = self._layer.crs()
            if c_crs.isValid() and l_crs.isValid() and c_crs != l_crs:
                try:
                    return QgsCoordinateTransform(c_crs, l_crs, QgsProject.instance()).transform(pt)
                except Exception:
                    pass
        return pt

    def _layer_pt_to_canvas(self, x: float, y: float) -> QgsPointXY:
        pt = QgsPointXY(float(x), float(y))
        if self._layer is not None:
            c_crs = self.canvas.mapSettings().destinationCrs()
            l_crs = self._layer.crs()
            if c_crs.isValid() and l_crs.isValid() and c_crs != l_crs:
                try:
                    return QgsCoordinateTransform(l_crs, c_crs, QgsProject.instance()).transform(pt)
                except Exception:
                    pass
        return pt

    def _geom_to_canvas(self, geom: QgsGeometry) -> QgsGeometry:
        if self._layer is not None and geom and not geom.isEmpty():
            c_crs = self.canvas.mapSettings().destinationCrs()
            l_crs = self._layer.crs()
            if c_crs.isValid() and l_crs.isValid() and c_crs != l_crs:
                g = QgsGeometry(geom)
                try:
                    g.transform(QgsCoordinateTransform(l_crs, c_crs, QgsProject.instance()))
                    return g
                except Exception:
                    pass
        return geom

    def can_commit(self) -> bool:
        return self._phase == 'sculpting' and self._last_solution is not None

    def can_swap(self) -> bool:
        return (
            self._phase == 'sculpting'
            and self._pair_type == 'corridor_pair'
            and self._junction_kind not in ('taper_connector', 'corridor_bend')
            and self._host is not None
            and self._branch is not None
            and self._host.get('kind') == 'corridor'
            and str(self._host.get('corridor_type', '')).lower() == str(self._branch.get('corridor_type', '')).lower()
        )

    def phase(self) -> str:
        return self._phase

    def pair_type(self) -> str:
        return self._pair_type

    def effective_junction_kind(self) -> str:
        if self._pair_type == 'roundabout_pair':
            return 'dual_roundabout_slip' if self._junction_kind == 'dual_roundabout_slip' else 'roundabout_slip'
        if self._junction_kind == 'taper_connector':
            return 'taper_connector'
        if self._junction_kind == 'corridor_bend':
            return 'corridor_bend'
        return 'slip_lane' if self._junction_kind == 'slip_lane' else 'junction'

    def main_corridor_type(self) -> str:
        return self._corridor_type

    def adopted_branch_width(self) -> float:
        return float(self._branch['width_m']) if self._branch is not None else 10.0

    def adopted_connector_widths(self) -> tuple:
        wa = float(self._host['width_m']) if self._host is not None and 'width_m' in self._host else 0.0
        wb = float(self._branch['width_m']) if self._branch is not None and 'width_m' in self._branch else 0.0
        return wa, wb

    def last_solution(self):
        return self._last_solution

    def reset_state(self):
        self._phase = 'awaiting_first'
        self._first_elem = None
        self._host = None
        self._host_chain = None
        self._host_kerb_chain = None
        self._host_end = 'end'
        self._branch = None
        self._branch_end = 'start'
        self._pair_type = ''
        self._landing_station = None
        self._landing_angle_rad = None
        self._landing_angle_left_rad = None
        self._landing_angle_right_rad = None
        self._dragging_handle = None
        self._handle_l_pt = None
        self._handle_r_pt = None
        self._handle_branch_pt = None
        self._handle_a_pt = None
        self._handle_fl_pt = None
        self._handle_fr_pt = None
        self._handle_wl_pt = None
        self._handle_wr_pt = None
        self._drag_fillet_frame = None
        self._drag_fillet_start = None
        self._drag_outer_pts = None
        self._drag_bend_frame = None
        self._drag_bend_seg_start = None
        self._bend_orig_host_pts = None
        self._bend_orig_branch_pts = None
        self._host_pts_modified = False
        self._branch_pts_modified = False
        self._last_solution = None
        self._clear_rubberbands()
        self.stateChanged.emit()

    def modified_branch_corridor_update(self):
        """Return (branch_fid, updated_pts_list) if the user dragged the branch-end handle, else None."""
        if not self._branch_pts_modified or self._branch is None:
            return None
        fid = self._branch.get('fid', -1)
        pts = self._branch.get('pts') or []
        if fid is None or int(fid) < 0 or len(pts) < 2:
            return None
        return (int(fid), [tuple(p) for p in pts])

    def modified_corridor_updates(self) -> list:
        """Return list of (fid, updated_pts_list) for any parent corridors moved via Orange endpoint handles."""
        updates = []
        if self._host_pts_modified and self._host is not None and self._host.get('kind') == 'corridor':
            fid_h = self._host.get('fid', -1)
            pts_h = self._host.get('pts') or []
            if fid_h is not None and int(fid_h) >= 0 and len(pts_h) >= 2:
                updates.append((int(fid_h), [tuple(p) for p in pts_h]))
        if self._branch_pts_modified and self._branch is not None and self._branch.get('kind') == 'corridor':
            fid_b = self._branch.get('fid', -1)
            pts_b = self._branch.get('pts') or []
            if fid_b is not None and int(fid_b) >= 0 and len(pts_b) >= 2:
                updates.append((int(fid_b), [tuple(p) for p in pts_b]))
        return updates

    def clear_branch_modified(self):
        self._host_pts_modified = False
        self._branch_pts_modified = False
        if self._host is not None and self._host.get('kind') == 'corridor':
            self._bend_orig_host_pts = [tuple(p) for p in (self._host.get('pts') or [])]
        if self._branch is not None and self._branch.get('kind') == 'corridor':
            self._bend_orig_branch_pts = [tuple(p) for p in (self._branch.get('pts') or [])]

    def _highlight_element(self, rb: QgsRubberBand, elem: dict):
        rb.reset(_LINE_GEOM)
        if elem is None:
            return
        if elem['kind'] in ('corridor', 'bend', 'taper'):
            pts = elem.get('center_pts') or elem.get('pts') or []
            if len(pts) >= 2:
                g = QgsGeometry.fromPolylineXY(_ring_to_qgs_pts(pts))
                rb.setToGeometry(self._geom_to_canvas(g), None)
        elif elem['kind'] == 'layby':
            pts = elem.get('outer_boundary_pts') or elem.get('outer_edge') or elem.get('polygon_ring') or []
            if len(pts) >= 2:
                g = QgsGeometry.fromPolylineXY(_ring_to_qgs_pts(pts))
                rb.setToGeometry(self._geom_to_canvas(g), None)
        elif elem['kind'] == 'junction':
            parts = []
            for k_side in ('lhs_pts', 'rhs_pts'):
                s_pts = elem.get(k_side) or []
                if len(s_pts) >= 2:
                    parts.append(_ring_to_qgs_pts(s_pts))
            if parts:
                g = QgsGeometry.fromMultiPolylineXY(parts)
                rb.setToGeometry(self._geom_to_canvas(g), None)
            elif len(elem.get('polygon_ring') or []) >= 2:
                g = QgsGeometry.fromPolylineXY(_ring_to_qgs_pts(elem['polygon_ring']))
                rb.setToGeometry(self._geom_to_canvas(g), None)
        elif elem['kind'] == 'roundabout':
            ring = _sample_circle_arc_pts(elem['cx'], elem['cy'], elem['outer_radius_m'], 0.0, 2.0 * math.pi, step_m=2.0)
            g = QgsGeometry.fromPolylineXY(_ring_to_qgs_pts(ring))
            rb.setToGeometry(self._geom_to_canvas(g), None)

    def _solve_current(self):
        if self._phase != 'sculpting' or self._host is None or self._branch is None:
            return None
        b_gap = float(self._branch.get('sample_gap_m', 12.0))
        if self._pair_type == 'roundabout_pair':
            r_in = self._host.get('inner_radius_m')
            if self._junction_kind == 'dual_roundabout_slip':
                sol = solve_roundabout_dual_slip(
                    cx=self._host['cx'],
                    cy=self._host['cy'],
                    outer_radius_m=self._host['outer_radius_m'],
                    branch_pts=self._branch['pts'],
                    branch_width_m=self._branch['width_m'],
                    branch_end=self._branch_end,
                    slip_width_m=self._slip_width_m,
                    slip_width_right_m=self._slip_width_right_m,
                    landing_angle_left_rad=self._landing_angle_left_rad,
                    landing_angle_right_rad=self._landing_angle_right_rad,
                    fillet_left_m=self._fillet_left_m,
                    fillet_right_m=self._fillet_right_m,
                    branch_sample_gap_m=b_gap,
                    inner_radius_m=r_in,
                )
                if sol:
                    self._landing_angle_left_rad = sol['landing_angle_left_rad']
                    self._landing_angle_right_rad = sol['landing_angle_right_rad']
                return sol
            sol = solve_roundabout_single_slip(
                cx=self._host['cx'],
                cy=self._host['cy'],
                outer_radius_m=self._host['outer_radius_m'],
                branch_pts=self._branch['pts'],
                branch_width_m=self._branch['width_m'],
                branch_end=self._branch_end,
                landing_angle_rad=self._landing_angle_rad,
                fillet_left_m=self._fillet_left_m,
                fillet_right_m=self._fillet_right_m,
                branch_sample_gap_m=b_gap,
                slip_width_m=self._slip_width_m,
                inner_radius_m=r_in,
            )
            if sol:
                self._landing_angle_rad = sol['landing_angle_rad']
            return sol

        if self._junction_kind == 'taper_connector':
            h_gap = float(self._host.get('sample_gap_m', 12.0))
            return solve_tapered_connector(
                pts_a=self._host['pts'],
                width_a_m=self._host['width_m'],
                end_a=self._host_end,
                pts_b=self._branch['pts'],
                width_b_m=self._branch['width_m'],
                end_b=self._branch_end,
                sample_gap_a_m=h_gap,
                sample_gap_b_m=b_gap,
            )

        if self._junction_kind == 'corridor_bend':
            h_gap = float(self._host.get('sample_gap_m', 12.0))
            base_a = self._bend_orig_host_pts if self._bend_orig_host_pts else self._host['pts']
            base_b = self._bend_orig_branch_pts if self._bend_orig_branch_pts else self._branch['pts']
            sol = solve_corridor_bend(
                pts_a=base_a,
                width_a_m=self._host['width_m'],
                end_a=self._host_end,
                pts_b=base_b,
                width_b_m=self._branch['width_m'],
                end_b=self._branch_end,
                fillet_radius_m=self._bend_radius_m,
                bend_segments=self._bend_segments,
                lead_tangent_m=self._bend_lead_m,
                trail_tangent_m=self._bend_trail_m,
                sample_gap_a_m=h_gap,
                sample_gap_b_m=b_gap,
            )
            if sol:
                self._bend_radius_m = float(sol.get('fillet_radius_m', self._bend_radius_m))
                self._bend_segments = int(sol.get('bend_segments', self._bend_segments))
                self._bend_lead_m = float(sol.get('lead_tangent_m', 0.0))
                self._bend_trail_m = float(sol.get('trail_tangent_m', 0.0))
                adj_a = sol.get('adjusted_pts_a')
                adj_b = sol.get('adjusted_pts_b')
                if adj_a and len(adj_a) >= 2:
                    self._host = dict(self._host)
                    self._host['pts'] = list(adj_a)
                    end_idx_a = 0 if self._host_end == 'start' else -1
                    self._host_pts_modified = (
                        math.hypot(adj_a[end_idx_a][0] - base_a[end_idx_a][0], adj_a[end_idx_a][1] - base_a[end_idx_a][1]) > 1e-3
                    )
                if adj_b and len(adj_b) >= 2:
                    self._branch = dict(self._branch)
                    self._branch['pts'] = list(adj_b)
                    end_idx_b = 0 if self._branch_end == 'start' else -1
                    self._branch_pts_modified = (
                        math.hypot(adj_b[end_idx_b][0] - base_b[end_idx_b][0], adj_b[end_idx_b][1] - base_b[end_idx_b][1]) > 1e-3
                    )
            return sol

        if self._host_kerb_chain is not None:
            sol = solve_corridor_pair_junction_on_kerb(
                kerb_chain=self._host_kerb_chain,
                branch_pts=self._branch['pts'],
                branch_width_m=self._branch['width_m'],
                branch_end=self._branch_end,
                landing_station=self._landing_station,
                fillet_left_m=self._fillet_left_m,
                fillet_right_m=self._fillet_right_m,
                branch_sample_gap_m=b_gap,
                junction_kind=self.effective_junction_kind(),
            )
            if sol:
                self._landing_station = sol['landing_station']
            return sol

        chain = self._host_chain
        h_pts = chain['center_pts'] if chain else (self._host.get('center_pts') or self._host['pts'])
        h_w = chain['avg_width_m'] if chain else float(self._host['width_m'])
        h_widths = chain['widths'] if chain else self._host.get('widths')
        h_lhs = chain['lhs_pts'] if chain else self._host.get('lhs_pts')
        h_rhs = chain['rhs_pts'] if chain else self._host.get('rhs_pts')
        sol = solve_corridor_pair_junction(
            host_pts=h_pts,
            host_width_m=h_w,
            branch_pts=self._branch['pts'],
            branch_width_m=self._branch['width_m'],
            branch_end=self._branch_end,
            landing_station=self._landing_station,
            fillet_left_m=self._fillet_left_m,
            fillet_right_m=self._fillet_right_m,
            branch_sample_gap_m=b_gap,
            junction_kind=self.effective_junction_kind(),
            host_widths=h_widths,
            host_lhs_pts=h_lhs,
            host_rhs_pts=h_rhs,
        )
        if sol:
            self._landing_station = sol['landing_station']
        return sol

    def build_layer_geometry_and_meta(self) -> tuple:
        if not self.can_commit():
            return None, {}
        sol = self._solve_current()
        if not sol or not sol.get('polygon_ring'):
            return None, {}
        rings = [_ring_to_qgs_pts(sol['polygon_ring'])]
        for hr in (sol.get('holes') or []):
            if len(hr) >= 4:
                rings.append(_ring_to_qgs_pts(hr))
        poly = QgsGeometry.fromPolygonXY(rings)

        meta = {
            'solver_version': '4.0',
            'auto_generated': False,
            'corridor_type': self._corridor_type,
            'host_corridor_type': str(self._host.get('corridor_type', self._corridor_type)).strip().lower() if self._host is not None else self._corridor_type,
            'pair_mode': sol['mode'],
            'branch_id': self._branch['id'],
            'branch_fid': self._branch['fid'],
            'branch_end': self._branch_end,
            'branch_width_m': float(self._branch['width_m']),
            'branch_sample_gap_m': float(self._branch.get('sample_gap_m', 12.0)),
            'branch_pts': list(self._branch['pts']),
            'branch_clip_dist': float(sol.get('branch_clip_dist', 0.0)),
            'fillet_left_m': float(self._fillet_left_m),
            'fillet_right_m': float(self._fillet_right_m),
            'sample_step_m': float(sol.get('sample_step_m', 6.0)),
        }
        if self._pair_type == 'roundabout_pair':
            meta.update({
                'anchor_kind': 'roundabout',
                'rb_fid': self._host['fid'],
                'rb_cx': float(self._host['cx']),
                'rb_cy': float(self._host['cy']),
                'rb_outer_radius_m': float(self._host['outer_radius_m']),
                'rb_inner_radius_m': float(self._host.get('inner_radius_m', self._host['outer_radius_m'] * 0.56)),
                'slip_width_m': float(self._slip_width_m),
            })
            if sol['mode'] == 'dual_roundabout_slip':
                meta.update({
                    'slip_width_right_m': float(self._slip_width_right_m),
                    'landing_angle_left_rad': float(sol['landing_angle_left_rad']),
                    'landing_angle_right_rad': float(sol['landing_angle_right_rad']),
                    'has_island': bool(sol.get('has_island', False)),
                })
            else:
                meta['landing_angle_rad'] = float(sol['landing_angle_rad'])
        elif sol['mode'] == 'taper_connector':
            meta.update({
                'anchor_kind': 'corridor',
                'host_id': self._host['id'],
                'host_fid': self._host['fid'],
                'host_end': self._host_end,
                'end_a': self._host_end,
                'end_b': self._branch_end,
                'host_width_m': float(self._host['width_m']),
                'width_a_m': float(sol.get('width_a_m', self._host['width_m'])),
                'width_b_m': float(sol.get('width_b_m', self._branch['width_m'])),
                'host_sample_gap_m': float(self._host.get('sample_gap_m', 12.0)),
                'host_pts': list(self._host['pts']),
                'main_id': self._host['id'],
                'main_width_m': float(self._host['width_m']),
                'outside_side': str(sol.get('outside_side', '')),
                'curve_radius_m': float(sol.get('curve_radius_m', 0.0)),
                'tangent_ext_a_m': float(sol.get('tangent_ext_a_m', 0.0)),
                'tangent_ext_b_m': float(sol.get('tangent_ext_b_m', 0.0)),
                'deflection_deg': float(sol.get('deflection_deg', 0.0)),
            })
        elif sol['mode'] == 'corridor_bend':
            meta.update({
                'anchor_kind': 'corridor',
                'host_id': self._host['id'],
                'host_fid': self._host['fid'],
                'host_end': self._host_end,
                'end_a': self._host_end,
                'end_b': self._branch_end,
                'host_width_m': float(self._host['width_m']),
                'width_a_m': float(sol.get('width_a_m', self._host['width_m'])),
                'width_b_m': float(sol.get('width_b_m', self._branch['width_m'])),
                'host_sample_gap_m': float(self._host.get('sample_gap_m', 12.0)),
                'host_pts': list(self._host['pts']),
                'branch_pts': list(self._branch['pts']),
                'main_id': self._host['id'],
                'main_width_m': float(self._host['width_m']),
                'fillet_radius_m': float(sol.get('fillet_radius_m', self._bend_radius_m)),
                'bend_segments': int(sol.get('bend_segments', self._bend_segments)),
                'lead_tangent_m': float(sol.get('lead_tangent_m', 0.0)),
                'trail_tangent_m': float(sol.get('trail_tangent_m', 0.0)),
                'deflection_deg': float(sol.get('deflection_deg', 0.0)),
                'host_clip_dist': 0.0,
                'branch_clip_dist': 0.0,
            })
        else:
            if self._host_kerb_chain is not None and sol.get('kerb_mode'):
                kc = self._host_kerb_chain
                members_meta = [
                    {
                        'piece_kind': m['piece_kind'],
                        'id': m['id'],
                        'fid': m['fid'],
                        's_start': m['s_start'],
                        's_end': m['s_end'],
                        'reversed': bool(m.get('reversed', False)),
                    }
                    for m in (kc.get('members') or [])
                ]
                dep_fids = []
                seen_dep = set()
                for hit in map_kerb_interval_to_members(
                    kc.get('members') or [], float(sol.get('host_s_lo', 0.0)), float(sol.get('host_s_hi', 0.0))
                ):
                    if hit.get('piece_kind') in ('layby', 'junction_lhs', 'junction_rhs'):
                        hf = hit.get('fid')
                        if hf is not None and int(hf) >= 0 and int(hf) not in seen_dep:
                            seen_dep.add(int(hf))
                            dep_fids.append(int(hf))
                if self._host.get('kind') in ('layby', 'junction'):
                    hf0 = self._host.get('fid')
                    if hf0 is not None and int(hf0) >= 0 and int(hf0) not in seen_dep:
                        seen_dep.add(int(hf0))
                        dep_fids.append(int(hf0))
                l_pt = sol.get('landing_pt')
                h_w_loc = float(sol.get('local_host_width_m', kc.get('avg_width_m', self._host.get('width_m', 12.0))))
                meta.update({
                    'anchor_kind': 'corridor',
                    'kerb_mode': True,
                    'host_kind': str(self._host.get('kind', 'corridor')),
                    'host_id': self._host['id'],
                    'host_fid': self._host['fid'],
                    'host_width_m': h_w_loc,
                    'host_sample_gap_m': float(self._host.get('sample_gap_m', 12.0)),
                    'host_pts': [list(p) for p in kc['center_pts']],
                    'host_kerb_pts': [list(p) for p in kc['edge_pts']],
                    'host_kerb_center_pts': [list(p) for p in kc['center_pts']],
                    'host_chain_members': members_meta,
                    'depends_on_fids': dep_fids,
                    'landing_station': float(sol['landing_station']),
                    'landing_pt': [float(l_pt[0]), float(l_pt[1])] if l_pt is not None else None,
                    'main_id': self._host['id'],
                    'main_width_m': h_w_loc,
                })
            else:
                chain = self._host_chain
                h_pts = chain['center_pts'] if chain else (self._host.get('center_pts') or self._host['pts'])
                h_w = chain['avg_width_m'] if chain else float(self._host['width_m'])
                h_widths = chain['widths'] if chain else self._host.get('widths')
                h_lhs = chain['lhs_pts'] if chain else self._host.get('lhs_pts')
                h_rhs = chain['rhs_pts'] if chain else self._host.get('rhs_pts')
                members_meta = [
                    {
                        'piece_kind': m['piece_kind'],
                        'id': m['id'],
                        'fid': m['fid'],
                        's_start': m['s_start'],
                        's_end': m['s_end'],
                        'reversed': bool(m['reversed']),
                    }
                    for m in ((chain or {}).get('members') or [])
                ]
                l_pt = sol.get('landing_pt')
                meta.update({
                    'anchor_kind': 'corridor',
                    'host_kind': str(self._host.get('kind', 'corridor')),
                    'host_id': self._host['id'],
                    'host_fid': self._host['fid'],
                    'host_width_m': float(sol.get('local_host_width_m', h_w)),
                    'host_sample_gap_m': float(self._host.get('sample_gap_m', 12.0)),
                    'host_pts': list(h_pts),
                    'host_widths': list(h_widths) if h_widths else None,
                    'host_lhs_pts': list(h_lhs) if h_lhs else None,
                    'host_rhs_pts': list(h_rhs) if h_rhs else None,
                    'host_chain_members': members_meta,
                    'landing_station': float(sol['landing_station']),
                    'landing_pt': [float(l_pt[0]), float(l_pt[1])] if l_pt is not None else None,
                    'main_id': self._host['id'],
                    'main_width_m': float(sol.get('local_host_width_m', h_w)),
                })
        return poly, meta

    def _refresh_rubberbands(self):
        self._clear_rubberbands()
        if self._phase == 'awaiting_second' and self._first_elem is not None:
            self._highlight_element(self._host_hl_rb, self._first_elem)
            return
        if self._phase != 'sculpting' or self._host is None or self._branch is None:
            return

        sol = self._solve_current()
        self._last_solution = sol
        if (
            self._pair_type == 'corridor_pair'
            and self._host_kerb_chain is not None
            and self._junction_kind not in ('taper_connector', 'corridor_bend')
            and len(self._host_kerb_chain.get('edge_pts') or []) >= 2
        ):
            cg_host = QgsGeometry.fromPolylineXY(_ring_to_qgs_pts(self._host_kerb_chain['edge_pts']))
            self._host_hl_rb.setToGeometry(self._geom_to_canvas(cg_host), None)
        elif (
            self._pair_type == 'corridor_pair'
            and self._host_chain is not None
            and self._junction_kind not in ('taper_connector', 'corridor_bend')
            and len(self._host_chain.get('center_pts') or []) >= 2
        ):
            cg_host = QgsGeometry.fromPolylineXY(_ring_to_qgs_pts(self._host_chain['center_pts']))
            self._host_hl_rb.setToGeometry(self._geom_to_canvas(cg_host), None)
        else:
            self._highlight_element(self._host_hl_rb, self._host)
        self._highlight_element(self._branch_hl_rb, self._branch)
        if not sol or not sol.get('polygon_ring'):
            return

        rings = [_ring_to_qgs_pts(sol['polygon_ring'])]
        for hr in (sol.get('holes') or []):
            if len(hr) >= 4:
                rings.append(_ring_to_qgs_pts(hr))
        poly = QgsGeometry.fromPolygonXY(rings)
        self._apron_rb.setToGeometry(self._geom_to_canvas(poly), None)

        def _set_pt_rb(rb, pt_xy):
            if pt_xy is not None:
                rb.setToGeometry(
                    self._geom_to_canvas(QgsGeometry.fromPointXY(QgsPointXY(pt_xy[0], pt_xy[1]))),
                    None,
                )

        # Route-alignment centreline(s) & live handles
        self._handle_fl_pt = sol.get('fillet_left_handle_pt')
        self._handle_fr_pt = sol.get('fillet_right_handle_pt')
        self._handle_wl_pt = sol.get('width_left_handle_pt')
        self._handle_wr_pt = sol.get('width_right_handle_pt')

        self._handle_a_pt = None
        if sol['mode'] == 'dual_roundabout_slip':
            parts = []
            if len(sol.get('l_ctr_pts') or []) >= 2:
                parts.append(_ring_to_qgs_pts(sol['l_ctr_pts']))
            if len(sol.get('r_ctr_pts') or []) >= 2:
                parts.append(_ring_to_qgs_pts(sol['r_ctr_pts']))
            if len(sol.get('throat_pts') or []) >= 2:
                parts.append(_ring_to_qgs_pts(sol['throat_pts']))
            if parts:
                cg = QgsGeometry.fromMultiPolylineXY(parts)
                self._center_rb.setToGeometry(self._geom_to_canvas(cg), None)
            self._handle_l_pt = sol['handle_left_pt']
            self._handle_r_pt = sol['handle_right_pt']
            self._handle_branch_pt = sol.get('branch_seam_pt')
        elif sol['mode'] == 'taper_connector':
            cpts = sol.get('center_pts') or []
            if len(cpts) >= 2:
                cg = QgsGeometry.fromPolylineXY(_ring_to_qgs_pts(cpts))
                self._center_rb.setToGeometry(self._geom_to_canvas(cg), None)
            self._handle_l_pt = None
            self._handle_r_pt = None
            self._handle_a_pt = sol.get('handle_a_pt')
            self._handle_branch_pt = sol.get('handle_b_pt')
        elif sol['mode'] == 'corridor_bend':
            cpts = sol.get('center_pts') or []
            if len(cpts) >= 2:
                cg = QgsGeometry.fromPolylineXY(_ring_to_qgs_pts(cpts))
                self._center_rb.setToGeometry(self._geom_to_canvas(cg), None)
            self._handle_l_pt = sol.get('lead_handle_pt')
            self._handle_r_pt = sol.get('trail_handle_pt')
            self._handle_fl_pt = sol.get('radius_handle_pt')
            self._handle_wl_pt = sol.get('seg_handle_pt')
            self._handle_fr_pt = None
            self._handle_wr_pt = None
            self._handle_branch_pt = None
        else:
            cpts = sol.get('center_pts') or []
            if len(cpts) >= 2:
                cg = QgsGeometry.fromPolylineXY(_ring_to_qgs_pts(cpts))
                self._center_rb.setToGeometry(self._geom_to_canvas(cg), None)
            self._handle_l_pt = sol.get('landing_pt')
            self._handle_r_pt = None
            self._handle_branch_pt = (
                sol.get('branch_seam_pt')
                if self._pair_type in ('roundabout_pair', 'corridor_pair')
                else None
            )

        _set_pt_rb(self._handle_l_rb, self._handle_l_pt)
        _set_pt_rb(self._handle_r_rb, self._handle_r_pt)
        _set_pt_rb(self._handle_branch_rb, self._handle_branch_pt)
        _set_pt_rb(self._handle_branch_a_rb, self._handle_a_pt)
        _set_pt_rb(self._handle_fl_rb, self._handle_fl_pt)
        _set_pt_rb(self._handle_fr_rb, self._handle_fr_pt)
        _set_pt_rb(self._handle_wl_rb, self._handle_wl_pt)
        _set_pt_rb(self._handle_wr_rb, self._handle_wr_pt)

    def _pick_element_at(
        self,
        pt: QgsPointXY,
        exclude_id: str = None,
        required_type: str = None,
        allowed_types=None,
        corridor_only_types=None,
        allow_roundabout: bool = True,
        allow_links: bool = False,
    ):
        px, py = pt.x(), pt.y()
        tol_m = max(6.0, self.canvas.mapUnitsPerPixel() * 14.0)
        allowed_set = set(allowed_types) if allowed_types is not None else ({required_type} if required_type else None)
        corr_only_set = set(corridor_only_types) if corridor_only_types is not None else set()

        def _type_ok(ct_val: str, is_corridor: bool) -> bool:
            ct_n = str(ct_val or 'road').strip().lower()
            if allowed_set is not None and ct_n not in allowed_set:
                return False
            if not is_corridor and ct_n in corr_only_set:
                return False
            return True

        best_elem = None
        best_score = float('inf')

        for c in self._corridors:
            if exclude_id and c['id'] == exclude_id:
                continue
            if not _type_ok(c['corridor_type'], is_corridor=True):
                continue
            proj = project_point_onto_polyline(c['pts'], px, py)
            hit_tol = max(tol_m, c['width_m'] * 0.65)
            if proj['dist'] <= hit_tol and proj['dist'] < best_score:
                best_score = proj['dist']
                best_elem = c

        if allow_links:
            for lk in self._links:
                if exclude_id and lk['id'] == exclude_id:
                    continue
                if not _type_ok(lk['corridor_type'], is_corridor=False):
                    continue
                c_pts = lk.get('center_pts') or lk.get('pts') or []
                if len(c_pts) < 2:
                    continue
                proj = project_point_onto_polyline(c_pts, px, py)
                in_poly = _point_in_ring(px, py, lk.get('polygon_ring') or [])
                hit_tol = max(tol_m, float(lk.get('width_m', 12.0)) * 0.70)
                eff_d = proj['dist'] * (0.85 if in_poly else 1.0)
                if (in_poly or proj['dist'] <= hit_tol) and eff_d < best_score:
                    best_score = eff_d
                    best_elem = lk

            for lb in self._laybys:
                if exclude_id and lb['id'] == exclude_id:
                    continue
                if not _type_ok(lb['corridor_type'], is_corridor=False):
                    continue
                o_pts = lb.get('outer_boundary_pts') or lb.get('outer_edge') or []
                if len(o_pts) < 2:
                    continue
                proj = project_point_onto_polyline(o_pts, px, py)
                in_poly = _point_in_ring(px, py, lb.get('polygon_ring') or [])
                eff_d = proj['dist'] * (0.55 if in_poly else 0.90)
                if (in_poly or proj['dist'] <= tol_m) and eff_d < best_score:
                    best_score = eff_d
                    best_elem = lb

            for pj in self._pair_junctions:
                if exclude_id and pj['id'] == exclude_id:
                    continue
                if not _type_ok(pj['corridor_type'], is_corridor=False):
                    continue
                d_min = float('inf')
                for k_side in ('lhs_pts', 'rhs_pts', 'center_pts'):
                    s_pts = pj.get(k_side) or []
                    if len(s_pts) >= 2:
                        d_min = min(d_min, project_point_onto_polyline(s_pts, px, py)['dist'])
                in_poly = _point_in_ring(px, py, pj.get('polygon_ring') or [])
                eff_d = d_min * (0.60 if in_poly else 0.90)
                if (in_poly or d_min <= tol_m) and eff_d < best_score:
                    best_score = eff_d
                    best_elem = pj

        if allow_roundabout:
            for rb in self._roundabouts:
                if exclude_id and rb['id'] == exclude_id:
                    continue
                if not _type_ok(rb['corridor_type'], is_corridor=False):
                    continue
                d_center = math.hypot(px - rb['cx'], py - rb['cy'])
                d_ring = abs(d_center - rb['outer_radius_m'])
                hit_tol = max(tol_m, rb['outer_radius_m'] * 0.45)
                if (d_ring <= hit_tol or d_center <= rb['outer_radius_m'] + tol_m) and d_ring < best_score:
                    best_score = d_ring
                    best_elem = rb

        return best_elem

    def _hit_test_handle(self, event) -> str:
        """Return active draggable handle name or None if mouse press misses all handles."""
        if self._phase != 'sculpting':
            return None
        ev_pos = event.pos()
        m2p = self.canvas.getCoordinateTransform()
        hit_px = 18.0

        def _px_dist(lpt):
            if lpt is None:
                return float('inf')
            cpt = self._layer_pt_to_canvas(lpt[0], lpt[1])
            scr = m2p.transform(cpt)
            return math.hypot(scr.x() - ev_pos.x(), scr.y() - ev_pos.y())

        is_bend = (self._last_solution or {}).get('mode') == 'corridor_bend'
        candidates = []
        if is_bend:
            if self._handle_l_pt is not None:
                candidates.append((_px_dist(self._handle_l_pt), 'bend_lead'))
            if self._handle_r_pt is not None:
                candidates.append((_px_dist(self._handle_r_pt), 'bend_trail'))
            if self._handle_fl_pt is not None:
                candidates.append((_px_dist(self._handle_fl_pt), 'bend_radius'))
            if self._handle_wl_pt is not None:
                candidates.append((_px_dist(self._handle_wl_pt), 'bend_segments'))
        else:
            if self._handle_a_pt is not None:
                candidates.append((_px_dist(self._handle_a_pt), 'conn_end_a'))
                if self._handle_branch_pt is not None:
                    candidates.append((_px_dist(self._handle_branch_pt), 'conn_end_b'))
            elif self._handle_branch_pt is not None:
                candidates.append((_px_dist(self._handle_branch_pt), 'branch_end'))
            if self._handle_r_pt is not None:
                candidates.append((_px_dist(self._handle_l_pt), 'left'))
                candidates.append((_px_dist(self._handle_r_pt), 'right'))
            elif self._handle_l_pt is not None:
                candidates.append((_px_dist(self._handle_l_pt), 'primary'))
            if self._handle_fl_pt is not None:
                candidates.append((_px_dist(self._handle_fl_pt), 'fillet_left'))
            if self._handle_fr_pt is not None:
                candidates.append((_px_dist(self._handle_fr_pt), 'fillet_right'))
            if self._handle_wl_pt is not None:
                candidates.append((_px_dist(self._handle_wl_pt), 'width_left'))
            if self._handle_wr_pt is not None:
                candidates.append((_px_dist(self._handle_wr_pt), 'width_right'))

        if not candidates:
            return None
        candidates.sort(key=lambda item: item[0])
        if candidates[0][0] <= hit_px:
            return candidates[0][1]
        return None

    def _trim_branch_pts_to_seam(self, clip_d: float):
        """Trim buried branch vertices behind clip_d so the dragged endpoint starts right at branch_seam_pt."""
        if self._branch is None or clip_d <= 0.25:
            return
        pts = list(self._branch['pts'])
        if len(pts) < 2:
            return
        tot = polyline_length(pts)
        if clip_d >= tot - 1.0:
            return
        if self._branch_end == 'start':
            sx, sy, _tx, _ty = polyline_point_and_tangent_at_station(pts, clip_d)
            acc = 0.0
            tail = []
            for i in range(len(pts) - 1):
                seg = math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
                if acc + seg > clip_d + 0.25:
                    tail = pts[i + 1:]
                    break
                acc += seg
            new_pts = [(sx, sy)] + list(tail)
        else:
            target_s = tot - clip_d
            sx, sy, _tx, _ty = polyline_point_and_tangent_at_station(pts, target_s)
            acc = 0.0
            head = [pts[0]]
            for i in range(len(pts) - 1):
                seg = math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
                if acc + seg < target_s - 0.25:
                    head.append(pts[i + 1])
                    acc += seg
                else:
                    break
            new_pts = list(head) + [(sx, sy)]
        if len(new_pts) >= 2:
            self._branch = dict(self._branch)
            self._branch['pts'] = new_pts

    def activate(self):
        super().activate()
        self._is_active = True

    def deactivate(self):
        was = self._is_active
        self._is_active = False
        self._dragging_handle = None
        self._clear_rubberbands()
        super().deactivate()
        if was:
            self.toolDeactivated.emit()

    def canvasPressEvent(self, event):
        if event.button() != _LEFT_BTN:
            return
        pt = self._to_layer_pt(event)

        if self._phase == 'awaiting_first':
            allow_rb_first = (self._junction_kind not in ('taper_connector', 'corridor_bend'))
            allow_links_first = (self._junction_kind not in ('taper_connector', 'corridor_bend', 'roundabout_slip', 'dual_roundabout_slip'))
            elem = self._pick_element_at(pt, allow_roundabout=allow_rb_first, allow_links=allow_links_first)
            if elem is None:
                return
            self._first_elem = elem
            self._corridor_type = elem['corridor_type']
            self._phase = 'awaiting_second'
            self._apply_colors()
            self._refresh_rubberbands()
            self.stateChanged.emit()
            return

        if self._phase == 'awaiting_second':
            first_type = str(self._first_elem.get('corridor_type', 'road')).strip().lower()
            first_kind = self._first_elem.get('kind', 'corridor')
            is_connector_mode = self._junction_kind in ('taper_connector', 'corridor_bend')
            allow_rb = (
                first_kind == 'corridor'
                and not is_connector_mode
            )
            allow_links_second = (
                first_kind == 'corridor'
                and self._junction_kind not in ('taper_connector', 'corridor_bend', 'roundabout_slip', 'dual_roundabout_slip')
            )
            allowed_second = {first_type}
            corr_only_second = set()
            if not is_connector_mode:
                if first_type == 'road':
                    allowed_second.add('footpath')
                    corr_only_second.add('footpath')
                elif first_type == 'footpath' and first_kind == 'corridor':
                    allowed_second.add('road')
            elem2 = self._pick_element_at(
                pt,
                exclude_id=self._first_elem['id'],
                allowed_types=allowed_second,
                corridor_only_types=corr_only_second,
                allow_roundabout=allow_rb,
                allow_links=allow_links_second,
            )
            if elem2 is None:
                return
            if not _pair_types_compatible(
                first_type,
                elem2.get('corridor_type', 'road'),
                kind_a=first_kind,
                kind_b=elem2.get('kind', 'corridor'),
                junction_kind=self._junction_kind,
            ):
                return
            roles = detect_pair_roles(self._first_elem, elem2)
            if not roles:
                return
            self._pair_type = roles['pair_type']
            if self._junction_kind in ('taper_connector', 'corridor_bend') and self._pair_type == 'corridor_pair':
                self._host = dict(roles.get('conn_elem_a', roles['host']))
                self._branch = dict(roles.get('conn_elem_b', roles['branch']))
                self._host_end = roles.get('conn_end_a', 'end')
                self._branch_end = roles.get('conn_end_b', 'start')
                self._host_chain = None
                self._host_kerb_chain = None
                if self._junction_kind == 'corridor_bend':
                    self._bend_orig_host_pts = [tuple(p) for p in self._host['pts']]
                    self._bend_orig_branch_pts = [tuple(p) for p in self._branch['pts']]
                    self._bend_lead_m = None
                    self._bend_trail_m = None
            else:
                self._host = roles['host']
                self._branch = roles['branch']
                self._host_end = roles.get('conn_end_a', 'end')
                self._branch_end = roles['branch_end']
                self._rebuild_host_chain()
            self._corridor_type = self._branch['corridor_type']
            if (
                self._pair_type == 'corridor_pair'
                and self._host_kerb_chain is not None
                and self._junction_kind not in ('taper_connector', 'corridor_bend')
            ):
                b_end_pt = self._branch['pts'][0] if self._branch_end == 'start' else self._branch['pts'][-1]
                self._landing_station = float(
                    project_point_onto_polyline(self._host_kerb_chain['edge_pts'], b_end_pt[0], b_end_pt[1])['station']
                )
            elif (
                self._pair_type == 'corridor_pair'
                and self._host_chain is not None
                and self._junction_kind not in ('taper_connector', 'corridor_bend')
            ):
                b_end_pt = self._branch['pts'][0] if self._branch_end == 'start' else self._branch['pts'][-1]
                self._landing_station = float(
                    project_point_onto_polyline(self._host_chain['center_pts'], b_end_pt[0], b_end_pt[1])['station']
                )
            else:
                self._landing_station = roles.get('initial_landing_station')
            self._landing_angle_rad = roles.get('initial_landing_angle_rad')
            self._landing_angle_left_rad = None
            self._landing_angle_right_rad = None
            self._phase = 'sculpting'
            self._apply_colors()
            self.widthAdopted.emit(float(self._branch['width_m']))
            self.pairTypeChanged.emit(self._pair_type)
            self._refresh_rubberbands()
            if self._junction_kind == 'corridor_bend' and self._last_solution:
                self.bendParamsDragged.emit(
                    float(self._bend_radius_m),
                    int(self._bend_segments),
                    float(self._bend_lead_m or 0.0),
                    float(self._bend_trail_m or 0.0),
                )
            self.stateChanged.emit()
            return

        if self._phase == 'sculpting':
            hit = self._hit_test_handle(event)
            if hit is not None:
                sol = self._last_solution or {}
                if hit == 'branch_end' and sol:
                    self._trim_branch_pts_to_seam(float(sol.get('branch_clip_dist', 0.0)))
                elif hit in ('bend_lead', 'bend_trail', 'bend_radius'):
                    self._drag_bend_frame = sol.get('bend_drag_frame')
                elif hit == 'bend_segments':
                    ev_pos = event.pos()
                    m2p = self.canvas.getCoordinateTransform()
                    c_pt = sol.get('arc_center_pt')
                    h_pt = sol.get('seg_handle_pt')
                    sux, suy = 0.0, -1.0
                    if c_pt is not None and h_pt is not None:
                        sc = m2p.transform(self._layer_pt_to_canvas(c_pt[0], c_pt[1]))
                        sh = m2p.transform(self._layer_pt_to_canvas(h_pt[0], h_pt[1]))
                        sdx, sdy = float(sh.x() - sc.x()), float(sh.y() - sc.y())
                        sl = math.hypot(sdx, sdy)
                        if sl > 1e-3:
                            sux, suy = sdx / sl, sdy / sl
                    self._drag_bend_seg_start = (float(ev_pos.x()), float(ev_pos.y()), int(self._bend_segments), sux, suy)
                elif hit == 'fillet_left':
                    self._drag_fillet_frame = sol.get('fillet_left_frame')
                    self._drag_fillet_start = (
                        float(pt.x()),
                        float(pt.y()),
                        float(self._fillet_left_m),
                        sol.get('landing_pt') or sol.get('branch_seam_pt') or (float(pt.x()), float(pt.y())),
                    )
                elif hit == 'fillet_right':
                    self._drag_fillet_frame = sol.get('fillet_right_frame')
                    self._drag_fillet_start = (
                        float(pt.x()),
                        float(pt.y()),
                        float(self._fillet_right_m),
                        sol.get('landing_pt') or sol.get('branch_seam_pt') or (float(pt.x()), float(pt.y())),
                    )
                elif hit == 'width_left':
                    self._drag_outer_pts = list(sol.get('l_out_pts') or [])
                elif hit == 'width_right':
                    self._drag_outer_pts = list(sol.get('r_out_pts') or [])
                self._dragging_handle = hit
                self.setCursor(_POINTING_CURSOR)

    def canvasMoveEvent(self, event):
        if self._phase != 'sculpting':
            return
        if self._dragging_handle is None:
            hit = self._hit_test_handle(event)
            self.setCursor(_POINTING_CURSOR if hit is not None else _CROSS_CURSOR)
            return

        pt = self._to_layer_pt(event)
        mx, my = float(pt.x()), float(pt.y())

        if self._dragging_handle == 'bend_radius' and self._drag_bend_frame is not None:
            pi_pt, bis_dir, k_bis, r_cap, _pc_pt, _pt_pt, _t_a, _t_b = self._drag_bend_frame
            p_bis = (mx - pi_pt[0]) * bis_dir[0] + (my - pi_pt[1]) * bis_dir[1]
            r_new = round(max(0.5, min(min(500.0, float(r_cap)), p_bis / max(0.02, float(k_bis)))), 1)
            self._bend_radius_m = r_new
            self._refresh_rubberbands()
            self.bendParamsDragged.emit(
                float(self._bend_radius_m),
                int(self._bend_segments),
                float(self._bend_lead_m or 0.0),
                float(self._bend_trail_m or 0.0),
            )
            return

        if self._dragging_handle == 'bend_lead' and self._drag_bend_frame is not None:
            _pi_pt, _bis_dir, _k_bis, _r_cap, pc_pt, _pt_pt, t_a, _t_b = self._drag_bend_frame
            l_new = round(max(0.0, min(500.0, (pc_pt[0] - mx) * t_a[0] + (pc_pt[1] - my) * t_a[1])), 1)
            self._bend_lead_m = l_new
            self._refresh_rubberbands()
            self.bendParamsDragged.emit(
                float(self._bend_radius_m),
                int(self._bend_segments),
                float(self._bend_lead_m or 0.0),
                float(self._bend_trail_m or 0.0),
            )
            return

        if self._dragging_handle == 'bend_trail' and self._drag_bend_frame is not None:
            _pi_pt, _bis_dir, _k_bis, _r_cap, _pc_pt, pt_pt, _t_a, t_b = self._drag_bend_frame
            t_new = round(max(0.0, min(500.0, (mx - pt_pt[0]) * t_b[0] + (my - pt_pt[1]) * t_b[1])), 1)
            self._bend_trail_m = t_new
            self._refresh_rubberbands()
            self.bendParamsDragged.emit(
                float(self._bend_radius_m),
                int(self._bend_segments),
                float(self._bend_lead_m or 0.0),
                float(self._bend_trail_m or 0.0),
            )
            return

        if self._dragging_handle == 'bend_segments' and self._drag_bend_seg_start is not None:
            sx0, sy0, start_segs, sux, suy = self._drag_bend_seg_start
            ev_pos = event.pos()
            delta_px = (float(ev_pos.x()) - sx0) * sux + (float(ev_pos.y()) - sy0) * suy
            new_segs = max(1, min(64, int(round(start_segs + delta_px / 10.0))))
            if new_segs != self._bend_segments:
                self._bend_segments = new_segs
                self._refresh_rubberbands()
                self.bendParamsDragged.emit(
                    float(self._bend_radius_m),
                    int(self._bend_segments),
                    float(self._bend_lead_m or 0.0),
                    float(self._bend_trail_m or 0.0),
                )
            return

        if self._dragging_handle == 'conn_end_a' and self._host is not None:
            pts = list(self._host['pts'])
            if len(pts) >= 2:
                adj_idx = 1 if self._host_end == 'start' else -2
                if math.hypot(mx - pts[adj_idx][0], my - pts[adj_idx][1]) >= 0.5:
                    if self._host_end == 'start':
                        pts[0] = (mx, my)
                    else:
                        pts[-1] = (mx, my)
                    self._host = dict(self._host)
                    self._host['pts'] = pts
                    self._host_pts_modified = True
                    self._refresh_rubberbands()
            return

        if self._dragging_handle == 'conn_end_b' and self._branch is not None:
            pts = list(self._branch['pts'])
            if len(pts) >= 2:
                adj_idx = 1 if self._branch_end == 'start' else -2
                if math.hypot(mx - pts[adj_idx][0], my - pts[adj_idx][1]) >= 0.5:
                    if self._branch_end == 'start':
                        pts[0] = (mx, my)
                    else:
                        pts[-1] = (mx, my)
                    self._branch = dict(self._branch)
                    self._branch['pts'] = pts
                    self._branch_pts_modified = True
                    self._refresh_rubberbands()
            return

        if self._dragging_handle == 'branch_end' and self._branch is not None and self._host is not None:
            if self._pair_type == 'roundabout_pair':
                dx = mx - float(self._host['cx'])
                dy = my - float(self._host['cy'])
                dist_c = math.hypot(dx, dy)
                min_r = float(self._host['outer_radius_m']) + 2.0
                if dist_c < min_r:
                    if dist_c < 1e-6:
                        dx, dy, dist_c = 1.0, 0.0, 1.0
                    mx = float(self._host['cx']) + (dx / dist_c) * min_r
                    my = float(self._host['cy']) + (dy / dist_c) * min_r
            elif self._pair_type == 'corridor_pair':
                if self._host_kerb_chain is not None:
                    proj_k = project_point_onto_polyline(self._host_kerb_chain['edge_pts'], mx, my)
                    out_nx, out_ny = -proj_k['ty'], proj_k['tx']
                    signed_d = (mx - proj_k['foot_x']) * out_nx + (my - proj_k['foot_y']) * out_ny
                    if signed_d < 1.8:
                        mx += out_nx * (1.8 - signed_d)
                        my += out_ny * (1.8 - signed_d)
                else:
                    chain = self._host_chain
                    h_pts = chain['center_pts'] if chain else (self._host.get('center_pts') or self._host['pts'])
                    h_w = chain['avg_width_m'] if chain else float(self._host['width_m'])
                    h_widths = chain['widths'] if chain else self._host.get('widths')
                    h_lhs = chain['lhs_pts'] if chain else self._host.get('lhs_pts')
                    h_rhs = chain['rhs_pts'] if chain else self._host.get('rhs_pts')
                    proj_h = project_point_onto_polyline(h_pts, mx, my)
                    _ex, _ey, _etx, _ety, _cx, _cy, local_hw = _composite_width_and_edge_at_station(
                        h_pts,
                        proj_h['station'],
                        h_w,
                        proj_h['side_sign'],
                        widths=h_widths,
                        lhs_pts=h_lhs,
                        rhs_pts=h_rhs,
                    )
                    min_clear = local_hw + 1.8
                    dx = mx - proj_h['foot_x']
                    dy = my - proj_h['foot_y']
                    d_cl = math.hypot(dx, dy)
                    if d_cl < min_clear:
                        if d_cl < 1e-6:
                            nx_c = -proj_h['ty'] * proj_h['side_sign']
                            ny_c = proj_h['tx'] * proj_h['side_sign']
                            mx = proj_h['foot_x'] + nx_c * min_clear
                            my = proj_h['foot_y'] + ny_c * min_clear
                        else:
                            mx = proj_h['foot_x'] + (dx / d_cl) * min_clear
                            my = proj_h['foot_y'] + (dy / d_cl) * min_clear
            pts = list(self._branch['pts'])
            if len(pts) >= 2:
                adj_idx = 1 if self._branch_end == 'start' else -2
                if math.hypot(mx - pts[adj_idx][0], my - pts[adj_idx][1]) >= 0.5:
                    if self._branch_end == 'start':
                        pts[0] = (mx, my)
                    else:
                        pts[-1] = (mx, my)
                    self._branch = dict(self._branch)
                    self._branch['pts'] = pts
                    self._branch_pts_modified = True
                    self._refresh_rubberbands()
            return

        if self._dragging_handle in ('fillet_left', 'fillet_right'):
            is_left = (self._dragging_handle == 'fillet_left')
            if self._drag_fillet_frame is not None:
                chord_mid, apex, k_scale = self._drag_fillet_frame
                vx = apex[0] - chord_mid[0]
                vy = apex[1] - chord_mid[1]
                v2 = vx * vx + vy * vy
                if v2 > 1e-6:
                    t_proj = ((mx - chord_mid[0]) * vx + (my - chord_mid[1]) * vy) / v2
                    w_target = max(0.16, min(0.92, t_proj / 0.75))
                    r_val = float(k_scale) * (0.80 / max(0.02, w_target - 0.14) - 1.0)
                    r_new = round(max(0.5, min(80.0, r_val)), 1)
                    if is_left:
                        self._fillet_left_m = r_new
                    else:
                        self._fillet_right_m = r_new
                    self.paramsDragged.emit(
                        self._fillet_left_m,
                        self._fillet_right_m,
                        self._slip_width_m,
                        self._slip_width_right_m,
                    )
                    self._refresh_rubberbands()
                    return
            if self._drag_fillet_start is not None:
                sx, sy, start_r, ref_pt = self._drag_fillet_start
                d0 = math.hypot(sx - ref_pt[0], sy - ref_pt[1])
                d1 = math.hypot(mx - ref_pt[0], my - ref_pt[1])
                r_new = round(max(0.5, min(80.0, start_r + (d1 - d0) * 1.15)), 1)
                if is_left:
                    self._fillet_left_m = r_new
                else:
                    self._fillet_right_m = r_new
                self.paramsDragged.emit(
                    self._fillet_left_m,
                    self._fillet_right_m,
                    self._slip_width_m,
                    self._slip_width_right_m,
                )
                self._refresh_rubberbands()
            return

        if self._dragging_handle in ('width_left', 'width_right'):
            is_left = (self._dragging_handle == 'width_left')
            if self._drag_outer_pts and len(self._drag_outer_pts) >= 2:
                proj = project_point_onto_polyline(self._drag_outer_pts, mx, my)
                px_c, py_c = proj['foot_x'], proj['foot_y']
                tx, ty = proj['tx'], proj['ty']
                inx, iny = (ty, -tx) if is_left else (-ty, tx)
                signed_d = (mx - px_c) * inx + (my - py_c) * iny
                w_new = round(max(1.5, min(30.0, signed_d)), 1)
                if is_left:
                    self._slip_width_m = w_new
                else:
                    self._slip_width_right_m = w_new
                self.paramsDragged.emit(
                    self._fillet_left_m,
                    self._fillet_right_m,
                    self._slip_width_m,
                    self._slip_width_right_m,
                )
                self._refresh_rubberbands()
                return
            if self._pair_type == 'roundabout_pair' and self._host is not None and self._handle_l_pt is not None:
                d_rim = math.hypot(mx - self._handle_l_pt[0], my - self._handle_l_pt[1])
                w_new = round(max(1.5, min(30.0, d_rim * 2.0)), 1)
                self._slip_width_m = w_new
                self.paramsDragged.emit(
                    self._fillet_left_m,
                    self._fillet_right_m,
                    self._slip_width_m,
                    self._slip_width_right_m,
                )
                self._refresh_rubberbands()
            return

        if self._pair_type == 'corridor_pair' and self._host is not None:
            if self._host_kerb_chain is not None:
                proj = project_point_onto_polyline(self._host_kerb_chain['edge_pts'], pt.x(), pt.y())
            else:
                h_pts = self._host_chain['center_pts'] if self._host_chain else (self._host.get('center_pts') or self._host['pts'])
                proj = project_point_onto_polyline(h_pts, pt.x(), pt.y())
            self._landing_station = float(proj['station'])
            self._refresh_rubberbands()
        elif self._pair_type == 'roundabout_pair' and self._host is not None:
            ang = math.atan2(pt.y() - self._host['cy'], pt.x() - self._host['cx'])
            if self._dragging_handle == 'left':
                self._landing_angle_left_rad = ang
            elif self._dragging_handle == 'right':
                self._landing_angle_right_rad = ang
            else:
                self._landing_angle_rad = ang
            self._refresh_rubberbands()

    def canvasReleaseEvent(self, event):
        # Strictly ends dragging — NEVER auto-commits!
        if self._dragging_handle is not None:
            self._dragging_handle = None
            self._drag_fillet_frame = None
            self._drag_fillet_start = None
            self._drag_outer_pts = None
            self._drag_bend_frame = None
            self._drag_bend_seg_start = None
            self.setCursor(_CROSS_CURSOR)
            self.stateChanged.emit()

    def canvasDoubleClickEvent(self, event):
        # Strictly disabled — junctions finalize ONLY via the dock Commit / Save button!
        pass

    def keyPressEvent(self, event):
        k = event.key()
        if k == _KEY_ESC:
            self.cancelRequested.emit()

