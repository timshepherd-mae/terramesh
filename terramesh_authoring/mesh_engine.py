# -*- coding: utf-8 -*-
"""
Curvature-Filtered Constrained Delaunay TIN Mesher with Corridor Tramlines
& Rotated Uniform Polygon Grids (GDAL + NumPy + Native QGIS/SciPy/Matplotlib).

Key Engineering Properties (v3.0):
  1. Corridor LineStrings are resampled at user-defined sample_gap_m (with per-type
     defaults) while ALWAYS preserving original LineString vertices (sharp bends /
     tight curves where original points are closer than sample_gap_m are kept intact).
  2. Each central sample vertex is offset laterally by +/- (width_m / 2) along a
     clamped miter bisector to form left & right parallel tramlines. Both offset
     vertices adopt the EXACT Z value sampled at that central vertex (DTM, DSM, or
     Fixed Z).
  3. Common-area Polygons generate a rotated uniform interior grid controlled by
     grid_density_m and grid_rotation_deg (0-180 deg) plus resampled perimeter breaklines.
  4. All exterior curvature-filtered terrain points inside any corridor tramline
     footprint or polygon footprint are REMOVED at build time.
  5. Direct watertight Constrained Delaunay Triangulation (with Sloan 1993 edge-flip
     recovery) enforces every left/right tramline, cross-rung, and polygon boundary
     edge verbatim, yielding minimal triangle counts and zero T-junction cracks.
  6. Supports local GeoTIFFs (GDAL warp) AND online QGIS basemaps (Google Satellite
     XYZ tiles, WMS, WMTS) via QGIS's native map renderer, strictly in the user-confirmed
     GeoTIFF CRS.
"""

import math
import os
import numpy as np
from osgeo import gdal
from qgis.PyQt.QtCore import QEventLoop, QRect, QSize, Qt, QTimer
from qgis.PyQt.QtGui import QColor, QImage, QPainter
from qgis.core import (
    Qgis,
    QgsCategorizedSymbolRenderer,
    QgsCoordinateReferenceSystem,
    QgsCoordinateTransform,
    QgsFillSymbol,
    QgsGeometry,
    QgsLineSymbol,
    QgsMapRendererSequentialJob,
    QgsMapSettings,
    QgsPointXY,
    QgsProcessingException,
    QgsProject,
    QgsProperty,
    QgsRectangle,
    QgsRendererCategory,
    QgsSimpleFillSymbolLayer,
    QgsSimpleLineSymbolLayer,
    QgsSingleSymbolRenderer,
    QgsSymbolLayer,
    QgsUnitTypes,
    QgsWkbTypes,
)

from .junction_solver import (
    _composite_width_and_edge_at_station,
    _kerb_edge_at_station,
    _map_kerb_member_station,
    _polyline_vertex_stations,
    build_composite_host_chain,
    build_junction_apron,
    build_kerb_boundary_graph,
    build_layby_footprint,
    build_layby_footprint_on_kerb,
    build_roundabout_approach_fillets,
    build_roundabout_arm_apron,
    build_variable_offset_tramlines,
    clip_polyline_ends,
    compute_layby_extra_width_at_station,
    detect_same_type_junctions,
    hermite_smooth,
    map_composite_interval_to_members,
    map_kerb_interval_to_members,
    parse_anchor_meta,
    polyline_length,
    polyline_point_and_tangent_at_station,
    project_point_onto_polyline,
    resolve_station_on_composite_chain,
    resample_polyline_with_stations,
    select_kerb_chain_for_host_and_branch,
    select_nearest_kerb_chain_for_point,
    solve_corridor_bend,
    solve_corridor_pair_junction,
    solve_corridor_pair_junction_on_kerb,
    solve_roundabout_dual_slip,
    solve_roundabout_single_slip,
    solve_tapered_connector,
    topological_sort_connection_items,
    weld_mesh_vertices_and_constraints,
)
from .styles import (
    DEFAULT_CORRIDOR_WIDTHS,
    DEFAULT_POLY_DENSITIES,
    DEFAULT_SAMPLE_GAPS,
    DEFAULT_TYPE_BAKE_COLORS,
)

gdal.UseExceptions()

CORRIDOR_TYPES = ('road', 'rail', 'water', 'utility', 'footpath', 'common_area')

_RGB32_FORMAT = (
    QImage.Format.Format_RGB32
    if hasattr(QImage, 'Format') and hasattr(QImage.Format, 'Format_RGB32')
    else QImage.Format_RGB32
)
_ARGB32_FORMAT = (
    QImage.Format.Format_ARGB32_Premultiplied
    if hasattr(QImage, 'Format') and hasattr(QImage.Format, 'Format_ARGB32_Premultiplied')
    else (
        QImage.Format.Format_ARGB32
        if hasattr(QImage, 'Format') and hasattr(QImage.Format, 'Format_ARGB32')
        else QImage.Format_ARGB32
    )
)
_GRAY8_FORMAT = (
    QImage.Format.Format_Grayscale8
    if hasattr(QImage, 'Format') and hasattr(QImage.Format, 'Format_Grayscale8')
    else getattr(QImage, 'Format_Grayscale8', None)
)
_IGNORE_ASPECT = (
    Qt.AspectRatioMode.IgnoreAspectRatio
    if hasattr(Qt, 'AspectRatioMode')
    else Qt.IgnoreAspectRatio
)
_SMOOTH_TRANSFORM = (
    Qt.TransformationMode.SmoothTransformation
    if hasattr(Qt, 'TransformationMode')
    else Qt.SmoothTransformation
)


def _convert_qimage_to_greyscale(img: QImage) -> QImage:
    """Fast Qt C++ luminance greyscale conversion (Qt5/Qt6 safe, zero external deps)."""
    if img is None or img.isNull():
        return img
    if _GRAY8_FORMAT is not None:
        try:
            g = img.convertToFormat(_GRAY8_FORMAT)
            if g is not None and not g.isNull():
                return g.convertToFormat(_RGB32_FORMAT)
        except Exception:
            pass
    return img


def _adjust_qimage_brightness(img: QImage, brightness_pct: float) -> QImage:
    """
    Fast pure-Qt C++ brightness adjustment (-100..+100%) on the aerial base image ONLY.
    Positive values add uniform luminance via CompositionMode_Plus (clamped at 255);
    negative values darken linearly toward black via SourceOver.
    """
    if img is None or img.isNull():
        return img
    b = max(-100.0, min(100.0, float(brightness_pct or 0.0)))
    if abs(b) <= 1e-4:
        return img
    out = img.convertToFormat(_RGB32_FORMAT)
    painter = QPainter(out)
    try:
        if b > 0.0:
            delta = max(0, min(255, int(round((b / 100.0) * 255.0))))
            comp_enum = getattr(QPainter, 'CompositionMode', QPainter)
            plus_mode = getattr(comp_enum, 'CompositionMode_Plus', None)
            if plus_mode is not None:
                painter.setCompositionMode(plus_mode)
                painter.fillRect(0, 0, out.width(), out.height(), QColor(delta, delta, delta, 255))
            else:
                painter.setOpacity(b / 100.0)
                painter.fillRect(0, 0, out.width(), out.height(), QColor(255, 255, 255, 255))
        else:
            alpha = max(0, min(255, int(round((-b / 100.0) * 255.0))))
            painter.fillRect(0, 0, out.width(), out.height(), QColor(0, 0, 0, alpha))
    finally:
        painter.end()
    return out


def _crs_to_wkt(crs: QgsCoordinateReferenceSystem) -> str:
    wkt = crs.toWkt(QgsCoordinateReferenceSystem.WKT_PREFERRED_GDAL)
    return wkt if wkt else crs.toWkt()


def _transform_extent(rect: QgsRectangle, src_crs, dst_crs) -> QgsRectangle:
    if src_crs == dst_crs or not src_crs.isValid():
        return QgsRectangle(rect)
    xform = QgsCoordinateTransform(src_crs, dst_crs, QgsProject.instance())
    return xform.transformBoundingBox(rect)


def _warp_single_band(src_path: str, target_wkt: str, bounds: tuple, size: int) -> tuple:
    min_x, min_y, max_x, max_y = bounds
    warp_opts = gdal.WarpOptions(
        format='MEM',
        dstSRS=target_wkt,
        outputBounds=(min_x, min_y, max_x, max_y),
        width=size,
        height=size,
        resampleAlg='bilinear',
        dstNodata=-9999.0,
        outputType=gdal.GDT_Float32,
    )
    ds = gdal.Warp('', src_path, options=warp_opts)
    if ds is None:
        raise QgsProcessingException(f'GDAL failed to warp raster: {src_path}')
    band = ds.GetRasterBand(1)
    arr = band.ReadAsArray().astype(np.float32)
    nodata = band.GetNoDataValue()
    valid = np.isfinite(arr)
    if nodata is not None:
        valid &= np.abs(arr - float(nodata)) > 1e-4
    ds = None
    return arr, valid


def _safe_float(feat, field_name, default_val):
    if not field_name or field_name not in feat.fields().names():
        return float(default_val)
    val = feat[field_name]
    try:
        if val is None or str(val).strip() == '':
            return float(default_val)
        return float(val)
    except Exception:
        return float(default_val)


def _safe_str(feat, field_name, default_val):
    if not field_name or field_name not in feat.fields().names():
        return default_val
    val = feat[field_name]
    if val is None or str(val).strip() == '':
        return default_val
    return str(val).strip().lower()


def _bilinear_sample(arr: np.ndarray, bounds: tuple, wx: float, wy: float) -> float:
    """Bilinear sample on GDAL row-down raster (row 0 = max_y North, row H-1 = min_y South)."""
    min_x, min_y, max_x, max_y = bounds
    h, w = arr.shape
    u = max(0.0, min(1.0, (wx - min_x) / max(1e-9, max_x - min_x)))
    v = max(0.0, min(1.0, (wy - min_y) / max(1e-9, max_y - min_y)))
    fc = u * (w - 1)
    fr = (1.0 - v) * (h - 1)
    c0 = int(math.floor(fc))
    r0 = int(math.floor(fr))
    c1 = min(w - 1, c0 + 1)
    r1 = min(h - 1, r0 + 1)
    tc = fc - c0
    tr = fr - r0
    z00 = float(arr[r0, c0])
    z10 = float(arr[r0, c1])
    z01 = float(arr[r1, c0])
    z11 = float(arr[r1, c1])
    return (
        z00 * (1.0 - tc) * (1.0 - tr)
        + z10 * tc * (1.0 - tr)
        + z01 * (1.0 - tc) * tr
        + z11 * tc * tr
    )


def _resample_polyline_preserving_vertices(pts: list, gap_m: float) -> list:
    """
    Resample a LineString at interval gap_m while ALWAYS preserving every original vertex.
    Segments shorter than gap_m (tight turns / detailed bends) are kept untouched;
    longer segments are subdivided evenly into steps <= gap_m.
    """
    if len(pts) < 2:
        return list(pts)
    gap = max(0.25, float(gap_m))
    out = [(float(pts[0][0]), float(pts[0][1]))]
    for i in range(len(pts) - 1):
        ax, ay = out[-1]
        bx, by = float(pts[i + 1][0]), float(pts[i + 1][1])
        seg_len = math.hypot(bx - ax, by - ay)
        if seg_len < 1e-6:
            continue
        if seg_len > gap * 1.001:
            steps = max(2, int(math.ceil(seg_len / gap)))
            for s in range(1, steps):
                t = float(s) / float(steps)
                out.append((ax + (bx - ax) * t, ay + (by - ay) * t))
        out.append((bx, by))
    return out


def _build_offset_tramlines(center_pts: list, width_m: float, bounds: tuple) -> tuple:
    """
    Offset each central sample vertex laterally by +/- (width_m / 2) along a clamped
    miter bisector to produce parallel left and right tramline vertex sequences.
    """
    min_x, min_y, max_x, max_y = bounds
    half_w = max(0.1, float(width_m) * 0.5)
    n = len(center_pts)
    left_pts = []
    right_pts = []

    def _seg_left_normal(ax, ay, bx, by):
        dx = bx - ax
        dy = by - ay
        length = math.hypot(dx, dy)
        if length < 1e-9:
            return 0.0, 1.0
        return -dy / length, dx / length

    for i in range(n):
        cx, cy = center_pts[i]
        if i == 0:
            nx, ny = _seg_left_normal(cx, cy, center_pts[1][0], center_pts[1][1])
            scale = half_w
        elif i == n - 1:
            nx, ny = _seg_left_normal(center_pts[n - 2][0], center_pts[n - 2][1], cx, cy)
            scale = half_w
        else:
            n0x, n0y = _seg_left_normal(center_pts[i - 1][0], center_pts[i - 1][1], cx, cy)
            n1x, n1y = _seg_left_normal(cx, cy, center_pts[i + 1][0], center_pts[i + 1][1])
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

        lx = max(min_x, min(max_x, cx + nx * scale))
        ly = max(min_y, min(max_y, cy + ny * scale))
        rx = max(min_x, min(max_x, cx - nx * scale))
        ry = max(min_y, min(max_y, cy - ny * scale))
        left_pts.append((lx, ly))
        right_pts.append((rx, ry))

    return left_pts, right_pts


def _resample_closed_polygon(ring: list, density_m: float) -> list:
    """Resample a closed polygon ring at density_m while keeping every original corner."""
    if len(ring) < 3:
        return []
    pts = [(float(p[0]), float(p[1])) for p in ring]
    if len(pts) > 1 and math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) < 1e-6:
        pts.pop()
    if len(pts) < 3:
        return []
    gap = max(0.5, float(density_m))
    out = []
    m = len(pts)
    for i in range(m):
        ax, ay = pts[i]
        bx, by = pts[(i + 1) % m]
        out.append((ax, ay))
        seg_len = math.hypot(bx - ax, by - ay)
        if seg_len > gap * 1.001:
            steps = max(2, int(math.ceil(seg_len / gap)))
            for s in range(1, steps):
                t = float(s) / float(steps)
                out.append((ax + (bx - ax) * t, ay + (by - ay) * t))
    return out


def _point_in_ring(px: float, py: float, ring: list) -> bool:
    inside = False
    n = len(ring)
    if n < 3:
        return False
    j = n - 1
    for i in range(n):
        xi, yi = ring[i]
        xj, yj = ring[j]
        if ((yi > py) != (yj > py)) and (px < (xj - xi) * (py - yi) / ((yj - yi) or 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def _dist_point_to_segment(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    dx = bx - ax
    dy = by - ay
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _dist_to_ring(px: float, py: float, ring: list) -> float:
    best = float('inf')
    n = len(ring)
    for i in range(n):
        ax, ay = ring[i]
        bx, by = ring[(i + 1) % n]
        d = _dist_point_to_segment(px, py, ax, ay, bx, by)
        if d < best:
            best = d
    return best


def _point_in_triangle_2d(px: float, py: float, ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> bool:
    d1 = (px - bx) * (ay - by) - (ax - bx) * (py - by)
    d2 = (px - cx) * (by - cy) - (bx - cx) * (py - cy)
    d3 = (px - ax) * (cy - ay) - (cx - ax) * (py - ay)
    has_neg = (d1 < -1e-9) or (d2 < -1e-9) or (d3 < -1e-9)
    has_pos = (d1 > 1e-9) or (d2 > 1e-9) or (d3 > 1e-9)
    return not (has_neg and has_pos)


def _point_in_quad(px: float, py: float, quad: tuple, clearance: float = 0.0) -> bool:
    l0, r0, r1, l1, min_x, max_x, min_y, max_y = quad
    if px < min_x - clearance or px > max_x + clearance or py < min_y - clearance or py > max_y + clearance:
        return False
    if _point_in_triangle_2d(px, py, l0[0], l0[1], r0[0], r0[1], r1[0], r1[1]):
        return True
    if _point_in_triangle_2d(px, py, l0[0], l0[1], r1[0], r1[1], l1[0], l1[1]):
        return True
    if clearance > 0.0:
        for (a, b) in ((l0, r0), (r0, r1), (r1, l1), (l1, l0)):
            if _dist_point_to_segment(px, py, a[0], a[1], b[0], b[1]) <= clearance:
                return True
    return False


def _point_in_poly_record(px: float, py: float, poly_rec: dict, clearance: float = 0.0) -> bool:
    min_x, max_x, min_y, max_y = poly_rec['bbox']
    if px < min_x - clearance or px > max_x + clearance or py < min_y - clearance or py > max_y + clearance:
        return False
    ext = poly_rec['exterior']
    inside = _point_in_ring(px, py, ext)
    if inside:
        for hole in poly_rec['holes']:
            if _point_in_ring(px, py, hole):
                inside = False
                break
    if inside:
        return True
    if clearance > 0.0 and _dist_to_ring(px, py, ext) <= clearance:
        return True
    return False


def _build_rotated_polygon_grid(
    exterior: list,
    holes: list,
    density_m: float,
    rotation_deg: float,
    bounds: tuple,
    corridor_quads: list,
    corridor_clearance: float,
) -> list:
    """
    Generate a uniform interior point lattice rotated by rotation_deg (0-180 deg)
    at spacing density_m inside a polygon, preserving clearance to the perimeter
    and skipping any points inside corridor tramline footprints.
    """
    if len(exterior) < 3:
        return []
    min_bx, min_by, max_bx, max_by = bounds
    step = max(0.5, float(density_m))
    theta = math.radians(float(rotation_deg) % 180.0)
    cos_t = math.cos(theta)
    sin_t = math.sin(theta)

    cx = sum(p[0] for p in exterior) / float(len(exterior))
    cy = sum(p[1] for p in exterior) / float(len(exterior))

    us = [(p[0] - cx) * cos_t + (p[1] - cy) * sin_t for p in exterior]
    vs = [-(p[0] - cx) * sin_t + (p[1] - cy) * cos_t for p in exterior]
    u_min, u_max = min(us), max(us)
    v_min, v_max = min(vs), max(vs)

    # Guard against runaway dense grids on huge polygons with tiny user density
    est_cells = max(1.0, ((u_max - u_min) / step) * ((v_max - v_min) / step))
    if est_cells > 9000.0:
        step = step * math.sqrt(est_cells / 9000.0)

    boundary_clearance = step * 0.34
    pts = []
    u0 = math.floor(u_min / step) * step
    v0 = math.floor(v_min / step) * step

    u = u0
    while u <= u_max + step * 0.5:
        v = v0
        while v <= v_max + step * 0.5:
            wx = cx + u * cos_t - v * sin_t
            wy = cy + u * sin_t + v * cos_t
            if min_bx <= wx <= max_bx and min_by <= wy <= max_by:
                if _point_in_ring(wx, wy, exterior):
                    in_hole = any(_point_in_ring(wx, wy, h) for h in holes)
                    if not in_hole and _dist_to_ring(wx, wy, exterior) >= boundary_clearance:
                        in_corridor = any(
                            _point_in_quad(wx, wy, q, corridor_clearance)
                            for q in corridor_quads
                        )
                        if not in_corridor:
                            pts.append((wx, wy))
            v += step
        u += step
    return pts


def _orient2d(ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> float:
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def _segments_strictly_intersect(
    ax: float, ay: float, bx: float, by: float,
    cx: float, cy: float, dx: float, dy: float,
) -> bool:
    o1 = _orient2d(ax, ay, bx, by, cx, cy)
    o2 = _orient2d(ax, ay, bx, by, dx, dy)
    o3 = _orient2d(cx, cy, dx, dy, ax, ay)
    o4 = _orient2d(cx, cy, dx, dy, bx, by)
    return ((o1 > 1e-9 and o2 < -1e-9) or (o1 < -1e-9 and o2 > 1e-9)) and (
        (o3 > 1e-9 and o4 < -1e-9) or (o3 < -1e-9 and o4 > 1e-9)
    )


def _delaunay_2d(xs: list, ys: list, bounds: tuple) -> list:
    """
    Zero-pip-dependency 2D Delaunay triangulation using fast C/C++ kernels already
    bundled inside QGIS:
      1. scipy.spatial.Delaunay (Qhull)
      2. matplotlib.tri.Triangulation (Qhull)
      3. QgsGeometry.delaunayTriangulation (GEOS — guaranteed in every QGIS 3.28-4.99)
    Returns a list of CCW vertex-index triples [(a, b, c), ...].
    """
    n = len(xs)
    if n < 3:
        return []

    raw_tris = None
    pts_np = np.column_stack([np.asarray(xs, dtype=np.float64), np.asarray(ys, dtype=np.float64)])

    try:
        from scipy.spatial import Delaunay
        tri = Delaunay(pts_np)
        raw_tris = [tuple(int(v) for v in row) for row in tri.simplices]
    except Exception:
        raw_tris = None

    if raw_tris is None:
        try:
            from matplotlib.tri import Triangulation
            tri = Triangulation(pts_np[:, 0], pts_np[:, 1])
            raw_tris = [tuple(int(v) for v in row) for row in tri.triangles]
        except Exception:
            raw_tris = None

    if raw_tris is None:
        # Guaranteed native QGIS GEOS fallback
        min_x, min_y, max_x, max_y = bounds
        tol = max(1e-9, max(max_x - min_x, max_y - min_y) * 1e-6)
        lookup = {}
        mp = []
        for idx in range(n):
            kx = int(round((xs[idx] - min_x) / tol))
            ky = int(round((ys[idx] - min_y) / tol))
            lookup[(kx, ky)] = idx
            mp.append(QgsPointXY(xs[idx], ys[idx]))

        geom = QgsGeometry.fromMultiPointXY(mp)
        tri_geom = geom.delaunayTriangulation(0.0, False)
        raw_tris = []
        if tri_geom and not tri_geom.isEmpty():
            parts = tri_geom.asGeometryCollection() if tri_geom.isMultipart() else [tri_geom]
            for part in parts:
                poly = part.asPolygon()
                if not poly or len(poly[0]) < 3:
                    continue
                ring = poly[0]
                ids = []
                for p in ring[:3]:
                    kx = int(round((p.x() - min_x) / tol))
                    ky = int(round((p.y() - min_y) / tol))
                    vid = lookup.get((kx, ky))
                    if vid is None:
                        # Search immediate 3x3 quantized neighborhood
                        for ox in (-1, 0, 1):
                            for oy in (-1, 0, 1):
                                cand = lookup.get((kx + ox, ky + oy))
                                if cand is not None:
                                    vid = cand
                                    break
                            if vid is not None:
                                break
                    if vid is not None:
                        ids.append(vid)
                if len(ids) == 3 and len(set(ids)) == 3:
                    raw_tris.append((ids[0], ids[1], ids[2]))

    # Normalize every triangle to positive (CCW) orientation
    ccw_tris = []
    for (a, b, c) in (raw_tris or []):
        if a == b or b == c or a == c:
            continue
        area2 = _orient2d(xs[a], ys[a], xs[b], ys[b], xs[c], ys[c])
        if abs(area2) <= 1e-11:
            continue
        if area2 < 0.0:
            ccw_tris.append([a, c, b])
        else:
            ccw_tris.append([a, b, c])
    return ccw_tris


def _enforce_constrained_edges(xs: list, ys: list, tris: list, constraints: list) -> list:
    """
    Sloan (1993) Constrained Edge-Flip Recovery:
    Guarantees every corridor tramline edge, cross-section rung, and polygon
    perimeter edge exists verbatim in the watertight triangle mesh.
    """
    if not tris or not constraints:
        return tris

    half_edge = {}

    def _register_tri(t_idx):
        a, b, c = tris[t_idx]
        half_edge[(a, b)] = (t_idx, c)
        half_edge[(b, c)] = (t_idx, a)
        half_edge[(c, a)] = (t_idx, b)

    def _unregister_tri(t_idx):
        a, b, c = tris[t_idx]
        half_edge.pop((a, b), None)
        half_edge.pop((b, c), None)
        half_edge.pop((c, a), None)

    for t_idx in range(len(tris)):
        _register_tri(t_idx)

    for (ca, cb) in constraints:
        if ca == cb:
            continue
        if (ca, cb) in half_edge or (cb, ca) in half_edge:
            continue

        ax, ay = xs[ca], ys[ca]
        bx, by = xs[cb], ys[cb]

        # Collect undirected edges strictly crossing segment (ca, cb)
        intersecting = []
        seen = set()
        for (u, v) in list(half_edge.keys()):
            if u == ca or u == cb or v == ca or v == cb:
                continue
            ekey = (u, v) if u < v else (v, u)
            if ekey in seen:
                continue
            seen.add(ekey)
            if _segments_strictly_intersect(ax, ay, bx, by, xs[u], ys[u], xs[v], ys[v]):
                intersecting.append((u, v))

        guard = 0
        max_flips = max(64, len(intersecting) * 16)
        while intersecting and guard < max_flips:
            guard += 1
            u, v = intersecting.pop(0)
            he1 = half_edge.get((u, v))
            he2 = half_edge.get((v, u))
            if he1 is None or he2 is None:
                continue
            t1, opp1 = he1
            t2, opp2 = he2
            if opp1 == opp2:
                continue

            # Strict convexity check for diagonal flip (u, v) -> (opp1, opp2)
            o_a = _orient2d(xs[opp1], ys[opp1], xs[opp2], ys[opp2], xs[u], ys[u])
            o_b = _orient2d(xs[opp1], ys[opp1], xs[opp2], ys[opp2], xs[v], ys[v])
            o_c = _orient2d(xs[u], ys[u], xs[v], ys[v], xs[opp1], ys[opp1])
            o_d = _orient2d(xs[u], ys[u], xs[v], ys[v], xs[opp2], ys[opp2])
            if not (o_a * o_b < -1e-11 and o_c * o_d < -1e-11):
                intersecting.append((u, v))
                continue

            # Perform flip maintaining CCW winding on both new triangles
            _unregister_tri(t1)
            _unregister_tri(t2)

            nt1 = [opp1, opp2, u]
            if _orient2d(xs[nt1[0]], ys[nt1[0]], xs[nt1[1]], ys[nt1[1]], xs[nt1[2]], ys[nt1[2]]) < 0.0:
                nt1 = [opp1, u, opp2]
            nt2 = [opp2, opp1, v]
            if _orient2d(xs[nt2[0]], ys[nt2[0]], xs[nt2[1]], ys[nt2[1]], xs[nt2[2]], ys[nt2[2]]) < 0.0:
                nt2 = [opp2, v, opp1]

            tris[t1] = nt1
            tris[t2] = nt2
            _register_tri(t1)
            _register_tri(t2)

            if (opp1 == ca and opp2 == cb) or (opp1 == cb and opp2 == ca):
                continue
            if opp1 != ca and opp1 != cb and opp2 != ca and opp2 != cb:
                if _segments_strictly_intersect(
                    ax, ay, bx, by, xs[opp1], ys[opp1], xs[opp2], ys[opp2]
                ):
                    intersecting.append((opp1, opp2))

    return tris


def _run_qgis_render_pass(
    render_layers: list,
    target_crs: QgsCoordinateReferenceSystem,
    bounds: tuple,
    tex_w: int,
    tex_h: int,
    img_format,
    bg_color: QColor,
    feedback,
) -> QImage:
    min_x, min_y, max_x, max_y = bounds
    map_settings = QgsMapSettings()
    map_settings.setLayers(render_layers)
    map_settings.setDestinationCrs(target_crs)
    map_settings.setTransformContext(QgsProject.instance().transformContext())
    map_settings.setExtent(QgsRectangle(min_x, min_y, max_x, max_y))
    map_settings.setOutputSize(QSize(tex_w, tex_h))
    map_settings.setOutputImageFormat(img_format)
    map_settings.setBackgroundColor(bg_color)

    for flag_name in ('Antialiasing', 'UseAdvancedEffects'):
        flag_val = getattr(QgsMapSettings, flag_name, None)
        if flag_val is not None:
            map_settings.setFlag(flag_val, True)

    job = QgsMapRendererSequentialJob(map_settings)
    loop = QEventLoop()
    state = {'timed_out': False, 'canceled': False}

    def _on_finished():
        if loop.isRunning():
            loop.quit()

    def _on_timeout():
        state['timed_out'] = True
        job.cancel()
        if loop.isRunning():
            loop.quit()

    def _poll_cancel():
        if feedback is not None and feedback.isCanceled():
            state['canceled'] = True
            job.cancel()
            if loop.isRunning():
                loop.quit()

    job.finished.connect(_on_finished)

    timeout_timer = QTimer()
    timeout_timer.setSingleShot(True)
    timeout_timer.timeout.connect(_on_timeout)
    timeout_timer.start(180000)

    cancel_timer = QTimer()
    cancel_timer.timeout.connect(_poll_cancel)
    cancel_timer.start(250)

    job.start()
    if hasattr(loop, 'exec'):
        loop.exec()
    else:
        loop.exec_()

    timeout_timer.stop()
    cancel_timer.stop()

    if state['canceled']:
        raise QgsProcessingException('Aerial texture rendering canceled by user.')
    if state['timed_out']:
        raise QgsProcessingException(
            'Timed out waiting for online aerial tiles (180s). Check network access or reduce texture resolution.'
        )

    render_errors = job.errors()
    if render_errors and feedback is not None:
        for err in render_errors[:3]:
            feedback.pushInfo(f'QGIS map renderer notice: {err.message}')

    img = job.renderedImage()
    if img.isNull() or img.width() <= 0 or img.height() <= 0:
        raise QgsProcessingException(
            'QGIS map renderer returned an empty aerial image. Verify the aerial layer renders in the map canvas.'
        )

    # Precision-crop if QGIS padded visibleExtent() to enforce square pixels
    vis = map_settings.visibleExtent()
    vis_w = max(1e-9, vis.width())
    vis_h = max(1e-9, vis.height())
    x0 = max(0, min(img.width() - 1, int(round(((min_x - vis.xMinimum()) / vis_w) * img.width()))))
    x1 = max(x0 + 1, min(img.width(), int(round(((max_x - vis.xMinimum()) / vis_w) * img.width()))))
    y0 = max(0, min(img.height() - 1, int(round(((vis.yMaximum() - max_y) / vis_h) * img.height()))))
    y1 = max(y0 + 1, min(img.height(), int(round(((vis.yMaximum() - min_y) / vis_h) * img.height()))))

    if x0 > 0 or y0 > 0 or x1 < img.width() or y1 < img.height():
        img = img.copy(QRect(x0, y0, x1 - x0, y1 - y0))
    if img.width() != tex_w or img.height() != tex_h:
        img = img.scaled(tex_w, tex_h, _IGNORE_ASPECT, _SMOOTH_TRANSFORM)
    return img


def _resolve_type_bake_colors(type_colors: dict = None) -> dict:
    resolved = dict(DEFAULT_TYPE_BAKE_COLORS)
    if isinstance(type_colors, dict):
        for k, v in type_colors.items():
            if k and v and str(v).strip():
                resolved[str(k).strip().lower()] = str(v).strip()
    return resolved


def _build_by_type_bake_renderer(
    layer,
    is_line: bool,
    type_field: str = 'corridor_type',
    width_field: str = 'width_m',
    type_colors: dict = None,
):
    """
    Create an opaque flat ByCorridorType renderer (no borders or accent centrelines)
    using the user's configured Corridor Type Colours so all corridors, junctions,
    bends, tapers, and polygons flatten cleanly into one seamless overlay pass before
    compositing at Road transparency (185/255).
    """
    map_units = (
        Qgis.RenderUnit.MapUnits
        if hasattr(Qgis, 'RenderUnit') and hasattr(Qgis.RenderUnit, 'MapUnits')
        else QgsUnitTypes.RenderMapUnits
    )
    prop_stroke = (
        QgsSymbolLayer.Property.StrokeWidth
        if hasattr(QgsSymbolLayer, 'Property') and hasattr(QgsSymbolLayer.Property, 'StrokeWidth')
        else QgsSymbolLayer.PropertyStrokeWidth
    )
    cap_flat = getattr(getattr(Qt, 'PenCapStyle', Qt), 'FlatCap')
    join_round = getattr(getattr(Qt, 'PenJoinStyle', Qt), 'RoundJoin')
    no_pen = getattr(getattr(Qt, 'PenStyle', Qt), 'NoPen')
    palette = _resolve_type_bake_colors(type_colors)

    def _make_sym(hex_col: str):
        col = QColor(hex_col)
        if not col.isValid():
            col = QColor('#475569')
        col.setAlpha(255)
        if is_line:
            sym = QgsLineSymbol()
            sym.deleteSymbolLayer(0)
            body = QgsSimpleLineSymbolLayer()
            body.setColor(col)
            body.setWidth(12.0)
            body.setWidthUnit(map_units)
            body.setPenCapStyle(cap_flat)
            body.setPenJoinStyle(join_round)
            if layer is not None and width_field and layer.fields().indexOf(width_field) >= 0:
                body.setDataDefinedProperty(prop_stroke, QgsProperty.fromField(width_field))
            sym.appendSymbolLayer(body)
            return sym
        sym = QgsFillSymbol()
        sym.deleteSymbolLayer(0)
        fill_l = QgsSimpleFillSymbolLayer()
        fill_l.setColor(col)
        fill_l.setStrokeStyle(no_pen)
        sym.appendSymbolLayer(fill_l)
        return sym

    has_type_field = bool(layer is not None and type_field and layer.fields().indexOf(type_field) >= 0)
    if not has_type_field:
        return QgsSingleSymbolRenderer(_make_sym(palette.get('road', '#475569')))

    categories = []
    for key in CORRIDOR_TYPES:
        hx = palette.get(key, palette.get('road', '#475569'))
        categories.append(QgsRendererCategory(key, _make_sym(hx), key))
    categories.append(QgsRendererCategory('', _make_sym(palette.get('road', '#475569')), 'Other'))
    return QgsCategorizedSymbolRenderer(type_field, categories)


def _render_aerial_via_qgis_map(
    aerial_layer,
    corridor_layer,
    polygon_layer,
    bake_corridors: bool,
    target_crs: QgsCoordinateReferenceSystem,
    bounds: tuple,
    tex_w: int,
    tex_h: int,
    output_texture_path: str,
    texture_format: str,
    feedback,
    junction_layer=None,
    bake_style: str = 'none',
    type_field: str = 'corridor_type',
    width_field: str = 'width_m',
    aerial_greyscale: bool = False,
    aerial_brightness: float = 0.0,
    aerial_transparency: float = 0.0,
    type_colors: dict = None,
) -> tuple:
    eff_bake = (bake_style or '').strip().lower()
    if eff_bake == 'single_color':
        eff_bake = 'by_corridor_type'
    if eff_bake not in ('none', 'design', 'by_corridor_type'):
        eff_bake = 'design' if bake_corridors else 'none'

    use_grey = bool(aerial_greyscale)
    bright_pct = max(-100.0, min(100.0, float(aerial_brightness or 0.0)))
    transp_pct = max(0.0, min(100.0, float(aerial_transparency or 0.0)))
    aerial_opacity = max(0.0, min(1.0, 1.0 - (transp_pct / 100.0)))

    # Pass 1: Clean aerial base layer ONLY — apply optional greyscale, brightness & transparency
    # here so feature/corridor painting in Pass 2 is NEVER altered by aerial adjustments.
    if aerial_opacity <= 1e-4:
        img = QImage(tex_w, tex_h, _RGB32_FORMAT)
        img.fill(QColor(255, 255, 255))
    else:
        aerial_img = _run_qgis_render_pass(
            render_layers=[aerial_layer],
            target_crs=target_crs,
            bounds=bounds,
            tex_w=tex_w,
            tex_h=tex_h,
            img_format=_RGB32_FORMAT,
            bg_color=QColor(255, 255, 255) if transp_pct > 0.0 else QColor(18, 24, 33),
            feedback=feedback,
        )
        if use_grey:
            aerial_img = _convert_qimage_to_greyscale(aerial_img)
        if abs(bright_pct) > 1e-4:
            aerial_img = _adjust_qimage_brightness(aerial_img, bright_pct)

        if transp_pct > 0.0:
            img = QImage(tex_w, tex_h, _RGB32_FORMAT)
            img.fill(QColor(255, 255, 255))
            p_base = QPainter(img)
            try:
                p_base.setOpacity(aerial_opacity)
                p_base.drawImage(0, 0, aerial_img)
            finally:
                p_base.end()
        else:
            img = aerial_img

    # Pass 2: Feature & corridor paint overlay (independent of aerial greyscale/brightness/transparency)
    if eff_bake == 'by_corridor_type':
        vec_specs = []
        if corridor_layer is not None:
            vec_specs.append((corridor_layer, True))
        if junction_layer is not None:
            vec_specs.append((junction_layer, False))
        if polygon_layer is not None:
            vec_specs.append((polygon_layer, False))

        if vec_specs:
            overlay_layers = []
            restore_entries = []
            try:
                for v_lyr, is_line in vec_specs:
                    renderer = _build_by_type_bake_renderer(
                        v_lyr,
                        is_line=is_line,
                        type_field=type_field,
                        width_field=width_field,
                        type_colors=type_colors,
                    )
                    cloned = None
                    try:
                        cloned = v_lyr.clone()
                    except Exception:
                        cloned = None
                    if cloned is not None and cloned.isValid():
                        cloned.setRenderer(renderer)
                        overlay_layers.append(cloned)
                    else:
                        orig_r = v_lyr.renderer().clone() if v_lyr.renderer() is not None else None
                        v_lyr.setRenderer(renderer)
                        restore_entries.append((v_lyr, orig_r))
                        overlay_layers.append(v_lyr)

                overlay_img = _run_qgis_render_pass(
                    render_layers=overlay_layers,
                    target_crs=target_crs,
                    bounds=bounds,
                    tex_w=tex_w,
                    tex_h=tex_h,
                    img_format=_ARGB32_FORMAT,
                    bg_color=QColor(0, 0, 0, 0),
                    feedback=feedback,
                )
            finally:
                for orig_lyr, orig_r in restore_entries:
                    if orig_r is not None:
                        try:
                            orig_lyr.setRenderer(orig_r)
                        except Exception:
                            pass

            # Composite flat ByCorridorType overlay onto aerial with exact Road transparency (185/255)
            painter = QPainter(img)
            try:
                painter.setOpacity(185.0 / 255.0)
                painter.drawImage(0, 0, overlay_img)
            finally:
                painter.end()
    elif eff_bake == 'design':
        design_layers = []
        if corridor_layer is not None:
            design_layers.append(corridor_layer)
        if junction_layer is not None:
            design_layers.append(junction_layer)
        if polygon_layer is not None:
            design_layers.append(polygon_layer)
        if design_layers:
            overlay_img = _run_qgis_render_pass(
                render_layers=design_layers,
                target_crs=target_crs,
                bounds=bounds,
                tex_w=tex_w,
                tex_h=tex_h,
                img_format=_ARGB32_FORMAT,
                bg_color=QColor(0, 0, 0, 0),
                feedback=feedback,
            )
            painter = QPainter(img)
            try:
                painter.setOpacity(1.0)
                painter.drawImage(0, 0, overlay_img)
            finally:
                painter.end()

    is_jpeg = texture_format.upper() == 'JPEG'
    ok = img.save(output_texture_path, 'JPG', 92) if is_jpeg else img.save(output_texture_path, 'PNG')
    if not ok:
        raise QgsProcessingException(f'Failed saving rendered aerial texture: {output_texture_path}')
    return tex_w, tex_h


def _clip_aerial_texture(
    aerial_layer,
    corridor_layer,
    polygon_layer,
    bake_corridors: bool,
    target_crs: QgsCoordinateReferenceSystem,
    target_wkt: str,
    bounds: tuple,
    output_texture_path: str,
    texture_max_size: int,
    texture_format: str,
    feedback,
    junction_layer=None,
    bake_style: str = 'none',
    type_field: str = 'corridor_type',
    width_field: str = 'width_m',
    aerial_greyscale: bool = False,
    aerial_brightness: float = 0.0,
    aerial_transparency: float = 0.0,
    type_colors: dict = None,
) -> tuple:
    min_x, min_y, max_x, max_y = bounds
    extent_w = max(1e-9, max_x - min_x)
    extent_h = max(1e-9, max_y - min_y)
    if extent_w >= extent_h:
        tex_w = int(texture_max_size)
        tex_h = max(64, int(round(texture_max_size * (extent_h / extent_w))))
    else:
        tex_h = int(texture_max_size)
        tex_w = max(64, int(round(texture_max_size * (extent_w / extent_h))))

    eff_bake = (bake_style or '').strip().lower()
    if eff_bake == 'single_color':
        eff_bake = 'by_corridor_type'
    if eff_bake not in ('none', 'design', 'by_corridor_type'):
        eff_bake = 'design' if bake_corridors else 'none'
    do_bake = eff_bake != 'none'
    use_grey = bool(aerial_greyscale)
    bright_pct = max(-100.0, min(100.0, float(aerial_brightness or 0.0)))
    transp_pct = max(0.0, min(100.0, float(aerial_transparency or 0.0)))

    provider = (aerial_layer.providerType() or '').lower() if aerial_layer is not None else ''
    aerial_source = aerial_layer.source() if aerial_layer is not None else ''

    # Fast local GDAL warp for local GeoTIFF/VRT/COG files when not baking or styling the aerial base
    if provider == 'gdal' and not do_bake and not use_grey and abs(bright_pct) <= 1e-4 and transp_pct <= 0.0:
        feedback.pushInfo(f'Warping & clipping aerial GeoTIFF to {tex_w}x{tex_h}px ({texture_format})...')
        try:
            warped = gdal.Warp(
                '',
                aerial_source,
                options=gdal.WarpOptions(
                    format='MEM',
                    dstSRS=target_wkt,
                    outputBounds=(min_x, min_y, max_x, max_y),
                    width=tex_w,
                    height=tex_h,
                    resampleAlg='bilinear',
                    outputType=gdal.GDT_Byte,
                ),
            )
            if warped is not None:
                band_list = [1, 2, 3] if warped.RasterCount >= 3 else [1, 1, 1]
                drv = 'JPEG' if texture_format.upper() == 'JPEG' else 'PNG'
                opts = ['QUALITY=92'] if drv == 'JPEG' else ['ZLEVEL=6']
                out = gdal.Translate(
                    output_texture_path,
                    warped,
                    options=gdal.TranslateOptions(
                        format=drv,
                        bandList=band_list,
                        outputType=gdal.GDT_Byte,
                        creationOptions=opts,
                    ),
                )
                warped = None
                if out is not None:
                    out = None
                    return tex_w, tex_h
        except Exception as exc:
            feedback.pushInfo(
                f'GDAL direct warp unavailable ({exc}); switching to QGIS native map renderer...'
            )

    provider_label = provider.upper() if provider else 'QGIS'
    fx_parts = []
    if use_grey:
        fx_parts.append('Greyscale')
    if abs(bright_pct) > 1e-4:
        fx_parts.append(f'{int(round(bright_pct)):+d}% brightness')
    if transp_pct > 0.0:
        fx_parts.append(f'{int(round(transp_pct))}% transparent')
    fx_note = f' [{", ".join(fx_parts)}]' if fx_parts else ''
    if eff_bake == 'by_corridor_type':
        feedback.pushInfo(
            f'Rendering aerial ({provider_label}{fx_note}) + ByCorridorType flat colours (@ 73% opacity) overlay to {tex_w}x{tex_h}px ({texture_format})...'
        )
    elif eff_bake == 'design':
        feedback.pushInfo(
            f'Rendering aerial ({provider_label}{fx_note}) + styled design corridors to {tex_w}x{tex_h}px ({texture_format}) via QGIS Map Renderer...'
        )
    else:
        feedback.pushInfo(
            f'Rendering {provider_label} aerial layer{fx_note} to {tex_w}x{tex_h}px ({texture_format}) in {target_crs.authid()} via QGIS Map Renderer...'
        )

    return _render_aerial_via_qgis_map(
        aerial_layer=aerial_layer,
        corridor_layer=corridor_layer,
        polygon_layer=polygon_layer,
        bake_corridors=do_bake,
        target_crs=target_crs,
        bounds=bounds,
        tex_w=tex_w,
        tex_h=tex_h,
        output_texture_path=output_texture_path,
        texture_format=texture_format,
        feedback=feedback,
        junction_layer=junction_layer,
        bake_style=eff_bake,
        type_field=type_field,
        width_field=width_field,
        aerial_greyscale=use_grey,
        aerial_brightness=bright_pct,
        aerial_transparency=transp_pct,
        type_colors=type_colors,
    )


def _norm_angle(a: float) -> float:
    twopi = 2.0 * math.pi
    v = a % twopi
    return v + twopi if v < 0.0 else v


def _angle_in_ccw_arc(ang: float, start_ang: float, end_ang: float, eps: float = 1e-3) -> bool:
    """True if ang lies strictly inside the CCW arc from start_ang -> end_ang."""
    twopi = 2.0 * math.pi
    span = (end_ang - start_ang) % twopi
    rel = (ang - start_ang) % twopi
    return eps < rel < max(eps, span - eps)


def build_adaptive_curvature_mesh(
    dtm_layer,
    dsm_layer,
    corridor_layer,
    polygon_layer,
    aerial_layer,
    target_crs: QgsCoordinateReferenceSystem,
    field_map: dict,
    exterior_surface: str,
    curvature_threshold: float,
    max_cell_size: float,
    min_cell_size: float,
    texture_max_size: int,
    texture_format: str,
    output_obj_path: str,
    feedback,
    bake_corridors: bool = False,
    junction_layer=None,
    auto_detect_junctions: bool = True,
    junction_snap_multiplier: float = 0.75,
    default_fillet_radius: float = 8.0,
    default_fillet_segments: int = 6,
    default_roundabout_segments: int = 24,
    join_weld_tolerance_m: float = 0.35,
    breaklines_only: bool = False,
    bake_style: str = 'none',
    aerial_greyscale: bool = False,
    aerial_brightness: float = 0.0,
    aerial_transparency: float = 0.0,
    type_colors: dict = None,
) -> dict:
    """
    Build a low-triangle Curvature-Filtered Constrained Delaunay TIN in target_crs:
      - Corridor LineStrings -> resampled parallel tramlines (center-Z adopted)
      - Common-Area Polygons -> rotated uniform grids + constrained boundary rings
      - Exterior Terrain -> unbalanced curvature-filtered sparse point cloud with
        all points inside corridor tramlines and polygons removed
      - Direct watertight Constrained Delaunay stitch
    """
    if not target_crs or not target_crs.isValid():
        raise QgsProcessingException('A valid user-confirmed GeoTIFF CRS is required.')

    target_wkt = _crs_to_wkt(target_crs)
    feedback.pushInfo(f'Confirmed OBJ GeoTIFF CRS: {target_crs.authid()} — {target_crs.description()}')

    dtm_ext = _transform_extent(dtm_layer.extent(), dtm_layer.crs(), target_crs)
    dsm_ext = _transform_extent(dsm_layer.extent(), dsm_layer.crs(), target_crs)
    common = dtm_ext.intersect(dsm_ext)
    if common.isEmpty():
        raise QgsProcessingException('DTM and DSM extents do not overlap in the confirmed CRS.')

    min_x, min_y = common.xMinimum(), common.yMinimum()
    max_x, max_y = common.xMaximum(), common.yMaximum()
    bounds = (min_x, min_y, max_x, max_y)
    extent_w = max_x - min_x
    extent_h = max_y - min_y
    max_extent = max(extent_w, extent_h)

    # Power-of-2 evaluation raster for accurate curvature analysis & bilinear Z sampling
    desired_n = max(64.0, max_extent / max(0.25, float(min_cell_size)))
    power = max(6, min(9, int(round(math.log2(desired_n)))))
    grid_n = 1 << power
    size = grid_n + 1
    cell_base = 0.5 * ((extent_w / grid_n) + (extent_h / grid_n))

    feedback.pushInfo(
        f'Curvature evaluation lattice: {grid_n}x{grid_n} (finest step {cell_base:.2f} CRS units)'
    )
    feedback.setProgress(10)

    dtm_arr, dtm_valid = _warp_single_band(dtm_layer.source(), target_wkt, bounds, size)
    dsm_arr, dsm_valid = _warp_single_band(dsm_layer.source(), target_wkt, bounds, size)
    valid_mask = dtm_valid & dsm_valid
    if not np.any(valid_mask):
        raise QgsProcessingException('No valid overlapping elevation pixels found.')

    dtm_clean = np.where(dtm_valid, dtm_arr, dsm_arr).astype(np.float64)
    dsm_clean = np.where(dsm_valid, dsm_arr, dtm_arr).astype(np.float64)
    exterior_arr = dtm_clean if exterior_surface == 'dtm' else dsm_clean
    median_dtm = float(np.median(dtm_clean[valid_mask]))
    feedback.setProgress(24)

    def _sample_rule_z(z_rule: str, fixed_z_val: float, wx: float, wy: float) -> float:
        if z_rule == 'fixed_z':
            return fixed_z_val
        if z_rule == 'dsm':
            return _bilinear_sample(dsm_clean, bounds, wx, wy)
        return _bilinear_sample(dtm_clean, bounds, wx, wy)

    # Unified deduplicated TIN vertex pool
    dedup_tol = max(1e-6, max_extent * 1e-5)
    vert_lookup = {}
    vx = []
    vy = []
    vz = []
    vert_priority = []

    def _add_vertex(wx: float, wy: float, wz: float, priority: bool = False) -> int:
        cx = max(min_x, min(max_x, float(wx)))
        cy = max(min_y, min(max_y, float(wy)))
        key = (int(round((cx - min_x) / dedup_tol)), int(round((cy - min_y) / dedup_tol)))
        existing = vert_lookup.get(key)
        if existing is not None:
            if priority:
                vert_priority[existing] = True
            return existing
        idx = len(vx)
        vert_lookup[key] = idx
        vx.append(cx)
        vy.append(cy)
        vz.append(float(wz))
        vert_priority.append(bool(priority))
        return idx

    constraints = []
    breaklines = []          # Unified 3D breaklines used for BOTH CDT enforcement AND 3D DXF export
    corridor_quads = []      # (l0, r0, r1, l1, qminx, qmaxx, qminy, qmaxy)
    corridor_quad_zones = [] # parallel zone_code per quad
    apron_records = []       # {'exterior': [...], 'holes': [], 'bbox': (...), 'zone': int}
    roundabout_records = []  # {'cx': float, 'cy': float, 'r_in': float, 'r_out': float, 'island_surface': str, 'zone': int}
    polygon_records = []     # {'exterior': [...], 'holes': [...], 'bbox': (...), 'zone': int}

    def _add_breakline(pts_xyz: list, layer_name: str, corridor_type: str, role: str, closed: bool = False, vert_ids: list = None):
        min_n = 3 if closed else 2
        if pts_xyz and len(pts_xyz) >= min_n:
            rec = {
                'pts_xyz': [(float(p[0]), float(p[1]), float(p[2])) for p in pts_xyz],
                'layer_name': str(layer_name),
                'corridor_type': str(corridor_type or 'road'),
                'role': str(role or 'outer_edge'),
                'closed': bool(closed),
            }
            if vert_ids is not None and len(vert_ids) == len(pts_xyz):
                rec['vert_ids'] = [int(v) for v in vert_ids]
            breaklines.append(rec)

    def _add_breakline_vids(vids: list, layer_name: str, corridor_type: str, role: str, closed: bool = False):
        if not vids:
            return
        dedup_ids = []
        for vid in vids:
            if vid is None:
                continue
            iv = int(vid)
            if not dedup_ids or dedup_ids[-1] != iv:
                dedup_ids.append(iv)
        if closed and len(dedup_ids) >= 2 and dedup_ids[0] == dedup_ids[-1]:
            dedup_ids.pop()
        min_n = 3 if closed else 2
        if len(dedup_ids) < min_n:
            return
        pts = [(vx[iv], vy[iv], vz[iv]) for iv in dedup_ids]
        _add_breakline(pts, layer_name, corridor_type, role, closed=closed, vert_ids=dedup_ids)

    def _finalize_breaklines_after_weld(remap_arr, cur_vx, cur_vy, cur_vz):
        cleaned = []
        for bl in breaklines:
            vids = bl.get('vert_ids')
            if vids is not None and remap_arr is not None:
                new_ids = []
                for old_v in vids:
                    if 0 <= old_v < len(remap_arr):
                        nv = int(remap_arr[old_v])
                        if not new_ids or new_ids[-1] != nv:
                            new_ids.append(nv)
                if bl.get('closed') and len(new_ids) >= 2 and new_ids[0] == new_ids[-1]:
                    new_ids.pop()
                min_n = 3 if bl.get('closed') else 2
                if len(new_ids) >= min_n:
                    bl_out = dict(bl)
                    bl_out['pts_xyz'] = [(float(cur_vx[iv]), float(cur_vy[iv]), float(cur_vz[iv])) for iv in new_ids]
                    bl_out.pop('vert_ids', None)
                    cleaned.append(bl_out)
            else:
                bl_out = dict(bl)
                bl_out.pop('vert_ids', None)
                cleaned.append(bl_out)
        breaklines[:] = cleaned

    # 1A. Collect Corridor LineStrings into editable parametric records
    tramline_vert_start = len(vx)
    corridor_recs = []
    corridor_by_id = {}
    corridor_by_fid = {}
    if corridor_layer is not None:
        src_crs = corridor_layer.crs()
        xform = (
            QgsCoordinateTransform(src_crs, target_crs, QgsProject.instance())
            if src_crs.isValid() and src_crs != target_crs
            else None
        )
        for qf in corridor_layer.getFeatures():
            if feedback.isCanceled():
                raise QgsProcessingException('Canceled by user.')
            geom = QgsGeometry(qf.geometry())
            if geom.isNull() or geom.isEmpty() or geom.type() != QgsWkbTypes.LineGeometry:
                continue
            if xform is not None:
                geom.transform(xform)

            c_type = _safe_str(qf, field_map.get('type', 'corridor_type'), 'road')
            def_w = DEFAULT_CORRIDOR_WIDTHS.get(c_type, 12.0)
            def_gap = DEFAULT_SAMPLE_GAPS.get(c_type, 12.0)
            width_m = max(0.5, _safe_float(qf, field_map.get('width', 'width_m'), def_w))
            sample_gap_m = max(0.5, _safe_float(qf, field_map.get('sample_gap', 'sample_gap_m'), def_gap))
            z_rule = _safe_str(qf, field_map.get('z_rule', 'z_rule'), 'dtm')
            fixed_z_val = _safe_float(qf, field_map.get('fixed_z', 'fixed_z'), median_dtm)
            zone_code = (CORRIDOR_TYPES.index(c_type) + 1) if c_type in CORRIDOR_TYPES else 1

            parts = geom.asMultiPolyline() if geom.isMultipart() else [geom.asPolyline()]
            for p_idx, part in enumerate(parts):
                raw_pts = [(p.x(), p.y()) for p in part]
                total_len = polyline_length(raw_pts)
                if len(raw_pts) < 2 or total_len < 0.5:
                    continue
                rec = {
                    'id': f'{qf.id()}_{p_idx}',
                    'fid': int(qf.id()),
                    'corridor_type': c_type,
                    'width_m': width_m,
                    'sample_gap_m': sample_gap_m,
                    'z_rule': z_rule,
                    'fixed_z': fixed_z_val,
                    'zone_code': zone_code,
                    'pts': raw_pts,
                    'total_len': total_len,
                    'clip_start': 0.0,
                    'clip_end': 0.0,
                    'cross_gaps': [],
                    'side_openings': [],
                    'extra_stations': [],
                    'seam_pins': [],
                    'emitted_intervals': [],
                    'laybys': [],
                }
                corridor_recs.append(rec)
                corridor_by_id[rec['id']] = rec
                corridor_by_fid.setdefault(rec['fid'], []).append(rec)

    # 1B. Read authored connections (v4.0 pair junctions, single & dual roundabout slips, legacy arms, roundabouts, laybys)
    roundabout_specs = []
    authored_rb_arms = []
    v4_rb_slips = []
    v4_pair_junctions = []
    v4_taper_connectors = []
    v4_corridor_bends = []
    layby_specs = []
    authored_junction_specs = []
    if junction_layer is not None:
        j_crs = junction_layer.crs()
        j_xform = (
            QgsCoordinateTransform(j_crs, target_crs, QgsProject.instance())
            if j_crs.isValid() and j_crs != target_crs
            else None
        )

        def _tx_pt(px: float, py: float) -> tuple:
            if j_xform is None:
                return float(px), float(py)
            p = j_xform.transform(QgsPointXY(float(px), float(py)))
            return float(p.x()), float(p.y())

        def _tx_pts_list(raw_list) -> list:
            if not raw_list:
                return []
            return [_tx_pt(p[0], p[1]) for p in raw_list]

        def _tx_dir(px: float, py: float, dx: float, dy: float) -> tuple:
            if j_xform is None:
                l = math.hypot(dx, dy)
                return (dx / l, dy / l) if l > 1e-9 else (1.0, 0.0)
            p0 = j_xform.transform(QgsPointXY(float(px), float(py)))
            p1 = j_xform.transform(QgsPointXY(float(px) + float(dx), float(py) + float(dy)))
            vx_d, vy_d = float(p1.x() - p0.x()), float(p1.y() - p0.y())
            l = math.hypot(vx_d, vy_d)
            return (vx_d / l, vy_d / l) if l > 1e-9 else (1.0, 0.0)

        for jf in junction_layer.getFeatures():
            if feedback.isCanceled():
                raise QgsProcessingException('Canceled by user.')
            geom = QgsGeometry(jf.geometry())
            if geom.isNull() or geom.isEmpty():
                continue
            if j_xform is not None:
                geom.transform(j_xform)

            j_kind = _safe_str(jf, 'junction_kind', '')
            c_type = _safe_str(jf, field_map.get('type', 'corridor_type'), 'road')
            if c_type == 'common_area' or not j_kind:
                continue
            fillet_r = max(0.5, _safe_float(jf, 'fillet_radius_m', default_fillet_radius))
            taper_l = max(2.0, _safe_float(jf, 'taper_length_m', 18.0))
            extra_w = max(0.5, _safe_float(jf, 'extra_width_m', 8.0))
            outer_r = _safe_float(jf, 'outer_radius_m', 18.0)
            arc_seg = max(3, int(round(_safe_float(jf, 'arc_segments', default_roundabout_segments if j_kind == 'roundabout' else default_fillet_segments))))
            z_rule = _safe_str(jf, field_map.get('z_rule', 'z_rule'), 'blend')
            fixed_z_val = _safe_float(jf, field_map.get('fixed_z', 'fixed_z'), median_dtm)
            island_surf = _safe_str(jf, 'island_surface', 'dsm')
            if island_surf not in ('dtm', 'dsm'):
                island_surf = 'dsm'
            zone_code = (CORRIDOR_TYPES.index(c_type) + 1) if c_type in CORRIDOR_TYPES else 1
            meta = parse_anchor_meta(jf['anchor_meta'] if 'anchor_meta' in jf.fields().names() else '')
            fillet_l = max(0.5, _safe_float(jf, 'fillet_left_m', float(meta.get('fillet_left_m', fillet_r))))
            fillet_r_side = max(0.5, _safe_float(jf, 'fillet_right_m', float(meta.get('fillet_right_m', fillet_r))))
            slip_w = max(1.5, _safe_float(jf, 'slip_width_m', float(meta.get('slip_width_m', 6.0))))
            slip_w_r = max(1.5, _safe_float(jf, 'slip_width_right_m', float(meta.get('slip_width_right_m', slip_w))))
            stem_l = max(0.0, _safe_float(jf, 'stem_length_m', float(meta.get('stem_length_m', 0.0))))

            if j_kind == 'roundabout':
                if 'cx' in meta and 'cy' in meta:
                    cx, cy = _tx_pt(meta['cx'], meta['cy'])
                else:
                    bb = geom.boundingBox()
                    cx, cy = float(bb.center().x()), float(bb.center().y())
                if outer_r <= 2.0:
                    bb = geom.boundingBox()
                    outer_r = max(4.0, 0.25 * (bb.width() + bb.height()))
                roundabout_specs.append({
                    'fid': int(jf.id()),
                    'cx': cx,
                    'cy': cy,
                    'outer_radius_m': max(4.0, outer_r),
                    'carriageway_width_m': max(2.0, min(outer_r - 1.5, extra_w)),
                    'fillet_radius_m': fillet_r,
                    'fillet_left_m': fillet_l,
                    'fillet_right_m': fillet_r_side,
                    'arc_segments': max(12, arc_seg),
                    'corridor_type': c_type,
                    'z_rule': z_rule,
                    'fixed_z': fixed_z_val,
                    'island_surface': island_surf,
                    'zone_code': zone_code,
                })
            elif j_kind == 'layby':
                bb = geom.boundingBox()
                pos_g = geom.pointOnSurface()
                if pos_g and not pos_g.isNull() and not pos_g.isEmpty():
                    p_in = pos_g.asPoint()
                    interior_pt = (float(p_in.x()), float(p_in.y()))
                else:
                    c_g = geom.centroid()
                    if c_g and not c_g.isNull() and not c_g.isEmpty():
                        p_in = c_g.asPoint()
                        interior_pt = (float(p_in.x()), float(p_in.y()))
                    else:
                        interior_pt = (float(bb.center().x()), float(bb.center().y()))
                bs_raw = meta.get('bay_start_pt')
                be_raw = meta.get('bay_end_pt')
                bside_raw = meta.get('bay_side_pt')
                raw_lb_taper = max(0.0, _safe_float(jf, 'taper_length_m', 12.0))
                taper_s = max(0.0, float(meta['taper_start_m'])) if 'taper_start_m' in meta else raw_lb_taper
                taper_e = max(0.0, float(meta['taper_end_m'])) if 'taper_end_m' in meta else raw_lb_taper
                width_s = max(0.5, float(meta['width_start_m'])) if 'width_start_m' in meta else extra_w
                width_e = max(0.5, float(meta['width_end_m'])) if 'width_end_m' in meta else extra_w
                layby_specs.append({
                    'fid': int(jf.id()),
                    'kerb_mode': bool(meta.get('kerb_mode', False)),
                    'depends_on_fids': [int(x) for x in (meta.get('depends_on_fids') or []) if x is not None],
                    'parent_kind': str(meta.get('parent_kind', 'corridor')),
                    'parent_id': meta.get('parent_id'),
                    'parent_fid': meta.get('parent_fid'),
                    'parent_width_m': float(meta.get('parent_width_m', DEFAULT_CORRIDOR_WIDTHS.get(c_type, 12.0))),
                    'parent_pts': _tx_pts_list(meta.get('parent_pts')),
                    'parent_kerb_pts': _tx_pts_list(meta.get('parent_kerb_pts')),
                    'parent_widths': meta.get('parent_widths'),
                    'parent_lhs_pts': _tx_pts_list(meta.get('parent_lhs_pts')),
                    'parent_rhs_pts': _tx_pts_list(meta.get('parent_rhs_pts')),
                    's_bay_start': float(meta.get('s_bay_start', 0.0)),
                    's_bay_end': float(meta.get('s_bay_end', 20.0)),
                    'bay_start_pt': _tx_pt(bs_raw[0], bs_raw[1]) if (isinstance(bs_raw, (list, tuple)) and len(bs_raw) >= 2) else None,
                    'bay_end_pt': _tx_pt(be_raw[0], be_raw[1]) if (isinstance(be_raw, (list, tuple)) and len(be_raw) >= 2) else None,
                    'bay_side_pt': _tx_pt(bside_raw[0], bside_raw[1]) if (isinstance(bside_raw, (list, tuple)) and len(bside_raw) >= 2) else None,
                    'interior_pt': interior_pt,
                    'side_sign': float(meta.get('side_sign', 1.0)),
                    'extra_width_m': 0.5 * (width_s + width_e),
                    'width_start_m': width_s,
                    'width_end_m': width_e,
                    'taper_length_m': raw_lb_taper,
                    'taper_start_m': taper_s,
                    'taper_end_m': taper_e,
                    'corridor_type': c_type,
                    'z_rule': z_rule,
                    'fixed_z': fixed_z_val,
                    'zone_code': zone_code,
                    'center_hint': interior_pt,
                })
            elif j_kind in ('roundabout_slip', 'dual_roundabout_slip') or (
                meta.get('solver_version') == '4.0' and meta.get('pair_mode') in ('roundabout_slip', 'dual_roundabout_slip')
            ):
                rb_cx_t, rb_cy_t = _tx_pt(float(meta.get('rb_cx', meta.get('cx', 0.0))), float(meta.get('rb_cy', meta.get('cy', 0.0))))
                slip_mode = 'dual_roundabout_slip' if (j_kind == 'dual_roundabout_slip' or meta.get('pair_mode') == 'dual_roundabout_slip') else 'roundabout_slip'
                v4_rb_slips.append({
                    'mode': slip_mode,
                    'rb_fid': meta.get('rb_fid'),
                    'rb_cx': rb_cx_t,
                    'rb_cy': rb_cy_t,
                    'rb_outer_radius_m': float(meta.get('rb_outer_radius_m', outer_r or 18.0)),
                    'branch_id': meta.get('branch_id'),
                    'branch_fid': meta.get('branch_fid'),
                    'branch_end': str(meta.get('branch_end', 'start')),
                    'branch_width_m': float(meta.get('branch_width_m', extra_w or 8.0)),
                    'branch_sample_gap_m': float(meta.get('branch_sample_gap_m', DEFAULT_SAMPLE_GAPS.get(c_type, 12.0))),
                    'branch_pts': _tx_pts_list(meta.get('branch_pts')),
                    'slip_width_m': slip_w,
                    'slip_width_right_m': slip_w_r,
                    'landing_angle_rad': meta.get('landing_angle_rad'),
                    'landing_angle_left_rad': meta.get('landing_angle_left_rad'),
                    'landing_angle_right_rad': meta.get('landing_angle_right_rad'),
                    'fillet_left_m': fillet_l,
                    'fillet_right_m': fillet_r_side,
                    'corridor_type': c_type,
                    'z_rule': z_rule,
                    'fixed_z': fixed_z_val,
                    'zone_code': zone_code,
                    'island_surface': island_surf,
                })
            elif j_kind == 'taper_connector' or (
                meta.get('solver_version') == '4.0' and meta.get('pair_mode') == 'taper_connector'
            ):
                v4_taper_connectors.append({
                    'fid': int(jf.id()),
                    'link_id': f'conn_{int(jf.id())}',
                    'host_id': meta.get('host_id') or meta.get('main_id'),
                    'host_fid': meta.get('host_fid'),
                    'host_end': str(meta.get('host_end', meta.get('end_a', 'end'))),
                    'host_width_m': float(meta.get('host_width_m', meta.get('width_a_m', DEFAULT_CORRIDOR_WIDTHS.get(c_type, 12.0)))),
                    'host_sample_gap_m': float(meta.get('host_sample_gap_m', DEFAULT_SAMPLE_GAPS.get(c_type, 12.0))),
                    'host_pts': _tx_pts_list(meta.get('host_pts')),
                    'branch_id': meta.get('branch_id'),
                    'branch_fid': meta.get('branch_fid'),
                    'branch_end': str(meta.get('branch_end', meta.get('end_b', 'start'))),
                    'branch_width_m': float(meta.get('branch_width_m', meta.get('width_b_m', extra_w or 8.0))),
                    'branch_sample_gap_m': float(meta.get('branch_sample_gap_m', DEFAULT_SAMPLE_GAPS.get(c_type, 12.0))),
                    'branch_pts': _tx_pts_list(meta.get('branch_pts')),
                    'corridor_type': c_type,
                    'z_rule': z_rule,
                    'fixed_z': fixed_z_val,
                    'zone_code': zone_code,
                })
            elif j_kind == 'corridor_bend' or (
                meta.get('solver_version') == '4.0' and meta.get('pair_mode') == 'corridor_bend'
            ):
                b_seg_raw = _safe_float(jf, 'arc_segments', float(meta.get('bend_segments', 8)))
                lead_raw = jf['lead_tangent_m'] if 'lead_tangent_m' in jf.fields().names() else None
                trail_raw = jf['trail_tangent_m'] if 'trail_tangent_m' in jf.fields().names() else None
                lead_val = float(lead_raw) if (lead_raw is not None and str(lead_raw).strip() != '') else meta.get('lead_tangent_m')
                trail_val = float(trail_raw) if (trail_raw is not None and str(trail_raw).strip() != '') else meta.get('trail_tangent_m')
                v4_corridor_bends.append({
                    'fid': int(jf.id()),
                    'link_id': f'conn_{int(jf.id())}',
                    'host_id': meta.get('host_id') or meta.get('main_id'),
                    'host_fid': meta.get('host_fid'),
                    'host_end': str(meta.get('host_end', meta.get('end_a', 'end'))),
                    'host_width_m': float(meta.get('host_width_m', meta.get('width_a_m', DEFAULT_CORRIDOR_WIDTHS.get(c_type, 12.0)))),
                    'host_sample_gap_m': float(meta.get('host_sample_gap_m', DEFAULT_SAMPLE_GAPS.get(c_type, 12.0))),
                    'host_pts': _tx_pts_list(meta.get('host_pts')),
                    'branch_id': meta.get('branch_id'),
                    'branch_fid': meta.get('branch_fid'),
                    'branch_end': str(meta.get('branch_end', meta.get('end_b', 'start'))),
                    'branch_width_m': float(meta.get('branch_width_m', meta.get('width_b_m', extra_w or 8.0))),
                    'branch_sample_gap_m': float(meta.get('branch_sample_gap_m', DEFAULT_SAMPLE_GAPS.get(c_type, 12.0))),
                    'branch_pts': _tx_pts_list(meta.get('branch_pts')),
                    'fillet_radius_m': max(0.5, _safe_float(jf, 'fillet_radius_m', float(meta.get('fillet_radius_m', 15.0)))),
                    'bend_segments': max(1, min(64, int(round(b_seg_raw)))),
                    'lead_tangent_m': None if lead_val is None else max(0.0, float(lead_val)),
                    'trail_tangent_m': None if trail_val is None else max(0.0, float(trail_val)),
                    'corridor_type': c_type,
                    'z_rule': z_rule,
                    'fixed_z': fixed_z_val,
                    'zone_code': zone_code,
                })
            elif meta.get('solver_version') == '4.0' and meta.get('pair_mode') == 'corridor_pair':
                lp_raw = meta.get('landing_pt')
                v4_pair_junctions.append({
                    'fid': int(jf.id()),
                    'kerb_mode': bool(meta.get('kerb_mode', False)),
                    'depends_on_fids': [int(x) for x in (meta.get('depends_on_fids') or []) if x is not None],
                    'junction_kind': 'slip_lane' if j_kind == 'slip_lane' else 'junction',
                    'host_kind': str(meta.get('host_kind', 'corridor')),
                    'host_id': meta.get('host_id') or meta.get('main_id'),
                    'host_fid': meta.get('host_fid'),
                    'host_width_m': float(meta.get('host_width_m', meta.get('main_width_m', DEFAULT_CORRIDOR_WIDTHS.get(c_type, 12.0)))),
                    'host_pts': _tx_pts_list(meta.get('host_pts')),
                    'host_kerb_pts': _tx_pts_list(meta.get('host_kerb_pts')),
                    'host_widths': meta.get('host_widths'),
                    'host_lhs_pts': _tx_pts_list(meta.get('host_lhs_pts')),
                    'host_rhs_pts': _tx_pts_list(meta.get('host_rhs_pts')),
                    'branch_id': meta.get('branch_id'),
                    'branch_fid': meta.get('branch_fid'),
                    'branch_end': str(meta.get('branch_end', 'start')),
                    'branch_width_m': float(meta.get('branch_width_m', extra_w or 8.0)),
                    'branch_sample_gap_m': float(meta.get('branch_sample_gap_m', DEFAULT_SAMPLE_GAPS.get(c_type, 12.0))),
                    'branch_pts': _tx_pts_list(meta.get('branch_pts')),
                    'landing_station': meta.get('landing_station'),
                    'landing_pt': _tx_pt(lp_raw[0], lp_raw[1]) if (isinstance(lp_raw, (list, tuple)) and len(lp_raw) >= 2) else None,
                    'fillet_left_m': fillet_l,
                    'fillet_right_m': fillet_r_side,
                    'corridor_type': c_type,
                    'host_corridor_type': str(meta.get('host_corridor_type', c_type)).strip().lower(),
                    'z_rule': z_rule,
                    'fixed_z': fixed_z_val,
                    'zone_code': zone_code,
                })
            elif j_kind == 'roundabout_arm' or meta.get('anchor_kind') == 'roundabout':
                raw_ax = float(meta.get('join_x', 0.0))
                raw_ay = float(meta.get('join_y', 0.0))
                ax_t, ay_t = _tx_pt(raw_ax, raw_ay)
                rb_cx_t, rb_cy_t = _tx_pt(float(meta.get('rb_cx', meta.get('cx', raw_ax))), float(meta.get('rb_cy', meta.get('cy', raw_ay))))
                btx, bty = _tx_dir(raw_ax, raw_ay, float(meta.get('branch_out_tx', 1.0)), float(meta.get('branch_out_ty', 0.0)))
                authored_rb_arms.append({
                    'rb_fid': meta.get('rb_fid'),
                    'rb_cx': rb_cx_t,
                    'rb_cy': rb_cy_t,
                    'rb_outer_radius_m': float(meta.get('rb_outer_radius_m', outer_r or 18.0)),
                    'anchor_x': ax_t,
                    'anchor_y': ay_t,
                    'branch_out_tx': btx,
                    'branch_out_ty': bty,
                    'branch_width_m': float(extra_w or meta.get('branch_width_m', 8.0)),
                    'fillet_left_m': fillet_l,
                    'fillet_right_m': fillet_r_side,
                    'stem_length_m': stem_l,
                    'arc_segments': max(3, arc_seg),
                    'corridor_type': c_type,
                    'z_rule': z_rule,
                    'fixed_z': fixed_z_val,
                    'zone_code': zone_code,
                    'target_corridor_id': meta.get('target_corridor_id') or meta.get('branch_id'),
                    'target_end': meta.get('target_end') or meta.get('branch_end'),
                })
            else:
                if 'join_x' in meta and 'join_y' in meta:
                    jx, jy = _tx_pt(meta['join_x'], meta['join_y'])
                    mtx, mty = _tx_dir(meta['join_x'], meta['join_y'], float(meta.get('main_tx', 1.0)), float(meta.get('main_ty', 0.0)))
                    btx, bty = _tx_dir(meta['join_x'], meta['join_y'], float(meta.get('branch_out_tx', 0.0)), float(meta.get('branch_out_ty', 1.0)))
                else:
                    bb = geom.boundingBox()
                    jx, jy = float(bb.center().x()), float(bb.center().y())
                    mtx, mty, btx, bty = 1.0, 0.0, 0.0, 1.0
                authored_junction_specs.append({
                    'junction_kind': j_kind if j_kind in ('junction', 'slip_lane') else 'junction',
                    'corridor_type': c_type,
                    'host_corridor_type': str(meta.get('host_corridor_type', c_type)).strip().lower(),
                    'fillet_radius_m': fillet_r,
                    'fillet_left_m': fillet_l,
                    'fillet_right_m': fillet_r_side,
                    'stem_length_m': stem_l,
                    'taper_length_m': taper_l,
                    'branch_width_m': float(extra_w or meta.get('branch_width_m', 8.0)),
                    'main_width_m': float(meta.get('main_width_m', DEFAULT_CORRIDOR_WIDTHS.get(c_type, 12.0))),
                    'arc_segments': max(3, arc_seg),
                    'z_rule': z_rule,
                    'fixed_z': fixed_z_val,
                    'zone_code': zone_code,
                    'join_x': jx,
                    'join_y': jy,
                    'main_tx': mtx,
                    'main_ty': mty,
                    'branch_out_tx': btx,
                    'branch_out_ty': bty,
                    'main_id': meta.get('main_id'),
                    'branch_id': meta.get('branch_id') or meta.get('target_corridor_id'),
                    'branch_end': meta.get('branch_end') or meta.get('target_end'),
                    'is_crossing': bool(meta.get('is_crossing', False)),
                    'branch_station': meta.get('branch_station'),
                })

    # 1C. Optional build-time auto-detection for unauthored same-type corridor junctions
    active_junctions = list(authored_junction_specs)
    v4_covered_pairs = set()
    for vj in v4_pair_junctions:
        if vj.get('host_id') and vj.get('branch_id'):
            v4_covered_pairs.add((vj['host_id'], vj['branch_id']))
            v4_covered_pairs.add((vj['branch_id'], vj['host_id']))
    for tc in v4_taper_connectors:
        if tc.get('host_id') and tc.get('branch_id'):
            v4_covered_pairs.add((tc['host_id'], tc['branch_id']))
            v4_covered_pairs.add((tc['branch_id'], tc['host_id']))
    for cb in v4_corridor_bends:
        if cb.get('host_id') and cb.get('branch_id'):
            v4_covered_pairs.add((cb['host_id'], cb['branch_id']))
            v4_covered_pairs.add((cb['branch_id'], cb['host_id']))
    auto_added_juncs = 0
    if auto_detect_junctions and len(corridor_recs) >= 2:
        auto_detected = detect_same_type_junctions(
            corridor_recs,
            snap_multiplier=float(junction_snap_multiplier),
            default_fillet_radius_m=float(default_fillet_radius),
            default_taper_length_m=max(12.0, float(default_fillet_radius) * 2.2),
            default_arc_segments=int(default_fillet_segments),
        )
        for spec in auto_detected:
            meta = spec['anchor_meta']
            jx, jy = float(meta['join_x']), float(meta['join_y'])
            # Skip if already covered by an authored v4.0 pair junction, roundabout, or legacy junction
            covered = (meta.get('main_id'), meta.get('branch_id')) in v4_covered_pairs
            if not covered:
                for rb in roundabout_specs:
                    if math.hypot(jx - rb['cx'], jy - rb['cy']) <= rb['outer_radius_m'] * 1.25:
                        covered = True
                        break
            if not covered:
                tol_dup = max(6.0, max(float(meta['main_width_m']), float(meta['branch_width_m'])) * 0.75)
                for aj in active_junctions:
                    if aj['corridor_type'] == spec['corridor_type'] and math.hypot(jx - aj['join_x'], jy - aj['join_y']) <= tol_dup:
                        if not (meta.get('is_crossing') and aj.get('branch_end') != meta.get('branch_end')):
                            covered = True
                            break
            if covered:
                continue
            ctype = spec['corridor_type']
            fr_auto = float(spec['fillet_radius_m'])
            active_junctions.append({
                'junction_kind': spec['junction_kind'],
                'corridor_type': ctype,
                'host_corridor_type': str(meta.get('host_corridor_type', ctype)).strip().lower(),
                'fillet_radius_m': fr_auto,
                'fillet_left_m': float(spec.get('fillet_left_m', fr_auto)),
                'fillet_right_m': float(spec.get('fillet_right_m', fr_auto)),
                'stem_length_m': float(spec.get('stem_length_m', meta.get('stem_length_m', 0.0))),
                'taper_length_m': float(spec['taper_length_m']),
                'branch_width_m': float(meta['branch_width_m']),
                'main_width_m': float(meta['main_width_m']),
                'arc_segments': int(spec['arc_segments']),
                'z_rule': 'blend',
                'fixed_z': median_dtm,
                'zone_code': (CORRIDOR_TYPES.index(ctype) + 1) if ctype in CORRIDOR_TYPES else 1,
                'join_x': jx,
                'join_y': jy,
                'main_tx': float(meta['main_tx']),
                'main_ty': float(meta['main_ty']),
                'branch_out_tx': float(meta['branch_out_tx']),
                'branch_out_ty': float(meta['branch_out_ty']),
                'main_id': meta.get('main_id'),
                'branch_id': meta.get('branch_id'),
                'branch_end': meta.get('branch_end'),
                'is_crossing': bool(meta.get('is_crossing', False)),
                'branch_station': meta.get('branch_station'),
            })
            auto_added_juncs += 1

    # 1D. Laybys are resolved right after Taper Connectors & Corridor Bends in Step 1F so multi-element chains work seamlessly.

    # 1E. Solve Roundabouts (flat annular carriageway + DTM/DSM central island + v4.0 Single/Dual Slips + legacy/auto arms)
    solved_rb_arms = 0
    solved_v4_rb_slips = 0
    for rb in roundabout_specs:
        cx, cy = rb['cx'], rb['cy']
        r_out = rb['outer_radius_m']
        w_ring = rb['carriageway_width_m']
        r_in = max(1.5, r_out - w_ring)
        r_mid = 0.5 * (r_out + r_in)
        n_seg = rb['arc_segments']
        rb_ctype = rb['corridor_type']
        rb_zone = rb['zone_code']
        rb_fid = rb.get('fid')

        approaches = []
        v4_slips_for_rb = []
        handled_rb_ends = set()

        # 1E-0. v4.0 Alignment-Driven Single & Dual Roundabout Slips (including special case: footpath onto road)
        for sl in v4_rb_slips:
            if not (sl['corridor_type'] == rb_ctype or (rb_ctype == 'road' and sl['corridor_type'] == 'footpath')):
                continue
            same_rb = (
                (rb_fid is not None and sl.get('rb_fid') == rb_fid)
                or math.hypot(sl['rb_cx'] - cx, sl['rb_cy'] - cy) <= max(6.0, r_out * 0.5)
            )
            if not same_rb:
                continue
            branch_c = corridor_by_id.get(sl.get('branch_id'))
            if branch_c is None and sl.get('branch_fid') in corridor_by_fid:
                branch_c = corridor_by_fid[sl['branch_fid']][0]
            b_pts = branch_c['pts'] if branch_c is not None else sl.get('branch_pts')
            if not b_pts or len(b_pts) < 2:
                continue
            bw = branch_c['width_m'] if branch_c is not None else sl['branch_width_m']
            bgap = branch_c['sample_gap_m'] if branch_c is not None else sl['branch_sample_gap_m']
            b_end = sl['branch_end']
            if sl['mode'] == 'dual_roundabout_slip':
                sol = solve_roundabout_dual_slip(
                    cx=cx,
                    cy=cy,
                    outer_radius_m=r_out,
                    branch_pts=b_pts,
                    branch_width_m=bw,
                    branch_end=b_end,
                    slip_width_m=sl['slip_width_m'],
                    slip_width_right_m=sl.get('slip_width_right_m', sl['slip_width_m']),
                    landing_angle_left_rad=sl.get('landing_angle_left_rad'),
                    landing_angle_right_rad=sl.get('landing_angle_right_rad'),
                    fillet_left_m=sl['fillet_left_m'],
                    fillet_right_m=sl['fillet_right_m'],
                    branch_sample_gap_m=bgap,
                    inner_radius_m=r_in,
                )
            else:
                sol = solve_roundabout_single_slip(
                    cx=cx,
                    cy=cy,
                    outer_radius_m=r_out,
                    branch_pts=b_pts,
                    branch_width_m=bw,
                    branch_end=b_end,
                    landing_angle_rad=sl.get('landing_angle_rad'),
                    fillet_left_m=sl['fillet_left_m'],
                    fillet_right_m=sl['fillet_right_m'],
                    branch_sample_gap_m=bgap,
                    slip_width_m=sl['slip_width_m'],
                    inner_radius_m=r_in,
                )
            if not sol or not sol.get('polygon_ring'):
                continue
            bx_c, by_c = sol['branch_seam_pt']
            if branch_c is not None:
                handled_rb_ends.add((branch_c['id'], b_end))
                req_clip = max(0.0, float(sol['branch_clip_dist']))
                if req_clip < branch_c['total_len'] - 0.5:
                    if b_end == 'start':
                        branch_c['clip_start'] = max(branch_c['clip_start'], req_clip)
                    else:
                        branch_c['clip_end'] = max(branch_c['clip_end'], req_clip)
                z_branch_clip = _sample_rule_z(branch_c['z_rule'], branch_c['fixed_z'], bx_c, by_c)
            else:
                z_rule_s = 'dtm' if sl['z_rule'] == 'blend' else sl['z_rule']
                z_branch_clip = _sample_rule_z(z_rule_s, sl['fixed_z'], bx_c, by_c)

            v4_slips_for_rb.append({
                'spec': sl,
                'sol': sol,
                'z_branch_clip': z_branch_clip,
            })
            solved_v4_rb_slips += 1

        # 1E-i. Attach legacy explicitly authored curved Roundabout Arms (radial OR eccentric split lanes; incl. footpath onto road)
        for arm in authored_rb_arms:
            if not (arm['corridor_type'] == rb_ctype or (rb_ctype == 'road' and arm['corridor_type'] == 'footpath')):
                continue
            same_rb = (
                (rb_fid is not None and arm.get('rb_fid') == rb_fid)
                or math.hypot(arm['rb_cx'] - cx, arm['rb_cy'] - cy) <= max(6.0, r_out * 0.5)
            )
            if not same_rb:
                continue
            app = build_roundabout_arm_apron(
                cx=cx,
                cy=cy,
                outer_radius_m=r_out,
                anchor_x=arm['anchor_x'],
                anchor_y=arm['anchor_y'],
                branch_out_tx=arm['branch_out_tx'],
                branch_out_ty=arm['branch_out_ty'],
                branch_width_m=arm['branch_width_m'],
                fillet_left_m=arm['fillet_left_m'],
                fillet_right_m=arm['fillet_right_m'],
                stem_length_m=arm['stem_length_m'],
                arc_segments=arm['arc_segments'],
            )
            if not app:
                continue
            cap_cx, cap_cy = app['cap_center']
            branch_c = corridor_by_id.get(arm.get('target_corridor_id'))
            branch_end = arm.get('target_end')
            if branch_c is None:
                best_d = float('inf')
                for c in corridor_recs:
                    if c['corridor_type'] != arm['corridor_type']:
                        continue
                    for we in ('start', 'end'):
                        ep = c['pts'][0] if we == 'start' else c['pts'][-1]
                        d_ep = math.hypot(ep[0] - cap_cx, ep[1] - cap_cy)
                        if d_ep < max(8.0, arm['branch_width_m'] * 1.1) and d_ep < best_d:
                            best_d = d_ep
                            branch_c = c
                            branch_end = we
            if branch_c is not None and branch_end in ('start', 'end'):
                handled_rb_ends.add((branch_c['id'], branch_end))
                p_cap = project_point_onto_polyline(branch_c['pts'], cap_cx, cap_cy)
                tot_b = branch_c['total_len']
                if p_cap['dist'] <= max(5.0, arm['branch_width_m']):
                    if branch_end == 'start':
                        req_clip = max(0.0, p_cap['station'])
                        if req_clip < tot_b - 0.5:
                            branch_c['clip_start'] = max(branch_c['clip_start'], req_clip)
                    else:
                        req_clip = max(0.0, tot_b - p_cap['station'])
                        if req_clip < tot_b - 0.5:
                            branch_c['clip_end'] = max(branch_c['clip_end'], req_clip)
                z_branch_clip = _sample_rule_z(branch_c['z_rule'], branch_c['fixed_z'], cap_cx, cap_cy)
            else:
                z_arm_rule = 'dtm' if arm['z_rule'] == 'blend' else arm['z_rule']
                z_branch_clip = _sample_rule_z(z_arm_rule, arm['fixed_z'], cap_cx, cap_cy)
            approaches.append({
                'app': app,
                'ang_right': _norm_angle(app['ang_right']),
                'ang_left': _norm_angle(app['ang_left']),
                'z_branch_clip': z_branch_clip,
                'z_rule': arm['z_rule'],
                'fixed_z': arm['fixed_z'],
                'corridor_type': arm['corridor_type'],
                'zone_code': arm['zone_code'],
            })
            solved_rb_arms += 1

        # 1E-ii. Auto-fillet remaining unauthored same-type (or footpath-onto-road) corridors touching the roundabout ring
        for c in corridor_recs:
            if not (c['corridor_type'] == rb_ctype or (rb_ctype == 'road' and c['corridor_type'] == 'footpath')):
                continue
            snap_r = r_out + max(6.0, float(junction_snap_multiplier) * (w_ring + c['width_m']))
            pts = c['pts']
            tot = c['total_len']
            for which_end in ('start', 'end'):
                if (c['id'], which_end) in handled_rb_ends:
                    continue
                ep = pts[0] if which_end == 'start' else pts[-1]
                d_ep = math.hypot(ep[0] - cx, ep[1] - cy)
                if d_ep > snap_r:
                    continue
                probe_s = min(tot, max(2.0, r_out * 1.15))
                if which_end == 'start':
                    px, py, _tx, _ty = polyline_point_and_tangent_at_station(pts, probe_s)
                else:
                    px, py, _tx, _ty = polyline_point_and_tangent_at_station(pts, max(0.0, tot - probe_s))
                dx, dy = px - cx, py - cy
                dl = math.hypot(dx, dy)
                if dl < 1e-6:
                    continue
                btx, bty = dx / dl, dy / dl
                app = build_roundabout_approach_fillets(
                    cx=cx,
                    cy=cy,
                    outer_radius_m=r_out,
                    branch_out_tx=btx,
                    branch_out_ty=bty,
                    branch_width_m=c['width_m'],
                    fillet_radius_m=rb['fillet_radius_m'],
                    arc_segments=int(default_fillet_segments),
                )
                if not app:
                    continue
                clip_r = float(app['clip_radius'])
                proj_c = project_point_onto_polyline(pts, cx, cy)
                if which_end == 'start':
                    req_clip = max(0.0, proj_c['station'] + clip_r)
                    if req_clip < tot - 1.0:
                        c['clip_start'] = max(c['clip_start'], req_clip)
                        bx_c, by_c, _, _ = polyline_point_and_tangent_at_station(pts, c['clip_start'])
                    else:
                        continue
                else:
                    req_clip = max(0.0, (tot - proj_c['station']) + clip_r)
                    if req_clip < tot - 1.0:
                        c['clip_end'] = max(c['clip_end'], req_clip)
                        bx_c, by_c, _, _ = polyline_point_and_tangent_at_station(pts, max(0.0, tot - c['clip_end']))
                    else:
                        continue
                z_branch_clip = _sample_rule_z(c['z_rule'], c['fixed_z'], bx_c, by_c)
                approaches.append({
                    'app': app,
                    'ang_right': _norm_angle(app['ang_right']),
                    'ang_left': _norm_angle(app['ang_left']),
                    'z_branch_clip': z_branch_clip,
                    'z_rule': 'blend',
                    'fixed_z': rb['fixed_z'],
                    'corridor_type': c['corridor_type'],
                    'zone_code': c['zone_code'],
                })

        # Unified list of open outer-ring mouth arcs (CCW start -> end)
        all_open_mouths = []
        for item in v4_slips_for_rb:
            for (ma, mb) in item['sol'].get('open_mouths') or []:
                all_open_mouths.append((_norm_angle(ma), _norm_angle(mb)))
        for ap in approaches:
            all_open_mouths.append((ap['ang_right'], ap['ang_left']))

        # Build sorted annular ring angles (regular N + all slip/approach contact angles, skipping inside mouths)
        raw_angles = []
        for k in range(n_seg):
            ang = _norm_angle((2.0 * math.pi * k) / float(n_seg))
            if any(_angle_in_ccw_arc(ang, ma, mb) for (ma, mb) in all_open_mouths):
                continue
            raw_angles.append(ang)
        for item in v4_slips_for_rb:
            sol = item['sol']
            if sol['mode'] == 'dual_roundabout_slip':
                for key_a in ('ang_l_kerb', 'ang_l_ctr', 'ang_l_in', 'ang_r_kerb', 'ang_r_ctr', 'ang_r_in'):
                    raw_angles.append(_norm_angle(sol[key_a]))
            else:
                for key_a in ('ang_right', 'ang_center', 'ang_left'):
                    raw_angles.append(_norm_angle(sol[key_a]))
        for ap in approaches:
            raw_angles.append(ap['ang_right'])
            raw_angles.append(ap['ang_left'])
        raw_angles.sort()

        ring_angles = []
        for a in raw_angles:
            if not ring_angles or abs(a - ring_angles[-1]) > 2e-3:
                ring_angles.append(a)
        if len(ring_angles) >= 2 and (2.0 * math.pi - ring_angles[-1] + ring_angles[0]) < 2e-3:
            ring_angles.pop()

        # Sample mid-ring elevation & apply 3-tap circular smoothing for a flat cross-section deck
        m_ang = len(ring_angles)
        if m_ang >= 6:
            z_rule_rb = 'dtm' if rb['z_rule'] == 'blend' else rb['z_rule']
            raw_z = [
                _sample_rule_z(z_rule_rb, rb['fixed_z'], cx + r_mid * math.cos(a), cy + r_mid * math.sin(a))
                for a in ring_angles
            ]
            if z_rule_rb == 'fixed_z':
                ring_z = raw_z
            else:
                ring_z = [
                    0.25 * raw_z[(i - 1) % m_ang] + 0.50 * raw_z[i] + 0.25 * raw_z[(i + 1) % m_ang]
                    for i in range(m_ang)
                ]

            inner_ids = []
            outer_ids = []
            for i, a in enumerate(ring_angles):
                ca, sa = math.cos(a), math.sin(a)
                zi = ring_z[i]
                iid = _add_vertex(cx + r_in * ca, cy + r_in * sa, zi, priority=True)
                oid = _add_vertex(cx + r_out * ca, cy + r_out * sa, zi, priority=True)
                inner_ids.append(iid)
                outer_ids.append(oid)

            outer_seg_open = []
            for i in range(m_ang):
                j = (i + 1) % m_ang
                if inner_ids[i] != inner_ids[j]:
                    constraints.append((inner_ids[i], inner_ids[j]))
                if inner_ids[i] != outer_ids[i]:
                    constraints.append((inner_ids[i], outer_ids[i]))
                a0 = ring_angles[i]
                a1 = ring_angles[j]
                span = (a1 - a0) % (2.0 * math.pi)
                mid_a = _norm_angle(a0 + 0.5 * span)
                in_mouth = any(_angle_in_ccw_arc(mid_a, ma, mb, eps=1e-4) for (ma, mb) in all_open_mouths)
                outer_seg_open.append(in_mouth)
                if not in_mouth and outer_ids[i] != outer_ids[j]:
                    constraints.append((outer_ids[i], outer_ids[j]))

            # 3D Breaklines for Roundabout inner kerb (closed) & outer kerb non-mouth arcs
            _add_breakline_vids(
                inner_ids,
                'ISLAND_KERB',
                rb_ctype,
                'island_kerb',
                closed=True,
            )
            rb_edge_layer = f'ROUNDABOUT_{rb_ctype.upper()}_EDGE'
            if not any(outer_seg_open):
                _add_breakline_vids(
                    outer_ids,
                    rb_edge_layer,
                    rb_ctype,
                    'outer_edge',
                    closed=True,
                )
            else:
                cur_chain = []
                for i in range(m_ang):
                    j = (i + 1) % m_ang
                    if not outer_seg_open[i]:
                        if not cur_chain:
                            cur_chain.append(outer_ids[i])
                        cur_chain.append(outer_ids[j])
                    else:
                        if len(cur_chain) >= 2:
                            _add_breakline_vids(cur_chain, rb_edge_layer, rb_ctype, 'outer_edge', closed=False)
                        cur_chain = []
                if len(cur_chain) >= 2:
                    _add_breakline_vids(cur_chain, rb_edge_layer, rb_ctype, 'outer_edge', closed=False)

            def _ring_z_at(target_ang: float) -> float:
                best_idx = 0
                best_diff = 99.0
                for idx_a, ang_a in enumerate(ring_angles):
                    d_a = abs(((ang_a - target_ang + math.pi) % (2.0 * math.pi)) - math.pi)
                    if d_a < best_diff:
                        best_diff = d_a
                        best_idx = idx_a
                return ring_z[best_idx]

            # Emit v4.0 Alignment-Driven Single & Dual Roundabout Slips (CL-driven Z married to ring rim & branch CL)
            for item in v4_slips_for_rb:
                sl = item['spec']
                sol = item['sol']
                zb = item['z_branch_clip']
                s_zr = sl['z_rule']
                s_fz = sl['fixed_z']
                sl_ctype = sl.get('corridor_type', rb_ctype)
                sl_zone = sl.get('zone_code', rb_zone)
                s_edge_lyr = f'JUNCTION_{sl_ctype.upper()}_EDGE'
                s_ctr_lyr = f'JUNCTION_{sl_ctype.upper()}_CENTER'

                def _build_cl_raw_profile(cl_pts_2d, cl_u_list):
                    if s_zr not in ('dtm', 'dsm') or not cl_pts_2d:
                        return None, None
                    raw_zs = [_sample_rule_z(s_zr, s_fz, cp[0], cp[1]) for cp in cl_pts_2d]
                    us = [
                        float(cl_u_list[i]) if (cl_u_list and i < len(cl_u_list)) else (float(i) / float(max(1, len(cl_pts_2d) - 1)))
                        for i in range(len(cl_pts_2d))
                    ]
                    return us, raw_zs

                def _interp_u_val(u_arr, z_arr, u_val):
                    if not u_arr or not z_arr:
                        return 0.0
                    if u_val <= u_arr[0]:
                        return z_arr[0]
                    if u_val >= u_arr[-1]:
                        return z_arr[-1]
                    for idx_u in range(len(u_arr) - 1):
                        if u_val <= u_arr[idx_u + 1] + 1e-9:
                            du = u_arr[idx_u + 1] - u_arr[idx_u]
                            f = max(0.0, min(1.0, (u_val - u_arr[idx_u]) / du)) if du > 1e-9 else 0.0
                            return z_arr[idx_u] + (z_arr[idx_u + 1] - z_arr[idx_u]) * f
                    return z_arr[-1]

                def _z_sl(z0: float, z1: float, u_val: float, cl_prof=None) -> float:
                    if s_zr == 'fixed_z':
                        return s_fz
                    h = hermite_smooth(u_val)
                    if s_zr in ('dtm', 'dsm') and cl_prof is not None and cl_prof[0]:
                        u_arr, z_arr = cl_prof
                        zc_u = _interp_u_val(u_arr, z_arr, u_val)
                        return zc_u + (z0 - z_arr[0]) * (1.0 - h) + (z1 - z_arr[-1]) * h
                    return z0 + (z1 - z0) * h

                def _emit_chain(pts_2d, u_list, z0, z1, override_last_z=None, cl_prof=None):
                    ids = []
                    xyz = []
                    n_c = len(pts_2d)
                    for k, (px, py) in enumerate(pts_2d):
                        uk = float(u_list[k]) if k < len(u_list) else (float(k) / float(max(1, n_c - 1)))
                        zk = override_last_z if (override_last_z is not None and k == n_c - 1) else _z_sl(z0, z1, uk, cl_prof=cl_prof)
                        vid = _add_vertex(px, py, zk, priority=True)
                        ids.append(vid)
                        xyz.append((vx[vid], vy[vid], vz[vid]))
                    for k in range(len(ids) - 1):
                        if ids[k] != ids[k + 1]:
                            constraints.append((ids[k], ids[k + 1]))
                    return ids, xyz

                if sol['mode'] == 'roundabout_slip':
                    zl0 = _ring_z_at(sol['ang_left'])
                    zc0 = _ring_z_at(sol['ang_center'])
                    zr0 = _ring_z_at(sol['ang_right'])
                    u_p = sol['u_params']
                    cl_prof_s = _build_cl_raw_profile(sol['center_pts'], u_p)
                    l_ids, l_xyz = _emit_chain(sol['lhs_pts'], u_p, zl0, zb, cl_prof=cl_prof_s)
                    c_ids, c_xyz = _emit_chain(sol['center_pts'], u_p, zc0, zb, cl_prof=cl_prof_s)
                    r_ids, r_xyz = _emit_chain(sol['rhs_pts'], u_p, zr0, zb, cl_prof=cl_prof_s)
                    n_sync = min(len(l_ids), len(c_ids), len(r_ids))
                    for k in range(n_sync):
                        if l_ids[k] != c_ids[k]:
                            constraints.append((l_ids[k], c_ids[k]))
                        if c_ids[k] != r_ids[k]:
                            constraints.append((c_ids[k], r_ids[k]))
                    _add_breakline_vids(l_ids, s_edge_lyr, sl_ctype, 'outer_edge', closed=False)
                    _add_breakline_vids(r_ids, s_edge_lyr, sl_ctype, 'outer_edge', closed=False)
                    _add_breakline_vids(c_ids, s_ctr_lyr, sl_ctype, 'centerline', closed=False)
                    if l_ids and c_ids and r_ids:
                        _add_breakline_vids([l_ids[-1], c_ids[-1], r_ids[-1]], s_edge_lyr, sl_ctype, 'cap', closed=False)
                    ring_p = sol.get('polygon_ring') or []
                    if len(ring_p) >= 4:
                        ext_p = list(ring_p[:-1])
                        pxs = [p[0] for p in ext_p]
                        pys = [p[1] for p in ext_p]
                        apron_records.append({
                            'exterior': ext_p,
                            'holes': [],
                            'bbox': (min(pxs), max(pxs), min(pys), max(pys)),
                            'zone': sl_zone,
                        })
                else:
                    # Dedicated Dual Roundabout Slip: 2 aligned outer edges + trimmed inner edges meeting at nose + splitter island hole
                    z_lo0 = _ring_z_at(sol['ang_l_kerb'])
                    z_lc0 = _ring_z_at(sol['ang_l_ctr'])
                    z_li0 = _ring_z_at(sol['ang_l_in'])
                    z_ro0 = _ring_z_at(sol['ang_r_kerb'])
                    z_rc0 = _ring_z_at(sol['ang_r_ctr'])
                    z_ri0 = _ring_z_at(sol['ang_r_in'])

                    cl_prof_l = _build_cl_raw_profile(sol['l_ctr_pts'], sol['l_ctr_u'])
                    cl_prof_r = _build_cl_raw_profile(sol['r_ctr_pts'], sol['r_ctr_u'])
                    lo_ids, lo_xyz = _emit_chain(sol['l_out_pts'], sol['u_l'], z_lo0, zb, cl_prof=cl_prof_l)
                    ro_ids, ro_xyz = _emit_chain(sol['r_out_pts'], sol['u_r'], z_ro0, zb, cl_prof=cl_prof_r)
                    lc_ids, lc_xyz = _emit_chain(sol['l_ctr_pts'], sol['l_ctr_u'], z_lc0, zb, cl_prof=cl_prof_l)
                    rc_ids, rc_xyz = _emit_chain(sol['r_ctr_pts'], sol['r_ctr_u'], z_rc0, zb, cl_prof=cl_prof_r)

                    _add_breakline_vids(lo_ids, s_edge_lyr, sl_ctype, 'outer_edge', closed=False)
                    _add_breakline_vids(ro_ids, s_edge_lyr, sl_ctype, 'outer_edge', closed=False)
                    _add_breakline_vids(lc_ids, s_ctr_lyr, sl_ctype, 'centerline', closed=False)
                    _add_breakline_vids(rc_ids, s_ctr_lyr, sl_ctype, 'centerline', closed=False)

                    hole_rings_rec = []
                    throat_ids = []
                    if sol.get('has_island') and sol.get('nose_pt') is not None:
                        nx_p, ny_p = sol['nose_pt']
                        z_nose = 0.5 * (
                            _z_sl(z_li0, zb, float(sol['u_nose_l']), cl_prof=cl_prof_l)
                            + _z_sl(z_ri0, zb, float(sol['u_nose_r']), cl_prof=cl_prof_r)
                        )
                        li_ids, li_xyz = _emit_chain(sol['l_in_pts'], sol['l_in_u'], z_li0, zb, override_last_z=z_nose, cl_prof=cl_prof_l)
                        ri_ids, ri_xyz = _emit_chain(sol['r_in_pts'], sol['r_in_u'], z_ri0, zb, override_last_z=z_nose, cl_prof=cl_prof_r)

                        # Cross-rungs across each individual slip lane (strictly outside overlap zone)
                        for k in range(min(len(lo_ids), len(lc_ids), len(li_ids))):
                            if lo_ids[k] != lc_ids[k]:
                                constraints.append((lo_ids[k], lc_ids[k]))
                            if lc_ids[k] != li_ids[k]:
                                constraints.append((lc_ids[k], li_ids[k]))
                        for k in range(min(len(ro_ids), len(rc_ids), len(ri_ids))):
                            if ro_ids[k] != rc_ids[k]:
                                constraints.append((ro_ids[k], rc_ids[k]))
                            if rc_ids[k] != ri_ids[k]:
                                constraints.append((rc_ids[k], ri_ids[k]))

                        # Merge throat alignment from nose_pt -> branch_seam_pt
                        th_pts = sol.get('throat_pts') or []
                        th_u = sol.get('throat_u') or []
                        if len(th_pts) >= 2:
                            throat_ids = []
                            th_xyz = []
                            for k, (px, py) in enumerate(th_pts):
                                if k == 0:
                                    zk = z_nose
                                elif k == len(th_pts) - 1:
                                    zk = zb
                                else:
                                    t_frac = float(k) / float(len(th_pts) - 1)
                                    zk = z_nose + (zb - z_nose) * hermite_smooth(t_frac)
                                vid = _add_vertex(px, py, zk, priority=True)
                                throat_ids.append(vid)
                                th_xyz.append((vx[vid], vy[vid], vz[vid]))
                            for k in range(len(throat_ids) - 1):
                                if throat_ids[k] != throat_ids[k + 1]:
                                    constraints.append((throat_ids[k], throat_ids[k + 1]))
                            _add_breakline_vids(throat_ids, s_ctr_lyr, sl_ctype, 'centerline', closed=False)

                        # Closed splitter-island kerb breakline & polygon hole (retains DTM/DSM island terrain!)
                        isl_arc = sol.get('island_arc') or []
                        isl_arc_xyz = []
                        for (ax_p, ay_p) in isl_arc:
                            ang_p = _norm_angle(math.atan2(ay_p - cy, ax_p - cx))
                            isl_arc_xyz.append((ax_p, ay_p, _ring_z_at(ang_p)))
                        isl_loop_xyz = list(reversed(li_xyz)) + list(isl_arc_xyz[1:]) + list(ri_xyz[1:-1])
                        if len(isl_loop_xyz) >= 3:
                            _add_breakline(isl_loop_xyz, 'ISLAND_KERB', sl_ctype, 'island_kerb', closed=True)
                        isl_ring = sol.get('island_ring') or []
                        if len(isl_ring) >= 4:
                            hole_rings_rec.append(list(isl_ring[:-1]))

                    # Branch seam cap connecting branch LHS -> throat/center -> branch RHS
                    if lo_ids and ro_ids:
                        mid_b = throat_ids[-1] if throat_ids else _add_vertex(sol['branch_seam_pt'][0], sol['branch_seam_pt'][1], zb, priority=True)
                        if lo_ids[-1] != mid_b:
                            constraints.append((lo_ids[-1], mid_b))
                        if mid_b != ro_ids[-1]:
                            constraints.append((mid_b, ro_ids[-1]))
                        _add_breakline_vids(
                            [lo_ids[-1], mid_b, ro_ids[-1]],
                            s_edge_lyr,
                            sl_ctype,
                            'cap',
                            closed=False,
                        )

                    ring_p = sol.get('polygon_ring') or []
                    if len(ring_p) >= 4:
                        ext_p = list(ring_p[:-1])
                        pxs = [p[0] for p in ext_p]
                        pys = [p[1] for p in ext_p]
                        apron_records.append({
                            'exterior': ext_p,
                            'holes': hole_rings_rec,
                            'bbox': (min(pxs), max(pxs), min(pys), max(pys)),
                            'zone': sl_zone,
                            'island_surface': sl.get('island_surface', rb['island_surface']),
                        })

            # Emit Hermite Z-blended legacy/auto approach bellmouth fillets (marrying ring rim Z to branch CL Z)
            for ap in approaches:
                app = ap['app']
                zl0 = _ring_z_at(ap['ang_left'])
                zr0 = _ring_z_at(ap['ang_right'])
                zb = ap['z_branch_clip']
                ap_zr = ap.get('z_rule', 'blend')
                ap_fz = ap.get('fixed_z', rb['fixed_z'])
                arc_l = app['arc_left']
                arc_r = app['arc_right']
                lid_seq = []
                rid_seq = []
                nl = max(1, len(arc_l) - 1)
                for k, (px, py) in enumerate(arc_l):
                    if ap_zr == 'fixed_z':
                        zk = ap_fz
                    else:
                        u = float(k) / float(nl)
                        zk = zl0 + (zb - zl0) * hermite_smooth(u)
                    lid_seq.append(_add_vertex(px, py, zk, priority=True))
                nr = max(1, len(arc_r) - 1)
                for k, (px, py) in enumerate(arc_r):
                    if ap_zr == 'fixed_z':
                        zk = ap_fz
                    else:
                        u = float(k) / float(nr)
                        zk = zr0 + (zb - zr0) * hermite_smooth(u)
                    rid_seq.append(_add_vertex(px, py, zk, priority=True))
                for k in range(len(lid_seq) - 1):
                    if lid_seq[k] != lid_seq[k + 1]:
                        constraints.append((lid_seq[k], lid_seq[k + 1]))
                for k in range(len(rid_seq) - 1):
                    if rid_seq[k] != rid_seq[k + 1]:
                        constraints.append((rid_seq[k], rid_seq[k + 1]))
                if lid_seq and rid_seq and lid_seq[-1] != rid_seq[-1]:
                    constraints.append((lid_seq[-1], rid_seq[-1]))
                ap_ctype = ap.get('corridor_type', rb_ctype)
                ap_zone = ap.get('zone_code', rb_zone)
                j_e_lyr = f'JUNCTION_{ap_ctype.upper()}_EDGE'
                _add_breakline_vids(lid_seq, j_e_lyr, ap_ctype, 'outer_edge', closed=False)
                _add_breakline_vids(rid_seq, j_e_lyr, ap_ctype, 'outer_edge', closed=False)
                if lid_seq and rid_seq:
                    _add_breakline_vids([lid_seq[-1], rid_seq[-1]], j_e_lyr, ap_ctype, 'cap', closed=False)
                ring_p = app.get('polygon_ring') or []
                if len(ring_p) >= 4:
                    ext_p = list(ring_p[:-1])
                    pxs = [p[0] for p in ext_p]
                    pys = [p[1] for p in ext_p]
                    apron_records.append({
                        'exterior': ext_p,
                        'holes': [],
                        'bbox': (min(pxs), max(pxs), min(pys), max(pys)),
                        'zone': ap_zone,
                    })

            roundabout_records.append({
                'cx': cx,
                'cy': cy,
                'r_in': r_in,
                'r_out': r_out,
                'island_surface': rb['island_surface'],
                'zone': rb_zone,
            })

    # 1F. Solve Tapered Connectors & Corridor Bends first so Pair Junctions & Laybys can chain across multi-element edges
    pending_v4_taper_connectors = []
    mesh_link_records = []
    mesh_link_by_id = {}
    mesh_link_by_fid = {}

    for tc in v4_taper_connectors:
        corr_a = corridor_by_id.get(tc.get('host_id'))
        if corr_a is None and tc.get('host_fid') in corridor_by_fid:
            corr_a = corridor_by_fid[tc['host_fid']][0]
        corr_b = corridor_by_id.get(tc.get('branch_id'))
        if corr_b is None and tc.get('branch_fid') in corridor_by_fid:
            corr_b = corridor_by_fid[tc['branch_fid']][0]
        a_pts = corr_a['pts'] if corr_a is not None else tc.get('host_pts')
        b_pts = corr_b['pts'] if corr_b is not None else tc.get('branch_pts')
        if not a_pts or len(a_pts) < 2 or not b_pts or len(b_pts) < 2:
            continue
        wa = corr_a['width_m'] if corr_a is not None else tc['host_width_m']
        wb = corr_b['width_m'] if corr_b is not None else tc['branch_width_m']
        agap = corr_a['sample_gap_m'] if corr_a is not None else tc['host_sample_gap_m']
        bgap = corr_b['sample_gap_m'] if corr_b is not None else tc['branch_sample_gap_m']
        sol = solve_tapered_connector(
            pts_a=a_pts,
            width_a_m=wa,
            end_a=tc['host_end'],
            pts_b=b_pts,
            width_b_m=wb,
            end_b=tc['branch_end'],
            sample_gap_a_m=agap,
            sample_gap_b_m=bgap,
        )
        if not sol or not sol.get('polygon_ring'):
            continue
        ptc_entry = {
            'tc': tc,
            'sol': sol,
            'corr_a': corr_a,
            'corr_b': corr_b,
            'side_openings': [],
            'lhs_extra_s': [],
            'rhs_extra_s': [],
        }
        pending_v4_taper_connectors.append(ptc_entry)
        c_pts = list(sol.get('center_pts') or [])
        l_pts = list(sol.get('lhs_pts') or [])
        r_pts = list(sol.get('rhs_pts') or [])
        if len(c_pts) >= 2:
            st_c = _polyline_vertex_stations(c_pts)
            tot_c = max(1e-6, st_c[-1])
            ws = (
                [max(0.5, math.hypot(lp[0] - rp[0], lp[1] - rp[1])) for lp, rp in zip(l_pts, r_pts)]
                if len(l_pts) == len(c_pts) and len(r_pts) == len(c_pts)
                else [wa + (wb - wa) * (sv / tot_c) for sv in st_c]
            )
            lk_rec = {
                'kind': 'taper',
                'id': tc['link_id'],
                'fid': tc['fid'],
                'corridor_type': tc['corridor_type'],
                'host_id': corr_a['id'] if corr_a is not None else tc.get('host_id'),
                'host_fid': corr_a['fid'] if corr_a is not None else tc.get('host_fid'),
                'host_end': tc['host_end'],
                'branch_id': corr_b['id'] if corr_b is not None else tc.get('branch_id'),
                'branch_fid': corr_b['fid'] if corr_b is not None else tc.get('branch_fid'),
                'branch_end': tc['branch_end'],
                'width_a_m': wa,
                'width_b_m': wb,
                'width_m': sum(ws) / max(1, len(ws)),
                'pts': c_pts,
                'center_pts': c_pts,
                'widths': ws,
                'lhs_pts': l_pts,
                'rhs_pts': r_pts,
                'polygon_ring': list(sol.get('polygon_ring') or []),
                'pending_ref': ptc_entry,
                'z_rule': tc['z_rule'],
                'fixed_z': tc['fixed_z'],
            }
            mesh_link_records.append(lk_rec)
            mesh_link_by_id[lk_rec['id']] = lk_rec
            mesh_link_by_fid[lk_rec['fid']] = lk_rec

    pending_v4_corridor_bends = []
    for cb in v4_corridor_bends:
        corr_a = corridor_by_id.get(cb.get('host_id'))
        if corr_a is None and cb.get('host_fid') in corridor_by_fid:
            corr_a = corridor_by_fid[cb['host_fid']][0]
        corr_b = corridor_by_id.get(cb.get('branch_id'))
        if corr_b is None and cb.get('branch_fid') in corridor_by_fid:
            corr_b = corridor_by_fid[cb['branch_fid']][0]
        a_pts = corr_a['pts'] if corr_a is not None else cb.get('host_pts')
        b_pts = corr_b['pts'] if corr_b is not None else cb.get('branch_pts')
        if not a_pts or len(a_pts) < 2 or not b_pts or len(b_pts) < 2:
            continue
        wa = corr_a['width_m'] if corr_a is not None else cb['host_width_m']
        wb = corr_b['width_m'] if corr_b is not None else cb['branch_width_m']
        agap = corr_a['sample_gap_m'] if corr_a is not None else cb['host_sample_gap_m']
        bgap = corr_b['sample_gap_m'] if corr_b is not None else cb['branch_sample_gap_m']
        sol = solve_corridor_bend(
            pts_a=a_pts,
            width_a_m=wa,
            end_a=cb['host_end'],
            pts_b=b_pts,
            width_b_m=wb,
            end_b=cb['branch_end'],
            fillet_radius_m=cb['fillet_radius_m'],
            bend_segments=cb['bend_segments'],
            lead_tangent_m=cb['lead_tangent_m'],
            trail_tangent_m=cb['trail_tangent_m'],
            sample_gap_a_m=agap,
            sample_gap_b_m=bgap,
        )
        if not sol or not sol.get('polygon_ring'):
            continue
        if corr_a is not None:
            hc = max(0.0, float(sol.get('host_clip_dist', 0.0)))
            if hc > 1e-3 and hc < corr_a['total_len'] - 0.5:
                if cb['host_end'] == 'start':
                    corr_a['clip_start'] = max(corr_a['clip_start'], hc)
                else:
                    corr_a['clip_end'] = max(corr_a['clip_end'], hc)
        if corr_b is not None:
            bc = max(0.0, float(sol.get('branch_clip_dist', 0.0)))
            if bc > 1e-3 and bc < corr_b['total_len'] - 0.5:
                if cb['branch_end'] == 'start':
                    corr_b['clip_start'] = max(corr_b['clip_start'], bc)
                else:
                    corr_b['clip_end'] = max(corr_b['clip_end'], bc)
        pcb_entry = {
            'cb': cb,
            'sol': sol,
            'corr_a': corr_a,
            'corr_b': corr_b,
            'side_openings': [],
            'lhs_extra_s': [],
            'rhs_extra_s': [],
        }
        pending_v4_corridor_bends.append(pcb_entry)
        c_pts = list(sol.get('center_pts') or [])
        l_pts = list(sol.get('lhs_pts') or [])
        r_pts = list(sol.get('rhs_pts') or [])
        ws = list(sol.get('widths') or [])
        if len(c_pts) >= 2:
            if len(ws) != len(c_pts):
                st_c = _polyline_vertex_stations(c_pts)
                tot_c = max(1e-6, st_c[-1])
                ws = [wa + (wb - wa) * (sv / tot_c) for sv in st_c]
            lk_rec = {
                'kind': 'bend',
                'id': cb['link_id'],
                'fid': cb['fid'],
                'corridor_type': cb['corridor_type'],
                'host_id': corr_a['id'] if corr_a is not None else cb.get('host_id'),
                'host_fid': corr_a['fid'] if corr_a is not None else cb.get('host_fid'),
                'host_end': cb['host_end'],
                'branch_id': corr_b['id'] if corr_b is not None else cb.get('branch_id'),
                'branch_fid': corr_b['fid'] if corr_b is not None else cb.get('branch_fid'),
                'branch_end': cb['branch_end'],
                'width_a_m': wa,
                'width_b_m': wb,
                'width_m': sum(ws) / max(1, len(ws)),
                'pts': c_pts,
                'center_pts': c_pts,
                'widths': ws,
                'lhs_pts': l_pts,
                'rhs_pts': r_pts,
                'polygon_ring': list(sol.get('polygon_ring') or []),
                'pending_ref': pcb_entry,
                'z_rule': cb['z_rule'],
                'fixed_z': cb['fixed_z'],
            }
            mesh_link_records.append(lk_rec)
            mesh_link_by_id[lk_rec['id']] = lk_rec
            mesh_link_by_fid[lk_rec['fid']] = lk_rec

    def _register_chain_side_openings(members_list, s_lo_val, s_hi_val, side_sgn, extra_chain_stations=None):
        overlaps = map_composite_interval_to_members(members_list, s_lo_val, s_hi_val, side_sgn)
        for ov in overlaps:
            if ov['piece_kind'] == 'corridor':
                mc = corridor_by_id.get(ov['id'])
                if mc is not None:
                    mc['side_openings'].append((ov['local_lo'], ov['local_hi'], ov['side_sign']))
                    mc['extra_stations'].append(ov['local_lo'])
                    mc['extra_stations'].append(ov['local_hi'])
            else:
                ml = mesh_link_by_id.get(ov['id'])
                if ml is not None and ml.get('pending_ref') is not None:
                    ml['pending_ref']['side_openings'].append((ov['local_lo'], ov['local_hi'], ov['side_sign']))
                    ekey = 'lhs_extra_s' if float(ov['side_sign']) >= 0.0 else 'rhs_extra_s'
                    ml['pending_ref'].setdefault(ekey, []).append(ov['local_lo'])
                    ml['pending_ref'].setdefault(ekey, []).append(ov['local_hi'])
        if extra_chain_stations:
            for m in members_list:
                ms0, ms1 = float(m['s_start']), float(m['s_end'])
                orig_l = float(m['orig_len'])
                c_off = float(m.get('clip_start', 0.0))
                if m['piece_kind'] == 'corridor':
                    mc = corridor_by_id.get(m['id'])
                    if mc is None:
                        continue
                    for sv in extra_chain_stations:
                        if ms0 - 1e-3 <= sv <= ms1 + 1e-3:
                            loc = (orig_l - (sv - ms0)) if m['reversed'] else (sv - ms0)
                            mc['extra_stations'].append(c_off + max(0.0, min(orig_l, loc)))
                else:
                    ml = mesh_link_by_id.get(m['id'])
                    if ml is None or ml.get('pending_ref') is None:
                        continue
                    loc_sgn = (-side_sgn) if m.get('reversed') else side_sgn
                    ekey = 'lhs_extra_s' if float(loc_sgn) >= 0.0 else 'rhs_extra_s'
                    for sv in extra_chain_stations:
                        if ms0 - 1e-3 <= sv <= ms1 + 1e-3:
                            loc = (orig_l - (sv - ms0)) if m['reversed'] else (sv - ms0)
                            ml['pending_ref'].setdefault(ekey, []).append(max(0.0, min(orig_l, loc)))
        return overlaps

    # 1F-b/c. v4.6 Unified Topological Kerb-Boundary Solve for Laybys & Pair Corridor Junctions
    # Solves laybys and pair junctions together in dependency order so:
    #   - Pair junctions can land seamlessly across Corridors, Bends, Tapers, Laybys & existing Junctions
    #   - Laybys can wrap seamlessly around Junctions, Bends, Tapers & Corridors
    #   - Single-corridor untouched tapered laybys keep fast inline tramline emission; any layby that
    #     spans >1 element, touches a bend/taper/junction, uses square caps, OR receives a later
    #     junction landing is emitted via composite layby with split outer breaklines & exact seam welding.
    pending_composite_laybys = []
    pending_v4_pair_junctions = []
    solved_pair_junction_recs = []
    solved_pair_junc_by_id = {}
    solved_pair_junc_by_fid = {}
    solved_layby_recs = []
    solved_layby_by_id = {}
    solved_layby_by_fid = {}

    # Temporary layby coverage overlays used ONLY when building kerb graphs with include_laybys=True
    # (so two laybys on the same corridor never cut holes in each other's kerb graph while junctions
    # always see every earlier layby stitched seamlessly into the outer kerb boundary).
    lb_graph_corr_opens = {}
    lb_graph_link_opens = {}
    lb_graph_junc_lhs_opens = {}
    lb_graph_junc_rhs_opens = {}

    def _register_kerb_chain_openings(
        members_list,
        s_lo_val,
        s_hi_val,
        extra_kerb_stations=None,
        for_layby_overlay=False,
        kerb_chain=None,
    ):
        overlaps = map_kerb_interval_to_members(members_list, s_lo_val, s_hi_val)
        for ov in overlaps:
            pk = ov['piece_kind']
            if pk == 'corridor':
                if for_layby_overlay:
                    lb_graph_corr_opens.setdefault(ov['id'], []).append((ov['local_lo'], ov['local_hi'], ov['side_sign']))
                else:
                    mc = corridor_by_id.get(ov['id'])
                    if mc is not None:
                        mc['side_openings'].append((ov['local_lo'], ov['local_hi'], ov['side_sign']))
                        mc['extra_stations'].append(ov['local_lo'])
                        mc['extra_stations'].append(ov['local_hi'])
                        if kerb_chain is not None:
                            ks_lo = ov.get('kerb_s_lo')
                            ks_hi = ov.get('kerb_s_hi')
                            if ks_lo is not None:
                                ex_a, ey_a, *_ = _kerb_edge_at_station(kerb_chain, float(ks_lo))
                                mc['seam_pins'].append((float(ov['local_lo']), float(ov['side_sign']), float(ex_a), float(ey_a)))
                            if ks_hi is not None:
                                ex_b, ey_b, *_ = _kerb_edge_at_station(kerb_chain, float(ks_hi))
                                mc['seam_pins'].append((float(ov['local_hi']), float(ov['side_sign']), float(ex_b), float(ey_b)))
            elif pk in ('bend', 'taper'):
                if for_layby_overlay:
                    lb_graph_link_opens.setdefault(ov['id'], []).append((ov['local_lo'], ov['local_hi'], ov['side_sign']))
                else:
                    ml = mesh_link_by_id.get(ov['id'])
                    if ml is not None and ml.get('pending_ref') is not None:
                        ml['pending_ref']['side_openings'].append((ov['local_lo'], ov['local_hi'], ov['side_sign']))
                        ekey = 'lhs_extra_s' if float(ov['side_sign']) >= 0.0 else 'rhs_extra_s'
                        ml['pending_ref'].setdefault(ekey, []).append(float(ov['local_lo']))
                        ml['pending_ref'].setdefault(ekey, []).append(float(ov['local_hi']))
            elif pk == 'junction_lhs':
                pj = solved_pair_junc_by_id.get(ov['id']) or solved_pair_junc_by_fid.get(ov['fid'])
                if pj is not None:
                    if for_layby_overlay:
                        lb_graph_junc_lhs_opens.setdefault(pj['id'], []).append((ov['local_lo'], ov['local_hi']))
                    else:
                        pj['lhs_openings'].append((ov['local_lo'], ov['local_hi']))
                        if pj.get('pending_ref') is not None:
                            pj['pending_ref']['lhs_openings'].append((ov['local_lo'], ov['local_hi']))
                            pj['pending_ref']['lhs_extra_s'].append(ov['local_lo'])
                            pj['pending_ref']['lhs_extra_s'].append(ov['local_hi'])
            elif pk == 'junction_rhs':
                pj = solved_pair_junc_by_id.get(ov['id']) or solved_pair_junc_by_fid.get(ov['fid'])
                if pj is not None:
                    if for_layby_overlay:
                        lb_graph_junc_rhs_opens.setdefault(pj['id'], []).append((ov['local_lo'], ov['local_hi']))
                    else:
                        pj['rhs_openings'].append((ov['local_lo'], ov['local_hi']))
                        if pj.get('pending_ref') is not None:
                            pj['pending_ref']['rhs_openings'].append((ov['local_lo'], ov['local_hi']))
                            pj['pending_ref']['rhs_extra_s'].append(ov['local_lo'])
                            pj['pending_ref']['rhs_extra_s'].append(ov['local_hi'])
            elif pk == 'layby':
                lbr = solved_layby_by_id.get(ov['id']) or solved_layby_by_fid.get(ov['fid'])
                if lbr is not None and not for_layby_overlay:
                    lbr['outer_openings'].append((ov['local_lo'], ov['local_hi']))
                    lbr['outer_extra_s'].append(ov['local_lo'])
                    lbr['outer_extra_s'].append(ov['local_hi'])

        if extra_kerb_stations and not for_layby_overlay:
            for m in (members_list or []):
                ms0 = float(m['s_start'])
                ms1 = float(m['s_end'])
                pk = m.get('piece_kind', 'corridor')
                for sv in extra_kerb_stations:
                    if ms0 - 1e-3 <= sv <= ms1 + 1e-3:
                        loc_s = _map_kerb_member_station(m, float(sv))
                        if pk == 'corridor':
                            mc = corridor_by_id.get(m['id'])
                            if mc is not None:
                                mc['extra_stations'].append(float(loc_s))
                        elif pk in ('bend', 'taper'):
                            ml = mesh_link_by_id.get(m['id'])
                            if ml is not None and ml.get('pending_ref') is not None:
                                ekey = 'lhs_extra_s' if float(m.get('side_sign', 1.0)) >= 0.0 else 'rhs_extra_s'
                                ml['pending_ref'].setdefault(ekey, []).append(float(loc_s))
                        elif pk == 'junction_lhs':
                            pj = solved_pair_junc_by_id.get(m['id']) or solved_pair_junc_by_fid.get(m.get('fid'))
                            if pj is not None and pj.get('pending_ref') is not None:
                                pj['pending_ref']['lhs_extra_s'].append(float(loc_s))
                        elif pk == 'junction_rhs':
                            pj = solved_pair_junc_by_id.get(m['id']) or solved_pair_junc_by_fid.get(m.get('fid'))
                            if pj is not None and pj.get('pending_ref') is not None:
                                pj['pending_ref']['rhs_extra_s'].append(float(loc_s))
                        elif pk == 'layby':
                            lbr = solved_layby_by_id.get(m['id']) or solved_layby_by_fid.get(m.get('fid'))
                            if lbr is not None:
                                lbr['outer_extra_s'].append(float(loc_s))
        return overlaps

    def _kerb_graph_inputs_with_laybys():
        c_views = []
        for c in corridor_recs:
            ex = lb_graph_corr_opens.get(c['id'])
            if ex:
                cv = dict(c)
                cv['side_openings'] = list(c.get('side_openings') or []) + list(ex)
                c_views.append(cv)
            else:
                c_views.append(c)
        l_views = []
        for lk in mesh_link_records:
            ex = lb_graph_link_opens.get(lk['id'])
            if ex:
                lv = dict(lk)
                lv['side_openings'] = list(lk.get('side_openings') or []) + list(ex)
                l_views.append(lv)
            else:
                l_views.append(lk)
        j_views = []
        for pj in solved_pair_junction_recs:
            ex_l = lb_graph_junc_lhs_opens.get(pj['id'])
            ex_r = lb_graph_junc_rhs_opens.get(pj['id'])
            if ex_l or ex_r:
                jv = dict(pj)
                jv['lhs_openings'] = list(pj.get('lhs_openings') or []) + list(ex_l or [])
                jv['rhs_openings'] = list(pj.get('rhs_openings') or []) + list(ex_r or [])
                j_views.append(jv)
            else:
                j_views.append(pj)
        return c_views, l_views, j_views

    def _select_kerb_chain_for_layby_spec(k_chains, ref_a, ref_b, ref_side, c_type_val):
        if not k_chains:
            return None
        if ref_a is not None and ref_b is not None:
            best_ch = None
            best_sc = float('inf')
            for ch in k_chains:
                if c_type_val and ch.get('corridor_type') and ch['corridor_type'] != c_type_val:
                    continue
                ep = ch.get('edge_pts') or []
                if len(ep) < 2:
                    continue
                pa = project_point_onto_polyline(ep, float(ref_a[0]), float(ref_a[1]))
                pb = project_point_onto_polyline(ep, float(ref_b[0]), float(ref_b[1]))
                sc = 0.5 * (float(pa['dist']) + float(pb['dist']))
                if ref_side is not None:
                    ps = project_point_onto_polyline(ep, float(ref_side[0]), float(ref_side[1]))
                    out_nx, out_ny = -ps['ty'], ps['tx']
                    sd = (float(ref_side[0]) - ps['foot_x']) * out_nx + (float(ref_side[1]) - ps['foot_y']) * out_ny
                    if sd < -0.15:
                        sc += 25.0 + abs(sd)
                    else:
                        sc += 0.15 * float(ps['dist'])
                if sc < best_sc:
                    best_sc = sc
                    best_ch = ch
            if best_ch is not None:
                return best_ch
        if ref_side is not None:
            k_ch, _pr = select_nearest_kerb_chain_for_point(
                k_chains, float(ref_side[0]), float(ref_side[1]), corridor_type=c_type_val
            )
            return k_ch if k_ch else None
        return None

    topo_items = []
    for vj in v4_pair_junctions:
        deps = list(vj.get('depends_on_fids') or [])
        if vj.get('host_kind') in ('layby', 'junction') and vj.get('host_fid') is not None:
            hf = int(vj['host_fid'])
            if hf >= 0 and hf not in deps:
                deps.append(hf)
        topo_items.append({
            'item_kind': 'junction',
            'fid': int(vj.get('fid', -1)),
            'depends_on_fids': deps,
            'spec': vj,
        })
    for lb in layby_specs:
        deps = list(lb.get('depends_on_fids') or [])
        if lb.get('parent_kind') == 'junction' and lb.get('parent_fid') is not None:
            pf = int(lb['parent_fid'])
            if pf >= 0 and pf not in deps:
                deps.append(pf)
        topo_items.append({
            'item_kind': 'layby',
            'fid': int(lb.get('fid', -1)),
            'depends_on_fids': deps,
            'spec': lb,
        })
    ordered_conn_items = topological_sort_connection_items(topo_items)

    for item in ordered_conn_items:
        if item['item_kind'] == 'layby':
            lb = item['spec']
            p_kind = lb.get('parent_kind', 'corridor')
            parent_seed = None
            if p_kind in ('bend', 'taper') or str(lb.get('parent_id', '')).startswith('conn_'):
                parent_seed = mesh_link_by_id.get(lb.get('parent_id'))
                if parent_seed is None and lb.get('parent_fid') in mesh_link_by_fid:
                    parent_seed = mesh_link_by_fid[lb['parent_fid']]
            elif p_kind == 'junction' or str(lb.get('parent_id', '')).startswith('junc_'):
                parent_seed = solved_pair_junc_by_id.get(lb.get('parent_id'))
                if parent_seed is None and lb.get('parent_fid') in solved_pair_junc_by_fid:
                    parent_seed = solved_pair_junc_by_fid[lb['parent_fid']]
            if parent_seed is None:
                parent_seed = corridor_by_id.get(lb.get('parent_id'))
            if parent_seed is None and lb.get('parent_fid') in corridor_by_fid:
                parent_seed = corridor_by_fid[lb['parent_fid']][0]

            k_chains_lb = build_kerb_boundary_graph(
                corridor_recs,
                mesh_link_records,
                solved_pair_junction_recs,
                [],
                corridor_type=lb['corridor_type'],
                include_laybys=False,
            )
            ref_a = lb.get('bay_start_pt')
            ref_b = lb.get('bay_end_pt')
            ref_side = lb.get('bay_side_pt') or lb.get('interior_pt')
            # Synthesize kerb-edge reference points for legacy v4.5 laybys saved without bay_*_pt
            if (ref_a is None or ref_b is None or ref_side is None):
                p0_pts = lb.get('parent_pts') or (
                    (parent_seed.get('center_pts') or parent_seed.get('pts')) if parent_seed is not None else None
                )
                if p0_pts and len(p0_pts) >= 2:
                    pw0 = float(lb.get('parent_width_m', parent_seed.get('width_m', 12.0) if parent_seed else 12.0))
                    sgn0 = 1.0 if float(lb.get('side_sign', 1.0)) >= 0.0 else -1.0
                    if ref_side is not None:
                        p_ref0 = project_point_onto_polyline(p0_pts, float(ref_side[0]), float(ref_side[1]))
                        if p_ref0['dist'] > 0.25:
                            sgn0 = 1.0 if float(p_ref0['side_sign']) >= 0.0 else -1.0
                    eax, eay, *_ = _composite_width_and_edge_at_station(
                        p0_pts, float(lb['s_bay_start']), pw0, sgn0,
                        widths=lb.get('parent_widths'), lhs_pts=lb.get('parent_lhs_pts'), rhs_pts=lb.get('parent_rhs_pts'),
                    )
                    ebx, eby, *_ = _composite_width_and_edge_at_station(
                        p0_pts, float(lb['s_bay_end']), pw0, sgn0,
                        widths=lb.get('parent_widths'), lhs_pts=lb.get('parent_lhs_pts'), rhs_pts=lb.get('parent_rhs_pts'),
                    )
                    if ref_a is None:
                        ref_a = (eax, eay)
                    if ref_b is None:
                        ref_b = (ebx, eby)
                    if ref_side is None:
                        emx, emy, _cx0, _cy0, etx, ety, _hw0 = _composite_width_and_edge_at_station(
                            p0_pts, 0.5 * (float(lb['s_bay_start']) + float(lb['s_bay_end'])), pw0, sgn0,
                            widths=lb.get('parent_widths'), lhs_pts=lb.get('parent_lhs_pts'), rhs_pts=lb.get('parent_rhs_pts'),
                        )
                        ref_side = (emx + sgn0 * (-ety) * 1.5, emy + sgn0 * etx * 1.5)

            lb_kerb_chain = _select_kerb_chain_for_layby_spec(
                k_chains_lb, ref_a, ref_b, ref_side, lb['corridor_type']
            )
            raw_ts = float(lb.get('taper_start_m', lb.get('taper_length_m', 12.0)))
            raw_te = float(lb.get('taper_end_m', lb.get('taper_length_m', 12.0)))
            ew_val = max(0.5, float(lb['extra_width_m']))
            ws_val = max(0.5, float(lb.get('width_start_m', ew_val)))
            we_val = max(0.5, float(lb.get('width_end_m', ew_val)))

            if lb_kerb_chain is not None and len(lb_kerb_chain.get('edge_pts') or []) >= 2:
                e_pts = lb_kerb_chain['edge_pts']
                e_tot = polyline_length(e_pts)
                if ref_a is not None and ref_b is not None:
                    sa = float(project_point_onto_polyline(e_pts, float(ref_a[0]), float(ref_a[1]))['station'])
                    sb = float(project_point_onto_polyline(e_pts, float(ref_b[0]), float(ref_b[1]))['station'])
                else:
                    sa = max(0.0, min(e_tot, float(lb['s_bay_start'])))
                    sb = max(0.0, min(e_tot, float(lb['s_bay_end'])))
                if sa > sb:
                    sa, sb = sb, sa
                    raw_ts, raw_te = raw_te, raw_ts
                    ws_val, we_val = we_val, ws_val
                taper_s = 0.0 if raw_ts < 0.25 else max(0.0, raw_ts)
                taper_e = 0.0 if raw_te < 0.25 else max(0.0, raw_te)
                lb_sol = build_layby_footprint_on_kerb(
                    kerb_chain=lb_kerb_chain,
                    s_bay_start=sa,
                    s_bay_end=sb,
                    extra_width_m=0.5 * (ws_val + we_val),
                    taper_length_m=0.5 * (taper_s + taper_e),
                    taper_start_m=taper_s,
                    taper_end_m=taper_e,
                    width_start_m=ws_val,
                    width_end_m=we_val,
                )
                if not lb_sol or not lb_sol.get('polygon_ring'):
                    continue
                ov_members = map_kerb_interval_to_members(
                    lb_kerb_chain.get('members') or [], lb_sol['s_taper_start'], lb_sol['s_taper_end']
                )
                can_inline = (
                    len(ov_members) == 1
                    and ov_members[0]['piece_kind'] == 'corridor'
                    and not lb_sol.get('square_start')
                    and not lb_sol.get('square_end')
                )
                # Record layby overlay openings so subsequent junctions see this layby stitched into the kerb boundary
                _register_kerb_chain_openings(
                    lb_kerb_chain.get('members') or [],
                    lb_sol['s_taper_start'],
                    lb_sol['s_taper_end'],
                    for_layby_overlay=True,
                )
                lb_rec = {
                    'kind': 'layby',
                    'id': f"layby_{lb['fid']}",
                    'fid': lb['fid'],
                    'corridor_type': lb['corridor_type'],
                    'width_m': 0.5 * (ws_val + we_val),
                    'width_start_m': ws_val,
                    'width_end_m': we_val,
                    'outer_edge': list(lb_sol['outer_edge']),
                    'inner_edge': list(lb_sol['inner_edge']),
                    'outer_boundary_pts': list(lb_sol.get('outer_boundary_pts') or lb_sol['outer_edge']),
                    'outer_boundary_center_pts': list(lb_sol.get('outer_boundary_center_pts') or lb_sol['center_pts']),
                    'center_pts': list(lb_sol['center_pts']),
                    'polygon_ring': list(lb_sol['polygon_ring']),
                    'outer_openings': [],
                    'outer_extra_s': [],
                    'lb': lb,
                    'sol': lb_sol,
                    'parent_seed': parent_seed,
                    'kerb_chain': lb_kerb_chain,
                    'ov_members': ov_members,
                    'can_inline': can_inline,
                }
                solved_layby_recs.append(lb_rec)
                solved_layby_by_id[lb_rec['id']] = lb_rec
                solved_layby_by_fid[lb_rec['fid']] = lb_rec
            elif lb.get('parent_pts') and len(lb['parent_pts']) >= 2:
                # Fallback for disconnected legacy layby
                p_pts = lb['parent_pts']
                tot = polyline_length(p_pts)
                sa = max(0.0, min(tot, float(lb['s_bay_start'])))
                sb = max(0.0, min(tot, float(lb['s_bay_end'])))
                if sa > sb:
                    sa, sb = sb, sa
                    raw_ts, raw_te = raw_te, raw_ts
                    ws_val, we_val = we_val, ws_val
                taper_s = 0.0 if raw_ts < 0.25 else max(0.0, raw_ts)
                taper_e = 0.0 if raw_te < 0.25 else max(0.0, raw_te)
                s_sgn = 1.0 if float(lb['side_sign']) >= 0.0 else -1.0
                lb_sol = build_layby_footprint(
                    parent_pts=p_pts,
                    parent_width_m=float(lb['parent_width_m']),
                    s_bay_start=sa,
                    s_bay_end=sb,
                    side_sign=s_sgn,
                    extra_width_m=0.5 * (ws_val + we_val),
                    taper_length_m=0.5 * (taper_s + taper_e),
                    parent_widths=lb.get('parent_widths'),
                    parent_lhs_pts=lb.get('parent_lhs_pts'),
                    parent_rhs_pts=lb.get('parent_rhs_pts'),
                    taper_start_m=taper_s,
                    taper_end_m=taper_e,
                    width_start_m=ws_val,
                    width_end_m=we_val,
                )
                if lb_sol and lb_sol.get('polygon_ring'):
                    pending_composite_laybys.append({
                        'lb': lb,
                        'sol': lb_sol,
                        'parent_seed': parent_seed,
                        'kerb_chain': None,
                        'outer_openings': [],
                        'outer_extra_s': [],
                        'lbr': None,
                    })
            continue

        # item['item_kind'] == 'junction'
        vj = item['spec']
        h_kind = vj.get('host_kind', 'corridor')
        host_seed = None
        if h_kind in ('bend', 'taper') or str(vj.get('host_id', '')).startswith('conn_'):
            host_seed = mesh_link_by_id.get(vj.get('host_id'))
            if host_seed is None and vj.get('host_fid') in mesh_link_by_fid:
                host_seed = mesh_link_by_fid[vj['host_fid']]
        elif h_kind == 'layby' or str(vj.get('host_id', '')).startswith('layby_'):
            host_seed = solved_layby_by_id.get(vj.get('host_id'))
            if host_seed is None and vj.get('host_fid') in solved_layby_by_fid:
                host_seed = solved_layby_by_fid[vj['host_fid']]
        elif h_kind == 'junction' or str(vj.get('host_id', '')).startswith('junc_'):
            host_seed = solved_pair_junc_by_id.get(vj.get('host_id'))
            if host_seed is None and vj.get('host_fid') in solved_pair_junc_by_fid:
                host_seed = solved_pair_junc_by_fid[vj['host_fid']]
        if host_seed is None:
            host_seed = corridor_by_id.get(vj.get('host_id'))
        if host_seed is None and vj.get('host_fid') in corridor_by_fid:
            host_seed = corridor_by_fid[vj['host_fid']][0]
        branch_c = corridor_by_id.get(vj.get('branch_id'))
        if branch_c is None and vj.get('branch_fid') in corridor_by_fid:
            branch_c = corridor_by_fid[vj['branch_fid']][0]

        b_pts = branch_c['pts'] if branch_c is not None else vj.get('branch_pts')
        if not b_pts or len(b_pts) < 2:
            continue
        bw = branch_c['width_m'] if branch_c is not None else vj['branch_width_m']
        bgap = branch_c['sample_gap_m'] if branch_c is not None else vj['branch_sample_gap_m']
        excl_ids = {branch_c['id']} if branch_c is not None else None

        host_ctype = str(
            (host_seed.get('corridor_type') if host_seed is not None else None)
            or vj.get('host_corridor_type')
            or vj['corridor_type']
        ).strip().lower()
        c_views, l_views, j_views = _kerb_graph_inputs_with_laybys()
        kerb_chains_j = build_kerb_boundary_graph(
            c_views,
            l_views,
            j_views,
            solved_layby_recs,
            corridor_type=host_ctype,
            include_laybys=True,
            exclude_corridor_ids=excl_ids,
        )
        branch_stub = branch_c if branch_c is not None else {
            'kind': 'corridor',
            'id': vj.get('branch_id', 'branch_0'),
            'pts': b_pts,
            'width_m': bw,
        }
        host_kerb_chain = None
        if host_seed is not None and kerb_chains_j:
            host_kerb_chain = select_kerb_chain_for_host_and_branch(
                kerb_chains_j,
                host_seed,
                branch_stub,
                vj['branch_end'],
                preferred_pt=vj.get('landing_pt'),
            )
            if not host_kerb_chain or len(host_kerb_chain.get('edge_pts') or []) < 2:
                host_kerb_chain = None
        if host_kerb_chain is None and kerb_chains_j:
            if vj.get('landing_pt') is not None:
                lp0 = vj['landing_pt']
                kc_fb, _ = select_nearest_kerb_chain_for_point(
                    kerb_chains_j, float(lp0[0]), float(lp0[1]), corridor_type=host_ctype
                )
                if kc_fb and len(kc_fb.get('edge_pts') or []) >= 2:
                    host_kerb_chain = kc_fb
            else:
                bep = b_pts[0] if vj['branch_end'] == 'start' else b_pts[-1]
                kc_fb, _ = select_nearest_kerb_chain_for_point(
                    kerb_chains_j, float(bep[0]), float(bep[1]), corridor_type=host_ctype
                )
                if kc_fb and len(kc_fb.get('edge_pts') or []) >= 2:
                    host_kerb_chain = kc_fb

        if host_kerb_chain is not None:
            e_pts_j = host_kerb_chain['edge_pts']
            land_st = None
            if vj.get('landing_pt') is not None:
                lp = vj['landing_pt']
                land_st = float(project_point_onto_polyline(e_pts_j, float(lp[0]), float(lp[1]))['station'])
            elif vj.get('landing_station') is not None:
                ref_poly = vj.get('host_kerb_pts') if (vj.get('kerb_mode') and vj.get('host_kerb_pts')) else vj.get('host_pts')
                if ref_poly and len(ref_poly) >= 2:
                    lx_o, ly_o, _, _ = polyline_point_and_tangent_at_station(ref_poly, float(vj['landing_station']))
                    land_st = float(project_point_onto_polyline(e_pts_j, lx_o, ly_o)['station'])
            sol = solve_corridor_pair_junction_on_kerb(
                kerb_chain=host_kerb_chain,
                branch_pts=b_pts,
                branch_width_m=bw,
                branch_end=vj['branch_end'],
                landing_station=land_st,
                fillet_left_m=vj['fillet_left_m'],
                fillet_right_m=vj['fillet_right_m'],
                branch_sample_gap_m=bgap,
                junction_kind=vj['junction_kind'],
            )
            if not sol or not sol.get('polygon_ring'):
                continue
            _register_kerb_chain_openings(
                host_kerb_chain.get('members') or [],
                float(sol['host_s_lo']),
                float(sol['host_s_hi']),
                extra_kerb_stations=[
                    float(sol['host_s_left']),
                    float(sol['landing_station']),
                    float(sol['host_s_right']),
                ],
                for_layby_overlay=False,
                kerb_chain=host_kerb_chain,
            )
            if branch_c is not None:
                req_clip = max(0.0, float(sol['branch_clip_dist']))
                if req_clip < branch_c['total_len'] - 0.5:
                    if vj['branch_end'] == 'start':
                        branch_c['clip_start'] = max(branch_c['clip_start'], req_clip)
                    else:
                        branch_c['clip_end'] = max(branch_c['clip_end'], req_clip)
            pv_entry = {
                'vj': vj,
                'sol': sol,
                'host_c': host_seed if (host_seed is not None and 'z_rule' in host_seed) else None,
                'branch_c': branch_c,
                'h_pts': host_kerb_chain['center_pts'],
                'kerb_chain': host_kerb_chain,
                'lhs_openings': [],
                'rhs_openings': [],
                'lhs_extra_s': [],
                'rhs_extra_s': [],
            }
            pending_v4_pair_junctions.append(pv_entry)
            pj_rec = {
                'kind': 'junction',
                'id': f"junc_{vj['fid']}",
                'fid': vj['fid'],
                'corridor_type': vj['corridor_type'],
                'branch_id': branch_c['id'] if branch_c is not None else vj.get('branch_id'),
                'branch_width_m': bw,
                'width_m': bw,
                'lhs_pts': list(sol['lhs_pts']),
                'rhs_pts': list(sol['rhs_pts']),
                'center_pts': list(sol['center_pts']),
                'polygon_ring': list(sol['polygon_ring']),
                'lhs_openings': [],
                'rhs_openings': [],
                'pending_ref': pv_entry,
                'z_rule': vj['z_rule'],
                'fixed_z': vj['fixed_z'],
            }
            solved_pair_junction_recs.append(pj_rec)
            solved_pair_junc_by_id[pj_rec['id']] = pj_rec
            solved_pair_junc_by_fid[pj_rec['fid']] = pj_rec
            continue

        # Fallback: legacy centreline-hosted pair junction
        host_chain = (
            build_composite_host_chain(host_seed, corridor_recs, mesh_link_records, exclude_corridor_ids=excl_ids)
            if (host_seed is not None and host_seed.get('kind', 'corridor') in ('corridor', 'bend', 'taper'))
            else None
        )
        if host_chain and len(host_chain.get('center_pts') or []) >= 2:
            h_pts = host_chain['center_pts']
            hw = host_chain['avg_width_m']
            h_widths = host_chain['widths']
            h_lhs = host_chain['lhs_pts']
            h_rhs = host_chain['rhs_pts']
        else:
            h_pts = host_seed['pts'] if (host_seed is not None and host_seed.get('pts')) else vj.get('host_pts')
            hw = host_seed['width_m'] if host_seed is not None else vj['host_width_m']
            h_widths = vj.get('host_widths')
            h_lhs = vj.get('host_lhs_pts')
            h_rhs = vj.get('host_rhs_pts')
        if not h_pts or len(h_pts) < 2:
            continue
        if host_chain and len(host_chain.get('center_pts') or []) >= 2:
            land_st = resolve_station_on_composite_chain(
                host_chain,
                saved_station=vj.get('landing_station'),
                saved_pt=vj.get('landing_pt'),
                saved_orig_pts=vj.get('host_pts'),
                seed_elem=host_seed,
            )
        else:
            land_st = vj.get('landing_station')
            if vj.get('landing_pt') is not None:
                lp = vj['landing_pt']
                land_st = float(project_point_onto_polyline(h_pts, float(lp[0]), float(lp[1]))['station'])
            elif land_st is not None and vj.get('host_pts') and len(vj['host_pts']) >= 2 and h_pts is not vj['host_pts']:
                lx_o, ly_o, _, _ = polyline_point_and_tangent_at_station(vj['host_pts'], float(land_st))
                land_st = float(project_point_onto_polyline(h_pts, lx_o, ly_o)['station'])
        sol = solve_corridor_pair_junction(
            host_pts=h_pts,
            host_width_m=hw,
            branch_pts=b_pts,
            branch_width_m=bw,
            branch_end=vj['branch_end'],
            landing_station=land_st,
            fillet_left_m=vj['fillet_left_m'],
            fillet_right_m=vj['fillet_right_m'],
            branch_sample_gap_m=bgap,
            junction_kind=vj['junction_kind'],
            host_widths=h_widths,
            host_lhs_pts=h_lhs,
            host_rhs_pts=h_rhs,
        )
        if not sol or not sol.get('polygon_ring'):
            continue
        if host_chain and host_chain.get('members'):
            _register_chain_side_openings(
                host_chain['members'],
                sol['host_s_lo'],
                sol['host_s_hi'],
                sol['host_side_sign'],
                extra_chain_stations=[sol['host_s_left'], sol['landing_station'], sol['host_s_right']],
            )
        elif host_seed is not None and host_seed.get('kind', 'corridor') == 'corridor':
            host_seed['side_openings'].append((sol['host_s_lo'], sol['host_s_hi'], sol['host_side_sign']))
            host_seed['extra_stations'].append(sol['host_s_left'])
            host_seed['extra_stations'].append(sol['landing_station'])
            host_seed['extra_stations'].append(sol['host_s_right'])
        if branch_c is not None:
            req_clip = max(0.0, float(sol['branch_clip_dist']))
            if req_clip < branch_c['total_len'] - 0.5:
                if vj['branch_end'] == 'start':
                    branch_c['clip_start'] = max(branch_c['clip_start'], req_clip)
                else:
                    branch_c['clip_end'] = max(branch_c['clip_end'], req_clip)
        pv_entry = {
            'vj': vj,
            'sol': sol,
            'host_c': host_seed if (host_seed is not None and 'z_rule' in host_seed) else None,
            'branch_c': branch_c,
            'h_pts': h_pts,
            'kerb_chain': None,
            'lhs_openings': [],
            'rhs_openings': [],
            'lhs_extra_s': [],
            'rhs_extra_s': [],
        }
        pending_v4_pair_junctions.append(pv_entry)
        pj_rec = {
            'kind': 'junction',
            'id': f"junc_{vj['fid']}",
            'fid': vj['fid'],
            'corridor_type': vj['corridor_type'],
            'branch_id': branch_c['id'] if branch_c is not None else vj.get('branch_id'),
            'branch_width_m': bw,
            'width_m': bw,
            'lhs_pts': list(sol['lhs_pts']),
            'rhs_pts': list(sol['rhs_pts']),
            'center_pts': list(sol['center_pts']),
            'polygon_ring': list(sol['polygon_ring']),
            'lhs_openings': [],
            'rhs_openings': [],
            'pending_ref': pv_entry,
            'z_rule': vj['z_rule'],
            'fixed_z': vj['fixed_z'],
        }
        solved_pair_junction_recs.append(pj_rec)
        solved_pair_junc_by_id[pj_rec['id']] = pj_rec
        solved_pair_junc_by_fid[pj_rec['fid']] = pj_rec

    # Finalize inline-vs-composite layby emission AFTER the topological loop so any layby
    # touched by a later junction landing automatically emits via composite layby with split outer breaklines!
    for lbr in solved_layby_recs:
        lb = lbr['lb']
        lb_sol = lbr['sol']
        kc_lb = lbr['kerb_chain']
        ov_members = lbr.get('ov_members') or []
        if lbr.get('can_inline') and not lbr.get('outer_openings') and len(ov_members) == 1:
            ov0 = ov_members[0]
            mc = corridor_by_id.get(ov0['id'])
            if mc is not None:
                m_meta = ov0.get('member') or {}
                c_ts = _map_kerb_member_station(m_meta, lb_sol['s_taper_start'])
                c_sa = _map_kerb_member_station(m_meta, lb_sol['s_bay_start'])
                c_sb = _map_kerb_member_station(m_meta, lb_sol['s_bay_end'])
                c_te = _map_kerb_member_station(m_meta, lb_sol['s_taper_end'])
                ws_i = max(0.5, float(lb_sol.get('width_start_m', lb['extra_width_m'])))
                we_i = max(0.5, float(lb_sol.get('width_end_m', lb['extra_width_m'])))
                if c_ts > c_te:
                    c_ts, c_sa, c_sb, c_te = c_te, c_sb, c_sa, c_ts
                    ws_i, we_i = we_i, ws_i
                mc['laybys'].append({
                    's_taper_start': float(c_ts),
                    's_bay_start': float(c_sa),
                    's_bay_end': float(c_sb),
                    's_taper_end': float(c_te),
                    'side_sign': float(ov0['side_sign']),
                    'extra_width_m': 0.5 * (ws_i + we_i),
                    'width_start_m': ws_i,
                    'width_end_m': we_i,
                })
                for st_val in (c_ts, c_sa, c_sb, c_te):
                    mc['extra_stations'].append(float(st_val))
                continue

        # Composite layby (multi-element, bend/taper/junction-hosted, square-cap, or overlapped by a junction):
        # Commit real kerb openings on all underlying corridors, bends, tapers & junctions!
        if kc_lb and kc_lb.get('members'):
            _register_kerb_chain_openings(
                kc_lb['members'],
                lb_sol['s_taper_start'],
                lb_sol['s_taper_end'],
                extra_kerb_stations=lb_sol.get('sample_stations'),
                for_layby_overlay=False,
                kerb_chain=kc_lb,
            )
        pending_composite_laybys.append({
            'lb': lb,
            'sol': lb_sol,
            'parent_seed': lbr.get('parent_seed'),
            'kerb_chain': kc_lb,
            'outer_openings': list(lbr.get('outer_openings') or []),
            'outer_extra_s': list(lbr.get('outer_extra_s') or []),
            'lbr': lbr,
        })

    pending_aprons = []
    for js in active_junctions:
        main_c = corridor_by_id.get(js.get('main_id'))
        branch_c = corridor_by_id.get(js.get('branch_id'))
        jx, jy = js['join_x'], js['join_y']
        j_ctype = js['corridor_type']

        j_host_ctype = str(js.get('host_corridor_type', j_ctype)).strip().lower()
        # Fallback resolution by proximity on host-type corridors for manually placed junctions
        if main_c is None:
            best_d = float('inf')
            for c in corridor_recs:
                if c['corridor_type'] != j_host_ctype:
                    continue
                p = project_point_onto_polyline(c['pts'], jx, jy)
                if p['dist'] < best_d:
                    best_d = p['dist']
                    main_c = c

        mw = main_c['width_m'] if main_c is not None else js['main_width_m']
        bw = branch_c['width_m'] if branch_c is not None else js['branch_width_m']
        apron = build_junction_apron(
            join_x=jx,
            join_y=jy,
            main_tx=js['main_tx'],
            main_ty=js['main_ty'],
            branch_out_tx=js['branch_out_tx'],
            branch_out_ty=js['branch_out_ty'],
            main_width_m=mw,
            branch_width_m=bw,
            fillet_radius_m=js['fillet_radius_m'],
            taper_length_m=js['taper_length_m'],
            arc_segments=js['arc_segments'],
            junction_kind=js['junction_kind'],
            fillet_left_m=js.get('fillet_left_m', js['fillet_radius_m']),
            fillet_right_m=js.get('fillet_right_m', js['fillet_radius_m']),
            stem_length_m=js.get('stem_length_m', 0.0),
        )
        if not apron or not apron.get('polygon_ring'):
            continue

        cap_cx, cap_cy = apron['cap_center']
        if branch_c is None and main_c is not None:
            best_d = float('inf')
            best_end = None
            for c in corridor_recs:
                if c['id'] == main_c['id'] or c['corridor_type'] != j_ctype:
                    continue
                for we in ('start', 'end'):
                    ep = c['pts'][0] if we == 'start' else c['pts'][-1]
                    d_cap = math.hypot(ep[0] - cap_cx, ep[1] - cap_cy)
                    d_join = math.hypot(ep[0] - jx, ep[1] - jy)
                    d_ref = min(d_cap, d_join)
                    if d_ref < max(12.0, (main_c['width_m'] + c['width_m']) * 1.1) and d_ref < best_d:
                        best_d = d_ref
                        branch_c = c
                        best_end = we
            if branch_c is not None and not js.get('branch_end'):
                js['branch_end'] = best_end

        s_join = 0.0
        if main_c is not None:
            p_m = project_point_onto_polyline(main_c['pts'], jx, jy)
            s_join = p_m['station']
            # Check tangent orientation alignment between stored main_t and polyline tangent
            dir_sgn = 1.0 if (js['main_tx'] * p_m['tx'] + js['main_ty'] * p_m['ty']) >= 0.0 else -1.0
            s_a = s_join + dir_sgn * apron['main_s_offset_neg']
            s_b = s_join + dir_sgn * apron['main_s_offset_pos']
            s_lo, s_hi = (s_a, s_b) if s_a <= s_b else (s_b, s_a)
            s_lo = max(0.0, min(main_c['total_len'], s_lo))
            s_hi = max(0.0, min(main_c['total_len'], s_hi))
            open_side = apron['main_side_sign'] * dir_sgn
            main_c['side_openings'].append((s_lo, s_hi, open_side))
            main_c['extra_stations'].append(s_lo)
            main_c['extra_stations'].append(s_hi)

        if branch_c is not None:
            clip_d = float(apron['branch_clip_dist'])
            p_b = project_point_onto_polyline(branch_c['pts'], jx, jy)
            p_cap = project_point_onto_polyline(branch_c['pts'], cap_cx, cap_cy)
            if js.get('is_crossing'):
                bs = float(js['branch_station']) if js.get('branch_station') is not None else p_b['station']
                branch_c['cross_gaps'].append((max(0.0, bs - clip_d), min(branch_c['total_len'], bs + clip_d)))
            elif js.get('branch_end') == 'start':
                req_clip = max(0.0, p_cap['station']) if p_cap['dist'] <= max(4.0, bw) else max(0.0, p_b['station'] + clip_d)
                if req_clip < branch_c['total_len'] - 0.5:
                    branch_c['clip_start'] = max(branch_c['clip_start'], req_clip)
            elif js.get('branch_end') == 'end':
                req_clip = max(0.0, branch_c['total_len'] - p_cap['station']) if p_cap['dist'] <= max(4.0, bw) else max(0.0, (branch_c['total_len'] - p_b['station']) + clip_d)
                if req_clip < branch_c['total_len'] - 0.5:
                    branch_c['clip_end'] = max(branch_c['clip_end'], req_clip)

        pending_aprons.append({
            'js': js,
            'apron': apron,
            'main_c': main_c,
            'branch_c': branch_c,
            's_join': s_join,
        })

    # 1F-cap. Detect corridors docked flush onto squared-off layby end caps so they share exact
    # cap corner vertices, parent-CL-driven elevation, and open throat breaklines!
    for pcl in pending_composite_laybys:
        lb_d = pcl['lb']
        sol_d = pcl['sol']
        in_pts_d = sol_d.get('inner_edge') or []
        out_pts_d = sol_d.get('outer_edge') or []
        ctr_pts_d = sol_d.get('center_pts') or []
        n_d = min(len(in_pts_d), len(out_pts_d), len(ctr_pts_d))
        if n_d < 2:
            continue
        p_seed_d = pcl.get('parent_seed')
        p_zr_d = p_seed_d['z_rule'] if (p_seed_d is not None and 'z_rule' in p_seed_d) else 'dtm'
        p_fz_d = p_seed_d['fixed_z'] if (p_seed_d is not None and 'fixed_z' in p_seed_d) else median_dtm
        # Exact outer boundary station length matching _emit_composite_layby_entry
        b_pts_d = []
        if sol_d.get('square_start'):
            b_pts_d.append((float(in_pts_d[0][0]), float(in_pts_d[0][1])))
        for k_b in range(n_d):
            b_pts_d.append((float(out_pts_d[k_b][0]), float(out_pts_d[k_b][1])))
        if sol_d.get('square_end'):
            b_pts_d.append((float(in_pts_d[-1][0]), float(in_pts_d[-1][1])))
        tot_b_d = polyline_length(b_pts_d)
        lb_ctype_d = lb_d['corridor_type']
        cap_defs = []
        if sol_d.get('square_start'):
            cap_defs.append(('start', in_pts_d[0], out_pts_d[0], ctr_pts_d[0]))
        if sol_d.get('square_end'):
            cap_defs.append(('end', in_pts_d[-1], out_pts_d[-1], ctr_pts_d[-1]))
        for (cap_tag, p_in_c, p_out_c, p_ctr_c) in cap_defs:
            cap_w = math.hypot(p_out_c[0] - p_in_c[0], p_out_c[1] - p_in_c[1])
            if cap_w < 0.4:
                continue
            cap_mx = 0.5 * (float(p_in_c[0]) + float(p_out_c[0]))
            cap_my = 0.5 * (float(p_in_c[1]) + float(p_out_c[1]))
            if lb_d.get('z_rule') == 'fixed_z':
                cap_z_val = float(lb_d.get('fixed_z', median_dtm))
            else:
                cap_z_val = float(_sample_rule_z(p_zr_d, p_fz_d, float(p_ctr_c[0]), float(p_ctr_c[1])))
            tol_pos = max(0.85, 0.35 * cap_w)
            tol_w = max(0.85, 0.35 * cap_w)
            for c_att in corridor_recs:
                if not (c_att['corridor_type'] == lb_ctype_d or (lb_ctype_d == 'road' and c_att['corridor_type'] == 'footpath')):
                    continue
                if abs(c_att['width_m'] - cap_w) > tol_w:
                    continue
                matched_end = None
                if float(c_att['clip_start']) <= 0.1 and math.hypot(c_att['pts'][0][0] - cap_mx, c_att['pts'][0][1] - cap_my) <= tol_pos:
                    matched_end = 'start'
                elif float(c_att['clip_end']) <= 0.1 and math.hypot(c_att['pts'][-1][0] - cap_mx, c_att['pts'][-1][1] - cap_my) <= tol_pos:
                    matched_end = 'end'
                if matched_end is None:
                    continue
                dock_rec = {
                    'z': cap_z_val,
                    'p_a': (float(p_in_c[0]), float(p_in_c[1])),
                    'p_b': (float(p_out_c[0]), float(p_out_c[1])),
                    'vids': [],
                }
                if matched_end == 'start':
                    c_att['start_cap_dock'] = dock_rec
                else:
                    c_att['end_cap_dock'] = dock_rec
                if cap_tag == 'start':
                    pcl['outer_openings'].append((0.0, float(cap_w)))
                    pcl.setdefault('docked_start_docks', []).append(dock_rec)
                else:
                    pcl['outer_openings'].append((max(0.0, float(tot_b_d) - float(cap_w)), float(tot_b_d)))
                    pcl.setdefault('docked_end_docks', []).append(dock_rec)

    # 1G. Emit Clipped, Layby-Flared & Junction-Split Corridor Tramlines (PRIMARY Z-Level Drivers: CL -> Edges)
    for c in corridor_recs:
        tot = c['total_len']
        s_start = max(0.0, float(c['clip_start']))
        s_end = min(tot, tot - max(0.0, float(c['clip_end'])))
        if s_end - s_start < 0.5:
            continue

        # Subtract any interior crossroad gaps from [s_start, s_end]
        intervals = [(s_start, s_end)]
        for (g0, g1) in sorted(c['cross_gaps']):
            next_iv = []
            for (ia, ib) in intervals:
                if g1 <= ia or g0 >= ib:
                    next_iv.append((ia, ib))
                else:
                    if g0 - ia >= 0.5:
                        next_iv.append((ia, g0))
                    if ib - g1 >= 0.5:
                        next_iv.append((g1, ib))
            intervals = next_iv

        half_base = c['width_m'] * 0.5
        seam_pins = list(c.get('seam_pins') or [])
        for (ia, ib) in intervals:
            sub_pts = clip_polyline_ends(c['pts'], ia, tot - ib)
            if len(sub_pts) < 2:
                continue
            local_extras = [s - ia for s in c['extra_stations'] if ia + 1e-3 < s < ib - 1e-3]
            center_pts, local_st = resample_polyline_with_stations(sub_pts, c['sample_gap_m'], local_extras)
            if len(center_pts) < 2:
                continue

            left_hw = []
            right_hw = []
            for ls in local_st:
                gs = ia + ls
                lw = half_base
                rw = half_base
                for lb in c['laybys']:
                    dw = compute_layby_extra_width_at_station(
                        gs,
                        lb['s_taper_start'],
                        lb['s_bay_start'],
                        lb['s_bay_end'],
                        lb['s_taper_end'],
                        lb['extra_width_m'],
                        width_start_m=lb.get('width_start_m'),
                        width_end_m=lb.get('width_end_m'),
                    )
                    if dw > 1e-5:
                        if lb['side_sign'] >= 0.0:
                            lw += dw
                        else:
                            rw += dw
                left_hw.append(lw)
                right_hw.append(rw)

            left_pts, right_pts = build_variable_offset_tramlines(center_pts, left_hw, right_hw, bounds)

            # Snap opening boundary edge vertices to exact kerb-chain seam coordinates when within corner tolerance
            if seam_pins:
                for idx_pt, ls in enumerate(local_st):
                    gs = ia + ls
                    for (pin_s, pin_sgn, pin_x, pin_y) in seam_pins:
                        if abs(gs - pin_s) <= 0.05:
                            if pin_sgn >= 0.0:
                                if math.hypot(left_pts[idx_pt][0] - pin_x, left_pts[idx_pt][1] - pin_y) <= 2.5:
                                    left_pts[idx_pt] = (pin_x, pin_y)
                            else:
                                if math.hypot(right_pts[idx_pt][0] - pin_x, right_pts[idx_pt][1] - pin_y) <= 2.5:
                                    right_pts[idx_pt] = (pin_x, pin_y)

            start_dock = c.get('start_cap_dock') if ia <= 0.05 else None
            end_dock = c.get('end_cap_dock') if (tot - ib) <= 0.05 else None
            snap_dock_tol = max(1.5, 0.45 * c['width_m'])
            if start_dock is not None:
                pa_d, pb_d = start_dock['p_a'], start_dock['p_b']
                d_aa = math.hypot(left_pts[0][0] - pa_d[0], left_pts[0][1] - pa_d[1]) + math.hypot(right_pts[0][0] - pb_d[0], right_pts[0][1] - pb_d[1])
                d_ab = math.hypot(left_pts[0][0] - pb_d[0], left_pts[0][1] - pb_d[1]) + math.hypot(right_pts[0][0] - pa_d[0], right_pts[0][1] - pa_d[1])
                t_l, t_r = (pa_d, pb_d) if d_aa <= d_ab else (pb_d, pa_d)
                if math.hypot(left_pts[0][0] - t_l[0], left_pts[0][1] - t_l[1]) <= snap_dock_tol:
                    left_pts[0] = t_l
                if math.hypot(right_pts[0][0] - t_r[0], right_pts[0][1] - t_r[1]) <= snap_dock_tol:
                    right_pts[0] = t_r
            if end_dock is not None:
                pa_d, pb_d = end_dock['p_a'], end_dock['p_b']
                d_aa = math.hypot(left_pts[-1][0] - pa_d[0], left_pts[-1][1] - pa_d[1]) + math.hypot(right_pts[-1][0] - pb_d[0], right_pts[-1][1] - pb_d[1])
                d_ab = math.hypot(left_pts[-1][0] - pb_d[0], left_pts[-1][1] - pb_d[1]) + math.hypot(right_pts[-1][0] - pa_d[0], right_pts[-1][1] - pa_d[1])
                t_l, t_r = (pa_d, pb_d) if d_aa <= d_ab else (pb_d, pa_d)
                if math.hypot(left_pts[-1][0] - t_l[0], left_pts[-1][1] - t_l[1]) <= snap_dock_tol:
                    left_pts[-1] = t_l
                if math.hypot(right_pts[-1][0] - t_r[0], right_pts[-1][1] - t_r[1]) <= snap_dock_tol:
                    right_pts[-1] = t_r

            left_ids = []
            right_ids = []
            center_xyz = []
            center_zs = []
            global_st = []
            n_cpts = len(center_pts)
            for idx_pt, (cx_p, cy_p) in enumerate(center_pts):
                if idx_pt == 0 and start_dock is not None:
                    cz = float(start_dock['z'])
                elif idx_pt == n_cpts - 1 and end_dock is not None:
                    cz = float(end_dock['z'])
                else:
                    cz = _sample_rule_z(c['z_rule'], c['fixed_z'], cx_p, cy_p)
                center_zs.append(float(cz))
                global_st.append(float(ia + local_st[idx_pt]))
                center_xyz.append((float(cx_p), float(cy_p), float(cz)))
                lid_p = _add_vertex(left_pts[idx_pt][0], left_pts[idx_pt][1], cz, priority=True)
                rid_p = _add_vertex(right_pts[idx_pt][0], right_pts[idx_pt][1], cz, priority=True)
                left_ids.append(lid_p)
                right_ids.append(rid_p)
                if idx_pt == 0 and start_dock is not None:
                    start_dock['vids'].extend([lid_p, rid_p])
                if idx_pt == n_cpts - 1 and end_dock is not None:
                    end_dock['vids'].extend([lid_p, rid_p])

            c['emitted_intervals'].append({
                's0': float(ia),
                's1': float(ib),
                'st': global_st,
                'cz': center_zs,
            })

            c_edge_lyr = f"CORRIDOR_{c['corridor_type'].upper()}_EDGE"
            c_ctr_lyr = f"CORRIDOR_{c['corridor_type'].upper()}_CENTER"
            _add_breakline(center_xyz, c_ctr_lyr, c['corridor_type'], 'centerline', closed=False)

            cur_l_ids = []
            cur_r_ids = []
            for i in range(len(center_pts) - 1):
                l0, l1 = left_ids[i], left_ids[i + 1]
                r0, r1 = right_ids[i], right_ids[i + 1]
                gs_mid = ia + 0.5 * (local_st[i] + local_st[i + 1])

                left_open = any(
                    (o_sgn > 0.0 and o_lo + 1e-2 < gs_mid < o_hi - 1e-2)
                    for (o_lo, o_hi, o_sgn) in c['side_openings']
                )
                right_open = any(
                    (o_sgn < 0.0 and o_lo + 1e-2 < gs_mid < o_hi - 1e-2)
                    for (o_lo, o_hi, o_sgn) in c['side_openings']
                )
                if l0 != l1 and not left_open:
                    constraints.append((l0, l1))
                    if not cur_l_ids:
                        cur_l_ids.append(l0)
                    cur_l_ids.append(l1)
                else:
                    if len(cur_l_ids) >= 2:
                        _add_breakline_vids(cur_l_ids, c_edge_lyr, c['corridor_type'], 'outer_edge', closed=False)
                    cur_l_ids = []
                if r0 != r1 and not right_open:
                    constraints.append((r0, r1))
                    if not cur_r_ids:
                        cur_r_ids.append(r0)
                    cur_r_ids.append(r1)
                else:
                    if len(cur_r_ids) >= 2:
                        _add_breakline_vids(cur_r_ids, c_edge_lyr, c['corridor_type'], 'outer_edge', closed=False)
                    cur_r_ids = []
                if l0 != r0:
                    constraints.append((l0, r0))

                p_l0 = (vx[l0], vy[l0])
                p_r0 = (vx[r0], vy[r0])
                p_r1 = (vx[r1], vy[r1])
                p_l1 = (vx[l1], vy[l1])
                qxs = (p_l0[0], p_r0[0], p_r1[0], p_l1[0])
                qys = (p_l0[1], p_r0[1], p_r1[1], p_l1[1])
                corridor_quads.append((p_l0, p_r0, p_r1, p_l1, min(qxs), max(qxs), min(qys), max(qys)))
                corridor_quad_zones.append(c['zone_code'])

            if len(cur_l_ids) >= 2:
                _add_breakline_vids(cur_l_ids, c_edge_lyr, c['corridor_type'], 'outer_edge', closed=False)
            if len(cur_r_ids) >= 2:
                _add_breakline_vids(cur_r_ids, c_edge_lyr, c['corridor_type'], 'outer_edge', closed=False)
            if left_ids and right_ids:
                if start_dock is None:
                    _add_breakline_vids([left_ids[0], right_ids[0]], c_edge_lyr, c['corridor_type'], 'cap', closed=False)
                if end_dock is None:
                    _add_breakline_vids([left_ids[-1], right_ids[-1]], c_edge_lyr, c['corridor_type'], 'cap', closed=False)

            if left_ids[-1] != right_ids[-1]:
                constraints.append((left_ids[-1], right_ids[-1]))

    # Authoritative 3D elevation profile helpers (CL-driven Z propagation across all features)
    def _interp_profile_z(st_arr, z_arr, s_val):
        if not st_arr or not z_arr:
            return median_dtm
        sv = float(s_val)
        if sv <= st_arr[0] + 1e-9:
            return float(z_arr[0])
        if sv >= st_arr[-1] - 1e-9:
            return float(z_arr[-1])
        for i in range(len(st_arr) - 1):
            if sv <= st_arr[i + 1] + 1e-9:
                seg_l = st_arr[i + 1] - st_arr[i]
                f = max(0.0, min(1.0, (sv - st_arr[i]) / seg_l)) if seg_l > 1e-9 else 0.0
                return float(z_arr[i] + (z_arr[i + 1] - z_arr[i]) * f)
        return float(z_arr[-1])

    def _eval_polyline_xyz_z_at_station(pts_xyz, s_val):
        if not pts_xyz:
            return median_dtm
        if len(pts_xyz) == 1:
            return float(pts_xyz[0][2])
        st_2d = _polyline_vertex_stations([(p[0], p[1]) for p in pts_xyz])
        zs = [float(p[2]) for p in pts_xyz]
        return _interp_profile_z(st_2d, zs, float(s_val))

    def _eval_corridor_cl_z(corr, s_val):
        if corr is None:
            return median_dtm
        sv = max(0.0, min(float(corr['total_len']), float(s_val)))
        for iv in (corr.get('emitted_intervals') or []):
            if iv['s0'] - 0.05 <= sv <= iv['s1'] + 0.05:
                return _interp_profile_z(iv['st'], iv['cz'], sv)
        cx_c, cy_c, _, _ = polyline_point_and_tangent_at_station(corr['pts'], sv)
        return _sample_rule_z(corr['z_rule'], corr['fixed_z'], cx_c, cy_c)

    def _eval_corridor_cl_z_near_pt(corr, wx, wy):
        if corr is None:
            return median_dtm
        pr = project_point_onto_polyline(corr['pts'], float(wx), float(wy))
        return _eval_corridor_cl_z(corr, float(pr['station']))

    def _emit_primary_link_feature(sol, corr_a, corr_b, j_ctype, j_zr, j_fz, zone_code, s_open, lhs_extra, rhs_extra, link_rec=None):
        """
        Emit a Tapered Connector or Corridor Bend as a PRIMARY Z-level driver:
          - Establish authoritative CL Z along sol['center_pts'] (DTM/DSM sampled strictly along
            CL and smoothly reconciled to corr_a / corr_b CL Z at both seams, or Hermite blend,
            or fixed_z).
          - Transfer center_z[k] outward to BOTH lhs_pts[k] and rhs_pts[k] (zero cross-slope twist).
          - Insert exact opening seam vertices on lhs_pts / rhs_pts so adjacent junction/layby
            sidewall breaklines join at identical 3D (x, y, z) vertices.
        """
        a_zr = corr_a['z_rule'] if corr_a is not None else 'dtm'
        a_fz = corr_a['fixed_z'] if corr_a is not None else median_dtm
        b_zr = corr_b['z_rule'] if corr_b is not None else a_zr
        b_fz = corr_b['fixed_z'] if corr_b is not None else a_fz

        pa_cx, pa_cy = sol['handle_a_pt']
        pb_cx, pb_cy = sol['handle_b_pt']
        z_a = _eval_corridor_cl_z_near_pt(corr_a, pa_cx, pa_cy) if corr_a is not None else _sample_rule_z(a_zr, a_fz, pa_cx, pa_cy)
        z_b = _eval_corridor_cl_z_near_pt(corr_b, pb_cx, pb_cy) if corr_b is not None else _sample_rule_z(b_zr, b_fz, pb_cx, pb_cy)

        c_pts = sol['center_pts']
        l_pts = sol['lhs_pts']
        r_pts = sol['rhs_pts']
        u_p = sol['u_params']
        n_c = len(c_pts)
        st_c = _polyline_vertex_stations(c_pts)
        tot_c = st_c[-1] if st_c else 0.0

        # Compute authoritative Centreline Z profile
        if j_zr == 'fixed_z':
            center_z = [float(j_fz)] * n_c
        elif j_zr in ('dtm', 'dsm'):
            raw_cz = [_sample_rule_z(j_zr, j_fz, float(cp[0]), float(cp[1])) for cp in c_pts]
            dz0 = (z_a - raw_cz[0]) if (corr_a is not None and raw_cz) else 0.0
            dz1 = (z_b - raw_cz[-1]) if (corr_b is not None and raw_cz) else 0.0
            center_z = []
            for k in range(n_c):
                uk = float(u_p[k]) if k < len(u_p) else (float(k) / float(max(1, n_c - 1)))
                h = hermite_smooth(uk)
                center_z.append(float(raw_cz[k] + dz0 * (1.0 - h) + dz1 * h))
        else:
            center_z = []
            for k in range(n_c):
                uk = float(u_p[k]) if k < len(u_p) else (float(k) / float(max(1, n_c - 1)))
                center_z.append(float(z_a + (z_b - z_a) * hermite_smooth(uk)))

        # Emit centreline vertices & constraints
        c_ids = []
        c_xyz = []
        for k, (cpx, cpy) in enumerate(c_pts):
            vid = _add_vertex(cpx, cpy, center_z[k], priority=True)
            c_ids.append(vid)
            c_xyz.append((vx[vid], vy[vid], vz[vid]))
        for k in range(len(c_ids) - 1):
            if c_ids[k] != c_ids[k + 1]:
                constraints.append((c_ids[k], c_ids[k + 1]))

        def _emit_link_side(side_pts, side_sgn, extra_s_list):
            side_opens = [
                (min(float(o_lo), float(o_hi)), max(float(o_lo), float(o_hi)))
                for (o_lo, o_hi, o_sgn) in (s_open or [])
                if (o_sgn >= 0.0 if side_sgn >= 0.0 else o_sgn < 0.0)
            ]
            pts_aug = []
            for k, (px, py) in enumerate(side_pts):
                sv_k = float(st_c[k]) if k < len(st_c) else 0.0
                zk_k = float(center_z[k]) if k < len(center_z) else float(center_z[-1])
                pts_aug.append((sv_k, float(px), float(py), zk_k, k))

            ins_s = list(extra_s_list or [])
            for (o_lo, o_hi) in side_opens:
                ins_s.append(o_lo)
                ins_s.append(o_hi)
            for sv in ins_s:
                sv_c = max(0.0, min(tot_c, float(sv)))
                if any(abs(sv_c - r[0]) < 1e-3 for r in pts_aug):
                    continue
                for k in range(len(st_c) - 1):
                    if st_c[k] <= sv_c <= st_c[k + 1] + 1e-9:
                        seg_l = max(1e-9, st_c[k + 1] - st_c[k])
                        t = max(0.0, min(1.0, (sv_c - st_c[k]) / seg_l))
                        ix = side_pts[k][0] + (side_pts[k + 1][0] - side_pts[k][0]) * t
                        iy = side_pts[k][1] + (side_pts[k + 1][1] - side_pts[k][1]) * t
                        iz = center_z[k] + (center_z[k + 1] - center_z[k]) * t
                        pts_aug.append((sv_c, float(ix), float(iy), float(iz), -1))
                        break
            pts_aug.sort(key=lambda r: r[0])

            orig_ids = [None] * len(side_pts)
            all_ids = []
            all_xyz = []
            all_s = []
            for (sv, px, py, zk, orig_idx) in pts_aug:
                vid = _add_vertex(px, py, zk, priority=True)
                all_ids.append(vid)
                all_xyz.append((vx[vid], vy[vid], vz[vid]))
                all_s.append(sv)
                if orig_idx >= 0:
                    orig_ids[orig_idx] = vid

            edge_id_chains = []
            cur_ids = []
            for k in range(len(all_ids) - 1):
                is_open = False
                if side_opens:
                    sm = 0.5 * (all_s[k] + all_s[k + 1])
                    is_open = any((o_lo + 1e-2 < sm < o_hi - 1e-2) for (o_lo, o_hi) in side_opens)
                if all_ids[k] != all_ids[k + 1] and not is_open:
                    constraints.append((all_ids[k], all_ids[k + 1]))
                    if not cur_ids:
                        cur_ids.append(all_ids[k])
                    cur_ids.append(all_ids[k + 1])
                else:
                    if len(cur_ids) >= 2:
                        edge_id_chains.append(cur_ids)
                    cur_ids = []
            if len(cur_ids) >= 2:
                edge_id_chains.append(cur_ids)
            return orig_ids, all_xyz, edge_id_chains

        l_ids, l_xyz, l_id_chains = _emit_link_side(l_pts, 1.0, lhs_extra)
        r_ids, r_xyz, r_id_chains = _emit_link_side(r_pts, -1.0, rhs_extra)

        n_sync = min(len(l_ids), len(c_ids), len(r_ids))
        for k in range(n_sync):
            if l_ids[k] is not None and c_ids[k] is not None and l_ids[k] != c_ids[k]:
                constraints.append((l_ids[k], c_ids[k]))
            if c_ids[k] is not None and r_ids[k] is not None and c_ids[k] != r_ids[k]:
                constraints.append((c_ids[k], r_ids[k]))

        j_edge_lyr = f'JUNCTION_{j_ctype.upper()}_EDGE'
        j_ctr_lyr = f'JUNCTION_{j_ctype.upper()}_CENTER'
        for ch_ids in l_id_chains:
            _add_breakline_vids(ch_ids, j_edge_lyr, j_ctype, 'outer_edge', closed=False)
        for ch_ids in r_id_chains:
            _add_breakline_vids(ch_ids, j_edge_lyr, j_ctype, 'outer_edge', closed=False)
        _add_breakline_vids(c_ids, j_ctr_lyr, j_ctype, 'centerline', closed=False)
        if l_ids and c_ids and r_ids:
            _add_breakline_vids([l_ids[0], c_ids[0], r_ids[0]], j_edge_lyr, j_ctype, 'cap', closed=False)
            _add_breakline_vids([l_ids[-1], c_ids[-1], r_ids[-1]], j_edge_lyr, j_ctype, 'cap', closed=False)

        if link_rec is not None:
            link_rec['emitted_st_c'] = st_c
            link_rec['emitted_cz'] = center_z
            link_rec['emitted_lhs_xyz'] = l_xyz
            link_rec['emitted_rhs_xyz'] = r_xyz
            link_rec['emitted_center_xyz'] = c_xyz

        ring_p = sol['polygon_ring']
        if len(ring_p) >= 4:
            ext_p = list(ring_p[:-1])
            pxs = [p[0] for p in ext_p]
            pys = [p[1] for p in ext_p]
            apron_records.append({
                'exterior': ext_p,
                'holes': [],
                'bbox': (min(pxs), max(pxs), min(pys), max(pys)),
                'zone': zone_code,
            })

    # 1H-b. Emit v4.3.8/v4.6 Tapered Connectors FIRST (PRIMARY Z-Level Drivers before Junctions & Laybys!)
    for ptc in pending_v4_taper_connectors:
        tc = ptc['tc']
        _emit_primary_link_feature(
            sol=ptc['sol'],
            corr_a=ptc['corr_a'],
            corr_b=ptc['corr_b'],
            j_ctype=tc['corridor_type'],
            j_zr=tc['z_rule'],
            j_fz=tc['fixed_z'],
            zone_code=tc['zone_code'],
            s_open=ptc.get('side_openings') or [],
            lhs_extra=ptc.get('lhs_extra_s') or [],
            rhs_extra=ptc.get('rhs_extra_s') or [],
            link_rec=mesh_link_by_id.get(tc['link_id']),
        )

    # 1H-c. Emit v4.4/v4.6 Filleted Corridor Bends SECOND (PRIMARY Z-Level Drivers before Junctions & Laybys!)
    for pcb in pending_v4_corridor_bends:
        cb = pcb['cb']
        _emit_primary_link_feature(
            sol=pcb['sol'],
            corr_a=pcb['corr_a'],
            corr_b=pcb['corr_b'],
            j_ctype=cb['corridor_type'],
            j_zr=cb['z_rule'],
            j_fz=cb['fixed_z'],
            zone_code=cb['zone_code'],
            s_open=pcb.get('side_openings') or [],
            lhs_extra=pcb.get('lhs_extra_s') or [],
            rhs_extra=pcb.get('rhs_extra_s') or [],
            link_rec=mesh_link_by_id.get(cb['link_id']),
        )

    # Authoritative continuous Z evaluator along ANY kerb boundary chain:
    # Reads exact emitted 3D edge elevation of the underlying Corridor/Bend/Taper (CL-driven!),
    # Parent Junction fillet edge, or Parent Layby outer edge.
    def _sample_kerb_member_z(kerb_chain_obj, s_k, fallback_zr, fallback_fz):
        _ex_k, _ey_k, cx_k, cy_k, _etx_k, _ety_k, _w_k = _kerb_edge_at_station(kerb_chain_obj, float(s_k))
        for m in (kerb_chain_obj.get('members') or []):
            if float(m['s_start']) - 1e-3 <= float(s_k) <= float(m['s_end']) + 1e-3:
                pk = m.get('piece_kind', 'corridor')
                loc_s = _map_kerb_member_station(m, float(s_k))
                if pk == 'corridor':
                    mc = corridor_by_id.get(m['id'])
                    if mc is not None:
                        return _eval_corridor_cl_z(mc, loc_s)
                elif pk in ('bend', 'taper'):
                    ml = mesh_link_by_id.get(m['id'])
                    if ml is not None:
                        if ml.get('emitted_st_c') and ml.get('emitted_cz'):
                            return _interp_profile_z(ml['emitted_st_c'], ml['emitted_cz'], loc_s)
                        mzr = ml.get('z_rule', 'dtm')
                        mfz = ml.get('fixed_z', median_dtm)
                        return _sample_rule_z(mzr if mzr in ('fixed_z', 'dtm', 'dsm') else 'dtm', mfz, cx_k, cy_k)
                elif pk == 'junction_lhs':
                    pj = solved_pair_junc_by_id.get(m['id']) or solved_pair_junc_by_fid.get(m.get('fid'))
                    if pj is not None:
                        if pj.get('emitted_lhs_xyz'):
                            return _eval_polyline_xyz_z_at_station(pj['emitted_lhs_xyz'], loc_s)
                        if pj.get('z_rule') == 'fixed_z':
                            return float(pj.get('fixed_z', median_dtm))
                elif pk == 'junction_rhs':
                    pj = solved_pair_junc_by_id.get(m['id']) or solved_pair_junc_by_fid.get(m.get('fid'))
                    if pj is not None:
                        if pj.get('emitted_rhs_xyz'):
                            return _eval_polyline_xyz_z_at_station(pj['emitted_rhs_xyz'], loc_s)
                        if pj.get('z_rule') == 'fixed_z':
                            return float(pj.get('fixed_z', median_dtm))
                elif pk == 'layby':
                    lbr = solved_layby_by_id.get(m['id']) or solved_layby_by_fid.get(m.get('fid'))
                    if lbr is not None:
                        if lbr.get('emitted_outer_xyz'):
                            return _eval_polyline_xyz_z_at_station(lbr['emitted_outer_xyz'], loc_s)
                        if lbr['lb'].get('z_rule') == 'fixed_z':
                            return float(lbr['lb'].get('fixed_z', median_dtm))
                break
        return _sample_rule_z(fallback_zr if fallback_zr in ('fixed_z', 'dtm', 'dsm') else 'dtm', fallback_fz, cx_k, cy_k)

    def _emit_pair_junction_entry(pv):
        vj = pv['vj']
        sol = pv['sol']
        host_c = pv['host_c']
        branch_c = pv['branch_c']
        h_pts = pv['h_pts']
        k_chain = pv.get('kerb_chain')
        lhs_open = list(pv.get('lhs_openings') or [])
        rhs_open = list(pv.get('rhs_openings') or [])
        lhs_extra = list(pv.get('lhs_extra_s') or [])
        rhs_extra = list(pv.get('rhs_extra_s') or [])
        j_ctype = vj['corridor_type']
        j_zr = vj['z_rule']
        j_fz = vj['fixed_z']

        h_zr = host_c['z_rule'] if host_c is not None else 'dtm'
        h_fz = host_c['fixed_z'] if host_c is not None else median_dtm
        b_zr = branch_c['z_rule'] if branch_c is not None else h_zr
        b_fz = branch_c['fixed_z'] if branch_c is not None else h_fz

        b_cx, b_cy = sol['branch_seam_pt']
        if k_chain is not None and sol.get('kerb_mode'):
            z_h_l = _sample_kerb_member_z(k_chain, sol['host_s_left'], h_zr, h_fz)
            z_h_c = _sample_kerb_member_z(k_chain, sol['landing_station'], h_zr, h_fz)
            z_h_r = _sample_kerb_member_z(k_chain, sol['host_s_right'], h_zr, h_fz)
        else:
            hl_cx, hl_cy, _, _ = polyline_point_and_tangent_at_station(h_pts, sol['host_s_left'])
            hc_cx, hc_cy, _, _ = polyline_point_and_tangent_at_station(h_pts, sol['landing_station'])
            hr_cx, hr_cy, _, _ = polyline_point_and_tangent_at_station(h_pts, sol['host_s_right'])
            if host_c is not None and 'emitted_intervals' in host_c:
                z_h_l = _eval_corridor_cl_z_near_pt(host_c, hl_cx, hl_cy)
                z_h_c = _eval_corridor_cl_z_near_pt(host_c, hc_cx, hc_cy)
                z_h_r = _eval_corridor_cl_z_near_pt(host_c, hr_cx, hr_cy)
            else:
                z_h_l = _sample_rule_z(h_zr, h_fz, hl_cx, hl_cy)
                z_h_c = _sample_rule_z(h_zr, h_fz, hc_cx, hc_cy)
                z_h_r = _sample_rule_z(h_zr, h_fz, hr_cx, hr_cy)
        z_b = _eval_corridor_cl_z_near_pt(branch_c, b_cx, b_cy) if branch_c is not None else _sample_rule_z(b_zr, b_fz, b_cx, b_cy)

        u_p = sol['u_params']
        c_pts_2d = sol['center_pts']
        # When z_rule is dtm/dsm, sample strictly along junction CENTRELINE and reconcile smoothly
        # so u=0 marries flush to target landing edge Z (z0) and u=1 marries flush to branch CL Z (z1).
        cl_raw_z = None
        if j_zr in ('dtm', 'dsm') and c_pts_2d:
            cl_raw_z = [_sample_rule_z(j_zr, j_fz, float(cp[0]), float(cp[1])) for cp in c_pts_2d]

        def _eval_junc_z(uk, z0, z1):
            if j_zr == 'fixed_z':
                return float(j_fz)
            h = hermite_smooth(uk)
            if j_zr in ('dtm', 'dsm') and cl_raw_z:
                z_cl_u = _interp_profile_z(u_p, cl_raw_z, uk)
                return float(z_cl_u + (z0 - cl_raw_z[0]) * (1.0 - h) + (z1 - cl_raw_z[-1]) * h)
            return float(z0 + (z1 - z0) * h)

        def _emit_openable_j_chain(pts_2d, u_list, z0, z1, openings=None, extra_s=None):
            openings = openings or []
            extra_s = extra_s or []
            base_s = _polyline_vertex_stations(pts_2d)
            tot_l = base_s[-1] if base_s else 0.0
            pts_aug = []
            for k, (px, py) in enumerate(pts_2d):
                uk = float(u_list[k]) if k < len(u_list) else (float(k) / float(max(1, len(pts_2d) - 1)))
                pts_aug.append((float(base_s[k]), float(px), float(py), uk, k))
            ins_s = list(extra_s)
            for (o_lo, o_hi) in openings:
                ins_s.append(float(o_lo))
                ins_s.append(float(o_hi))
            for sv in ins_s:
                sv = max(0.0, min(tot_l, float(sv)))
                if any(abs(sv - item_a[0]) < 1e-3 for item_a in pts_aug):
                    continue
                for k in range(len(base_s) - 1):
                    if base_s[k] <= sv <= base_s[k + 1] + 1e-9:
                        seg_l = max(1e-9, base_s[k + 1] - base_s[k])
                        t = max(0.0, min(1.0, (sv - base_s[k]) / seg_l))
                        ix = pts_2d[k][0] + (pts_2d[k + 1][0] - pts_2d[k][0]) * t
                        iy = pts_2d[k][1] + (pts_2d[k + 1][1] - pts_2d[k][1]) * t
                        u0 = float(u_list[k]) if k < len(u_list) else (float(k) / float(max(1, len(pts_2d) - 1)))
                        u1 = float(u_list[k + 1]) if (k + 1) < len(u_list) else (float(k + 1) / float(max(1, len(pts_2d) - 1)))
                        pts_aug.append((sv, float(ix), float(iy), u0 + (u1 - u0) * t, -1))
                        break
            pts_aug.sort(key=lambda r: r[0])

            orig_ids = [None] * len(pts_2d)
            all_ids = []
            all_xyz = []
            all_s = []
            for (sv, px, py, uk, orig_idx) in pts_aug:
                zk = _eval_junc_z(uk, z0, z1)
                vid = _add_vertex(px, py, zk, priority=True)
                all_ids.append(vid)
                all_xyz.append((vx[vid], vy[vid], vz[vid]))
                all_s.append(sv)
                if orig_idx >= 0:
                    orig_ids[orig_idx] = vid

            edge_id_chains = []
            cur_ids = []
            for k in range(len(all_ids) - 1):
                is_open = False
                if openings:
                    sm = 0.5 * (all_s[k] + all_s[k + 1])
                    is_open = any((o_lo + 1e-2 < sm < o_hi - 1e-2) for (o_lo, o_hi) in openings)
                if all_ids[k] != all_ids[k + 1] and not is_open:
                    constraints.append((all_ids[k], all_ids[k + 1]))
                    if not cur_ids:
                        cur_ids.append(all_ids[k])
                    cur_ids.append(all_ids[k + 1])
                else:
                    if len(cur_ids) >= 2:
                        edge_id_chains.append(cur_ids)
                    cur_ids = []
            if len(cur_ids) >= 2:
                edge_id_chains.append(cur_ids)
            return orig_ids, all_ids, all_xyz, edge_id_chains

        l_ids, _l_all, l_xyz, l_id_chains = _emit_openable_j_chain(sol['lhs_pts'], u_p, z_h_l, z_b, openings=lhs_open, extra_s=lhs_extra)
        c_ids, c_all, c_xyz, _ = _emit_openable_j_chain(sol['center_pts'], u_p, z_h_c, z_b, openings=[], extra_s=[])
        r_ids, _r_all, r_xyz, r_id_chains = _emit_openable_j_chain(sol['rhs_pts'], u_p, z_h_r, z_b, openings=rhs_open, extra_s=rhs_extra)

        n_sync = min(len(l_ids), len(c_ids), len(r_ids))
        for k in range(n_sync):
            if l_ids[k] is not None and c_ids[k] is not None and l_ids[k] != c_ids[k]:
                constraints.append((l_ids[k], c_ids[k]))
            if c_ids[k] is not None and r_ids[k] is not None and c_ids[k] != r_ids[k]:
                constraints.append((c_ids[k], r_ids[k]))

        j_edge_lyr = f'JUNCTION_{j_ctype.upper()}_EDGE'
        j_ctr_lyr = f'JUNCTION_{j_ctype.upper()}_CENTER'
        for ch_ids in l_id_chains:
            _add_breakline_vids(ch_ids, j_edge_lyr, j_ctype, 'outer_edge', closed=False)
        for ch_ids in r_id_chains:
            _add_breakline_vids(ch_ids, j_edge_lyr, j_ctype, 'outer_edge', closed=False)
        _add_breakline_vids(c_all, j_ctr_lyr, j_ctype, 'centerline', closed=False)
        if l_ids and c_ids and r_ids:
            _add_breakline_vids([l_ids[-1], c_ids[-1], r_ids[-1]], j_edge_lyr, j_ctype, 'cap', closed=False)

        pj_rec = solved_pair_junc_by_fid.get(vj['fid'])
        if pj_rec is not None:
            pj_rec['emitted_lhs_xyz'] = l_xyz
            pj_rec['emitted_rhs_xyz'] = r_xyz
            pj_rec['emitted_center_xyz'] = c_xyz

        ring_p = sol['polygon_ring']
        if len(ring_p) >= 4:
            ext_p = list(ring_p[:-1])
            pxs = [p[0] for p in ext_p]
            pys = [p[1] for p in ext_p]
            apron_records.append({
                'exterior': ext_p,
                'holes': [],
                'bbox': (min(pxs), max(pxs), min(pys), max(pys)),
                'zone': vj['zone_code'],
            })

    def _emit_composite_layby_entry(pcl):
        lb = pcl['lb']
        sol = pcl['sol']
        p_seed = pcl.get('parent_seed')
        k_chain_lb = pcl.get('kerb_chain')
        outer_open = list(pcl.get('outer_openings') or [])
        outer_extra = list(pcl.get('outer_extra_s') or [])
        j_ctype = lb['corridor_type']
        j_zr = lb.get('z_rule', 'blend')
        j_fz = lb.get('fixed_z', median_dtm)
        p_zr = p_seed['z_rule'] if (p_seed is not None and 'z_rule' in p_seed) else 'dtm'
        p_fz = p_seed['fixed_z'] if (p_seed is not None and 'fixed_z' in p_seed) else median_dtm
        in_pts = sol.get('inner_edge') or []
        out_pts = sol.get('outer_edge') or []
        ctr_pts = sol.get('center_pts') or []
        samp_s = sol.get('sample_stations') or []
        n_lb = min(len(in_pts), len(out_pts), len(ctr_pts))
        if n_lb < 2:
            return
        in_ids = []
        out_ids = []
        for k in range(n_lb):
            cx_k, cy_k = ctr_pts[k]
            # Laybys ALWAYS adopt their parent corridor/bend/taper/junction kerb edge Z
            # (derived from primary CL drivers), unless explicitly pinned to fixed_z.
            if j_zr == 'fixed_z':
                zk = j_fz
            elif k_chain_lb is not None and k < len(samp_s):
                zk = _sample_kerb_member_z(k_chain_lb, samp_s[k], p_zr, p_fz)
            elif p_seed is not None and 'emitted_intervals' in p_seed:
                zk = _eval_corridor_cl_z_near_pt(p_seed, cx_k, cy_k)
            else:
                zk = _sample_rule_z(p_zr, p_fz, cx_k, cy_k)
            iid = _add_vertex(in_pts[k][0], in_pts[k][1], zk, priority=True)
            oid = _add_vertex(out_pts[k][0], out_pts[k][1], zk, priority=True)
            in_ids.append(iid)
            out_ids.append(oid)
            if k == 0 and pcl.get('docked_start_docks'):
                for d_rec in pcl['docked_start_docks']:
                    for d_vid in d_rec.get('vids') or []:
                        vz[d_vid] = float(zk)
            if k == n_lb - 1 and pcl.get('docked_end_docks'):
                for d_rec in pcl['docked_end_docks']:
                    for d_vid in d_rec.get('vids') or []:
                        vz[d_vid] = float(zk)

        # Cross-rungs connecting inner kerb edge to outer layby edge (watertight TIN)
        for k in range(n_lb):
            if in_ids[k] != out_ids[k]:
                constraints.append((in_ids[k], out_ids[k]))

        # Assemble continuous outer boundary polyline (matches outer_boundary_pts 1:1)
        base_b_pts = []
        base_b_z = []
        base_b_vid = []
        if sol.get('square_start') and in_ids[0] != out_ids[0]:
            base_b_pts.append((float(in_pts[0][0]), float(in_pts[0][1])))
            base_b_z.append(float(vz[in_ids[0]]))
            base_b_vid.append(in_ids[0])
        for k in range(n_lb):
            base_b_pts.append((float(out_pts[k][0]), float(out_pts[k][1])))
            base_b_z.append(float(vz[out_ids[k]]))
            base_b_vid.append(out_ids[k])
        if sol.get('square_end') and in_ids[-1] != out_ids[-1]:
            base_b_pts.append((float(in_pts[-1][0]), float(in_pts[-1][1])))
            base_b_z.append(float(vz[in_ids[-1]]))
            base_b_vid.append(in_ids[-1])

        base_s = _polyline_vertex_stations(base_b_pts)
        tot_b = base_s[-1] if base_s else 0.0
        aug_b = [(float(base_s[k]), base_b_pts[k][0], base_b_pts[k][1], base_b_z[k], base_b_vid[k]) for k in range(len(base_b_pts))]
        ins_s = list(outer_extra)
        for (o_lo, o_hi) in outer_open:
            ins_s.append(float(o_lo))
            ins_s.append(float(o_hi))
        for sv in ins_s:
            sv = max(0.0, min(tot_b, float(sv)))
            if any(abs(sv - item_b[0]) < 1e-3 for item_b in aug_b):
                continue
            for k in range(len(base_s) - 1):
                if base_s[k] <= sv <= base_s[k + 1] + 1e-9:
                    seg_l = max(1e-9, base_s[k + 1] - base_s[k])
                    t = max(0.0, min(1.0, (sv - base_s[k]) / seg_l))
                    ix = base_b_pts[k][0] + (base_b_pts[k + 1][0] - base_b_pts[k][0]) * t
                    iy = base_b_pts[k][1] + (base_b_pts[k + 1][1] - base_b_pts[k][1]) * t
                    iz = base_b_z[k] + (base_b_z[k + 1] - base_b_z[k]) * t
                    vid_ins = _add_vertex(ix, iy, iz, priority=True)
                    aug_b.append((sv, float(ix), float(iy), float(iz), vid_ins))
                    break
        aug_b.sort(key=lambda r: r[0])

        j_edge_lyr = f'JUNCTION_{j_ctype.upper()}_EDGE'
        cur_ids = []
        for k in range(len(aug_b) - 1):
            is_open = False
            if outer_open:
                sm = 0.5 * (aug_b[k][0] + aug_b[k + 1][0])
                is_open = any((o_lo + 1e-2 < sm < o_hi - 1e-2) for (o_lo, o_hi) in outer_open)
            v0 = aug_b[k][4]
            v1 = aug_b[k + 1][4]
            if v0 != v1 and not is_open:
                constraints.append((v0, v1))
                if not cur_ids:
                    cur_ids.append(v0)
                cur_ids.append(v1)
            else:
                if len(cur_ids) >= 2:
                    _add_breakline_vids(cur_ids, j_edge_lyr, j_ctype, 'outer_edge', closed=False)
                cur_ids = []
        if len(cur_ids) >= 2:
            _add_breakline_vids(cur_ids, j_edge_lyr, j_ctype, 'outer_edge', closed=False)

        lbr = pcl.get('lbr') or solved_layby_by_fid.get(lb['fid'])
        if lbr is not None:
            lbr['emitted_outer_xyz'] = [(vx[r[4]], vy[r[4]], vz[r[4]]) for r in aug_b]

        ring_p = sol.get('polygon_ring') or []
        if len(ring_p) >= 4:
            ext_p = list(ring_p[:-1])
            pxs = [p[0] for p in ext_p]
            pys = [p[1] for p in ext_p]
            apron_records.append({
                'exterior': ext_p,
                'holes': [],
                'bbox': (min(pxs), max(pxs), min(pys), max(pys)),
                'zone': lb.get('zone_code', 1),
            })

    # 1H / 1H-d. Emit Pair Junctions & Composite Laybys in EXACT TOPOLOGICAL DEPENDENCY ORDER
    # so every junction landing on a layby/junction and every layby wrapping around a junction
    # reads the exact already-emitted 3D edge elevation of its parent feature!
    pv_by_fid = {int(pv['vj']['fid']): pv for pv in pending_v4_pair_junctions}
    pcl_by_fid = {int(pcl['lb']['fid']): pcl for pcl in pending_composite_laybys}
    emitted_pv_fids = set()
    emitted_pcl_fids = set()
    for item in ordered_conn_items:
        it_fid = int(item.get('fid', -1))
        if item['item_kind'] == 'junction' and it_fid in pv_by_fid and it_fid not in emitted_pv_fids:
            emitted_pv_fids.add(it_fid)
            _emit_pair_junction_entry(pv_by_fid[it_fid])
        elif item['item_kind'] == 'layby' and it_fid in pcl_by_fid and it_fid not in emitted_pcl_fids:
            emitted_pcl_fids.add(it_fid)
            _emit_composite_layby_entry(pcl_by_fid[it_fid])
    for pv in pending_v4_pair_junctions:
        if int(pv['vj']['fid']) not in emitted_pv_fids:
            _emit_pair_junction_entry(pv)
    for pcl in pending_composite_laybys:
        if int(pcl['lb']['fid']) not in emitted_pcl_fids:
            _emit_composite_layby_entry(pcl)

    for pa in pending_aprons:
        js = pa['js']
        apron = pa['apron']
        main_c = pa['main_c']
        branch_c = pa['branch_c']
        jx, jy = js['join_x'], js['join_y']
        j_zr = js['z_rule']
        j_fz = js['fixed_z']
        j_ctype = js['corridor_type']

        m_zr = main_c['z_rule'] if main_c is not None else 'dtm'
        m_fz = main_c['fixed_z'] if main_c is not None else median_dtm
        b_zr = branch_c['z_rule'] if branch_c is not None else m_zr
        b_fz = branch_c['fixed_z'] if branch_c is not None else m_fz

        m_neg_cx = jx + js['main_tx'] * apron['main_s_offset_neg']
        m_neg_cy = jy + js['main_ty'] * apron['main_s_offset_neg']
        m_pos_cx = jx + js['main_tx'] * apron['main_s_offset_pos']
        m_pos_cy = jy + js['main_ty'] * apron['main_s_offset_pos']
        b_clip_cx, b_clip_cy = apron['cap_center']

        z_m_neg = _eval_corridor_cl_z_near_pt(main_c, m_neg_cx, m_neg_cy) if main_c is not None else _sample_rule_z(m_zr, m_fz, m_neg_cx, m_neg_cy)
        z_m_pos = _eval_corridor_cl_z_near_pt(main_c, m_pos_cx, m_pos_cy) if main_c is not None else _sample_rule_z(m_zr, m_fz, m_pos_cx, m_pos_cy)
        z_b_end = _eval_corridor_cl_z_near_pt(branch_c, b_clip_cx, b_clip_cy) if branch_c is not None else _sample_rule_z(b_zr, b_fz, b_clip_cx, b_clip_cy)

        def _emit_arc(arc_pts, z0, z1):
            ids = []
            m = max(1, len(arc_pts) - 1)
            for k, (px, py) in enumerate(arc_pts):
                if j_zr == 'fixed_z':
                    zk = j_fz
                else:
                    zk = z0 + (z1 - z0) * hermite_smooth(float(k) / float(m))
                ids.append(_add_vertex(px, py, zk, priority=True))
            for k in range(len(ids) - 1):
                if ids[k] != ids[k + 1]:
                    constraints.append((ids[k], ids[k + 1]))
            return ids

        neg_ids = _emit_arc(apron['arc_neg'], z_m_neg, z_b_end)
        pos_ids = _emit_arc(apron['arc_pos'], z_m_pos, z_b_end)
        if neg_ids and pos_ids and neg_ids[-1] != pos_ids[-1]:
            constraints.append((neg_ids[-1], pos_ids[-1]))

        j_edge_lyr = f'JUNCTION_{j_ctype.upper()}_EDGE'
        _add_breakline_vids(neg_ids, j_edge_lyr, j_ctype, 'outer_edge', closed=False)
        _add_breakline_vids(pos_ids, j_edge_lyr, j_ctype, 'outer_edge', closed=False)
        if neg_ids and pos_ids:
            _add_breakline_vids([neg_ids[-1], pos_ids[-1]], j_edge_lyr, j_ctype, 'cap', closed=False)

        ring_p = apron['polygon_ring']
        if len(ring_p) >= 4:
            ext_p = list(ring_p[:-1])
            pxs = [p[0] for p in ext_p]
            pys = [p[1] for p in ext_p]
            apron_records.append({
                'exterior': ext_p,
                'holes': [],
                'bbox': (min(pxs), max(pxs), min(pys), max(pys)),
                'zone': js['zone_code'],
            })

    tramline_vertex_count = len(vx) - tramline_vert_start
    corridor_clearance = max(0.35, min(cell_base * 0.45, float(min_cell_size) * 0.35))
    if roundabout_records or pending_aprons or pending_v4_pair_junctions or pending_v4_taper_connectors or pending_v4_corridor_bends or layby_specs or solved_rb_arms or solved_v4_rb_slips:
        feedback.pushInfo(
            f'Solved connections: {len(pending_v4_pair_junctions)} v4.0 pair junction(s), '
            f'{len(pending_v4_taper_connectors)} tapered connector(s), '
            f'{len(pending_v4_corridor_bends)} corridor bend(s), '
            f'{solved_v4_rb_slips} v4.0 roundabout slip(s), '
            f'{len(pending_aprons)} legacy/auto junction(s) ({auto_added_juncs} auto-detected), '
            f'{len(roundabout_records)} roundabout(s), {len(layby_specs)} layby(s)'
        )
    feedback.setProgress(38)

    # 2. Common-Area Polygons -> Rotated Uniform Grid + Resampled Constrained Perimeter
    poly_vert_start = len(vx)
    if polygon_layer is not None:
        src_crs = polygon_layer.crs()
        xform = (
            QgsCoordinateTransform(src_crs, target_crs, QgsProject.instance())
            if src_crs.isValid() and src_crs != target_crs
            else None
        )
        for qf in polygon_layer.getFeatures():
            if feedback.isCanceled():
                raise QgsProcessingException('Canceled by user.')
            geom = QgsGeometry(qf.geometry())
            if geom.isNull() or geom.isEmpty() or geom.type() != QgsWkbTypes.PolygonGeometry:
                continue
            if xform is not None:
                geom.transform(xform)

            c_type = _safe_str(qf, field_map.get('type', 'corridor_type'), 'common_area')
            def_dens = DEFAULT_POLY_DENSITIES.get(c_type, 10.0)
            grid_dens = max(0.5, _safe_float(qf, field_map.get('grid_density', 'grid_density_m'), def_dens))
            grid_rot = _safe_float(qf, field_map.get('grid_rotation', 'grid_rotation_deg'), 0.0)
            z_rule = _safe_str(qf, field_map.get('z_rule', 'z_rule'), 'dtm')
            fixed_z_val = _safe_float(qf, field_map.get('fixed_z', 'fixed_z'), median_dtm)
            zone_code = (CORRIDOR_TYPES.index(c_type) + 1) if c_type in CORRIDOR_TYPES else 6

            parts = geom.asMultiPolygon() if geom.isMultipart() else [geom.asPolygon()]
            for poly_rings in parts:
                if not poly_rings or len(poly_rings[0]) < 3:
                    continue
                ext_raw = [(p.x(), p.y()) for p in poly_rings[0]]
                hole_rings = [[(p.x(), p.y()) for p in hr] for hr in poly_rings[1:] if len(hr) >= 3]
                ext_resampled = _resample_closed_polygon(ext_raw, grid_dens)
                if len(ext_resampled) < 3:
                    continue

                ex_xs = [p[0] for p in ext_resampled]
                ex_ys = [p[1] for p in ext_resampled]
                polygon_records.append({
                    'exterior': ext_resampled,
                    'holes': hole_rings,
                    'bbox': (min(ex_xs), max(ex_xs), min(ex_ys), max(ex_ys)),
                    'zone': zone_code,
                })

                # Register boundary vertices & constrained perimeter edges (skipping inside corridor tramlines)
                ring_ids = []
                poly_bl_xyz = []
                for (bx, by) in ext_resampled:
                    bz = _sample_rule_z(z_rule, fixed_z_val, bx, by)
                    poly_bl_xyz.append((bx, by, bz))
                    if any(_point_in_quad(bx, by, q, corridor_clearance * 0.5) for q in corridor_quads):
                        ring_ids.append(None)
                        continue
                    ring_ids.append(_add_vertex(bx, by, bz))
                _add_breakline(poly_bl_xyz, f'POLYGON_{c_type.upper()}_EDGE', c_type, 'polygon_edge', closed=True)

                m_ring = len(ring_ids)
                for i in range(m_ring):
                    a_id = ring_ids[i]
                    b_id = ring_ids[(i + 1) % m_ring]
                    if a_id is not None and b_id is not None and a_id != b_id:
                        constraints.append((a_id, b_id))

                # Uniform rotated interior lattice (skip when only generating 3D breaklines)
                if not breaklines_only:
                    interior_pts = _build_rotated_polygon_grid(
                        exterior=ext_resampled,
                        holes=hole_rings,
                        density_m=grid_dens,
                        rotation_deg=grid_rot,
                        bounds=bounds,
                        corridor_quads=corridor_quads,
                        corridor_clearance=corridor_clearance,
                    )
                    for (ix, iy) in interior_pts:
                        iz = _sample_rule_z(z_rule, fixed_z_val, ix, iy)
                        _add_vertex(ix, iy, iz)

    polygon_grid_vertex_count = len(vx) - poly_vert_start
    feedback.setProgress(52)

    if breaklines_only:
        if float(join_weld_tolerance_m) > 0.0 and len(vx) > 3:
            w_vx, w_vy, w_vz, _w_con, _w_cnt, w_remap = weld_mesh_vertices_and_constraints(
                vx,
                vy,
                vz,
                constraints,
                vert_priority,
                weld_tol_m=float(join_weld_tolerance_m),
                return_remap=True,
            )
            _finalize_breaklines_after_weld(w_remap, w_vx, w_vy, w_vz)
        else:
            _finalize_breaklines_after_weld(None, vx, vy, vz)
        feedback.pushInfo(f'Extracted {len(breaklines):,} 3D breakline polyline(s) in {target_crs.authid()}')
        feedback.setProgress(90)
        return {
            'breaklines': breaklines,
            'bounds': bounds,
            'target_crs': target_crs,
            'target_wkt': target_wkt,
        }

    # 3. Exterior Curvature-Filtered Sparse TIN Points (Unbalanced — NO 2:1 fan overhead!)
    min_sz_cells = max(1, min(32, 1 << max(0, int(round(math.log2(max(1.0, float(min_cell_size) / cell_base)))))))
    max_sz_cells = max(min_sz_cells, min(128, 1 << max(0, int(round(math.log2(max(1.0, float(max_cell_size) / cell_base)))))))

    def _cell_planar_err(c0, r0, sz):
        z00 = exterior_arr[r0, c0]
        z10 = exterior_arr[r0, c0 + sz]
        z01 = exterior_arr[r0 + sz, c0]
        z11 = exterior_arr[r0 + sz, c0 + sz]
        sub_z = exterior_arr[r0:r0 + sz + 1, c0:c0 + sz + 1]
        t = np.linspace(0.0, 1.0, sz + 1)
        tx, ty = np.meshgrid(t, t)
        z_plane = (
            z00 * (1.0 - tx) * (1.0 - ty)
            + z10 * tx * (1.0 - ty)
            + z01 * (1.0 - tx) * ty
            + z11 * tx * ty
        )
        return float(np.max(np.abs(sub_z - z_plane)))

    ext_rc_set = {(0, 0), (0, grid_n), (grid_n, 0), (grid_n, grid_n)}
    stack = [(0, 0, grid_n)]
    while stack:
        c0, r0, sz = stack.pop()
        needs_split = sz > min_sz_cells and (
            sz > max_sz_cells or _cell_planar_err(c0, r0, sz) > float(curvature_threshold)
        )
        if needs_split:
            h = sz // 2
            stack.append((c0 + h, r0 + h, h))
            stack.append((c0, r0 + h, h))
            stack.append((c0 + h, r0, h))
            stack.append((c0, r0, h))
        else:
            ext_rc_set.add((r0, c0))
            ext_rc_set.add((r0, c0 + sz))
            ext_rc_set.add((r0 + sz, c0))
            ext_rc_set.add((r0 + sz, c0 + sz))

    # Impose tramlines, junction aprons, roundabout rings & polygons:
    # REMOVE exterior points inside carriageways, while RETAINING DTM/DSM terrain inside roundabout islands!
    ext_vert_start = len(vx)
    poly_clearance = max(0.35, min(cell_base * 0.4, float(min_cell_size) * 0.35))
    removed_exterior = 0
    island_hit = [False] * len(roundabout_records)
    for (r, c) in sorted(ext_rc_set):
        if not valid_mask[r, c]:
            continue
        u = float(c) / float(grid_n)
        v = 1.0 - (float(r) / float(grid_n))
        wx = min_x + u * extent_w
        wy = min_y + v * extent_h

        # Check roundabouts first: purge annular carriageway ring, retain central island with island_surface Z
        in_rb_ring = False
        island_z_override = None
        for rb_idx, rb in enumerate(roundabout_records):
            dist_rb = math.hypot(wx - rb['cx'], wy - rb['cy'])
            if rb['r_in'] - corridor_clearance <= dist_rb <= rb['r_out'] + corridor_clearance:
                in_rb_ring = True
                break
            if dist_rb < rb['r_in'] - corridor_clearance:
                island_hit[rb_idx] = True
                island_z_override = float(dtm_clean[r, c] if rb['island_surface'] == 'dtm' else dsm_clean[r, c])
                break
        if in_rb_ring:
            removed_exterior += 1
            continue
        if island_z_override is not None:
            _add_vertex(wx, wy, island_z_override)
            continue

        if any(_point_in_quad(wx, wy, q, corridor_clearance) for q in corridor_quads):
            removed_exterior += 1
            continue
        if any(_point_in_poly_record(wx, wy, ap, corridor_clearance) for ap in apron_records):
            removed_exterior += 1
            continue
        if any(_point_in_poly_record(wx, wy, pr, poly_clearance) for pr in polygon_records):
            removed_exterior += 1
            continue
        _add_vertex(wx, wy, float(exterior_arr[r, c]))

    # Guarantee every roundabout central island & dual-slip splitter island has at least one DTM/DSM crown vertex
    for rb_idx, rb in enumerate(roundabout_records):
        if not island_hit[rb_idx] and rb['r_in'] > corridor_clearance * 1.2:
            if min_x <= rb['cx'] <= max_x and min_y <= rb['cy'] <= max_y:
                iz = _bilinear_sample(
                    dtm_clean if rb['island_surface'] == 'dtm' else dsm_clean,
                    bounds,
                    rb['cx'],
                    rb['cy'],
                )
                _add_vertex(rb['cx'], rb['cy'], iz)
    for ap in apron_records:
        for hr in ap.get('holes') or []:
            if len(hr) >= 3:
                h_cx = sum(p[0] for p in hr) / float(len(hr))
                h_cy = sum(p[1] for p in hr) / float(len(hr))
                if min_x <= h_cx <= max_x and min_y <= h_cy <= max_y and _point_in_ring(h_cx, h_cy, hr):
                    iz = _bilinear_sample(
                        dtm_clean if ap.get('island_surface', 'dsm') == 'dtm' else dsm_clean,
                        bounds,
                        h_cx,
                        h_cy,
                    )
                    _add_vertex(h_cx, h_cy, iz)

    exterior_tin_vertex_count = len(vx) - ext_vert_start
    feedback.pushInfo(
        f'TIN point cloud: {tramline_vertex_count:,} tramline/connection + {polygon_grid_vertex_count:,} polygon grid + '
        f'{exterior_tin_vertex_count:,} exterior/island pts ({removed_exterior:,} interior grid pts removed)'
    )
    feedback.setProgress(66)

    # 3B. Pre-CDT Spatial Seam Vertex Welding & Constrained Edge Cleanup (synced with 3D Breaklines)
    if float(join_weld_tolerance_m) > 0.0 and len(vx) > 3:
        vx, vy, vz, constraints, welded_cnt, weld_remap = weld_mesh_vertices_and_constraints(
            vx,
            vy,
            vz,
            constraints,
            vert_priority,
            weld_tol_m=float(join_weld_tolerance_m),
            return_remap=True,
        )
        _finalize_breaklines_after_weld(weld_remap, vx, vy, vz)
        if welded_cnt > 0:
            feedback.pushInfo(
                f'Seam weld pass (tol {float(join_weld_tolerance_m):.2f}m): '
                f'welded {welded_cnt:,} near-coincident vertices & cleaned overlapping join edges'
            )
    else:
        _finalize_breaklines_after_weld(None, vx, vy, vz)

    # 4. Direct Watertight Constrained Delaunay Triangulation + Sloan Edge Recovery
    raw_tris = _delaunay_2d(vx, vy, bounds)
    if not raw_tris:
        raise QgsProcessingException('Delaunay triangulation produced zero triangles.')
    cdt_tris = _enforce_constrained_edges(vx, vy, raw_tris, constraints)
    feedback.setProgress(78)

    # 5. Filter NoData triangles & tag triangle zones by centroid
    triangles = []
    tri_zones = []
    for (a, b, c) in cdt_tris:
        cx = (vx[a] + vx[b] + vx[c]) / 3.0
        cy = (vy[a] + vy[b] + vy[c]) / 3.0
        rc = max(0, min(grid_n, int(round(((cx - min_x) / max(1e-9, extent_w)) * grid_n))))
        rr = max(0, min(grid_n, int(round((1.0 - ((cy - min_y) / max(1e-9, extent_h))) * grid_n))))
        if not valid_mask[rr, rc]:
            continue

        zone = 0
        for q_idx, q in enumerate(corridor_quads):
            if _point_in_quad(cx, cy, q, 0.0):
                zone = corridor_quad_zones[q_idx]
                break
        if zone == 0:
            for ap in apron_records:
                if _point_in_poly_record(cx, cy, ap, 0.0):
                    zone = ap['zone']
                    break
        if zone == 0:
            for rb in roundabout_records:
                dist_rb = math.hypot(cx - rb['cx'], cy - rb['cy'])
                if rb['r_in'] <= dist_rb <= rb['r_out']:
                    zone = rb['zone']
                    break
        if zone == 0:
            for pr in polygon_records:
                if _point_in_poly_record(cx, cy, pr, 0.0):
                    zone = pr['zone']
                    break

        triangles.append((a, b, c))
        tri_zones.append(zone)

    coords_xyz = np.column_stack([
        np.asarray(vx, dtype=np.float64),
        np.asarray(vy, dtype=np.float64),
        np.asarray(vz, dtype=np.float64),
    ])
    uvs = np.column_stack([
        np.clip((coords_xyz[:, 0] - min_x) / max(1e-9, extent_w), 0.0, 1.0),
        np.clip((coords_xyz[:, 1] - min_y) / max(1e-9, extent_h), 0.0, 1.0),
    ])

    # Render or clip aerial image aligned to exact mesh bounding box (GeoTIFF, XYZ tiles, WMS, or baked corridors)
    base_no_ext = os.path.splitext(output_obj_path)[0]
    tex_ext = 'jpg' if texture_format.upper() == 'JPEG' else 'png'
    texture_path = f'{base_no_ext}_aerial.{tex_ext}'
    tex_w, tex_h = _clip_aerial_texture(
        aerial_layer=aerial_layer,
        corridor_layer=corridor_layer,
        polygon_layer=polygon_layer,
        bake_corridors=bake_corridors,
        target_crs=target_crs,
        target_wkt=target_wkt,
        bounds=bounds,
        output_texture_path=texture_path,
        texture_max_size=texture_max_size,
        texture_format=texture_format,
        feedback=feedback,
        junction_layer=junction_layer,
        bake_style=bake_style,
        type_field=field_map.get('type', 'corridor_type'),
        width_field=field_map.get('width', 'width_m'),
        aerial_greyscale=aerial_greyscale,
        aerial_brightness=aerial_brightness,
        aerial_transparency=aerial_transparency,
        type_colors=type_colors,
    )
    feedback.setProgress(88)

    return {
        'coords_xyz': coords_xyz,
        'uvs': uvs,
        'triangles': triangles,
        'tri_zones': tri_zones,
        'grid_n': grid_n,
        'bounds': bounds,
        'target_crs': target_crs,
        'target_wkt': target_wkt,
        'texture_path': texture_path,
        'texture_size': (tex_w, tex_h),
        'exterior_surface': exterior_surface,
        'curvature_threshold': float(curvature_threshold),
        'tramline_vertex_count': tramline_vertex_count,
        'polygon_grid_vertex_count': polygon_grid_vertex_count,
        'exterior_tin_vertex_count': exterior_tin_vertex_count,
        'breaklines': breaklines,
    }
