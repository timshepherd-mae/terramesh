# -*- coding: utf-8 -*-
"""
Pure-Python 3D Breakline DXF Exporter (AutoCAD 2000 / AC1015 3D POLYLINE) for TerraMesh Corridor Authoring v4.6.0.

Exports exact 3D (X, Y, Z) continuous tramline breaklines in the user-confirmed GeoTIFF CRS
with ZERO origin shifting:
  - Uses strictly compliant AC1015 (AutoCAD 2000) structure with unique handles, $HANDSEED,
    $MEASUREMENT, and explicit $INSUNITS (6 = Meters for metric CRS) so Autodesk Navisworks,
    AutoCAD, and Civil 3D federate 1:1 with the companion OBJ without unit scaling errors.
  - Strips all internal/external element endcaps (role == 'cap') so only continuous tramline
    kerb edges, island kerbs, polygon outlines, and optional centrelines are written.
  - Stitches touching corridor, junction, roundabout, and slip-lane edges into single
    continuous joined 3D polylines (with automatic loop closure for rings).
  - Applies user-configured breakline colour (mapped to AutoCAD ACI) and standard CAD lineweight.
"""

import math
import os


# Default hex colours by corridor type (synced with Settings -> Corridor Type Colours)
_DEFAULT_TYPE_HEX = {
    'road': '#475569',        # Road Slate
    'footpath': '#D2B48C',    # Light Brown (CSS tan)
    'water': '#0369A1',       # Existing Water Blue
    'rail': '#FF4500',        # Orange/Red (CSS orangered)
    'utility': '#A78BFA',     # Existing Pale Purple
    'common_area': '#B45309', # Common Area Amber/Ochre
}

# Standard AutoCAD ACI reference RGB palette for accurate hex -> ACI matching
_ACI_RGB_TABLE = (
    (1, 255, 0, 0),       # Red
    (2, 255, 255, 0),     # Yellow
    (3, 0, 255, 0),       # Green
    (4, 0, 255, 255),     # Cyan
    (5, 0, 0, 255),       # Blue
    (6, 255, 0, 255),     # Magenta
    (7, 255, 255, 255),   # White
    (8, 128, 128, 128),   # Dark Gray
    (9, 192, 192, 192),   # Light Gray
    (10, 255, 0, 0),
    (11, 255, 127, 127),
    (12, 204, 0, 0),
    (14, 153, 0, 0),
    (20, 255, 63, 0),     # Orange-Red (Rail #FF4500)
    (22, 204, 51, 0),
    (30, 255, 127, 0),    # Orange
    (31, 255, 191, 127),  # Light Tan / Peach
    (32, 204, 102, 0),    # Ochre / Burnt Orange (Common Area #B45309)
    (33, 204, 153, 102),  # Tan / Light Brown
    (34, 153, 76, 0),     # Brown
    (40, 255, 191, 0),    # Amber / Gold
    (41, 255, 223, 127),  # Sand
    (42, 204, 153, 0),
    (43, 204, 178, 102),  # Warm Light Brown (Footpath #D2B48C)
    (50, 255, 255, 0),
    (51, 255, 255, 127),
    (60, 191, 255, 0),    # Lime
    (70, 127, 255, 0),
    (80, 63, 255, 0),
    (90, 0, 255, 0),
    (92, 0, 204, 0),
    (94, 0, 153, 0),
    (100, 0, 255, 63),
    (110, 0, 255, 127),   # Emerald / Mint
    (120, 0, 255, 191),
    (130, 0, 255, 255),   # Cyan
    (132, 0, 204, 204),
    (140, 0, 191, 255),   # Sky Blue
    (144, 0, 114, 153),   # Deep Ocean Blue (Water #0369A1)
    (150, 0, 127, 255),   # Azure
    (152, 0, 102, 204),   # Cerulean Blue
    (154, 0, 76, 153),    # Steel Blue
    (155, 76, 114, 153),  # Slate Blue-Grey
    (160, 0, 63, 255),
    (165, 76, 95, 153),   # Slate
    (170, 0, 0, 255),     # Blue
    (172, 0, 0, 204),
    (180, 63, 0, 255),
    (181, 159, 127, 255), # Pale Purple / Lavender (Utility #A78BFA)
    (190, 127, 0, 255),   # Violet
    (191, 191, 127, 255), # Soft Lilac
    (200, 191, 0, 255),   # Purple
    (201, 223, 127, 255),
    (210, 255, 0, 255),   # Magenta
    (220, 255, 0, 191),   # Pink
    (230, 255, 0, 127),   # Rose
    (240, 255, 0, 63),
    (250, 51, 51, 51),    # Charcoal
    (251, 91, 91, 91),    # Dark Slate Grey (Road #475569)
    (252, 132, 132, 132),
    (253, 173, 173, 173),
    (254, 214, 214, 214),
    (255, 255, 255, 255),
)

# Official AutoCAD DXF group-code 370 lineweight values (in 1/100 mm)
_DXF_STANDARD_LINEWEIGHTS = (
    0, 5, 9, 13, 15, 18, 20, 25, 30, 35, 40, 50, 53,
    60, 70, 80, 90, 100, 106, 120, 140, 158, 200, 211,
)


def _dxf_lineweight_code(width_val: float) -> int:
    """Snap a user breakline width (mm / CAD weight) to the nearest valid AC1015 370 enum."""
    try:
        w = max(0.0, float(width_val))
    except Exception:
        w = 0.35
    if w <= 0.0:
        return 0
    target_100mm = int(round(w * 100.0))
    return min(_DXF_STANDARD_LINEWEIGHTS, key=lambda c: abs(c - target_100mm))


def _resolve_dxf_units(target_crs) -> tuple:
    """
    Always emit AutoCAD AC1015 Metric Meters ($INSUNITS=6, $MEASUREMENT=1)
    to enforce one universal Z-Up & Meters standard across all TerraMesh exports.
    """
    return (6, 1, 'Meters')


def hex_to_aci(hex_color: str, fallback: int = 30) -> int:
    """Map an HTML hex colour (#RRGGBB) to the nearest standard AutoCAD ACI index (1..255)."""
    if not hex_color:
        return int(fallback)
    s = str(hex_color).strip().lstrip('#')
    if len(s) == 3:
        s = ''.join(ch * 2 for ch in s)
    if len(s) != 6:
        return int(fallback)
    try:
        r = int(s[0:2], 16)
        g = int(s[2:4], 16)
        b = int(s[4:6], 16)
    except Exception:
        return int(fallback)

    best_aci = int(fallback)
    best_d2 = float('inf')
    for aci, ar, ag, ab in _ACI_RGB_TABLE:
        dr = r - ar
        dg = g - ag
        db = b - ab
        # Perceptual RGB distance
        d2 = 2 * dr * dr + 4 * dg * dg + 3 * db * db
        if d2 < best_d2:
            best_d2 = d2
            best_aci = aci
    return best_aci


def _sanitize_dxf_layer(name: str) -> str:
    cleaned = ''.join(ch if (ch.isalnum() or ch in ('_', '-')) else '_' for ch in str(name or 'BREAKLINES').upper())
    cleaned = cleaned.strip('_') or 'BREAKLINES'
    return cleaned[:31]


def _unified_layer_name(raw_layer: str, role: str, corridor_type: str) -> str:
    """
    Unify tramline outer edges across corridors, junctions, roundabouts, and slips onto
    one continuous CAD layer per corridor type (e.g. ROAD_EDGE) so touching edges stitch
    seamlessly into continuous polylines rather than fragmenting per element.
    """
    ctype_u = _sanitize_dxf_layer(corridor_type or 'ROAD')
    if role in ('outer_edge', 'junction_edge', 'roundabout_edge'):
        return _sanitize_dxf_layer(f'{ctype_u}_EDGE')
    if role in ('centerline', 'junction_center'):
        return _sanitize_dxf_layer(f'{ctype_u}_CENTER')
    if role == 'island_kerb':
        return 'ISLAND_KERB'
    if role == 'polygon_edge':
        return _sanitize_dxf_layer(f'POLYGON_{ctype_u}_EDGE')
    return _sanitize_dxf_layer(raw_layer or f'{ctype_u}_EDGE')


def _layer_aci(role: str, corridor_type: str, override_aci: int = None, type_colors: dict = None) -> int:
    if override_aci is not None and int(override_aci) > 0:
        return int(override_aci)
    ctype = (corridor_type or 'road').strip().lower()
    palette = dict(_DEFAULT_TYPE_HEX)
    if isinstance(type_colors, dict):
        for k, v in type_colors.items():
            if k and v and str(v).strip():
                palette[str(k).strip().lower()] = str(v).strip()
    hx = palette.get(ctype) or palette.get('road') or '#475569'
    return hex_to_aci(hx, fallback=7)


def _endpoint_tangent(pts: list, at_end: bool) -> tuple:
    """Unit 2D direction vector pointing OUTWARD from the chosen endpoint of pts."""
    if len(pts) < 2:
        return (1.0, 0.0)
    if at_end:
        p0, p1 = pts[-2], pts[-1]
    else:
        p0, p1 = pts[1], pts[0]
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    l = math.hypot(dx, dy)
    return (dx / l, dy / l) if l > 1e-9 else (1.0, 0.0)


def _merge_two_chains(pts_a: list, pts_b: list, rev_a: bool, rev_b: bool) -> list:
    a = list(reversed(pts_a)) if rev_a else list(pts_a)
    b = list(reversed(pts_b)) if rev_b else list(pts_b)
    if not a:
        return b
    if not b:
        return a
    ax, ay, az = a[-1]
    bx, by, bz = b[0]
    if math.hypot(ax - bx, ay - by) < 1e-4:
        return a + b[1:]
    # Average closely snapped seam vertex so no zero-length micro-kink is introduced
    mid = (0.5 * (ax + bx), 0.5 * (ay + by), 0.5 * (az + bz))
    return a[:-1] + [mid] + b[1:]


def _stitch_open_chains_3d(chains: list, tol_xy: float = 0.50) -> list:
    """
    Join touching open 3D polylines into continuous chains.
    Returns list of (pts_xyz, is_closed) tuples.
    At 3-way nodes, prefers the closest endpoint match and smoothest tangent continuation.
    Automatically marks stitched rings as closed when start & end meet within tol_xy.
    """
    tol = max(1e-4, float(tol_xy))
    work = [list(c) for c in chains if len(c) >= 2]
    if len(work) <= 1:
        out = []
        for c in work:
            is_cl = len(c) >= 4 and math.hypot(c[0][0] - c[-1][0], c[0][1] - c[-1][1]) <= tol
            out.append((c[:-1] if is_cl else c, is_cl))
        return out

    # Greedy continuous chaining
    merged_any = True
    while merged_any and len(work) > 1:
        merged_any = False
        best_pair = None
        best_score = (999999.0, 999999.0)

        n = len(work)
        for i in range(n):
            ci = work[i]
            if len(ci) < 2:
                continue
            i_s, i_e = ci[0], ci[-1]
            # Skip already-closed loops from absorbing unrelated open branches
            if len(ci) >= 4 and math.hypot(i_s[0] - i_e[0], i_s[1] - i_e[1]) <= min(0.05, tol * 0.2):
                continue
            ti_s = _endpoint_tangent(ci, at_end=False)
            ti_e = _endpoint_tangent(ci, at_end=True)

            for j in range(i + 1, n):
                cj = work[j]
                if len(cj) < 2:
                    continue
                j_s, j_e = cj[0], cj[-1]
                if len(cj) >= 4 and math.hypot(j_s[0] - j_e[0], j_s[1] - j_e[1]) <= min(0.05, tol * 0.2):
                    continue
                tj_s = _endpoint_tangent(cj, at_end=False)
                tj_e = _endpoint_tangent(cj, at_end=True)

                # 4 pairings: (rev_i, rev_j, p_a, p_b, out_tan_a, in_tan_b)
                # Smooth continuation has out_tan_a pointing SAME way as -out_tan_b (dot ~ -1 -> -dot ~ +1)
                candidates = (
                    (False, False, i_e, j_s, ti_e, (-tj_s[0], -tj_s[1])),
                    (False, True,  i_e, j_e, ti_e, (-tj_e[0], -tj_e[1])),
                    (True,  False, i_s, j_s, ti_s, (-tj_s[0], -tj_s[1])),
                    (True,  True,  i_s, j_e, ti_s, (-tj_e[0], -tj_e[1])),
                )
                for rev_i, rev_j, pa, pb, ta, tb in candidates:
                    d = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
                    if d <= tol:
                        # Prefer exact vertex weld (<0.05m) first, then smoothest tangent continuation
                        dist_tier = 0.0 if d <= 0.05 else round(d, 2)
                        smooth_penalty = -(ta[0] * tb[0] + ta[1] * tb[1])
                        score = (dist_tier, smooth_penalty)
                        if score < best_score:
                            best_score = score
                            best_pair = (i, j, rev_i, rev_j)

        if best_pair is not None:
            i, j, rev_i, rev_j = best_pair
            joined = _merge_two_chains(work[i], work[j], rev_i, rev_j)
            work[i] = joined
            work.pop(j)
            merged_any = True

    result = []
    for c in work:
        if len(c) < 2:
            continue
        is_cl = len(c) >= 4 and math.hypot(c[0][0] - c[-1][0], c[0][1] - c[-1][1]) <= tol
        if is_cl:
            c = c[:-1]
            if len(c) < 3:
                continue
        result.append((c, is_cl))
    return result


def write_3d_breaklines_dxf(
    breaklines: list,
    output_dxf_path: str,
    target_crs=None,
    include_centerlines: bool = True,
    breakline_color: str = '',
    breakline_width: float = 0.35,
    stitch_tol_xy: float = 0.50,
    feedback=None,
    type_colors: dict = None,
) -> dict:
    """
    Write continuous, stitched 3D breakline polylines to a strictly compliant AutoCAD 2000
    (AC1015) 3D POLYLINE DXF locked to Z-Up (X=East, Y=North, Z=Elev) and Meters
    ($INSUNITS=6, $MEASUREMENT=1), with World UCS header and a valid *Active Top-Plan VPORT
    for RealDWG (Navisworks / AutoCAD / Civil 3D), ODA (Synchro 4D), and QGIS.

    Each item in breaklines is a dict:
        {
            'pts_xyz': [(x, y, z), ...],
            'layer_name': str,
            'corridor_type': str,
            'role': str,         # 'outer_edge' | 'centerline' | 'island_kerb' | 'polygon_edge' | 'cap'
            'closed': bool,
        }
    """
    if not output_dxf_path:
        raise ValueError('Output DXF path is required.')
    if not output_dxf_path.lower().endswith('.dxf'):
        output_dxf_path += '.dxf'

    parent_dir = os.path.dirname(os.path.abspath(output_dxf_path))
    if parent_dir:
        os.makedirs(parent_dir, exist_ok=True)

    override_aci = hex_to_aci(breakline_color) if (breakline_color and str(breakline_color).strip()) else None
    bw_val = max(0.0, float(breakline_width if breakline_width is not None else 0.35))
    lw_code = _dxf_lineweight_code(bw_val)
    tol_stitch = max(1e-4, float(stitch_tol_xy if stitch_tol_xy is not None else 0.50))
    insunits_code, measurement_code, units_label = _resolve_dxf_units(target_crs)

    # Bucket open chains for continuous stitching vs closed rings
    open_buckets = {}   # (lname, role_grp) -> {'chains': [], 'aci': int}
    closed_items = []   # (lname, clean_pts, True, aci)
    layers_meta = {}

    for bl in (breaklines or []):
        role = str(bl.get('role') or 'outer_edge').strip().lower()
        # NEVER export element endcaps — only continuous tramline edges!
        if role == 'cap':
            continue
        if not include_centerlines and role in ('centerline', 'junction_center'):
            continue
        pts = bl.get('pts_xyz') or []
        if len(pts) < 2:
            continue

        clean_pts = []
        for p in pts:
            px, py, pz = float(p[0]), float(p[1]), float(p[2])
            if clean_pts:
                lx, ly, lz = clean_pts[-1]
                if abs(px - lx) < 1e-6 and abs(py - ly) < 1e-6 and abs(pz - lz) < 1e-6:
                    continue
            clean_pts.append((px, py, pz))
        if len(clean_pts) < 2:
            continue

        ctype = str(bl.get('corridor_type') or 'road').strip().lower()
        lname = _unified_layer_name(bl.get('layer_name') or '', role, ctype)
        aci = _layer_aci(role, ctype, override_aci=override_aci, type_colors=type_colors)
        ltype = 'DASHED' if role in ('centerline', 'junction_center') else 'Continuous'
        if lname not in layers_meta:
            layers_meta[lname] = (aci, ltype)

        closed = bool(bl.get('closed', False))
        if closed and len(clean_pts) >= 3:
            if abs(clean_pts[0][0] - clean_pts[-1][0]) < 1e-6 and abs(clean_pts[0][1] - clean_pts[-1][1]) < 1e-6:
                clean_pts = clean_pts[:-1]
            if len(clean_pts) >= 3:
                closed_items.append((lname, clean_pts, True, aci))
        else:
            role_grp = 'center' if role in ('centerline', 'junction_center') else 'edge'
            bkey = (lname, role_grp)
            if bkey not in open_buckets:
                open_buckets[bkey] = {'chains': [], 'aci': aci}
            open_buckets[bkey]['chains'].append(clean_pts)

    filtered = []
    for (lname, _rg), bucket in sorted(open_buckets.items()):
        stitched = _stitch_open_chains_3d(bucket['chains'], tol_xy=tol_stitch)
        for pts_c, is_cl in stitched:
            filtered.append((lname, pts_c, is_cl, bucket['aci']))
    for item in closed_items:
        filtered.append(item)

    min_x = float('inf')
    min_y = float('inf')
    min_z = float('inf')
    max_x = float('-inf')
    max_y = float('-inf')
    max_z = float('-inf')
    total_vertices = 0

    for _lname, pts_c, _cl, _aci in filtered:
        for (px, py, pz) in pts_c:
            if px < min_x:
                min_x = px
            if py < min_y:
                min_y = py
            if pz < min_z:
                min_z = pz
            if px > max_x:
                max_x = px
            if py > max_y:
                max_y = py
            if pz > max_z:
                max_z = pz
        total_vertices += len(pts_c)

    if not filtered:
        min_x = min_y = min_z = 0.0
        max_x = max_y = max_z = 0.0

    mid_x = 0.5 * (min_x + max_x)
    mid_y = 0.5 * (min_y + max_y)
    span_x = max(10.0, max_x - min_x)
    span_y = max(10.0, max_y - min_y)
    view_h = max(10.0, span_y * 1.15)
    view_aspect = max(0.5, min(4.0, span_x / max(1.0, span_y)))

    is_geo = bool(target_crs is not None and hasattr(target_crs, 'isGeographic') and target_crs.isGeographic())
    dec = 8 if is_geo else 6
    coord_fmt = f'{{:.{dec}f}}'
    bw_str = f'{bw_val:.4f}'

    # Sequential unique hex handle allocator (strictly required by AC1015 / RealDWG / ODA)
    _h_counter = [0x10]

    def _next_h() -> str:
        val = _h_counter[0]
        _h_counter[0] = val + 1
        return format(val, 'X')

    # Pre-allocate structural object & table handles so cross-references (330/340/350/390) are exact
    h_root_dict = _next_h()
    h_acad_group = _next_h()
    h_acad_layout = _next_h()
    h_acad_mlinestyle = _next_h()
    h_mlinestyle_std = _next_h()
    h_plotstyle_dict = _next_h()
    h_plotstyle_normal = _next_h()
    h_layout_model = _next_h()
    h_layout_paper = _next_h()

    h_tbl_vport = _next_h()
    h_tbl_ltype = _next_h()
    h_tbl_layer = _next_h()
    h_tbl_style = _next_h()
    h_tbl_view = _next_h()
    h_tbl_ucs = _next_h()
    h_tbl_appid = _next_h()
    h_tbl_dimstyle = _next_h()
    h_tbl_blkrec = _next_h()

    h_blkrec_model = _next_h()
    h_blkrec_paper = _next_h()

    lines = []

    def _emit(code: int, val):
        lines.append(f'{int(code)}\n{val}\n')

    # 1. HEADER SECTION (AutoCAD 2000 / DXF2000 / AC1015 with explicit $INSUNITS=6 Meters)
    _emit(0, 'SECTION')
    _emit(2, 'HEADER')
    _emit(9, '$ACADVER')
    _emit(1, 'AC1015')
    _emit(9, '$ACADMAINTVER')
    _emit(70, 0)
    _emit(9, '$DWGCODEPAGE')
    _emit(3, 'ANSI_1252')
    _emit(9, '$INSBASE')
    _emit(10, '0.0')
    _emit(20, '0.0')
    _emit(30, '0.0')
    _emit(9, '$EXTMIN')
    _emit(10, coord_fmt.format(min_x))
    _emit(20, coord_fmt.format(min_y))
    _emit(30, coord_fmt.format(min_z))
    _emit(9, '$EXTMAX')
    _emit(10, coord_fmt.format(max_x))
    _emit(20, coord_fmt.format(max_y))
    _emit(30, coord_fmt.format(max_z))
    _emit(9, '$LIMMIN')
    _emit(10, coord_fmt.format(min_x))
    _emit(20, coord_fmt.format(min_y))
    _emit(9, '$LIMMAX')
    _emit(10, coord_fmt.format(max_x))
    _emit(20, coord_fmt.format(max_y))
    _emit(9, '$LUNITS')
    _emit(70, 2)  # Decimal
    _emit(9, '$LUPREC')
    _emit(70, 4)
    _emit(9, '$MEASUREMENT')
    _emit(70, int(measurement_code))  # 1 = Metric
    _emit(9, '$INSUNITS')
    _emit(70, int(insunits_code))     # 6 = Meters (honored by Navisworks/RealDWG & Synchro/ODA)
    _emit(9, '$CLAYER')
    _emit(8, '0')
    _emit(9, '$CELTYPE')
    _emit(6, 'ByLayer')
    _emit(9, '$CECOLOR')
    _emit(62, 256)
    _emit(9, '$TILEMODE')
    _emit(70, 1)
    _emit(9, '$ELEVATION')
    _emit(40, '0.0')
    _emit(9, '$WORLDVIEW')
    _emit(70, 1)
    _emit(9, '$UCSORG')
    _emit(10, '0.0')
    _emit(20, '0.0')
    _emit(30, '0.0')
    _emit(9, '$UCSXDIR')
    _emit(10, '1.0')
    _emit(20, '0.0')
    _emit(30, '0.0')
    _emit(9, '$UCSYDIR')
    _emit(10, '0.0')
    _emit(20, '1.0')
    _emit(30, '0.0')
    _emit(9, '$LWDISPLAY')
    _emit(290, 1)
    _emit(9, '$PLINEWID')
    _emit(40, bw_str)
    _emit(9, '$HANDSEED')
    handseed_slot = len(lines)
    _emit(5, 'FFFF')  # Patched after all entities/objects are written
    _emit(0, 'ENDSEC')

    # 2. CLASSES SECTION (Mandatory ObjectDBX declarations for AC1015 RealDWG & ODA parsers)
    _emit(0, 'SECTION')
    _emit(2, 'CLASSES')
    for cls_dxf, cls_cpp in (
        ('ACDBDICTIONARYWDFLT', 'AcDbDictionaryWithDefault'),
        ('ACDBPLACEHOLDER', 'AcDbPlaceHolder'),
        ('LAYOUT', 'AcDbLayout'),
    ):
        _emit(0, 'CLASS')
        _emit(1, cls_dxf)
        _emit(2, cls_cpp)
        _emit(3, 'ObjectDBX Classes')
        _emit(90, 0)
        _emit(280, 0)
        _emit(281, 0)
    _emit(0, 'ENDSEC')

    # 3. TABLES SECTION (strict AC1015 symbol tables with valid handles & subclass markers)
    _emit(0, 'SECTION')
    _emit(2, 'TABLES')

    # VPORT table (strict AC1015 *Active World Z-Up Top-Plan viewport with 79=0)
    _emit(0, 'TABLE')
    _emit(2, 'VPORT')
    _emit(5, h_tbl_vport)
    _emit(330, '0')
    _emit(100, 'AcDbSymbolTable')
    _emit(70, 1)
    _emit(0, 'VPORT')
    _emit(5, _next_h())
    _emit(330, h_tbl_vport)
    _emit(100, 'AcDbSymbolTableRecord')
    _emit(100, 'AcDbViewportTableRecord')
    _emit(2, '*Active')
    _emit(70, 0)
    _emit(10, '0.0')
    _emit(20, '0.0')
    _emit(11, '1.0')
    _emit(21, '1.0')
    _emit(12, coord_fmt.format(mid_x))
    _emit(22, coord_fmt.format(mid_y))
    _emit(13, '0.0')
    _emit(23, '0.0')
    _emit(14, '10.0')
    _emit(24, '10.0')
    _emit(15, '10.0')
    _emit(25, '10.0')
    _emit(16, '0.0')
    _emit(26, '0.0')
    _emit(36, '1.0')
    _emit(17, '0.0')
    _emit(27, '0.0')
    _emit(37, '0.0')
    _emit(40, f'{view_h:.4f}')
    _emit(41, f'{view_aspect:.4f}')
    _emit(42, '50.0')
    _emit(43, '0.0')
    _emit(44, '0.0')
    _emit(50, '0.0')
    _emit(51, '0.0')
    _emit(71, 0)
    _emit(72, 100)
    _emit(73, 1)
    _emit(74, 3)
    _emit(75, 0)
    _emit(76, 0)
    _emit(77, 0)
    _emit(78, 0)
    _emit(281, 0)
    _emit(65, 1)
    _emit(110, '0.0')
    _emit(120, '0.0')
    _emit(130, '0.0')
    _emit(111, '1.0')
    _emit(121, '0.0')
    _emit(131, '0.0')
    _emit(112, '0.0')
    _emit(122, '1.0')
    _emit(132, '0.0')
    _emit(79, 0)
    _emit(146, '0.0')
    _emit(0, 'ENDTAB')

    # LTYPE table (ByBlock, ByLayer, Continuous, DASHED)
    _emit(0, 'TABLE')
    _emit(2, 'LTYPE')
    _emit(5, h_tbl_ltype)
    _emit(330, '0')
    _emit(100, 'AcDbSymbolTable')
    _emit(70, 4)
    for lt_name, lt_desc, lt_dashes, lt_len in (
        ('ByBlock', '', (), '0.0'),
        ('ByLayer', '', (), '0.0'),
        ('Continuous', 'Solid line', (), '0.0'),
        ('DASHED', 'Dashed __ __ __', ('2.0', '-1.0'), '3.0'),
    ):
        _emit(0, 'LTYPE')
        _emit(5, _next_h())
        _emit(330, h_tbl_ltype)
        _emit(100, 'AcDbSymbolTableRecord')
        _emit(100, 'AcDbLinetypeTableRecord')
        _emit(2, lt_name)
        _emit(70, 0)
        _emit(3, lt_desc)
        _emit(72, 65)
        _emit(73, len(lt_dashes))
        _emit(40, lt_len)
        for d_val in lt_dashes:
            _emit(49, d_val)
            _emit(74, 0)
    _emit(0, 'ENDTAB')

    # LAYER table (0 + unified breakline layers, with valid 370 lineweight & 390 plotstyle handle)
    _emit(0, 'TABLE')
    _emit(2, 'LAYER')
    _emit(5, h_tbl_layer)
    _emit(330, '0')
    _emit(100, 'AcDbSymbolTable')
    _emit(70, len(layers_meta) + 1)
    _emit(0, 'LAYER')
    _emit(5, _next_h())
    _emit(330, h_tbl_layer)
    _emit(100, 'AcDbSymbolTableRecord')
    _emit(100, 'AcDbLayerTableRecord')
    _emit(2, '0')
    _emit(70, 0)
    _emit(62, 7)
    _emit(6, 'Continuous')
    _emit(290, 1)
    _emit(370, lw_code)
    _emit(390, h_plotstyle_normal)
    for lname in sorted(layers_meta.keys()):
        aci, ltype = layers_meta[lname]
        _emit(0, 'LAYER')
        _emit(5, _next_h())
        _emit(330, h_tbl_layer)
        _emit(100, 'AcDbSymbolTableRecord')
        _emit(100, 'AcDbLayerTableRecord')
        _emit(2, lname)
        _emit(70, 0)
        _emit(62, int(aci))
        _emit(6, ltype)
        _emit(290, 1)
        _emit(370, lw_code)
        _emit(390, h_plotstyle_normal)
    _emit(0, 'ENDTAB')

    # STYLE table
    _emit(0, 'TABLE')
    _emit(2, 'STYLE')
    _emit(5, h_tbl_style)
    _emit(330, '0')
    _emit(100, 'AcDbSymbolTable')
    _emit(70, 1)
    _emit(0, 'STYLE')
    _emit(5, _next_h())
    _emit(330, h_tbl_style)
    _emit(100, 'AcDbSymbolTableRecord')
    _emit(100, 'AcDbTextStyleTableRecord')
    _emit(2, 'Standard')
    _emit(70, 0)
    _emit(40, '0.0')
    _emit(41, '1.0')
    _emit(50, '0.0')
    _emit(71, 0)
    _emit(42, '1.0')
    _emit(3, 'txt')
    _emit(4, '')
    _emit(0, 'ENDTAB')

    # VIEW table
    _emit(0, 'TABLE')
    _emit(2, 'VIEW')
    _emit(5, h_tbl_view)
    _emit(330, '0')
    _emit(100, 'AcDbSymbolTable')
    _emit(70, 0)
    _emit(0, 'ENDTAB')

    # UCS table
    _emit(0, 'TABLE')
    _emit(2, 'UCS')
    _emit(5, h_tbl_ucs)
    _emit(330, '0')
    _emit(100, 'AcDbSymbolTable')
    _emit(70, 0)
    _emit(0, 'ENDTAB')

    # APPID table
    _emit(0, 'TABLE')
    _emit(2, 'APPID')
    _emit(5, h_tbl_appid)
    _emit(330, '0')
    _emit(100, 'AcDbSymbolTable')
    _emit(70, 1)
    _emit(0, 'APPID')
    _emit(5, _next_h())
    _emit(330, h_tbl_appid)
    _emit(100, 'AcDbSymbolTableRecord')
    _emit(100, 'AcDbRegAppTableRecord')
    _emit(2, 'ACAD')
    _emit(70, 0)
    _emit(0, 'ENDTAB')

    # DIMSTYLE table (AC1015 uses group code 105 for DIMSTYLE record handles)
    _emit(0, 'TABLE')
    _emit(2, 'DIMSTYLE')
    _emit(5, h_tbl_dimstyle)
    _emit(330, '0')
    _emit(100, 'AcDbSymbolTable')
    _emit(70, 1)
    _emit(100, 'AcDbDimStyleTable')
    _emit(0, 'DIMSTYLE')
    _emit(105, _next_h())
    _emit(330, h_tbl_dimstyle)
    _emit(100, 'AcDbSymbolTableRecord')
    _emit(100, 'AcDbDimStyleTableRecord')
    _emit(2, 'Standard')
    _emit(70, 0)
    _emit(0, 'ENDTAB')

    # BLOCK_RECORD table (*Model_Space and *Paper_Space — official AcDbBlockTableRecord + 340 layout links)
    _emit(0, 'TABLE')
    _emit(2, 'BLOCK_RECORD')
    _emit(5, h_tbl_blkrec)
    _emit(330, '0')
    _emit(100, 'AcDbSymbolTable')
    _emit(70, 2)
    for h_br, br_name, h_lyt in (
        (h_blkrec_model, '*Model_Space', h_layout_model),
        (h_blkrec_paper, '*Paper_Space', h_layout_paper),
    ):
        _emit(0, 'BLOCK_RECORD')
        _emit(5, h_br)
        _emit(330, h_tbl_blkrec)
        _emit(100, 'AcDbSymbolTableRecord')
        _emit(100, 'AcDbBlockTableRecord')
        _emit(2, br_name)
        _emit(340, h_lyt)
    _emit(0, 'ENDTAB')
    _emit(0, 'ENDSEC')

    # 4. BLOCKS SECTION
    _emit(0, 'SECTION')
    _emit(2, 'BLOCKS')
    for h_br, br_name, is_paper in ((h_blkrec_model, '*Model_Space', False), (h_blkrec_paper, '*Paper_Space', True)):
        _emit(0, 'BLOCK')
        _emit(5, _next_h())
        _emit(330, h_br)
        _emit(100, 'AcDbEntity')
        if is_paper:
            _emit(67, 1)
        _emit(8, '0')
        _emit(100, 'AcDbBlockBegin')
        _emit(2, br_name)
        _emit(70, 0)
        _emit(10, '0.0')
        _emit(20, '0.0')
        _emit(30, '0.0')
        _emit(3, br_name)
        _emit(1, '')
        _emit(0, 'ENDBLK')
        _emit(5, _next_h())
        _emit(330, h_br)
        _emit(100, 'AcDbEntity')
        if is_paper:
            _emit(67, 1)
        _emit(8, '0')
        _emit(100, 'AcDbBlockEnd')
    _emit(0, 'ENDSEC')

    # 5. ENTITIES SECTION (True Continuous AC1015 3D POLYLINE + VERTEX + SEQEND in Z-Up CRS Meters)
    _emit(0, 'SECTION')
    _emit(2, 'ENTITIES')

    for lname, pts, closed, aci in filtered:
        h_pl = _next_h()
        _emit(0, 'POLYLINE')
        _emit(5, h_pl)
        _emit(330, h_blkrec_model)
        _emit(100, 'AcDbEntity')
        _emit(8, lname)
        _emit(62, int(aci))
        _emit(370, lw_code)
        _emit(100, 'AcDb3dPolyline')
        _emit(66, 1)            # Vertices follow
        _emit(10, '0.0')
        _emit(20, '0.0')
        _emit(30, '0.0')
        _emit(70, 9 if closed else 8)  # 8 = 3D polyline, +1 = closed
        for (px, py, pz) in pts:
            _emit(0, 'VERTEX')
            _emit(5, _next_h())
            _emit(330, h_pl)
            _emit(100, 'AcDbEntity')
            _emit(8, lname)
            _emit(100, 'AcDbVertex')
            _emit(100, 'AcDb3dPolylineVertex')
            _emit(10, coord_fmt.format(px))
            _emit(20, coord_fmt.format(py))
            _emit(30, coord_fmt.format(pz))
            _emit(70, 32)       # 3D polyline vertex
        _emit(0, 'SEQEND')
        _emit(5, _next_h())
        _emit(330, h_pl)
        _emit(100, 'AcDbEntity')
        _emit(8, lname)

    _emit(0, 'ENDSEC')

    # 6. OBJECTS SECTION (Complete AC1015 root dictionary: ACAD_GROUP, ACAD_LAYOUT, ACAD_MLINESTYLE, ACAD_PLOTSTYLENAME)
    _emit(0, 'SECTION')
    _emit(2, 'OBJECTS')

    _emit(0, 'DICTIONARY')
    _emit(5, h_root_dict)
    _emit(330, '0')
    _emit(100, 'AcDbDictionary')
    _emit(281, 1)
    _emit(3, 'ACAD_GROUP')
    _emit(350, h_acad_group)
    _emit(3, 'ACAD_LAYOUT')
    _emit(350, h_acad_layout)
    _emit(3, 'ACAD_MLINESTYLE')
    _emit(350, h_acad_mlinestyle)
    _emit(3, 'ACAD_PLOTSTYLENAME')
    _emit(350, h_plotstyle_dict)

    _emit(0, 'DICTIONARY')
    _emit(5, h_acad_group)
    _emit(330, h_root_dict)
    _emit(100, 'AcDbDictionary')
    _emit(281, 1)

    _emit(0, 'ACDBDICTIONARYWDFLT')
    _emit(5, h_plotstyle_dict)
    _emit(330, h_root_dict)
    _emit(100, 'AcDbDictionary')
    _emit(281, 1)
    _emit(3, 'Normal')
    _emit(350, h_plotstyle_normal)
    _emit(100, 'AcDbDictionaryWithDefault')
    _emit(340, h_plotstyle_normal)

    _emit(0, 'ACDBPLACEHOLDER')
    _emit(5, h_plotstyle_normal)
    _emit(330, h_plotstyle_dict)

    _emit(0, 'DICTIONARY')
    _emit(5, h_acad_mlinestyle)
    _emit(330, h_root_dict)
    _emit(100, 'AcDbDictionary')
    _emit(281, 1)
    _emit(3, 'Standard')
    _emit(350, h_mlinestyle_std)

    _emit(0, 'MLINESTYLE')
    _emit(5, h_mlinestyle_std)
    _emit(330, h_acad_mlinestyle)
    _emit(100, 'AcDbMlineStyle')
    _emit(2, 'Standard')
    _emit(70, 0)
    _emit(3, '')
    _emit(62, 256)
    _emit(51, '90.0')
    _emit(52, '90.0')
    _emit(71, 2)
    _emit(49, '0.5')
    _emit(62, 256)
    _emit(6, 'BYLAYER')
    _emit(49, '-0.5')
    _emit(62, 256)
    _emit(6, 'BYLAYER')

    _emit(0, 'DICTIONARY')
    _emit(5, h_acad_layout)
    _emit(330, h_root_dict)
    _emit(100, 'AcDbDictionary')
    _emit(281, 1)
    _emit(3, 'Model')
    _emit(350, h_layout_model)
    _emit(3, 'Layout1')
    _emit(350, h_layout_paper)

    for h_lyt, lyt_name, tab_ord, is_model_lyt, h_br in (
        (h_layout_model, 'Model', 0, True, h_blkrec_model),
        (h_layout_paper, 'Layout1', 1, False, h_blkrec_paper),
    ):
        _emit(0, 'LAYOUT')
        _emit(5, h_lyt)
        _emit(330, h_acad_layout)
        _emit(100, 'AcDbPlotSettings')
        _emit(1, '')
        _emit(2, 'none_device')
        _emit(4, 'ISO_A4_(297.00_x_210.00_MM)')
        _emit(6, '')
        _emit(40, '0.0')
        _emit(41, '0.0')
        _emit(42, '0.0')
        _emit(43, '0.0')
        _emit(44, '297.0')
        _emit(45, '210.0')
        _emit(46, '0.0')
        _emit(47, '0.0')
        _emit(48, '0.0')
        _emit(49, '0.0')
        _emit(140, '0.0')
        _emit(141, '0.0')
        _emit(142, '1.0')
        _emit(143, '1.0')
        _emit(70, 1712 if is_model_lyt else 688)
        _emit(72, 1)
        _emit(73, 0)
        _emit(74, 0 if is_model_lyt else 4)
        _emit(7, '')
        _emit(75, 0)
        _emit(147, '1.0')
        _emit(148, '0.0')
        _emit(149, '0.0')
        _emit(100, 'AcDbLayout')
        _emit(1, lyt_name)
        _emit(70, 1)
        _emit(71, tab_ord)
        _emit(10, coord_fmt.format(min_x) if is_model_lyt else '0.0')
        _emit(20, coord_fmt.format(min_y) if is_model_lyt else '0.0')
        _emit(11, coord_fmt.format(max_x) if is_model_lyt else '297.0')
        _emit(21, coord_fmt.format(max_y) if is_model_lyt else '210.0')
        _emit(12, '0.0')
        _emit(22, '0.0')
        _emit(32, '0.0')
        _emit(14, coord_fmt.format(min_x) if is_model_lyt else '0.0')
        _emit(24, coord_fmt.format(min_y) if is_model_lyt else '0.0')
        _emit(34, coord_fmt.format(min_z) if is_model_lyt else '0.0')
        _emit(15, coord_fmt.format(max_x) if is_model_lyt else '0.0')
        _emit(25, coord_fmt.format(max_y) if is_model_lyt else '0.0')
        _emit(35, coord_fmt.format(max_z) if is_model_lyt else '0.0')
        _emit(146, '0.0')
        _emit(13, '0.0')
        _emit(23, '0.0')
        _emit(33, '0.0')
        _emit(16, '1.0')
        _emit(26, '0.0')
        _emit(36, '0.0')
        _emit(17, '0.0')
        _emit(27, '1.0')
        _emit(37, '0.0')
        _emit(76, 0)
        _emit(330, h_br)

    _emit(0, 'ENDSEC')
    _emit(0, 'EOF')

    # Patch $HANDSEED with strictly greater next hex handle
    lines[handseed_slot] = f'5\n{format(_h_counter[0] + 1, "X")}\n'

    with open(output_dxf_path, 'w', encoding='utf-8', newline='\r\n') as df:
        df.writelines(lines)

    crs_auth = target_crs.authid() if (target_crs is not None and hasattr(target_crs, 'authid')) else 'CRS'
    if feedback is not None:
        feedback.pushInfo(
            f'Exported Continuous 3D DXF Breaklines (DXF2000/AC1015, {crs_auth}, Z-UP, Units={units_label}): '
            f'{len(filtered):,} joined 3D polylines, {total_vertices:,} vertices across '
            f'{len(layers_meta)} CAD layer(s) (lineweight={lw_code / 100.0:.2f} mm, '
            f'colour={breakline_color or "Auto"}) -> {output_dxf_path}'
        )

    return {
        'dxf_path': output_dxf_path,
        'dxf_version': 'AC1015',
        'axis_up': 'z_up',
        'insunits': insunits_code,
        'units_label': units_label,
        'polyline_count': len(filtered),
        'vertex_count': total_vertices,
        'layers': sorted(layers_meta.keys()),
        'breakline_color': breakline_color or '',
        'breakline_aci': override_aci,
        'breakline_width': bw_val,
        'lineweight_code': lw_code,
    }
