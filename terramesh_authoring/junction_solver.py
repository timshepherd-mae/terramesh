# -*- coding: utf-8 -*-
"""
Pure-Python Parametric Alignment-Driven Junction Solver for TerraMesh v4.0:
  - 2-Element Intelligent Pair Detection (Corridor+Corridor with Swap, Roundabout+Corridor)
  - Route-Alignment Centreline + Synchronized LHS/RHS edges at 0.5x branch sample gap
  - Independent Left/Right kerb fillets & draggable landing points (T, Y, Slip-Lane)
  - Single Roundabout Slip & Dedicated Dual Roundabout Slip (outer edges aligned to branch
    outer edges, user-controlled slip width, 2 draggable outer roundabout handles, automatic
    inner overlap cleaning & splitter-island extraction)
  - Smooth C1 Hermite LHS/Centre/RHS Z-interpolation & Pre-CDT Spatial Vertex Welding

Zero external pip dependencies (uses Python stdlib math & json only).
"""

import json
import math


def hermite_smooth(u: float) -> float:
    """Smooth C1 Hermite step in [0, 1] for seamless elevation & taper transitions."""
    t = max(0.0, min(1.0, float(u)))
    return t * t * (3.0 - 2.0 * t)


def polyline_length(pts: list) -> float:
    total = 0.0
    for i in range(len(pts) - 1):
        total += math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
    return total


def polyline_cumulative_stations(pts: list) -> list:
    if not pts:
        return []
    out = [0.0]
    acc = 0.0
    for i in range(len(pts) - 1):
        acc += math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        out.append(acc)
    return out


def polyline_point_and_tangent_at_station(pts: list, station: float) -> tuple:
    """Return (x, y, tx, ty) at arc-length station s along polyline pts."""
    if not pts:
        return 0.0, 0.0, 1.0, 0.0
    if len(pts) == 1:
        return float(pts[0][0]), float(pts[0][1]), 1.0, 0.0

    s_target = max(0.0, float(station))
    acc = 0.0
    last_tx, last_ty = 1.0, 0.0
    for i in range(len(pts) - 1):
        ax, ay = float(pts[i][0]), float(pts[i][1])
        bx, by = float(pts[i + 1][0]), float(pts[i + 1][1])
        seg = math.hypot(bx - ax, by - ay)
        if seg < 1e-9:
            continue
        tx, ty = (bx - ax) / seg, (by - ay) / seg
        last_tx, last_ty = tx, ty
        if acc + seg >= s_target - 1e-9:
            u = max(0.0, min(1.0, (s_target - acc) / seg))
            return ax + (bx - ax) * u, ay + (by - ay) * u, tx, ty
        acc += seg
    return float(pts[-1][0]), float(pts[-1][1]), last_tx, last_ty


def project_point_onto_polyline(pts: list, px: float, py: float) -> dict:
    """
    Project (px, py) onto polyline pts.
    Returns dict with: station, dist, signed_dist (+left, -right), foot_x, foot_y,
    tx, ty, total_len, seg_idx.
    """
    best_dist = float('inf')
    best = None
    acc = 0.0
    for i in range(len(pts) - 1):
        ax, ay = float(pts[i][0]), float(pts[i][1])
        bx, by = float(pts[i + 1][0]), float(pts[i + 1][1])
        dx, dy = bx - ax, by - ay
        seg = math.hypot(dx, dy)
        if seg < 1e-9:
            continue
        tx, ty = dx / seg, dy / seg
        t = ((px - ax) * dx + (py - ay) * dy) / (seg * seg)
        t_clamped = max(0.0, min(1.0, t))
        fx = ax + dx * t_clamped
        fy = ay + dy * t_clamped
        d = math.hypot(px - fx, py - fy)
        if d < best_dist:
            best_dist = d
            cross = (px - fx) * (-ty) + (py - fy) * tx
            signed = d if cross >= 0.0 else -d
            best = {
                'station': acc + seg * t_clamped,
                'dist': d,
                'signed_dist': signed,
                'side_sign': 1.0 if cross >= 0.0 else -1.0,
                'foot_x': fx,
                'foot_y': fy,
                'tx': tx,
                'ty': ty,
                'seg_idx': i,
            }
        acc += seg
    if best is None:
        return {
            'station': 0.0,
            'dist': float('inf'),
            'signed_dist': 0.0,
            'side_sign': 1.0,
            'foot_x': px,
            'foot_y': py,
            'tx': 1.0,
            'ty': 0.0,
            'seg_idx': 0,
            'total_len': 0.0,
        }
    best['total_len'] = acc
    return best


def _project_point_onto_segment(px: float, py: float, a: tuple, b: tuple) -> tuple:
    """Return (fx, fy, t_clamped, dist) projecting (px, py) onto segment a-b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return a[0], a[1], 0.0, math.hypot(px - a[0], py - a[1])
    t = max(0.0, min(1.0, ((px - a[0]) * dx + (py - a[1]) * dy) / l2))
    fx = a[0] + t * dx
    fy = a[1] + t * dy
    return fx, fy, t, math.hypot(px - fx, py - fy)


def _segment_intersection_2d(a0, a1, b0, b1):
    """Return (ix, iy, ua, ub) if segments a0-a1 and b0-b1 intersect strictly/touch, else None."""
    ax, ay = a1[0] - a0[0], a1[1] - a0[1]
    bx, by = b1[0] - b0[0], b1[1] - b0[1]
    denom = ax * by - ay * bx
    if abs(denom) < 1e-9:
        return None
    dx, dy = b0[0] - a0[0], b0[1] - a0[1]
    ua = (dx * by - dy * bx) / denom
    ub = (dx * ay - dy * ax) / denom
    if -1e-6 <= ua <= 1.0 + 1e-6 and -1e-6 <= ub <= 1.0 + 1e-6:
        return a0[0] + ua * ax, a0[1] + ua * ay, ua, ub
    return None


def _line_intersection_2d(p0, d0, p1, d1):
    """Intersect infinite rays/lines p0 + t*d0 and p1 + u*d1. Return (x, y, t, u) or None."""
    denom = d0[0] * d1[1] - d0[1] * d1[0]
    if abs(denom) < 1e-8:
        return None
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    t = (dx * d1[1] - dy * d1[0]) / denom
    u = (dx * d0[1] - dy * d0[0]) / denom
    return p0[0] + t * d0[0], p0[1] + t * d0[1], t, u


def quadratic_bezier_arc(p0: tuple, ctrl: tuple, p1: tuple, segments: int = 6) -> list:
    """Discretize a C1-tangent quadratic Bezier kerb fillet curve from p0 to p1."""
    n = max(2, min(32, int(segments)))
    pts = []
    for k in range(n + 1):
        t = float(k) / float(n)
        mt = 1.0 - t
        x = mt * mt * p0[0] + 2.0 * mt * t * ctrl[0] + t * t * p1[0]
        y = mt * mt * p0[1] + 2.0 * mt * t * ctrl[1] + t * t * p1[1]
        pts.append((x, y))
    return pts


def clip_polyline_ends(pts: list, clip_start: float = 0.0, clip_end: float = 0.0) -> list:
    """
    Clip a polyline cleanly from its start by clip_start and from its end by clip_end,
    preserving all interior vertices and inserting exact clipped endpoints.
    Returns [] if the entire polyline is consumed.
    """
    if len(pts) < 2:
        return []
    total = polyline_length(pts)
    s0 = max(0.0, float(clip_start))
    s1 = min(total, total - max(0.0, float(clip_end)))
    if s1 - s0 < 0.25:
        return []

    st = polyline_cumulative_stations(pts)
    p_start = polyline_point_and_tangent_at_station(pts, s0)
    p_end = polyline_point_and_tangent_at_station(pts, s1)
    out = [(p_start[0], p_start[1])]
    for idx, s in enumerate(st):
        if s0 + 1e-4 < s < s1 - 1e-4:
            out.append((float(pts[idx][0]), float(pts[idx][1])))
    out.append((p_end[0], p_end[1]))
    return out


def resample_polyline_with_stations(pts: list, gap_m: float, extra_stations: list = None) -> tuple:
    """
    Resample a polyline at max step gap_m while ALWAYS preserving original vertices
    AND any required extra arc-length stations (e.g. layby taper breakpoints or
    junction tangent stations).
    Returns (resampled_pts, resampled_stations).
    """
    if len(pts) < 2:
        return list(pts), [0.0] * len(pts)

    gap = max(0.5, float(gap_m))
    orig_st = polyline_cumulative_stations(pts)
    total = orig_st[-1]
    if total < 1e-6:
        return [(float(pts[0][0]), float(pts[0][1]))], [0.0]

    mand = list(orig_st)
    if extra_stations:
        for s in extra_stations:
            sf = float(s)
            if 0.0 <= sf <= total:
                mand.append(sf)
    mand.sort()

    cleaned = [mand[0]]
    for s in mand[1:]:
        if s - cleaned[-1] > 1e-4:
            cleaned.append(s)

    all_s = [cleaned[0]]
    for i in range(len(cleaned) - 1):
        sa, sb = cleaned[i], cleaned[i + 1]
        span = sb - sa
        if span > gap * 1.001:
            steps = max(2, int(math.ceil(span / gap)))
            for k in range(1, steps):
                all_s.append(sa + span * (float(k) / float(steps)))
        all_s.append(sb)

    out_pts = []
    for s in all_s:
        x, y, _tx, _ty = polyline_point_and_tangent_at_station(pts, s)
        out_pts.append((x, y))
    return out_pts, all_s


def _clean_concave_offset_fold(outer_edge: list, max_lookahead: int = 28) -> list:
    """
    Detect and collapse local concave-corner self-intersections (bow-tie loops) on an
    offset outer kerb polyline (e.g. when a corridor or layby wraps around a tight corner
    or junction fillet) while keeping len(outer_edge) unchanged so every inner/centreline
    vertex stays paired 1-to-1 for clean triangulation.
    """
    pts = [tuple(p) for p in (outer_edge or [])]
    n = len(pts)
    if n < 4:
        return pts
    look = max(2, int(max_lookahead))
    for _pass in range(4):
        changed = False
        i = 0
        while i < n - 3:
            a0, a1 = pts[i], pts[i + 1]
            if math.hypot(a1[0] - a0[0], a1[1] - a0[1]) < 1e-6:
                i += 1
                continue
            found_j = -1
            hit_pt = None
            j_max = min(n - 2, i + look)
            for j in range(j_max, i + 1, -1):
                b0, b1 = pts[j], pts[j + 1]
                if math.hypot(b1[0] - b0[0], b1[1] - b0[1]) < 1e-6:
                    continue
                hit = _segment_intersection_2d(a0, a1, b0, b1)
                if hit is not None:
                    ix, iy, ta, tb = hit
                    if 1e-5 < ta < 1.0 - 1e-5 or 1e-5 < tb < 1.0 - 1e-5:
                        found_j = j
                        hit_pt = (float(ix), float(iy))
                        break
            if found_j > i + 1 and hit_pt is not None:
                for k in range(i + 1, found_j + 1):
                    pts[k] = hit_pt
                changed = True
                i = found_j
            else:
                i += 1
        if not changed:
            break
    return pts


def build_variable_offset_tramlines(
    center_pts: list,
    left_half_widths: list,
    right_half_widths: list,
    bounds: tuple = None,
) -> tuple:
    """
    Offset center_pts laterally by per-vertex left_half_widths[i] and right_half_widths[i]
    using a clamped miter bisector with inner-corner bow-tie fold cleanup so edge
    breaklines stay 100% consistent with centreline geometry around sharp bends.
    """
    n = len(center_pts)
    if n < 2:
        return [], []

    def _left_norm(ax, ay, bx, by):
        dx = bx - ax
        dy = by - ay
        l = math.hypot(dx, dy)
        if l < 1e-9:
            return 0.0, 1.0
        return -dy / l, dx / l

    left_pts = []
    right_pts = []
    for i in range(n):
        cx, cy = center_pts[i]
        lw = max(0.2, float(left_half_widths[i]))
        rw = max(0.2, float(right_half_widths[i]))
        if i == 0:
            nx, ny = _left_norm(cx, cy, center_pts[1][0], center_pts[1][1])
            l_scale, r_scale = lw, rw
        elif i == n - 1:
            nx, ny = _left_norm(center_pts[n - 2][0], center_pts[n - 2][1], cx, cy)
            l_scale, r_scale = lw, rw
        else:
            n0x, n0y = _left_norm(center_pts[i - 1][0], center_pts[i - 1][1], cx, cy)
            n1x, n1y = _left_norm(cx, cy, center_pts[i + 1][0], center_pts[i + 1][1])
            bx, by = n0x + n1x, n0y + n1y
            bl = math.hypot(bx, by)
            if bl < 1e-6:
                nx, ny = n0x, n0y
                l_scale, r_scale = lw, rw
            else:
                nx, ny = bx / bl, by / bl
                denom = max(0.42, n0x * nx + n0y * ny)
                l_scale = min(lw * 2.2, lw / denom)
                r_scale = min(rw * 2.2, rw / denom)

        left_pts.append((cx + nx * l_scale, cy + ny * l_scale))
        right_pts.append((cx - nx * r_scale, cy - ny * r_scale))

    if n >= 4:
        left_pts = _clean_concave_offset_fold(left_pts, max_lookahead=8)
        right_pts = _clean_concave_offset_fold(right_pts, max_lookahead=8)

    if bounds is not None:
        min_x, min_y, max_x, max_y = bounds
        left_pts = [
            (max(min_x, min(max_x, p[0])), max(min_y, min(max_y, p[1])))
            for p in left_pts
        ]
        right_pts = [
            (max(min_x, min(max_x, p[0])), max(min_y, min(max_y, p[1])))
            for p in right_pts
        ]

    return left_pts, right_pts


# ==============================================================================
# 1. T-JUNCTION / Y-JUNCTION / SLIP-LANE WITH INDEPENDENT LEFT/RIGHT FILLETS
#    & EXTENDED T-STEM
# ==============================================================================
def build_junction_apron(
    join_x: float,
    join_y: float,
    main_tx: float,
    main_ty: float,
    branch_out_tx: float,
    branch_out_ty: float,
    main_width_m: float,
    branch_width_m: float,
    fillet_radius_m: float = 8.0,
    taper_length_m: float = 18.0,
    arc_segments: int = 6,
    junction_kind: str = 'junction',
    fillet_left_m: float = None,
    fillet_right_m: float = None,
    stem_length_m: float = 0.0,
) -> dict:
    """
    Build a curved (junction) or tapered (slip_lane) bellmouth apron marrying a
    joining branch corridor to the facing side tramline of a main corridor.

    Supports:
      - Independent left & right kerb fillet radii (looking OUTWARD along branch_out)
      - Straight T-stem extension beyond the fillets (stem_length_m) so the junction
        marries flush onto another corridor cap or centerline without a gap.
    """
    ml = math.hypot(main_tx, main_ty)
    bl = math.hypot(branch_out_tx, branch_out_ty)
    if ml < 1e-9 or bl < 1e-9:
        return {}
    mtx, mty = main_tx / ml, main_ty / ml
    btx, bty = branch_out_tx / bl, branch_out_ty / bl

    # Left normal of main corridor
    mnx, mny = -mty, mtx
    dot_n = btx * mnx + bty * mny
    side_sign = 1.0 if dot_n >= 0.0 else -1.0
    out_nx, out_ny = side_sign * mnx, side_sign * mny

    sin_ang = max(0.22, min(1.0, abs(btx * out_nx + bty * out_ny)))
    half_m = max(0.5, float(main_width_m) * 0.5)
    half_b = max(0.5, float(branch_width_m) * 0.5)

    r_base = max(0.5, float(fillet_radius_m))
    r_left = max(0.5, float(fillet_left_m)) if fillet_left_m is not None and float(fillet_left_m) > 0.0 else r_base
    r_right = max(0.5, float(fillet_right_m)) if fillet_right_m is not None and float(fillet_right_m) > 0.0 else r_base
    taper_len = max(max(r_left, r_right), float(taper_length_m))
    is_slip = (junction_kind or '').lower() == 'slip_lane'

    # Main corridor facing tramline anchor point
    m_edge_x = join_x + out_nx * half_m
    m_edge_y = join_y + out_ny * half_m

    # Explicit LEFT and RIGHT normals looking OUTWARD along (btx, bty)
    b_left_n = (-bty, btx)
    b_right_n = (bty, -btx)

    # Direction along main_t that each side sweeps toward
    dot_l_main = b_left_n[0] * mtx + b_left_n[1] * mty
    s_dir_left = 1.0 if dot_l_main >= 0.0 else -1.0
    s_dir_right = -s_dir_left

    def _solve_side(bn: tuple, s_dir: float, r_side: float):
        p_b = (join_x + bn[0] * half_b, join_y + bn[1] * half_b)
        hit = _line_intersection_2d((m_edge_x, m_edge_y), (mtx, mty), p_b, (btx, bty))
        if hit is None:
            return None
        ctrl = (hit[0], hit[1])
        s_c = hit[2]  # signed offset along +main_t
        u_c = hit[3]  # signed distance along +branch_out from p_b

        # Interior corner angle between ray (s_dir * main_t) and ray (+branch_out)
        cos_a = (s_dir * mtx) * btx + (s_dir * mty) * bty
        ang_rad = math.acos(max(-0.98, min(0.98, cos_a)))
        half_a = max(0.18, min(math.pi * 0.48, ang_rad * 0.5))
        base_d = r_side / max(0.22, math.tan(half_a))
        base_d = max(r_side * 0.25, min(r_side * 2.6, base_d))
        if is_slip and ang_rad < math.pi * 0.48:
            d_m = max(base_d, taper_len)
            d_b = max(base_d, taper_len * 0.55)
        else:
            d_m = base_d
            d_b = base_d

        s_main = s_c + s_dir * d_m
        main_t_pt = (m_edge_x + mtx * s_main, m_edge_y + mty * s_main)
        u_fillet_end = max(u_c + d_b, half_m / sin_ang + 0.25)
        fillet_end_pt = (p_b[0] + btx * u_fillet_end, p_b[1] + bty * u_fillet_end)
        curve = quadratic_bezier_arc(main_t_pt, ctrl, fillet_end_pt, arc_segments)
        return {
            'bn': bn,
            'p_b': p_b,
            'ctrl': ctrl,
            's_main': s_main,
            'main_t_pt': main_t_pt,
            'u_fillet_end': u_fillet_end,
            'fillet_end_pt': fillet_end_pt,
            'curve': curve,
            'ang_rad': ang_rad,
        }

    left_sol = _solve_side(b_left_n, s_dir_left, r_left)
    right_sol = _solve_side(b_right_n, s_dir_right, r_right)
    if left_sol is None or right_sol is None:
        return {}

    # Total T-stem length extends beyond BOTH independent fillets
    min_setback = max(left_sol['u_fillet_end'], right_sol['u_fillet_end'], half_m / sin_ang + 0.5)
    branch_clip_dist = max(min_setback, float(stem_length_m or 0.0))

    b_clip_cx = join_x + btx * branch_clip_dist
    b_clip_cy = join_y + bty * branch_clip_dist
    branch_t_left = (b_clip_cx + b_left_n[0] * half_b, b_clip_cy + b_left_n[1] * half_b)
    branch_t_right = (b_clip_cx + b_right_n[0] * half_b, b_clip_cy + b_right_n[1] * half_b)

    arc_left = list(left_sol['curve'])
    if math.hypot(branch_t_left[0] - arc_left[-1][0], branch_t_left[1] - arc_left[-1][1]) > 0.05:
        arc_left.append(branch_t_left)

    arc_right = list(right_sol['curve'])
    if math.hypot(branch_t_right[0] - arc_right[-1][0], branch_t_right[1] - arc_right[-1][1]) > 0.05:
        arc_right.append(branch_t_right)

    # Order into neg/pos along +main_t so polygon winding & main_s_offset stay strictly ordered
    if left_sol['s_main'] <= right_sol['s_main']:
        s_main_neg, s_main_pos = left_sol['s_main'], right_sol['s_main']
        main_t_neg, main_t_pos = left_sol['main_t_pt'], right_sol['main_t_pt']
        branch_t_neg, branch_t_pos = branch_t_left, branch_t_right
        arc_neg, arc_pos = arc_left, arc_right
    else:
        s_main_neg, s_main_pos = right_sol['s_main'], left_sol['s_main']
        main_t_neg, main_t_pos = right_sol['main_t_pt'], left_sol['main_t_pt']
        branch_t_neg, branch_t_pos = branch_t_right, branch_t_left
        arc_neg, arc_pos = arc_right, arc_left

    ring = list(arc_neg) + list(reversed(arc_pos))
    if ring:
        ring.append(ring[0])

    return {
        'anchor_kind': 'corridor',
        'main_side_sign': side_sign,
        'main_t_neg': main_t_neg,
        'main_t_pos': main_t_pos,
        'main_t_left': left_sol['main_t_pt'],
        'main_t_right': right_sol['main_t_pt'],
        'branch_t_neg': branch_t_neg,
        'branch_t_pos': branch_t_pos,
        'branch_t_left': branch_t_left,
        'branch_t_right': branch_t_right,
        'cap_center': (b_clip_cx, b_clip_cy),
        'arc_neg': arc_neg,
        'arc_pos': arc_pos,
        'arc_left': arc_left,
        'arc_right': arc_right,
        'polygon_ring': ring,
        'min_setback': float(min_setback),
        'branch_clip_dist': float(branch_clip_dist),
        'stem_length_m': float(branch_clip_dist),
        'main_s_offset_neg': float(s_main_neg),
        'main_s_offset_pos': float(s_main_pos),
        'fillet_left_m': float(r_left),
        'fillet_right_m': float(r_right),
        'join_angle_deg': math.degrees(min(left_sol['ang_rad'], right_sol['ang_rad'])),
    }


# ==============================================================================
# 2. ROUNDABOUT ANNULAR RING + CURVED ECCENTRIC ROUNDABOUT ARM SOLVER
# ==============================================================================
def build_roundabout_rings(
    cx: float,
    cy: float,
    outer_radius_m: float,
    carriageway_width_m: float = 8.0,
    arc_segments: int = 24,
) -> dict:
    """
    Build concentric outer & inner carriageway circles for an annular roundabout
    plus radial spokes for live QGIS preview.
    """
    r_out = max(4.0, float(outer_radius_m))
    w_ring = max(2.0, min(r_out - 1.5, float(carriageway_width_m)))
    r_in = max(1.5, r_out - w_ring)
    r_mid = 0.5 * (r_out + r_in)
    n = max(12, min(72, int(arc_segments)))

    outer_ring = []
    inner_ring = []
    spokes = []
    for k in range(n):
        ang = (2.0 * math.pi * k) / float(n)
        ca, sa = math.cos(ang), math.sin(ang)
        po = (cx + r_out * ca, cy + r_out * sa)
        pi = (cx + r_in * ca, cy + r_in * sa)
        outer_ring.append(po)
        inner_ring.append(pi)
        spokes.append([pi, po])

    outer_closed = list(outer_ring) + [outer_ring[0]]
    inner_closed = list(inner_ring) + [inner_ring[0]]
    return {
        'center': (float(cx), float(cy)),
        'outer_radius_m': r_out,
        'inner_radius_m': r_in,
        'mid_radius_m': r_mid,
        'carriageway_width_m': w_ring,
        'outer_ring': outer_closed,
        'inner_ring': inner_closed,
        'spokes': spokes,
    }


def _norm_ang_2pi(a: float) -> float:
    twopi = 2.0 * math.pi
    v = a % twopi
    return v + twopi if v < 0.0 else v


def build_roundabout_arm_apron(
    cx: float,
    cy: float,
    outer_radius_m: float,
    anchor_x: float,
    anchor_y: float,
    branch_out_tx: float,
    branch_out_ty: float,
    branch_width_m: float,
    fillet_left_m: float = 8.0,
    fillet_right_m: float = 8.0,
    stem_length_m: float = 0.0,
    arc_segments: int = 6,
) -> dict:
    """
    Build a curved roundabout approach/exit arm apron whose base hugs the EXACT
    circular arc of the roundabout's outer ring (R_out), with independent left & right
    kerb fillet radii and full support for eccentric/offset dual-carriageway lanes
    (e.g., split entry/exit arms flanking a splitter island).
    """
    bl = math.hypot(branch_out_tx, branch_out_ty)
    if bl < 1e-9:
        return {}
    btx, bty = branch_out_tx / bl, branch_out_ty / bl
    b_left_n = (-bty, btx)
    b_right_n = (bty, -btx)

    r_out = max(4.0, float(outer_radius_m))
    half_b = max(0.5, min(r_out * 0.85, float(branch_width_m) * 0.5))
    r_left = max(0.5, min(r_out * 1.6, float(fillet_left_m)))
    r_right = max(0.5, min(r_out * 1.6, float(fillet_right_m)))

    def _solve_circle_side(bn: tuple, ccw_sign: float, r_side: float):
        # Reference point on branch side line through anchor
        p_side = (anchor_x + bn[0] * half_b, anchor_y + bn[1] * half_b)
        ox = p_side[0] - cx
        oy = p_side[1] - cy
        b_dot = ox * btx + oy * bty
        c_val = ox * ox + oy * oy - r_out * r_out
        disc = b_dot * b_dot - c_val

        if disc >= 0.0:
            # Exit intersection along +branch_out
            u_hit = -b_dot + math.sqrt(disc)
            hx = p_side[0] + u_hit * btx
            hy = p_side[1] + u_hit * bty
            ang_hit = math.atan2(hy - cy, hx - cx)
        else:
            # Eccentric lane edge passes just outside circle: project closest point radially to R_out
            u_hit = -b_dot
            px_c = ox + u_hit * btx
            py_c = oy + u_hit * bty
            dl = max(1e-6, math.hypot(px_c, py_c))
            ang_hit = math.atan2(py_c / dl, px_c / dl)

        # Sweep around the roundabout outer circle (+CCW for left kerb, -CW for right kerb)
        delta_ang = min(math.pi * 0.36, max(0.03, r_side / max(2.5, r_out)))
        ang_touch = ang_hit + ccw_sign * delta_ang
        t_ring = (cx + r_out * math.cos(ang_touch), cy + r_out * math.sin(ang_touch))

        # Tangent vector along circle pointing TOWARD the branch mouth
        if ccw_sign > 0.0:
            tan_dir = (math.sin(ang_touch), -math.cos(ang_touch))
        else:
            tan_dir = (-math.sin(ang_touch), math.cos(ang_touch))

        # Intersect circle tangent ray with branch side line for C1 control point
        hit = _line_intersection_2d(t_ring, tan_dir, p_side, (btx, bty))
        u_end_default = u_hit + max(1.0, r_side * 0.95)
        if hit is not None and 0.05 < hit[2] < r_out * 2.5:
            ctrl = (hit[0], hit[1])
            u_ctrl = hit[3]
            u_fillet_end = max(u_hit + 0.5, u_ctrl + max(0.5, min(r_side * 1.1, hit[2] * 0.95)))
        else:
            u_fillet_end = u_end_default
            end_tmp = (p_side[0] + u_fillet_end * btx, p_side[1] + u_fillet_end * bty)
            chord = math.hypot(end_tmp[0] - t_ring[0], end_tmp[1] - t_ring[1])
            ctrl = (t_ring[0] + tan_dir[0] * (chord * 0.48), t_ring[1] + tan_dir[1] * (chord * 0.48))

        fillet_end_pt = (p_side[0] + btx * u_fillet_end, p_side[1] + bty * u_fillet_end)
        curve = quadratic_bezier_arc(t_ring, ctrl, fillet_end_pt, arc_segments)
        return {
            'ang_touch': ang_touch,
            't_ring': t_ring,
            'p_side': p_side,
            'u_hit': u_hit,
            'u_fillet_end': u_fillet_end,
            'curve': curve,
        }

    left_sol = _solve_circle_side(b_left_n, 1.0, r_left)
    right_sol = _solve_circle_side(b_right_n, -1.0, r_right)

    # Stem length from anchor_pt extends cleanly beyond BOTH circle-tangent fillets
    min_stem = max(left_sol['u_fillet_end'], right_sol['u_fillet_end'], left_sol['u_hit'] + 1.0, right_sol['u_hit'] + 1.0, 1.0)
    actual_stem = max(min_stem, float(stem_length_m or 0.0))

    cap_cx = anchor_x + btx * actual_stem
    cap_cy = anchor_y + bty * actual_stem
    b_left = (cap_cx + b_left_n[0] * half_b, cap_cy + b_left_n[1] * half_b)
    b_right = (cap_cx + b_right_n[0] * half_b, cap_cy + b_right_n[1] * half_b)

    arc_left = list(left_sol['curve'])
    if math.hypot(b_left[0] - arc_left[-1][0], b_left[1] - arc_left[-1][1]) > 0.05:
        arc_left.append(b_left)

    arc_right = list(right_sol['curve'])
    if math.hypot(b_right[0] - arc_right[-1][0], b_right[1] - arc_right[-1][1]) > 0.05:
        arc_right.append(b_right)

    # Discretize the true circular arc along R_out from ang_right CCW -> ang_left
    ang_r = _norm_ang_2pi(right_sol['ang_touch'])
    ang_l = _norm_ang_2pi(left_sol['ang_touch'])
    span_ccw = (ang_l - ang_r) % (2.0 * math.pi)
    if span_ccw < 1e-4 or span_ccw > math.pi * 1.45:
        # Guard against wrap inversion on extreme narrow arcs
        span_ccw = max(0.05, min(math.pi * 1.2, span_ccw))
    base_steps = max(4, min(28, int(math.ceil((span_ccw * r_out) / 2.2))))
    base_arc = []
    for k in range(base_steps + 1):
        ak = ang_r + span_ccw * (float(k) / float(base_steps))
        base_arc.append((cx + r_out * math.cos(ak), cy + r_out * math.sin(ak)))

    # Closed polygon: arc_left (T_L -> cap_L) -> reversed(arc_right) (cap_R -> T_R) -> base_arc (T_R -> T_L)
    ring = list(arc_left) + list(reversed(arc_right)) + list(base_arc[1:])
    if ring and math.hypot(ring[0][0] - ring[-1][0], ring[0][1] - ring[-1][1]) > 1e-6:
        ring.append(ring[0])

    clip_radius = math.hypot(cap_cx - cx, cap_cy - cy)

    return {
        'anchor_kind': 'roundabout',
        'ang_left': left_sol['ang_touch'],
        'ang_right': right_sol['ang_touch'],
        't_ring_left': left_sol['t_ring'],
        't_ring_right': right_sol['t_ring'],
        'branch_t_left': b_left,
        'branch_t_right': b_right,
        'cap_center': (cap_cx, cap_cy),
        'arc_left': arc_left,
        'arc_right': arc_right,
        'base_circle_arc': base_arc,
        'min_setback': float(min_stem),
        'stem_length_m': float(actual_stem),
        'clip_radius': float(clip_radius),
        'fillet_left_m': float(r_left),
        'fillet_right_m': float(r_right),
        'polygon_ring': ring,
    }


def build_roundabout_approach_fillets(
    cx: float,
    cy: float,
    outer_radius_m: float,
    branch_out_tx: float,
    branch_out_ty: float,
    branch_width_m: float,
    fillet_radius_m: float = 6.0,
    arc_segments: int = 6,
    fillet_left_m: float = None,
    fillet_right_m: float = None,
) -> dict:
    """
    Backward-compatible radial roundabout approach helper built on build_roundabout_arm_apron.
    """
    bl = math.hypot(branch_out_tx, branch_out_ty)
    if bl < 1e-9:
        return {}
    btx, bty = branch_out_tx / bl, branch_out_ty / bl
    r_out = max(4.0, float(outer_radius_m))
    rl = float(fillet_left_m) if fillet_left_m is not None else float(fillet_radius_m)
    rr = float(fillet_right_m) if fillet_right_m is not None else float(fillet_radius_m)
    res = build_roundabout_arm_apron(
        cx=cx,
        cy=cy,
        outer_radius_m=r_out,
        anchor_x=cx + btx * r_out,
        anchor_y=cy + bty * r_out,
        branch_out_tx=btx,
        branch_out_ty=bty,
        branch_width_m=branch_width_m,
        fillet_left_m=rl,
        fillet_right_m=rr,
        stem_length_m=0.0,
        arc_segments=arc_segments,
    )
    if res:
        res['phi_center'] = math.atan2(bty, btx)
    return res


# ==============================================================================
# 3. DUAL-ZONE TARGET SNAPPING (<= 1.0m CENTERLINE vs > 1.0m CAP SIDE)
# ==============================================================================
def snap_junction_stem_target(
    anchor_pt: tuple,
    cursor_pt: tuple,
    corridors: list,
    exclude_id=None,
    corridor_type: str = None,
    center_snap_tol_m: float = 1.0,
    cap_snap_tol_m: float = 10.0,
) -> dict:
    """
    Dual-zone target snapping for Click 2 when extending a Junction or Roundabout-Arm stem:
      - If cursor is within center_snap_tol_m (default 1.0 m) of another same-type corridor's
        centerline -> snap directly onto that corridor's centerline (preferring its cap center
        when near an end) and adopt its width.
      - If cursor is MORE than 1.0 m from the centerline, but near the corridor's cap end ->
        snap cleanly onto the cap side edge without yanking sideways to the centerline.
      - Otherwise -> free cursor placement.
    """
    px, py = float(cursor_pt[0]), float(cursor_pt[1])
    best = None
    best_score = float('inf')
    c_tol = max(0.1, float(center_snap_tol_m))
    cap_tol = max(2.0, float(cap_snap_tol_m))

    for c in corridors or []:
        if exclude_id is not None and c.get('id') == exclude_id:
            continue
        if corridor_type and str(c.get('corridor_type') or '').lower() != str(corridor_type).lower():
            continue
        pts = c.get('pts') or []
        if len(pts) < 2:
            continue
        w_m = max(0.5, float(c.get('width_m', 12.0)))
        half_w = w_m * 0.5
        proj = project_point_onto_polyline(pts, px, py)
        d_cl = proj['dist']

        # Inspect both cap ends (start and end)
        tot = proj['total_len']
        for which_end in ('start', 'end'):
            if which_end == 'start':
                ex, ey, tx, ty = polyline_point_and_tangent_at_station(pts, 0.0)
                cap_out = (-tx, -ty)  # pointing outward from corridor cap
            else:
                ex, ey, tx, ty = polyline_point_and_tangent_at_station(pts, tot)
                cap_out = (tx, ty)
            nx, ny = -ty, tx
            cap_l = (ex + nx * half_w, ey + ny * half_w)
            cap_r = (ex - nx * half_w, ey - ny * half_w)
            fx_cap, fy_cap, _t_cap, d_cap = _project_point_onto_segment(px, py, cap_l, cap_r)
            d_end = math.hypot(px - ex, py - ey)

            # Case A: Mouse is within 1.0 m of corridor centerline near cap
            if d_cl <= c_tol and d_end <= max(cap_tol, w_m):
                if d_end < best_score:
                    best_score = d_end
                    best = {
                        'snap_mode': 'centerline',
                        'snap_pt': (ex, ey),
                        'target_corridor_id': c.get('id'),
                        'target_end': which_end,
                        'target_width_m': w_m,
                        'cap_center': (ex, ey),
                        'cap_normal': cap_out,
                        'dist_to_centerline': d_cl,
                    }
            # Case B: Mouse is > 1.0 m from centerline, near the cap side edge
            elif d_cl > c_tol and d_cap <= min(cap_tol, max(3.5, half_w * 1.15)):
                score = d_cap + 0.5  # slight preference to exact centerline snap if both compete
                if score < best_score:
                    best_score = score
                    best = {
                        'snap_mode': 'cap_side',
                        'snap_pt': (fx_cap, fy_cap),
                        'target_corridor_id': c.get('id'),
                        'target_end': which_end,
                        'target_width_m': w_m,
                        'cap_center': (ex, ey),
                        'cap_normal': cap_out,
                        'dist_to_centerline': d_cl,
                    }

        # Mid-span centerline snap if within 1.0 m of another corridor's interior centerline
        if d_cl <= c_tol and d_cl < best_score:
            best_score = d_cl
            best = {
                'snap_mode': 'centerline',
                'snap_pt': (proj['foot_x'], proj['foot_y']),
                'target_corridor_id': c.get('id'),
                'target_end': 'interior',
                'target_width_m': w_m,
                'cap_center': (proj['foot_x'], proj['foot_y']),
                'cap_normal': (proj['tx'], proj['ty']),
                'dist_to_centerline': d_cl,
            }

    if best is not None:
        return best
    return {
        'snap_mode': 'free',
        'snap_pt': (px, py),
        'target_corridor_id': None,
        'target_end': None,
        'target_width_m': None,
        'cap_center': None,
        'cap_normal': None,
        'dist_to_centerline': float('inf'),
    }


# ==============================================================================
# 4. LAYBY / PASSING BAY PARAMETRIC SIDE FLARE BUILDER
# ==============================================================================
def compute_layby_extra_width_at_station(
    s: float,
    s_taper_start: float,
    s_bay_start: float,
    s_bay_end: float,
    s_taper_end: float,
    extra_width_m: float,
    width_start_m: float = None,
    width_end_m: float = None,
) -> float:
    """
    Linear extra lateral width for a layby along station s:
      - Independent start & end main bay widths (width_start_m -> width_end_m),
        linearly interpolated across the main layby span (including curved/segmented edges).
      - On straight corridors, produces exact linear taper edges.
      - On segmented/curved corridors, linearly interpolates width from end width to 0.
      - When taper length is reduced to near zero (< 0.25 m), collapses to a square cap end.
    """
    ws = max(0.0, float(width_start_m if width_start_m is not None else extra_width_m))
    we = max(0.0, float(width_end_m if width_end_m is not None else extra_width_m))
    if ws <= 1e-6 and we <= 1e-6:
        return 0.0
    eps = 1e-6
    if s < s_taper_start - eps or s > s_taper_end + eps:
        return 0.0
    if s_bay_start - eps <= s <= s_bay_end + eps:
        span_bay = s_bay_end - s_bay_start
        if span_bay <= 1e-6:
            return 0.5 * (ws + we)
        u = max(0.0, min(1.0, (s - s_bay_start) / span_bay))
        return ws + (we - ws) * u
    if s < s_bay_start:
        span = s_bay_start - s_taper_start
        if span < 0.25:
            return ws if s >= s_bay_start - eps else 0.0
        t = max(0.0, min(1.0, (s - s_taper_start) / span))
        return ws * t
    span = s_taper_end - s_bay_end
    if span < 0.25:
        return we if s <= s_bay_end + eps else 0.0
    t = max(0.0, min(1.0, (s_taper_end - s) / span))
    return we * t


def _polyline_vertex_stations(pts: list) -> list:
    """Return cumulative arc-length station for each vertex of pts."""
    if not pts:
        return []
    st = [0.0]
    for i in range(1, len(pts)):
        st.append(st[-1] + math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]))
    return st


def _composite_width_and_edge_at_station(
    pts: list,
    station: float,
    default_width_m: float,
    side_sign: float,
    widths: list = None,
    lhs_pts: list = None,
    rhs_pts: list = None,
) -> tuple:
    """
    Evaluate exact road centre, road side edge point, true side-edge unit tangent,
    and local half-width at arc-length station along a single or multi-element composite
    alignment (Corridor + Bend + Taper chain).
    Returns (ex, ey, cx, cy, etx, ety, half_w).
    """
    n = len(pts)
    if n < 2:
        hw = max(0.5, float(default_width_m) * 0.5)
        x0, y0 = (pts[0][0], pts[0][1]) if n == 1 else (0.0, 0.0)
        return x0, y0, x0, y0, 1.0, 0.0, hw

    st = _polyline_vertex_stations(pts)
    tot = st[-1]
    s = max(0.0, min(tot, float(station)))
    sgn = 1.0 if float(side_sign) >= 0.0 else -1.0

    # Find segment i where st[i] <= s <= st[i + 1]
    seg_i = n - 2
    frac = 1.0
    for i in range(n - 1):
        if s <= st[i + 1] + 1e-9 or i == n - 2:
            seg_i = i
            seg_l = st[i + 1] - st[i]
            frac = max(0.0, min(1.0, (s - st[i]) / seg_l)) if seg_l > 1e-9 else 0.0
            break

    p0, p1 = pts[seg_i], pts[seg_i + 1]
    cx = p0[0] + (p1[0] - p0[0]) * frac
    cy = p0[1] + (p1[1] - p0[1]) * frac
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    seg_l = math.hypot(dx, dy)
    if seg_l > 1e-9:
        tx, ty = dx / seg_l, dy / seg_l
    else:
        _, _, tx, ty = polyline_point_and_tangent_at_station(pts, s)

    if widths is not None and len(widths) == n:
        w_here = float(widths[seg_i]) + (float(widths[seg_i + 1]) - float(widths[seg_i])) * frac
        half_w = max(0.5, w_here * 0.5)
    else:
        half_w = max(0.5, float(default_width_m) * 0.5)

    edge_pts = lhs_pts if sgn >= 0.0 else rhs_pts
    if edge_pts is not None and len(edge_pts) == n:
        e0, e1 = edge_pts[seg_i], edge_pts[seg_i + 1]
        ex = e0[0] + (e1[0] - e0[0]) * frac
        ey = e0[1] + (e1[1] - e0[1]) * frac
        edx, edy = e1[0] - e0[0], e1[1] - e0[1]
        el = math.hypot(edx, edy)
        if el > 1e-4:
            etx, ety = edx / el, edy / el
        else:
            # Degenerate inner-miter vertex: fall back to centreline tangent
            etx, ety = tx, ty
        return ex, ey, cx, cy, etx, ety, half_w

    nx, ny = sgn * (-ty), sgn * tx
    return cx + nx * half_w, cy + ny * half_w, cx, cy, tx, ty, half_w


def _sample_composite_edge_arc(
    pts: list,
    s_from: float,
    s_to: float,
    default_width_m: float,
    side_sign: float,
    step_m: float = 3.0,
    widths: list = None,
    lhs_pts: list = None,
    rhs_pts: list = None,
) -> list:
    """
    Sample points strictly along a single or composite road side edge from s_from to s_to,
    preserving every interior chain vertex (such as bend arc chords and taper corners).
    """
    span = abs(s_to - s_from)
    n_steps = max(2, min(48, int(math.ceil(span / max(0.5, step_m)))))
    forward = s_to >= s_from
    lo = min(s_from, s_to)
    hi = max(s_from, s_to)

    raw_s = [s_from + (s_to - s_from) * (float(k) / float(n_steps)) for k in range(n_steps + 1)]
    for vs in _polyline_vertex_stations(pts):
        if lo + 1e-3 < vs < hi - 1e-3:
            raw_s.append(vs)
    raw_s.sort(reverse=(not forward))

    dedup_s = []
    for sv in raw_s:
        if not dedup_s or abs(sv - dedup_s[-1]) > 1e-3:
            dedup_s.append(sv)
    if not dedup_s:
        dedup_s = [s_from, s_to]

    out = []
    for sv in dedup_s:
        ex, ey, *_ = _composite_width_and_edge_at_station(
            pts, sv, default_width_m, side_sign, widths=widths, lhs_pts=lhs_pts, rhs_pts=rhs_pts
        )
        if not out or math.hypot(ex - out[-1][0], ey - out[-1][1]) > 1e-4:
            out.append((ex, ey))
    return out


def build_composite_host_chain(
    seed_elem: dict,
    corridors: list,
    link_records: list = None,
    exclude_corridor_ids=None,
) -> dict:
    """
    Walk connected Corridor <-> Bend / Taper <-> Corridor elements of the same corridor_type
    in both directions from seed_elem (which may be a corridor, bend, or taper) and stitch them
    into a single continuous composite alignment chain with synchronized center_pts, widths,
    lhs_pts, rhs_pts, and per-member station intervals.
    """
    if not seed_elem:
        return {}

    excl_ids = set(exclude_corridor_ids or [])
    ctype = (seed_elem.get('corridor_type') or 'road').strip().lower()
    corrs = [
        c for c in (corridors or [])
        if (c.get('corridor_type') or 'road').strip().lower() == ctype
        and c.get('id') not in excl_ids
        and len(c.get('pts') or []) >= 2
    ]
    links = [
        lk for lk in (link_records or [])
        if (lk.get('corridor_type') or 'road').strip().lower() == ctype
        and len(lk.get('center_pts') or []) >= 2
        and lk.get('host_id') not in excl_ids
        and lk.get('branch_id') not in excl_ids
    ]

    corr_by_id = {c['id']: c for c in corrs}
    corr_by_fid = {}
    for c in corrs:
        fid_c = c.get('fid')
        if fid_c is not None and fid_c not in corr_by_fid:
            corr_by_fid[fid_c] = c

    def _effective_corridor_pts(c_rec: dict) -> tuple:
        raw_pts = [(float(p[0]), float(p[1])) for p in c_rec['pts']]
        raw_len = polyline_length(raw_pts)
        c_cs = max(0.0, float(c_rec.get('clip_start', 0.0)))
        c_ce = max(0.0, float(c_rec.get('clip_end', 0.0)))
        if (c_cs > 1e-3 or c_ce > 1e-3) and (c_cs + c_ce < raw_len - 0.5):
            clipped = clip_polyline_ends(raw_pts, c_cs, c_ce)
            if len(clipped) >= 2:
                return clipped, c_cs
        return raw_pts, 0.0

    def _corridor_piece(c_rec: dict, reverse: bool) -> dict:
        eff_pts, c_cs = _effective_corridor_pts(c_rec)
        w_val = max(0.5, float(c_rec.get('width_m', 12.0)))
        pts = list(reversed(eff_pts)) if reverse else list(eff_pts)
        hw = [w_val * 0.5] * len(pts)
        l_pts, r_pts = build_variable_offset_tramlines(pts, hw, hw)
        return {
            'piece_kind': 'corridor',
            'id': c_rec['id'],
            'fid': c_rec.get('fid', -1),
            'pts': pts,
            'widths': [w_val] * len(pts),
            'lhs_pts': l_pts,
            'rhs_pts': r_pts,
            'reversed': bool(reverse),
            'orig_len': polyline_length(eff_pts),
            'clip_start': float(c_cs),
            'rec': c_rec,
        }

    def _link_piece(l_rec: dict, reverse: bool) -> dict:
        c_pts = [(float(p[0]), float(p[1])) for p in l_rec['center_pts']]
        n = len(c_pts)
        raw_w = l_rec.get('widths')
        if raw_w and len(raw_w) == n:
            ws = [max(0.5, float(v)) for v in raw_w]
        else:
            wa = max(0.5, float(l_rec.get('width_a_m', l_rec.get('width_m', 12.0))))
            wb = max(0.5, float(l_rec.get('width_b_m', l_rec.get('width_m', 12.0))))
            st_c = _polyline_vertex_stations(c_pts)
            tot_c = max(1e-6, st_c[-1])
            ws = [wa + (wb - wa) * (sv / tot_c) for sv in st_c]
        raw_l = l_rec.get('lhs_pts')
        raw_r = l_rec.get('rhs_pts')
        if raw_l and raw_r and len(raw_l) == n and len(raw_r) == n:
            l_pts = [(float(p[0]), float(p[1])) for p in raw_l]
            r_pts = [(float(p[0]), float(p[1])) for p in raw_r]
        else:
            hw = [w * 0.5 for w in ws]
            l_pts, r_pts = build_variable_offset_tramlines(c_pts, hw, hw)
        if reverse:
            # Reversing traversal swaps left and right road edges
            return {
                'piece_kind': str(l_rec.get('kind', 'bend')),
                'id': l_rec['id'],
                'fid': l_rec.get('fid', -1),
                'pts': list(reversed(c_pts)),
                'widths': list(reversed(ws)),
                'lhs_pts': list(reversed(r_pts)),
                'rhs_pts': list(reversed(l_pts)),
                'reversed': True,
                'orig_len': polyline_length(c_pts),
                'clip_start': 0.0,
                'rec': l_rec,
            }
        return {
            'piece_kind': str(l_rec.get('kind', 'bend')),
            'id': l_rec['id'],
            'fid': l_rec.get('fid', -1),
            'pts': c_pts,
            'widths': ws,
            'lhs_pts': l_pts,
            'rhs_pts': r_pts,
            'reversed': False,
            'orig_len': polyline_length(c_pts),
            'clip_start': 0.0,
            'rec': l_rec,
        }

    def _resolve_corridor(cid, cfid, near_pt=None):
        c = corr_by_id.get(cid)
        if c is None and cfid is not None:
            c = corr_by_fid.get(cfid)
        if c is None and near_pt is not None:
            best_c = None
            best_d = float('inf')
            for cand in corrs:
                pts, _ = _effective_corridor_pts(cand)
                d0 = math.hypot(pts[0][0] - near_pt[0], pts[0][1] - near_pt[1])
                d1 = math.hypot(pts[-1][0] - near_pt[0], pts[-1][1] - near_pt[1])
                dm = min(d0, d1)
                if dm < best_d and dm <= max(1.5, float(cand.get('width_m', 12.0)) * 0.35):
                    best_d = dm
                    best_c = cand
            c = best_c
        return c

    visited_corrs = set()
    visited_links = set()

    def _find_attached_link(c_rec: dict, exit_end: str):
        cid = c_rec['id']
        cfid = c_rec.get('fid')
        eff_pts, _ = _effective_corridor_pts(c_rec)
        ep = eff_pts[0] if exit_end == 'start' else eff_pts[-1]
        tol = max(2.0, float(c_rec.get('width_m', 12.0)) * 0.45)
        meta_tol = max(3.5, float(c_rec.get('width_m', 12.0)) * 0.75)
        # 1) Metadata ID + end match (verified by geometric seam proximity so stale IDs never jump)
        for lk in links:
            if lk['id'] in visited_links:
                continue
            cpts = lk['center_pts']
            da = math.hypot(cpts[0][0] - ep[0], cpts[0][1] - ep[1])
            db = math.hypot(cpts[-1][0] - ep[0], cpts[-1][1] - ep[1])
            if (lk.get('host_id') == cid or (cfid is not None and lk.get('host_fid') == cfid)) and lk.get('host_end') == exit_end:
                if min(da, db) <= meta_tol:
                    return lk, (db < da)
            if (lk.get('branch_id') == cid or (cfid is not None and lk.get('branch_fid') == cfid)) and lk.get('branch_end') == exit_end:
                if min(da, db) <= meta_tol:
                    return lk, (db < da)
        # 2) Proximity seam match
        best = None
        best_d = float('inf')
        for lk in links:
            if lk['id'] in visited_links:
                continue
            cpts = lk['center_pts']
            da = math.hypot(cpts[0][0] - ep[0], cpts[0][1] - ep[1])
            db = math.hypot(cpts[-1][0] - ep[0], cpts[-1][1] - ep[1])
            if da <= tol and da < best_d:
                best_d = da
                best = (lk, False)
            if db <= tol and db < best_d:
                best_d = db
                best = (lk, True)
        return best if best is not None else (None, False)

    def _find_touching_corridor(c_rec: dict, exit_end: str):
        pts, _ = _effective_corridor_pts(c_rec)
        ep = pts[0] if exit_end == 'start' else pts[-1]
        if exit_end == 'end':
            out_dx, out_dy = pts[-1][0] - pts[-2][0], pts[-1][1] - pts[-2][1]
        else:
            out_dx, out_dy = pts[0][0] - pts[1][0], pts[0][1] - pts[1][1]
        ol = math.hypot(out_dx, out_dy)
        out_t = (out_dx / ol, out_dy / ol) if ol > 1e-6 else (1.0, 0.0)

        best = None
        best_d = float('inf')
        for cand in corrs:
            if cand['id'] in visited_corrs:
                continue
            cpts, _ = _effective_corridor_pts(cand)
            tol = max(0.75, min(float(c_rec.get('width_m', 12.0)), float(cand.get('width_m', 12.0))) * 0.22)
            for end_k, cep, nxt in (('start', cpts[0], cpts[1]), ('end', cpts[-1], cpts[-2])):
                d = math.hypot(cep[0] - ep[0], cep[1] - ep[1])
                if d <= tol and d < best_d:
                    cdx, cdy = nxt[0] - cep[0], nxt[1] - cep[1]
                    cl = math.hypot(cdx, cdy)
                    if cl > 1e-6:
                        dot = (out_t[0] * cdx + out_t[1] * cdy) / cl
                        if dot > 0.25:
                            best_d = d
                            best = (cand, end_k == 'end')
        return best if best is not None else (None, False)

    def _step_once_from_corridor_end(cur_corr: dict, cur_exit: str, allow_terminal_link: bool = False):
        """Advance one step from (cur_corr, cur_exit) without closing a loop onto an already-visited corridor."""
        lk, lk_rev = _find_attached_link(cur_corr, cur_exit)
        if lk is not None:
            next_cid = lk.get('host_id') if lk_rev else lk.get('branch_id')
            next_cfid = lk.get('host_fid') if lk_rev else lk.get('branch_fid')
            next_entry_end = lk.get('host_end') if lk_rev else lk.get('branch_end')
            lk_exit_pt = lk['center_pts'][0] if lk_rev else lk['center_pts'][-1]
            nxt_corr = _resolve_corridor(next_cid, next_cfid, near_pt=lk_exit_pt)
            if nxt_corr is not None and nxt_corr['id'] in visited_corrs:
                # Avoid closing a loop back onto an already-visited corridor;
                # only keep a direct seed-adjacent link on tiny 2-corridor loops.
                if allow_terminal_link:
                    visited_links.add(lk['id'])
                    return [_link_piece(lk, lk_rev)], None, None
                return [], None, None
            visited_links.add(lk['id'])
            step_pieces = [_link_piece(lk, lk_rev)]
            if nxt_corr is None:
                return step_pieces, None, None
            visited_corrs.add(nxt_corr['id'])
            nxt_pts, _ = _effective_corridor_pts(nxt_corr)
            d0 = math.hypot(nxt_pts[0][0] - lk_exit_pt[0], nxt_pts[0][1] - lk_exit_pt[1])
            d1 = math.hypot(nxt_pts[-1][0] - lk_exit_pt[0], nxt_pts[-1][1] - lk_exit_pt[1])
            if next_entry_end not in ('start', 'end') or (next_entry_end == 'start' and d1 + 1.0 < d0) or (next_entry_end == 'end' and d0 + 1.0 < d1):
                next_entry_end = 'start' if d0 <= d1 else 'end'
            nxt_rev = (next_entry_end == 'end')
            step_pieces.append(_corridor_piece(nxt_corr, nxt_rev))
            return step_pieces, nxt_corr, ('start' if nxt_rev else 'end')

        nxt_corr, nxt_rev = _find_touching_corridor(cur_corr, cur_exit)
        if nxt_corr is not None and nxt_corr['id'] not in visited_corrs:
            visited_corrs.add(nxt_corr['id'])
            return [_corridor_piece(nxt_corr, nxt_rev)], nxt_corr, ('start' if nxt_rev else 'end')
        return [], None, None

    def _reverse_piece(pc: dict) -> dict:
        return {
            'piece_kind': pc['piece_kind'],
            'id': pc['id'],
            'fid': pc['fid'],
            'pts': list(reversed(pc['pts'])),
            'widths': list(reversed(pc['widths'])),
            'lhs_pts': list(reversed(pc['rhs_pts'])),
            'rhs_pts': list(reversed(pc['lhs_pts'])),
            'reversed': not pc['reversed'],
            'orig_len': pc['orig_len'],
            'clip_start': float(pc.get('clip_start', 0.0)),
            'rec': pc['rec'],
        }

    seed_kind = str(seed_elem.get('kind', 'corridor'))
    core_pieces = []
    fwd_pieces = []
    back_pieces = []
    fwd_state = (None, None)
    back_state = (None, None)

    if seed_kind in ('bend', 'taper', 'corridor_bend', 'taper_connector'):
        visited_links.add(seed_elem['id'])
        core_pieces.append(_link_piece(seed_elem, False))

        # Immediate forward corridor (End B)
        cb = _resolve_corridor(seed_elem.get('branch_id'), seed_elem.get('branch_fid'), near_pt=seed_elem['center_pts'][-1])
        if cb is not None and cb['id'] not in visited_corrs:
            visited_corrs.add(cb['id'])
            cb_pts, _ = _effective_corridor_pts(cb)
            eb = seed_elem.get('branch_end')
            d0 = math.hypot(cb_pts[0][0] - seed_elem['center_pts'][-1][0], cb_pts[0][1] - seed_elem['center_pts'][-1][1])
            d1 = math.hypot(cb_pts[-1][0] - seed_elem['center_pts'][-1][0], cb_pts[-1][1] - seed_elem['center_pts'][-1][1])
            if eb not in ('start', 'end') or (eb == 'start' and d1 + 1.0 < d0) or (eb == 'end' and d0 + 1.0 < d1):
                eb = 'start' if d0 <= d1 else 'end'
            cb_rev = (eb == 'end')
            fwd_pieces.append(_corridor_piece(cb, cb_rev))
            fwd_state = (cb, 'start' if cb_rev else 'end')

        # Immediate backward corridor (End A)
        ca = _resolve_corridor(seed_elem.get('host_id'), seed_elem.get('host_fid'), near_pt=seed_elem['center_pts'][0])
        if ca is not None and ca['id'] not in visited_corrs:
            visited_corrs.add(ca['id'])
            ca_pts, _ = _effective_corridor_pts(ca)
            ea = seed_elem.get('host_end')
            d0 = math.hypot(ca_pts[0][0] - seed_elem['center_pts'][0][0], ca_pts[0][1] - seed_elem['center_pts'][0][1])
            d1 = math.hypot(ca_pts[-1][0] - seed_elem['center_pts'][0][0], ca_pts[-1][1] - seed_elem['center_pts'][0][1])
            if ea not in ('start', 'end') or (ea == 'start' and d1 + 1.0 < d0) or (ea == 'end' and d0 + 1.0 < d1):
                ea = 'start' if d0 <= d1 else 'end'
            ca_back_rev = (ea == 'end')
            back_pieces.append(_corridor_piece(ca, ca_back_rev))
            back_state = (ca, 'start' if ca_back_rev else 'end')
    else:
        visited_corrs.add(seed_elem['id'])
        core_pieces.append(_corridor_piece(seed_elem, False))
        fwd_state = (seed_elem, 'end')
        back_state = (seed_elem, 'start')

    # Balanced alternating forward/backward walk keeps seed_elem centered on closed loops
    # so both ends of seed_elem connect cleanly to adjacent bends/tapers without wrap-around.
    for step_idx in range(32):
        progressed = False
        if fwd_state[0] is not None:
            pcs, nc, ne = _step_once_from_corridor_end(
                fwd_state[0], fwd_state[1], allow_terminal_link=(step_idx == 0)
            )
            if pcs:
                fwd_pieces.extend(pcs)
                progressed = True
            fwd_state = (nc, ne)
        if back_state[0] is not None:
            pcs, nc, ne = _step_once_from_corridor_end(
                back_state[0], back_state[1], allow_terminal_link=(step_idx == 0)
            )
            if pcs:
                back_pieces.extend(pcs)
                progressed = True
            back_state = (nc, ne)
        if not progressed:
            break

    prefix = [_reverse_piece(pc) for pc in reversed(back_pieces)]
    ordered_pieces = prefix + core_pieces + fwd_pieces

    # Stitch pieces cleanly into unified polylines & record exact member station intervals
    all_pts = []
    all_widths = []
    all_lhs = []
    all_rhs = []
    members = []
    cum_s = 0.0

    for pc in ordered_pieces:
        p_pts = pc['pts']
        p_w = pc['widths']
        p_l = pc['lhs_pts']
        p_r = pc['rhs_pts']
        if len(p_pts) < 2:
            continue
        p_len = polyline_length(p_pts)
        s_start = cum_s
        start_idx = 0
        if all_pts:
            seam_d = math.hypot(p_pts[0][0] - all_pts[-1][0], p_pts[0][1] - all_pts[-1][1])
            if seam_d <= 1e-2:
                start_idx = 1
            else:
                cum_s += seam_d
                s_start = cum_s
        for k in range(start_idx, len(p_pts)):
            if all_pts:
                cum_s += math.hypot(p_pts[k][0] - all_pts[-1][0], p_pts[k][1] - all_pts[-1][1])
            all_pts.append(p_pts[k])
            all_widths.append(p_w[k])
            all_lhs.append(p_l[k])
            all_rhs.append(p_r[k])
        members.append({
            'piece_kind': pc['piece_kind'],
            'id': pc['id'],
            'fid': pc['fid'],
            's_start': float(s_start),
            's_end': float(cum_s),
            'reversed': bool(pc['reversed']),
            'orig_len': float(p_len),
            'clip_start': float(pc.get('clip_start', 0.0)),
        })

    if len(all_pts) < 2:
        return {}

    avg_w = sum(all_widths) / float(max(1, len(all_widths)))
    return {
        'center_pts': all_pts,
        'widths': all_widths,
        'lhs_pts': all_lhs,
        'rhs_pts': all_rhs,
        'total_len': float(cum_s),
        'avg_width_m': float(avg_w),
        'members': members,
        'seed_id': seed_elem.get('id'),
        'seed_kind': seed_kind,
        'corridor_type': ctype,
    }


def map_composite_interval_to_members(
    members: list,
    s_lo: float,
    s_hi: float,
    side_sign: float,
) -> list:
    """
    Map a station interval [s_lo, s_hi] on side_sign (+1 left / -1 right) of a composite
    chain onto every overlapped member's local station interval and local side sign.
    Returns list of dicts with keys: piece_kind, id, fid, reversed, local_lo, local_hi, side_sign, member.
    """
    a = min(float(s_lo), float(s_hi))
    b = max(float(s_lo), float(s_hi))
    sgn = 1.0 if float(side_sign) >= 0.0 else -1.0
    hits = []
    for m in (members or []):
        ms0 = float(m['s_start'])
        ms1 = float(m['s_end'])
        ov0 = max(a, ms0)
        ov1 = min(b, ms1)
        if ov1 - ov0 <= 1e-3:
            continue
        orig_len = max(1e-6, float(m.get('orig_len', ms1 - ms0)))
        c_off = float(m.get('clip_start', 0.0))
        if m.get('reversed'):
            loc_hi = max(0.0, min(orig_len, orig_len - (ov0 - ms0)))
            loc_lo = max(0.0, min(orig_len, orig_len - (ov1 - ms0)))
            loc_sgn = -sgn
        else:
            loc_lo = max(0.0, min(orig_len, ov0 - ms0))
            loc_hi = max(0.0, min(orig_len, ov1 - ms0))
            loc_sgn = sgn
        if loc_hi - loc_lo > 1e-3:
            hits.append({
                'piece_kind': m.get('piece_kind', 'corridor'),
                'id': m.get('id'),
                'fid': m.get('fid'),
                'reversed': bool(m.get('reversed', False)),
                'local_lo': float(c_off + loc_lo),
                'local_hi': float(c_off + loc_hi),
                'side_sign': float(loc_sgn),
                'member': m,
            })
    return hits


def resolve_station_on_composite_chain(
    chain: dict,
    saved_station=None,
    saved_pt=None,
    saved_orig_pts=None,
    seed_elem=None,
):
    """
    Resolve a saved station (which may come from a single pre-v4.5 corridor or a
    differently ordered composite chain) onto the current composite chain's exact
    station coordinate system via 2D world-point projection.
    """
    if not chain or len(chain.get('center_pts') or []) < 2:
        return None if saved_station is None else float(saved_station)

    c_pts = chain['center_pts']
    c_tot = float(chain.get('total_len', polyline_length(c_pts)))

    wx = wy = None
    if saved_pt is not None and len(saved_pt) >= 2:
        wx, wy = float(saved_pt[0]), float(saved_pt[1])
    elif saved_station is not None:
        orig_pts = None
        if saved_orig_pts and len(saved_orig_pts) >= 2:
            orig_pts = saved_orig_pts
        elif seed_elem is not None:
            sp = seed_elem.get('center_pts') or seed_elem.get('pts')
            if sp and len(sp) >= 2:
                orig_pts = sp
        if orig_pts is not None:
            o_tot = polyline_length(orig_pts)
            st_clamped = max(0.0, min(o_tot, float(saved_station)))
            ox, oy, _, _ = polyline_point_and_tangent_at_station(orig_pts, st_clamped)
            wx, wy = float(ox), float(oy)
        else:
            return max(0.0, min(c_tot, float(saved_station)))
    else:
        return None

    proj_full = project_point_onto_polyline(c_pts, wx, wy)

    # When mapping a legacy scalar station (saved_pt is None) onto a multi-element loop,
    # prefer the seed element's own station span if its projection matches closely.
    if saved_pt is None and seed_elem is not None and chain.get('members'):
        sid = seed_elem.get('id')
        m_seed = next((m for m in chain['members'] if m.get('id') == sid), None)
        if m_seed is not None:
            ms0 = float(m_seed['s_start'])
            ms1 = float(m_seed['s_end'])
            sub_pts = clip_polyline_ends(c_pts, ms0, max(0.0, c_tot - ms1))
            if len(sub_pts) >= 2:
                proj_sub = project_point_onto_polyline(sub_pts, wx, wy)
                max_ok = max(2.5, float(seed_elem.get('width_m', 12.0)) * 0.5)
                if proj_sub['dist'] <= proj_full['dist'] + 0.75 and proj_sub['dist'] <= max_ok:
                    return float(max(0.0, min(c_tot, ms0 + proj_sub['station'])))

    return float(max(0.0, min(c_tot, proj_full['station'])))



def build_layby_footprint(
    parent_pts: list,
    parent_width_m: float,
    s_bay_start: float,
    s_bay_end: float,
    side_sign: float,
    extra_width_m: float = 3.5,
    taper_length_m: float = 12.0,
    parent_widths: list = None,
    parent_lhs_pts: list = None,
    parent_rhs_pts: list = None,
    taper_start_m: float = None,
    taper_end_m: float = None,
    width_start_m: float = None,
    width_end_m: float = None,
) -> dict:
    """
    Build a layby/passing-bay polygon directly attached to one side
    (side_sign = +1 left or -1 right) of parent_pts (single corridor or composite
    Corridor + Bend + Taper alignment chain).
      - Independent start & end main widths (width_start_m, width_end_m), smoothly
        interpolated along straight or curved main layby edges.
      - Independent start & end taper lengths (taper_start_m, taper_end_m).
      - Near-zero taper length (< 0.25 m) snaps to 0.0 m for a crisp square cap end,
        returning cap_start_mid_pt / cap_end_mid_pt for corridor snapping.
    """
    if len(parent_pts) < 2:
        return {}
    total = polyline_length(parent_pts)
    if total < 2.0:
        return {}

    sa = max(0.0, min(total, float(s_bay_start)))
    sb = max(0.0, min(total, float(s_bay_end)))
    raw_ts = float(taper_start_m) if taper_start_m is not None else float(taper_length_m)
    raw_te = float(taper_end_m) if taper_end_m is not None else float(taper_length_m)
    ws = max(0.5, float(width_start_m if width_start_m is not None else extra_width_m))
    we = max(0.5, float(width_end_m if width_end_m is not None else extra_width_m))
    if sa > sb:
        sa, sb = sb, sa
        raw_ts, raw_te = raw_te, raw_ts
        ws, we = we, ws
    if sb - sa < 1.0:
        mid = 0.5 * (sa + sb)
        sa = max(0.0, mid - 2.0)
        sb = min(total, mid + 2.0)

    taper_s = 0.0 if raw_ts < 0.25 else max(0.0, raw_ts)
    taper_e = 0.0 if raw_te < 0.25 else max(0.0, raw_te)
    ew = 0.5 * (ws + we)

    s_ts = max(0.0, sa - taper_s)
    s_te = min(total, sb + taper_e)
    square_start = (sa - s_ts) < 0.25
    square_end = (s_te - sb) < 0.25
    if square_start:
        s_ts = sa
        taper_s = 0.0
    else:
        taper_s = sa - s_ts
    if square_end:
        s_te = sb
        taper_e = 0.0
    else:
        taper_e = s_te - sb
    sgn = 1.0 if float(side_sign) >= 0.0 else -1.0

    # Key stations: taper tips + main layby start/end + parent polyline vertices
    # (straight corridors stay cleanly linear; curved/segmented corridors smoothly interpolate width)
    raw_s = [s_ts, sa, sb, s_te]
    step_span = 8.0 if abs(we - ws) > 0.05 else 12.0
    if sb - sa > step_span:
        body_steps = max(2, int(math.ceil((sb - sa) / step_span)))
        for k in range(1, body_steps):
            raw_s.append(sa + (sb - sa) * (float(k) / float(body_steps)))

    # Inject every interior parent chain vertex (bend chords / curved segments / taper joints) inside [s_ts, s_te]
    for vs in _polyline_vertex_stations(parent_pts):
        if s_ts + 1e-3 < vs < s_te - 1e-3:
            raw_s.append(vs)
    raw_s.sort()

    sample_s = []
    for val in raw_s:
        if not sample_s or val - sample_s[-1] > 1e-3:
            sample_s.append(val)

    if len(sample_s) < 2:
        return {}

    inner_edge = []
    outer_edge = []
    center_pts_sub = []
    for s in sample_s:
        ex, ey, cx, cy, etx, ety, _half_w = _composite_width_and_edge_at_station(
            parent_pts,
            s,
            parent_width_m,
            sgn,
            widths=parent_widths,
            lhs_pts=parent_lhs_pts,
            rhs_pts=parent_rhs_pts,
        )
        enx, eny = sgn * (-ety), sgn * etx
        dw = compute_layby_extra_width_at_station(s, s_ts, sa, sb, s_te, ew, width_start_m=ws, width_end_m=we)
        center_pts_sub.append((cx, cy))
        inner_edge.append((ex, ey))
        outer_edge.append((ex + enx * dw, ey + eny * dw))

    # Build clean polygon ring without duplicate collapsed taper-tip vertices
    ring = list(inner_edge)
    rev_out = list(reversed(outer_edge))
    if rev_out and ring and math.hypot(rev_out[0][0] - ring[-1][0], rev_out[0][1] - ring[-1][1]) < 1e-4:
        rev_out = rev_out[1:]
    if rev_out and ring and math.hypot(rev_out[-1][0] - ring[0][0], rev_out[-1][1] - ring[0][1]) < 1e-4:
        rev_out = rev_out[:-1]
    ring.extend(rev_out)
    if ring:
        ring.append(ring[0])

    def _square_cap_geom(p_in, p_out, p_adj_in):
        dx_c = float(p_out[0]) - float(p_in[0])
        dy_c = float(p_out[1]) - float(p_in[1])
        cl = math.hypot(dx_c, dy_c)
        if cl <= 1e-6:
            return None, None, 0.0
        mid = (0.5 * (float(p_in[0]) + float(p_out[0])), 0.5 * (float(p_in[1]) + float(p_out[1])))
        tx = -dy_c / cl
        ty = dx_c / cl
        ref_x = float(p_in[0]) - float(p_adj_in[0])
        ref_y = float(p_in[1]) - float(p_adj_in[1])
        if tx * ref_x + ty * ref_y < 0.0:
            tx, ty = -tx, -ty
        return mid, (tx, ty), cl

    cap_start_mid_pt, cap_start_out_dir, cap_start_w = (
        _square_cap_geom(inner_edge[0], outer_edge[0], inner_edge[1])
        if (square_start and len(inner_edge) >= 2 and len(outer_edge) >= 2)
        else (None, None, 0.0)
    )
    cap_end_mid_pt, cap_end_out_dir, cap_end_w = (
        _square_cap_geom(inner_edge[-1], outer_edge[-1], inner_edge[-2])
        if (square_end and len(inner_edge) >= 2 and len(outer_edge) >= 2)
        else (None, None, 0.0)
    )

    return {
        's_taper_start': s_ts,
        's_bay_start': sa,
        's_bay_end': sb,
        's_taper_end': s_te,
        'side_sign': sgn,
        'extra_width_m': ew,
        'width_start_m': ws,
        'width_end_m': we,
        'taper_length_m': 0.5 * (taper_s + taper_e),
        'taper_start_m': taper_s,
        'taper_end_m': taper_e,
        'square_start': square_start,
        'square_end': square_end,
        'cap_start_mid_pt': cap_start_mid_pt,
        'cap_end_mid_pt': cap_end_mid_pt,
        'cap_start_out_dir': cap_start_out_dir,
        'cap_end_out_dir': cap_end_out_dir,
        'cap_start_inner_pt': inner_edge[0] if (square_start and inner_edge) else None,
        'cap_start_outer_pt': outer_edge[0] if (square_start and outer_edge) else None,
        'cap_end_inner_pt': inner_edge[-1] if (square_end and inner_edge) else None,
        'cap_end_outer_pt': outer_edge[-1] if (square_end and outer_edge) else None,
        'cap_start_width_m': cap_start_w if square_start else 0.0,
        'cap_end_width_m': cap_end_w if square_end else 0.0,
        'sample_stations': sample_s,
        'center_pts': center_pts_sub,
        'inner_edge': inner_edge,
        'outer_edge': outer_edge,
        'polygon_ring': ring,
    }


# ==============================================================================
# 4B. ORIENTED HALF-EDGE KERB BOUNDARY GRAPH (v4.6)
#     Unifies Corridors + Bends + Tapers + Pair Junctions + Laybys into
#     continuous directed kerb chains (road on RIGHT, exterior terrain on LEFT,
#     outward normal ALWAYS (-ety, etx)) so:
#       - Junction landings seamlessly include Laybys and neighbouring Junctions
#       - Laybys seamlessly follow around Junction fillet corners
# ==============================================================================
def _subtract_intervals(total_len: float, openings: list, min_piece_m: float = 0.05) -> list:
    """Subtract a list of (lo, hi) opening intervals from [0, total_len] and return remaining intervals."""
    tot = float(total_len)
    if tot <= min_piece_m:
        return []
    if not openings:
        return [(0.0, tot)]
    norm = []
    for item in openings:
        a = max(0.0, min(tot, float(item[0])))
        b = max(0.0, min(tot, float(item[1])))
        if b < a:
            a, b = b, a
        if b - a > 1e-4:
            norm.append((a, b))
    if not norm:
        return [(0.0, tot)]
    norm.sort()
    merged = [list(norm[0])]
    for a, b in norm[1:]:
        if a <= merged[-1][1] + 1e-4:
            if b > merged[-1][1]:
                merged[-1][1] = b
        else:
            merged.append([a, b])
    rem = []
    cur = 0.0
    for a, b in merged:
        if a - cur > min_piece_m:
            rem.append((cur, a))
        cur = max(cur, b)
    if tot - cur > min_piece_m:
        rem.append((cur, tot))
    return rem


def _clip_synchronized_polylines(
    edge_pts: list,
    center_pts: list,
    widths: list,
    s_lo: float,
    s_hi: float,
    measure_on_center: bool = False,
    local_stations: list = None,
) -> tuple:
    """
    Clip an edge polyline (and its synchronized center_pts & widths of equal length)
    to arc-length interval [s_lo, s_hi] measured along edge_pts (or center_pts when
    measure_on_center=True for exact corridor/link centreline station alignment).
    When local_stations is supplied, returns a 4-tuple (out_e, out_c, out_w, out_ls)
    preserving exact 1-to-1 per-vertex local stations; otherwise returns 3-tuple.
    """
    n = len(edge_pts)
    want_ls = local_stations is not None and len(local_stations) == n
    if n < 2 or len(center_pts) != n or len(widths) != n:
        return ([], [], [], []) if want_ls else ([], [], [])
    st = _polyline_vertex_stations(center_pts if measure_on_center else edge_pts)
    tot = st[-1]
    if tot <= 1e-6:
        return ([], [], [], []) if want_ls else ([], [], [])
    a = max(0.0, min(tot, float(s_lo)))
    b = max(0.0, min(tot, float(s_hi)))
    if b - a <= 1e-4:
        return ([], [], [], []) if want_ls else ([], [], [])

    def _interp(s_val: float):
        for i in range(n - 1):
            if s_val <= st[i + 1] + 1e-9 or i == n - 2:
                seg_l = st[i + 1] - st[i]
                f = max(0.0, min(1.0, (s_val - st[i]) / seg_l)) if seg_l > 1e-9 else 0.0
                e = (
                    edge_pts[i][0] + (edge_pts[i + 1][0] - edge_pts[i][0]) * f,
                    edge_pts[i][1] + (edge_pts[i + 1][1] - edge_pts[i][1]) * f,
                )
                c = (
                    center_pts[i][0] + (center_pts[i + 1][0] - center_pts[i][0]) * f,
                    center_pts[i][1] + (center_pts[i + 1][1] - center_pts[i][1]) * f,
                )
                w = float(widths[i]) + (float(widths[i + 1]) - float(widths[i])) * f
                ls_v = (
                    float(local_stations[i]) + (float(local_stations[i + 1]) - float(local_stations[i])) * f
                    if want_ls
                    else 0.0
                )
                return e, c, w, ls_v
        return edge_pts[-1], center_pts[-1], float(widths[-1]), (float(local_stations[-1]) if want_ls else 0.0)

    e0, c0, w0, ls0 = _interp(a)
    out_e = [e0]
    out_c = [c0]
    out_w = [w0]
    out_ls = [ls0]
    for i in range(n):
        if a + 1e-4 < st[i] < b - 1e-4:
            if math.hypot(edge_pts[i][0] - out_e[-1][0], edge_pts[i][1] - out_e[-1][1]) > 1e-4:
                out_e.append(edge_pts[i])
                out_c.append(center_pts[i])
                out_w.append(float(widths[i]))
                if want_ls:
                    out_ls.append(float(local_stations[i]))
    e1, c1, w1, ls1 = _interp(b)
    if math.hypot(e1[0] - out_e[-1][0], e1[1] - out_e[-1][1]) > 1e-4:
        out_e.append(e1)
        out_c.append(c1)
        out_w.append(w1)
        if want_ls:
            out_ls.append(ls1)
    if len(out_e) < 2:
        return ([], [], [], []) if want_ls else ([], [], [])
    if want_ls:
        return out_e, out_c, out_w, out_ls
    return out_e, out_c, out_w


def _sync_center_to_edge_length(edge_pts: list, center_pts: list) -> list:
    """Resample center_pts by normalized arc-length fraction so len(center_pts) == len(edge_pts)."""
    ne = len(edge_pts)
    if ne == 0:
        return []
    if center_pts and len(center_pts) == ne:
        return [(float(p[0]), float(p[1])) for p in center_pts]
    if not center_pts or len(center_pts) < 2:
        return [(float(p[0]), float(p[1])) for p in edge_pts]
    st_e = _polyline_vertex_stations(edge_pts)
    tot_e = max(1e-6, st_e[-1])
    tot_c = polyline_length(center_pts)
    out = []
    for sv in st_e:
        frac = max(0.0, min(1.0, sv / tot_e))
        cx, cy, _, _ = polyline_point_and_tangent_at_station(center_pts, frac * tot_c)
        out.append((float(cx), float(cy)))
    return out


def _map_kerb_member_station(member: dict, s_kerb: float) -> float:
    """
    Map a kerb-chain arc-length station s_kerb inside member onto that member's exact
    native local station (centreline station for corridor/bend/taper; native edge arc-length
    for junction_lhs/junction_rhs/layby) using exact per-vertex piecewise interpolation when
    edge_s_pts/local_s_pts are present.
    """
    ms0 = float(member['s_start'])
    ms1 = float(member['s_end'])
    sv = max(ms0, min(ms1, float(s_kerb)))
    es_pts = member.get('edge_s_pts')
    ls_pts = member.get('local_s_pts')
    if es_pts and ls_pts and len(es_pts) == len(ls_pts) and len(es_pts) >= 2:
        if sv <= es_pts[0] + 1e-9:
            return float(ls_pts[0])
        if sv >= es_pts[-1] - 1e-9:
            return float(ls_pts[-1])
        for i in range(len(es_pts) - 1):
            if sv <= es_pts[i + 1] + 1e-9:
                seg_l = es_pts[i + 1] - es_pts[i]
                f = max(0.0, min(1.0, (sv - es_pts[i]) / seg_l)) if seg_l > 1e-9 else 0.0
                return float(ls_pts[i] + (ls_pts[i + 1] - ls_pts[i]) * f)
        return float(ls_pts[-1])
    span_m = max(1e-6, ms1 - ms0)
    f = max(0.0, min(1.0, (sv - ms0) / span_m))
    ls0 = float(member['local_s0'])
    ls1 = float(member['local_s1'])
    return float(ls0 + (ls1 - ls0) * f)


def _slice_member_station_table(member: dict, a: float, b: float, delta_s: float) -> tuple:
    """Slice a member's (edge_s_pts, local_s_pts) table to [a, b] and shift edge_s by delta_s."""
    es_pts = member.get('edge_s_pts')
    ls_pts = member.get('local_s_pts')
    if not es_pts or not ls_pts or len(es_pts) != len(ls_pts) or len(es_pts) < 2:
        return None, None
    out_e = [float(a + delta_s)]
    out_l = [_map_kerb_member_station(member, a)]
    for ek, lk in zip(es_pts, ls_pts):
        if a + 1e-4 < ek < b - 1e-4:
            out_e.append(float(ek + delta_s))
            out_l.append(float(lk))
    out_e.append(float(b + delta_s))
    out_l.append(_map_kerb_member_station(member, b))
    return out_e, out_l


def _rotate_closed_kerb_chain(chain: dict, seam_station: float) -> dict:
    """
    Rotate a closed kerb chain so station 0 lies at seam_station (typically opposite the
    anchor point) so all station intervals stay contiguous without wrapping around 0/total_len.
    """
    if not chain or not chain.get('is_closed'):
        return chain
    edge_pts = list(chain.get('edge_pts') or [])
    center_pts = list(chain.get('center_pts') or [])
    widths = list(chain.get('widths') or [])
    tot = float(chain.get('total_len', polyline_length(edge_pts)))
    if len(edge_pts) < 4 or tot < 1.0:
        return chain
    s_cut = float(seam_station) % tot
    if s_cut < 0.25 or tot - s_cut < 0.25:
        return chain

    e_hi, c_hi, w_hi = _clip_synchronized_polylines(edge_pts, center_pts, widths, s_cut, tot)
    e_lo, c_lo, w_lo = _clip_synchronized_polylines(edge_pts, center_pts, widths, 0.0, s_cut)
    if len(e_hi) < 2 or len(e_lo) < 2:
        return chain

    new_e = list(e_hi) + list(e_lo[1:])
    new_c = list(c_hi) + list(c_lo[1:])
    new_w = list(w_hi) + list(w_lo[1:])

    # Remap member intervals & exact station lookup tables across the cut
    new_members = []
    shift = tot - s_cut
    for m in (chain.get('members') or []):
        ms0 = float(m['s_start'])
        ms1 = float(m['s_end'])
        # Part above s_cut moves to [ms0 - s_cut, ms1 - s_cut]
        if ms1 > s_cut + 1e-4:
            a = max(ms0, s_cut)
            b = ms1
            if b - a > 1e-4:
                m2 = dict(m)
                m2['s_start'] = float(a - s_cut)
                m2['s_end'] = float(b - s_cut)
                m2['local_s0'] = _map_kerb_member_station(m, a)
                m2['local_s1'] = _map_kerb_member_station(m, b)
                es_sub, ls_sub = _slice_member_station_table(m, a, b, -s_cut)
                if es_sub is not None:
                    m2['edge_s_pts'] = es_sub
                    m2['local_s_pts'] = ls_sub
                new_members.append(m2)
        # Part below s_cut moves to [ms0 + shift, ms1 + shift]
        if ms0 < s_cut - 1e-4:
            a = ms0
            b = min(ms1, s_cut)
            if b - a > 1e-4:
                m2 = dict(m)
                m2['s_start'] = float(a + shift)
                m2['s_end'] = float(b + shift)
                m2['local_s0'] = _map_kerb_member_station(m, a)
                m2['local_s1'] = _map_kerb_member_station(m, b)
                es_sub, ls_sub = _slice_member_station_table(m, a, b, shift)
                if es_sub is not None:
                    m2['edge_s_pts'] = es_sub
                    m2['local_s_pts'] = ls_sub
                new_members.append(m2)
    new_members.sort(key=lambda item: item['s_start'])

    out = dict(chain)
    out['edge_pts'] = new_e
    out['center_pts'] = new_c
    out['widths'] = new_w
    out['total_len'] = float(polyline_length(new_e))
    out['members'] = new_members
    return out


def _kerb_edge_at_station(kerb_chain: dict, station: float) -> tuple:
    """
    Evaluate exact kerb edge point, paired centreline point, kerb unit tangent (etx, ety),
    and local half-width at arc-length station along an oriented kerb chain.
    Road interior is ALWAYS on the RIGHT; outward normal into exterior terrain is ALWAYS (-ety, etx).
    Returns (ex, ey, cx, cy, etx, ety, half_w).
    """
    edge_pts = kerb_chain.get('edge_pts') or []
    center_pts = kerb_chain.get('center_pts') or edge_pts
    widths = kerb_chain.get('widths')
    default_w = float(kerb_chain.get('avg_width_m', 12.0))
    n = len(edge_pts)
    if n < 2:
        hw = max(0.5, default_w * 0.5)
        x0, y0 = (edge_pts[0][0], edge_pts[0][1]) if n == 1 else (0.0, 0.0)
        return x0, y0, x0, y0, 1.0, 0.0, hw

    st = _polyline_vertex_stations(edge_pts)
    tot = st[-1]
    s = max(0.0, min(tot, float(station)))

    seg_i = n - 2
    frac = 1.0
    for i in range(n - 1):
        if s <= st[i + 1] + 1e-9 or i == n - 2:
            seg_i = i
            seg_l = st[i + 1] - st[i]
            frac = max(0.0, min(1.0, (s - st[i]) / seg_l)) if seg_l > 1e-9 else 0.0
            break

    e0, e1 = edge_pts[seg_i], edge_pts[seg_i + 1]
    ex = e0[0] + (e1[0] - e0[0]) * frac
    ey = e0[1] + (e1[1] - e0[1]) * frac
    edx, edy = e1[0] - e0[0], e1[1] - e0[1]
    el = math.hypot(edx, edy)
    if el > 1e-6:
        etx, ety = edx / el, edy / el
    else:
        _, _, etx, ety = polyline_point_and_tangent_at_station(edge_pts, s)

    if len(center_pts) == n:
        c0, c1 = center_pts[seg_i], center_pts[seg_i + 1]
        cx = c0[0] + (c1[0] - c0[0]) * frac
        cy = c0[1] + (c1[1] - c0[1]) * frac
    else:
        cx, cy = ex, ey

    if widths is not None and len(widths) == n:
        w_here = float(widths[seg_i]) + (float(widths[seg_i + 1]) - float(widths[seg_i])) * frac
        half_w = max(0.5, w_here * 0.5)
    else:
        half_w = max(0.5, default_w * 0.5)

    return ex, ey, cx, cy, etx, ety, half_w


def _sample_kerb_edge_arc(kerb_chain: dict, s_from: float, s_to: float, step_m: float = 3.0) -> list:
    """
    Sample points strictly along an oriented kerb chain from s_from to s_to, preserving
    every interior kerb vertex (bend chords, layby corners, junction fillet vertices).
    """
    edge_pts = kerb_chain.get('edge_pts') or []
    if len(edge_pts) < 2:
        return []
    span = abs(s_to - s_from)
    n_steps = max(2, min(64, int(math.ceil(span / max(0.5, step_m)))))
    forward = s_to >= s_from
    lo = min(s_from, s_to)
    hi = max(s_from, s_to)

    raw_s = [s_from + (s_to - s_from) * (float(k) / float(n_steps)) for k in range(n_steps + 1)]
    for vs in _polyline_vertex_stations(edge_pts):
        if lo + 1e-3 < vs < hi - 1e-3:
            raw_s.append(vs)
    raw_s.sort(reverse=(not forward))

    dedup_s = []
    for sv in raw_s:
        if not dedup_s or abs(sv - dedup_s[-1]) > 1e-3:
            dedup_s.append(sv)
    if not dedup_s:
        dedup_s = [s_from, s_to]

    out = []
    for sv in dedup_s:
        ex, ey, *_ = _kerb_edge_at_station(kerb_chain, sv)
        if not out or math.hypot(ex - out[-1][0], ey - out[-1][1]) > 1e-4:
            out.append((ex, ey))
    return out


def map_kerb_interval_to_members(members: list, s_lo: float, s_hi: float) -> list:
    """
    Map an arc-length interval [s_lo, s_hi] on an oriented kerb chain onto every overlapped
    member's exact local station interval and piece metadata (using exact per-vertex
    edge_s_pts -> local_s_pts mapping so bends, curves, and corners have zero drift).
    Note: for corridor/bend/taper pieces, local_lo/local_hi are mapped back to the piece's
    CENTRELINE station space (including clip_start offset for corridors) so side_openings
    match the exact station coordinates expected by mesh_engine.
    For junction_lhs, junction_rhs, and layby pieces, local_lo/local_hi are arc-length
    stations along that piece's native forward edge polyline.
    """
    a = min(float(s_lo), float(s_hi))
    b = max(float(s_lo), float(s_hi))
    hits = []
    for m in (members or []):
        ms0 = float(m['s_start'])
        ms1 = float(m['s_end'])
        ov0 = max(a, ms0)
        ov1 = min(b, ms1)
        if ov1 - ov0 <= 1e-3:
            continue
        val_a = _map_kerb_member_station(m, ov0)
        val_b = _map_kerb_member_station(m, ov1)
        if val_a <= val_b:
            loc_lo, loc_hi = val_a, val_b
            kerb_s_lo, kerb_s_hi = ov0, ov1
        else:
            loc_lo, loc_hi = val_b, val_a
            kerb_s_lo, kerb_s_hi = ov1, ov0
        if loc_hi - loc_lo > 1e-3:
            hits.append({
                'piece_kind': m.get('piece_kind', 'corridor'),
                'id': m.get('id'),
                'fid': m.get('fid'),
                'reversed': bool(m.get('reversed', False)),
                'local_lo': float(loc_lo),
                'local_hi': float(loc_hi),
                'kerb_s_lo': float(kerb_s_lo),
                'kerb_s_hi': float(kerb_s_hi),
                'side_sign': float(m.get('side_sign', 1.0)),
                'member': m,
            })
    return hits


def topological_sort_connection_items(items: list) -> list:
    """
    Stable topological sort for mixed layby & pair-junction feature records using
    each item's 'fid' and optional 'depends_on_fids', with ascending 'fid' tie-breaking.
    Cycles (if any) break deterministically by lowest fid.
    """
    if not items or len(items) <= 1:
        return list(items or [])
    by_fid = {}
    no_fid = []
    for idx, it in enumerate(items):
        fid = it.get('fid')
        if fid is not None:
            by_fid[int(fid)] = (idx, it)
        else:
            no_fid.append(it)
    fids = sorted(by_fid.keys())
    deps = {}
    for f in fids:
        raw_d = by_fid[f][1].get('depends_on_fids') or []
        d_set = set()
        for df in raw_d:
            try:
                di = int(df)
                if di in by_fid and di != f:
                    d_set.add(di)
            except Exception:
                pass
        deps[f] = d_set

    ordered = []
    remaining = set(fids)
    while remaining:
        ready = sorted([f for f in remaining if not (deps[f] & remaining)])
        if not ready:
            # Break any cycle deterministically by lowest fid
            pick = min(remaining)
        else:
            pick = ready[0]
        remaining.remove(pick)
        ordered.append(by_fid[pick][1])
    ordered.extend(no_fid)
    return ordered


def build_kerb_boundary_graph(
    corridors: list,
    link_records: list = None,
    pair_junctions: list = None,
    laybys: list = None,
    corridor_type: str = None,
    include_laybys: bool = False,
    exclude_corridor_ids=None,
    exclude_junction_fids=None,
    exclude_layby_fids=None,
    seam_tol_m: float = 1.25,
) -> list:
    """
    Build continuous oriented kerb boundary chains across Corridors, Bends, Tapers,
    Pair Junctions / Slip Lanes, and (when include_laybys=True) Laybys.
    Every chain satisfies the Orientation Invariant:
      - Road carriageway interior is strictly on the RIGHT
      - Exterior terrain is strictly on the LEFT
      - Outward unit normal is ALWAYS (-ety, etx)
    Pieces are clipped by existing openings/clips and stitched head-to-tail into open
    chains and closed loops with exact per-member station intervals.
    """
    excl_corrs = set(exclude_corridor_ids or [])
    excl_j_fids = set(int(x) for x in (exclude_junction_fids or []) if x is not None)
    excl_lb_fids = set(int(x) for x in (exclude_layby_fids or []) if x is not None)
    ctype_filter = (corridor_type or '').strip().lower() if corridor_type else None

    def _ctype_ok(rec) -> bool:
        if not ctype_filter:
            return True
        return (rec.get('corridor_type') or 'road').strip().lower() == ctype_filter

    atomic_pieces = []

    # 1. Corridor half-edge kerbs (left forward, right reversed), honouring clips & side_openings
    for c in (corridors or []):
        if not _ctype_ok(c) or c.get('id') in excl_corrs:
            continue
        raw_pts = [(float(p[0]), float(p[1])) for p in (c.get('pts') or [])]
        if len(raw_pts) < 2:
            continue
        raw_len = polyline_length(raw_pts)
        if raw_len < 0.5:
            continue
        c_cs = max(0.0, float(c.get('clip_start', 0.0)))
        c_ce = max(0.0, float(c.get('clip_end', 0.0)))
        if c_cs + c_ce >= raw_len - 0.5:
            continue
        eff_pts_raw = clip_polyline_ends(raw_pts, c_cs, c_ce) if (c_cs > 1e-3 or c_ce > 1e-3) else raw_pts
        if len(eff_pts_raw) < 2:
            continue
        # Resample with the exact corridor sample_gap_m so kerb edge geometry matches
        # mesh_engine Section 1G tramlines 1-to-1 around bends and corners.
        s_gap = max(0.5, float(c.get('sample_gap_m', 12.0)))
        eff_pts, eff_local_st = resample_polyline_with_stations(eff_pts_raw, s_gap)
        if len(eff_pts) < 2:
            continue
        eff_len = eff_local_st[-1] if eff_local_st else polyline_length(eff_pts)
        eff_global_st = [c_cs + float(sv) for sv in eff_local_st]
        w_val = max(0.5, float(c.get('width_m', 12.0)))
        hw = [w_val * 0.5] * len(eff_pts)
        l_pts, r_pts = build_variable_offset_tramlines(eff_pts, hw, hw)
        ws = [w_val] * len(eff_pts)

        # Split side_openings into local [0, eff_len] intervals per side
        l_opens = []
        r_opens = []
        for (o_lo, o_hi, o_sgn) in (c.get('side_openings') or []):
            a_loc = float(o_lo) - c_cs
            b_loc = float(o_hi) - c_cs
            if b_loc <= 0.0 or a_loc >= eff_len:
                continue
            iv = (max(0.0, a_loc), min(eff_len, b_loc))
            if float(o_sgn) >= 0.0:
                l_opens.append(iv)
            else:
                r_opens.append(iv)

        # Left kerb (forward along eff_pts -> road on RIGHT, exterior on LEFT)
        for (ia, ib) in _subtract_intervals(eff_len, l_opens):
            se, sc, sw, sls = _clip_synchronized_polylines(
                l_pts, eff_pts, ws, ia, ib, measure_on_center=True, local_stations=eff_global_st
            )
            if len(se) >= 2:
                atomic_pieces.append({
                    'piece_kind': 'corridor',
                    'id': c['id'],
                    'fid': c.get('fid', -1),
                    'corridor_type': (c.get('corridor_type') or 'road').strip().lower(),
                    'edge_pts': se,
                    'center_pts': sc,
                    'widths': sw,
                    'local_st': sls,
                    'reversed': False,
                    'side_sign': 1.0,
                    'local_s0': float(c_cs + ia),
                    'local_s1': float(c_cs + ib),
                    'orig_len': float(eff_len),
                    'clip_start': float(c_cs),
                })

        # Right kerb (reversed along eff_pts -> road on RIGHT, exterior on LEFT)
        for (ia, ib) in _subtract_intervals(eff_len, r_opens):
            se, sc, sw, sls = _clip_synchronized_polylines(
                r_pts, eff_pts, ws, ia, ib, measure_on_center=True, local_stations=eff_global_st
            )
            if len(se) >= 2:
                atomic_pieces.append({
                    'piece_kind': 'corridor',
                    'id': c['id'],
                    'fid': c.get('fid', -1),
                    'corridor_type': (c.get('corridor_type') or 'road').strip().lower(),
                    'edge_pts': list(reversed(se)),
                    'center_pts': list(reversed(sc)),
                    'widths': list(reversed(sw)),
                    'local_st': list(reversed(sls)),
                    'reversed': True,
                    'side_sign': -1.0,
                    'local_s0': float(c_cs + ib),
                    'local_s1': float(c_cs + ia),
                    'orig_len': float(eff_len),
                    'clip_start': float(c_cs),
                })

    # 2. Bend & Taper Link half-edge kerbs
    for lk in (link_records or []):
        if not _ctype_ok(lk):
            continue
        if lk.get('host_id') in excl_corrs or lk.get('branch_id') in excl_corrs:
            continue
        c_pts = [(float(p[0]), float(p[1])) for p in (lk.get('center_pts') or [])]
        n = len(c_pts)
        if n < 2:
            continue
        c_st = _polyline_vertex_stations(c_pts)
        c_len = c_st[-1]
        if c_len < 0.25:
            continue
        ws = [max(0.5, float(v)) for v in (lk.get('widths') or [])]
        if len(ws) != n:
            w_def = max(0.5, float(lk.get('width_m', 12.0)))
            ws = [w_def] * n
        l_pts = [(float(p[0]), float(p[1])) for p in (lk.get('lhs_pts') or [])]
        r_pts = [(float(p[0]), float(p[1])) for p in (lk.get('rhs_pts') or [])]
        if len(l_pts) != n or len(r_pts) != n:
            hw = [w * 0.5 for w in ws]
            l_pts, r_pts = build_variable_offset_tramlines(c_pts, hw, hw)

        raw_opens = list(lk.get('side_openings') or [])
        if lk.get('pending_ref') is not None:
            raw_opens.extend(lk['pending_ref'].get('side_openings') or [])
        l_opens = [(float(a), float(b)) for (a, b, sg) in raw_opens if float(sg) >= 0.0]
        r_opens = [(float(a), float(b)) for (a, b, sg) in raw_opens if float(sg) < 0.0]

        pk = str(lk.get('kind', 'bend'))
        for (ia, ib) in _subtract_intervals(c_len, l_opens):
            se, sc, sw, sls = _clip_synchronized_polylines(
                l_pts, c_pts, ws, ia, ib, measure_on_center=True, local_stations=c_st
            )
            if len(se) >= 2:
                atomic_pieces.append({
                    'piece_kind': pk,
                    'id': lk['id'],
                    'fid': lk.get('fid', -1),
                    'corridor_type': (lk.get('corridor_type') or 'road').strip().lower(),
                    'edge_pts': se,
                    'center_pts': sc,
                    'widths': sw,
                    'local_st': sls,
                    'reversed': False,
                    'side_sign': 1.0,
                    'local_s0': float(ia),
                    'local_s1': float(ib),
                    'orig_len': float(c_len),
                    'clip_start': 0.0,
                })

        for (ia, ib) in _subtract_intervals(c_len, r_opens):
            se, sc, sw, sls = _clip_synchronized_polylines(
                r_pts, c_pts, ws, ia, ib, measure_on_center=True, local_stations=c_st
            )
            if len(se) >= 2:
                atomic_pieces.append({
                    'piece_kind': pk,
                    'id': lk['id'],
                    'fid': lk.get('fid', -1),
                    'corridor_type': (lk.get('corridor_type') or 'road').strip().lower(),
                    'edge_pts': list(reversed(se)),
                    'center_pts': list(reversed(sc)),
                    'widths': list(reversed(sw)),
                    'local_st': list(reversed(sls)),
                    'reversed': True,
                    'side_sign': -1.0,
                    'local_s0': float(ib),
                    'local_s1': float(ia),
                    'orig_len': float(c_len),
                    'clip_start': 0.0,
                })

    # 3. Pair Junction / Slip Lane kerb fillets:
    #    - lhs_pts (H_L -> P_branch_L): road on RIGHT, exterior on LEFT (forward)
    #    - reversed(rhs_pts) (P_branch_R -> H_R): road on RIGHT, exterior on LEFT (reversed)
    for pj in (pair_junctions or []):
        if not _ctype_ok(pj):
            continue
        pfid = pj.get('fid')
        if pfid is not None and int(pfid) in excl_j_fids:
            continue
        if pj.get('branch_id') in excl_corrs:
            continue
        j_id = pj.get('id') or f"junc_{pfid if pfid is not None else 0}"
        c_pts = [(float(p[0]), float(p[1])) for p in (pj.get('center_pts') or [])]
        l_pts = [(float(p[0]), float(p[1])) for p in (pj.get('lhs_pts') or [])]
        r_pts = [(float(p[0]), float(p[1])) for p in (pj.get('rhs_pts') or [])]
        bw = max(0.5, float(pj.get('branch_width_m', pj.get('width_m', 8.0))))
        ct = (pj.get('corridor_type') or 'road').strip().lower()

        if len(l_pts) >= 2:
            l_st = _polyline_vertex_stations(l_pts)
            l_len = l_st[-1]
            l_ctr = _sync_center_to_edge_length(l_pts, c_pts)
            l_ws = [bw] * len(l_pts)
            l_opens = list(pj.get('lhs_openings') or [])
            for (ia, ib) in _subtract_intervals(l_len, l_opens):
                se, sc, sw, sls = _clip_synchronized_polylines(l_pts, l_ctr, l_ws, ia, ib, local_stations=l_st)
                if len(se) >= 2:
                    atomic_pieces.append({
                        'piece_kind': 'junction_lhs',
                        'id': j_id,
                        'fid': pfid if pfid is not None else -1,
                        'corridor_type': ct,
                        'edge_pts': se,
                        'center_pts': sc,
                        'widths': sw,
                        'local_st': sls,
                        'reversed': False,
                        'side_sign': 1.0,
                        'local_s0': float(ia),
                        'local_s1': float(ib),
                        'orig_len': float(l_len),
                        'clip_start': 0.0,
                    })

        if len(r_pts) >= 2:
            r_st = _polyline_vertex_stations(r_pts)
            r_len = r_st[-1]
            r_ctr = _sync_center_to_edge_length(r_pts, c_pts)
            r_ws = [bw] * len(r_pts)
            r_opens = list(pj.get('rhs_openings') or [])
            for (ia, ib) in _subtract_intervals(r_len, r_opens):
                se, sc, sw, sls = _clip_synchronized_polylines(r_pts, r_ctr, r_ws, ia, ib, local_stations=r_st)
                if len(se) >= 2:
                    atomic_pieces.append({
                        'piece_kind': 'junction_rhs',
                        'id': j_id,
                        'fid': pfid if pfid is not None else -1,
                        'corridor_type': ct,
                        'edge_pts': list(reversed(se)),
                        'center_pts': list(reversed(sc)),
                        'widths': list(reversed(sw)),
                        'local_st': list(reversed(sls)),
                        'reversed': True,
                        'side_sign': -1.0,
                        'local_s0': float(ib),
                        'local_s1': float(ia),
                        'orig_len': float(r_len),
                        'clip_start': 0.0,
                    })

    # 4. Layby outer kerb edges (when include_laybys=True, used for Junction landings!)
    if include_laybys:
        for lb in (laybys or []):
            if not _ctype_ok(lb):
                continue
            lfid = lb.get('fid')
            if lfid is not None and int(lfid) in excl_lb_fids:
                continue
            lb_id = lb.get('id') or f"layby_{lfid if lfid is not None else 0}"
            e_pts = [(float(p[0]), float(p[1])) for p in (lb.get('outer_boundary_pts') or [])]
            if len(e_pts) < 2:
                continue
            c_pts = _sync_center_to_edge_length(e_pts, lb.get('outer_boundary_center_pts') or lb.get('center_pts') or e_pts)
            w_val = max(0.5, float(lb.get('width_m', lb.get('parent_width_m', 12.0))))
            ws = [w_val] * len(e_pts)
            lb_st = _polyline_vertex_stations(e_pts)
            lb_len = lb_st[-1]
            lb_opens = list(lb.get('outer_openings') or [])
            ct = (lb.get('corridor_type') or 'road').strip().lower()
            for (ia, ib) in _subtract_intervals(lb_len, lb_opens):
                se, sc, sw, sls = _clip_synchronized_polylines(e_pts, c_pts, ws, ia, ib, local_stations=lb_st)
                if len(se) >= 2:
                    atomic_pieces.append({
                        'piece_kind': 'layby',
                        'id': lb_id,
                        'fid': lfid if lfid is not None else -1,
                        'corridor_type': ct,
                        'edge_pts': se,
                        'center_pts': sc,
                        'widths': sw,
                        'local_st': sls,
                        'reversed': False,
                        'side_sign': 1.0,
                        'local_s0': float(ia),
                        'local_s1': float(ib),
                        'orig_len': float(lb_len),
                        'clip_start': 0.0,
                    })

    if not atomic_pieces:
        return []

    # 5. Head-to-tail stitching of oriented half-edge pieces (match tail of A to head of B within seam_tol_m)
    def _end_tan(pts, at_end: bool):
        if len(pts) < 2:
            return 1.0, 0.0
        p0, p1 = (pts[-2], pts[-1]) if at_end else (pts[0], pts[1])
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        l = math.hypot(dx, dy)
        return (dx / l, dy / l) if l > 1e-6 else (1.0, 0.0)

    n_p = len(atomic_pieces)
    # Build greedy best 1-to-1 next_map & prev_map (same corridor_type, closest seam <= seam_tol_m)
    cand_edges = []
    for i in range(n_p):
        pi = atomic_pieces[i]
        tail_i = pi['edge_pts'][-1]
        ti_x, ti_y = _end_tan(pi['edge_pts'], True)
        ct_i = pi['corridor_type']
        for j in range(n_p):
            if i == j:
                continue
            pj = atomic_pieces[j]
            if pj['corridor_type'] != ct_i:
                continue
            head_j = pj['edge_pts'][0]
            d = math.hypot(head_j[0] - tail_i[0], head_j[1] - tail_i[1])
            if d <= seam_tol_m:
                tj_x, tj_y = _end_tan(pj['edge_pts'], False)
                dot = ti_x * tj_x + ti_y * tj_y
                # Never glue a piece back onto a 180-degree hair-pin opposite edge of the same corridor
                if pi['piece_kind'] == pj['piece_kind'] and pi['id'] == pj['id'] and dot < -0.6:
                    continue
                # Score prioritizes tiny seam distance, with tangent smoothness tie-breaker
                score = d - 0.15 * max(-1.0, min(1.0, dot))
                cand_edges.append((score, d, i, j))
    cand_edges.sort(key=lambda item: item[0])

    next_of = {}
    prev_of = {}
    for _score, _d, i, j in cand_edges:
        if i not in next_of and j not in prev_of:
            next_of[i] = j
            prev_of[j] = i

    visited = set()
    chains = []

    def _emit_chain(seq_indices: list, is_closed: bool):
        all_e = []
        all_c = []
        all_w = []
        members = []
        cum_s = 0.0
        for idx in seq_indices:
            pc = atomic_pieces[idx]
            pe = pc['edge_pts']
            pc_pts = pc['center_pts']
            pw = pc['widths']
            pls = pc.get('local_st')
            if len(pe) < 2:
                continue
            s_start = cum_s
            start_k = 0
            m_edge_s = []
            m_local_s = []
            if all_e:
                seam_d = math.hypot(pe[0][0] - all_e[-1][0], pe[0][1] - all_e[-1][1])
                if seam_d <= 0.05:
                    start_k = 1
                    m_edge_s.append(float(cum_s))
                    m_local_s.append(float(pls[0]) if (pls and len(pls) == len(pe)) else float(pc['local_s0']))
                else:
                    cum_s += seam_d
                    s_start = cum_s
            for k in range(start_k, len(pe)):
                if all_e:
                    cum_s += math.hypot(pe[k][0] - all_e[-1][0], pe[k][1] - all_e[-1][1])
                all_e.append(pe[k])
                all_c.append(pc_pts[k])
                all_w.append(pw[k])
                m_edge_s.append(float(cum_s))
                if pls and len(pls) == len(pe):
                    m_local_s.append(float(pls[k]))
            m_rec = {
                'piece_kind': pc['piece_kind'],
                'id': pc['id'],
                'fid': pc['fid'],
                's_start': float(s_start),
                's_end': float(cum_s),
                'local_s0': float(pc['local_s0']),
                'local_s1': float(pc['local_s1']),
                'reversed': bool(pc['reversed']),
                'side_sign': float(pc['side_sign']),
                'orig_len': float(pc['orig_len']),
                'clip_start': float(pc['clip_start']),
            }
            if len(m_edge_s) == len(m_local_s) and len(m_edge_s) >= 2:
                m_rec['edge_s_pts'] = m_edge_s
                m_rec['local_s_pts'] = m_local_s
            members.append(m_rec)
        if len(all_e) < 2:
            return
        if is_closed:
            close_d = math.hypot(all_e[-1][0] - all_e[0][0], all_e[-1][1] - all_e[0][1])
            if close_d > 1e-4 and close_d <= seam_tol_m:
                cum_s += close_d
                all_e.append(all_e[0])
                all_c.append(all_c[0])
                all_w.append(all_w[0])
        avg_w = sum(all_w) / float(max(1, len(all_w)))
        chains.append({
            'edge_pts': all_e,
            'center_pts': all_c,
            'widths': all_w,
            'total_len': float(cum_s),
            'avg_width_m': float(avg_w),
            'members': members,
            'is_closed': bool(is_closed),
            'corridor_type': atomic_pieces[seq_indices[0]]['corridor_type'],
        })

    # Open chains first (start at nodes with no predecessor)
    for i in range(n_p):
        if i in visited or i in prev_of:
            continue
        seq = []
        cur = i
        while cur is not None and cur not in visited:
            visited.add(cur)
            seq.append(cur)
            cur = next_of.get(cur)
        if seq:
            _emit_chain(seq, is_closed=False)

    # Closed loops (remaining unvisited nodes)
    for i in range(n_p):
        if i in visited:
            continue
        seq = []
        cur = i
        while cur is not None and cur not in visited:
            visited.add(cur)
            seq.append(cur)
            cur = next_of.get(cur)
        if seq:
            _emit_chain(seq, is_closed=(cur == i))

    return chains


def select_nearest_kerb_chain_for_point(
    kerb_chains: list,
    px: float,
    py: float,
    corridor_type: str = None,
) -> tuple:
    """
    Pick the oriented kerb chain whose outer kerb edge best matches click point (px, py).
    Prefers chains where (px, py) lies on the exterior side (left of edge tangent) on ties.
    Returns (chain_or_None, proj_or_None).
    """
    best_ch = None
    best_proj = None
    best_score = float('inf')
    ct_f = (corridor_type or '').strip().lower() if corridor_type else None
    for ch in (kerb_chains or []):
        if ct_f and ch.get('corridor_type') != ct_f:
            continue
        e_pts = ch.get('edge_pts') or []
        if len(e_pts) < 2:
            continue
        proj = project_point_onto_polyline(e_pts, px, py)
        # Outward normal is (-ty, tx); exterior points have dot >= 0
        out_dot = (px - proj['foot_x']) * (-proj['ty']) + (py - proj['foot_y']) * proj['tx']
        # Slight penalty when click is deep on the road/interior side of this kerb
        penalty = 0.0 if out_dot >= -0.05 else 1.25
        score = float(proj['dist']) + penalty
        if score < best_score:
            best_score = score
            best_ch = ch
            best_proj = proj
    if best_ch is not None and best_ch.get('is_closed') and best_proj is not None:
        tot = float(best_ch.get('total_len', 0.0))
        if tot > 1.0:
            opp_s = (float(best_proj['station']) + 0.5 * tot) % tot
            best_ch = _rotate_closed_kerb_chain(best_ch, opp_s)
            best_proj = project_point_onto_polyline(best_ch['edge_pts'], px, py)
    return best_ch, best_proj


def select_kerb_chain_for_host_and_branch(
    kerb_chains: list,
    host_elem: dict,
    branch_elem: dict,
    branch_end: str = 'start',
    preferred_pt=None,
) -> dict:
    """
    Select the continuous oriented kerb boundary chain containing host_elem (Corridor,
    Bend, Taper, Layby, or Pair Junction) that faces the joining branch endpoint (or
    preferred_pt if restoring an existing junction).
    """
    if not kerb_chains or not host_elem:
        return {}
    h_id = host_elem.get('id')
    h_fid = host_elem.get('fid')
    h_kind = str(host_elem.get('kind', 'corridor'))
    b_pts = (branch_elem or {}).get('pts') or []
    if preferred_pt is not None and len(preferred_pt) >= 2:
        ref_x, ref_y = float(preferred_pt[0]), float(preferred_pt[1])
    elif len(b_pts) >= 2:
        ep = b_pts[0] if branch_end == 'start' else b_pts[-1]
        ref_x, ref_y = float(ep[0]), float(ep[1])
    else:
        return {}

    def _chain_has_host(ch: dict) -> bool:
        for m in (ch.get('members') or []):
            pk = m.get('piece_kind', '')
            if h_kind == 'junction':
                if pk in ('junction_lhs', 'junction_rhs') and (
                    m.get('id') == h_id or (h_fid is not None and m.get('fid') == h_fid)
                ):
                    return True
            elif h_kind == 'layby':
                if pk == 'layby' and (
                    m.get('id') == h_id or (h_fid is not None and m.get('fid') == h_fid)
                ):
                    return True
            else:
                if m.get('id') == h_id or (
                    h_fid is not None and m.get('fid') == h_fid and pk == h_kind
                ):
                    return True
        return False

    # Prefer chains containing host_elem directly; fall back to any chain on same corridor_type
    matching = [ch for ch in kerb_chains if _chain_has_host(ch)]
    pool = matching if matching else list(kerb_chains)

    # Also evaluate branch endpoint exterior facing when preferred_pt is given
    b_ep = (b_pts[0] if branch_end == 'start' else b_pts[-1]) if len(b_pts) >= 2 else (ref_x, ref_y)

    best_ch = None
    best_score = float('inf')
    for ch in pool:
        e_pts = ch.get('edge_pts') or []
        if len(e_pts) < 2:
            continue
        pr = project_point_onto_polyline(e_pts, ref_x, ref_y)
        pr_b = project_point_onto_polyline(e_pts, float(b_ep[0]), float(b_ep[1]))
        out_dot = (float(b_ep[0]) - pr_b['foot_x']) * (-pr_b['ty']) + (float(b_ep[1]) - pr_b['foot_y']) * pr_b['tx']
        # Strong preference for the kerb chain facing the branch exterior
        side_pen = 0.0 if out_dot >= -0.15 else 12.0
        score = float(pr['dist']) + side_pen
        if score < best_score:
            best_score = score
            best_ch = ch

    if best_ch is not None and best_ch.get('is_closed'):
        pr_rot = project_point_onto_polyline(best_ch['edge_pts'], ref_x, ref_y)
        tot = float(best_ch.get('total_len', 0.0))
        if tot > 1.0:
            opp_s = (float(pr_rot['station']) + 0.5 * tot) % tot
            best_ch = _rotate_closed_kerb_chain(best_ch, opp_s)
    return best_ch or {}





def build_layby_footprint_on_kerb(
    kerb_chain: dict,
    s_bay_start: float,
    s_bay_end: float,
    extra_width_m: float = 3.5,
    taper_length_m: float = 12.0,
    taper_start_m: float = None,
    taper_end_m: float = None,
    width_start_m: float = None,
    width_end_m: float = None,
) -> dict:
    """
    Build a layby / passing-bay polygon directly attached to an oriented kerb boundary
    chain (Corridors + Bends + Tapers + Pair Junctions).
      - Independent start & end main bay widths (width_start_m -> width_end_m), smoothly
        interpolated across straight and curved/segmented kerb chains.
      - Outward offset is strictly along the kerb chain's exterior normal (-ety, etx)
        with clamped corner miters and concave-corner fold cleanup so laybys wrap smoothly
        around tight junction fillets without bow-tie self-intersections.
      - Independent start/end tapers (linear on straight segments, linearly interpolated
        across curved/segmented vertices, < 0.25 m snapped to 0.0 m square cap with
        cap_start_mid_pt / cap_end_mid_pt exported for corridor snapping).
    """
    edge_pts = (kerb_chain or {}).get('edge_pts') or []
    if len(edge_pts) < 2:
        return {}
    total = polyline_length(edge_pts)
    if total < 2.0:
        return {}

    sa = max(0.0, min(total, float(s_bay_start)))
    sb = max(0.0, min(total, float(s_bay_end)))
    raw_ts = float(taper_start_m) if taper_start_m is not None else float(taper_length_m)
    raw_te = float(taper_end_m) if taper_end_m is not None else float(taper_length_m)
    ws = max(0.5, float(width_start_m if width_start_m is not None else extra_width_m))
    we = max(0.5, float(width_end_m if width_end_m is not None else extra_width_m))
    if sa > sb:
        sa, sb = sb, sa
        raw_ts, raw_te = raw_te, raw_ts
        ws, we = we, ws
    if sb - sa < 1.0:
        mid = 0.5 * (sa + sb)
        sa = max(0.0, mid - 2.0)
        sb = min(total, mid + 2.0)

    taper_s = 0.0 if raw_ts < 0.25 else max(0.0, raw_ts)
    taper_e = 0.0 if raw_te < 0.25 else max(0.0, raw_te)
    ew = 0.5 * (ws + we)

    s_ts = max(0.0, sa - taper_s)
    s_te = min(total, sb + taper_e)
    square_start = (sa - s_ts) < 0.25
    square_end = (s_te - sb) < 0.25
    if square_start:
        s_ts = sa
        taper_s = 0.0
    else:
        taper_s = sa - s_ts
    if square_end:
        s_te = sb
        taper_e = 0.0
    else:
        taper_e = s_te - sb

    raw_s = [s_ts, sa, sb, s_te]
    step_span = 8.0 if abs(we - ws) > 0.05 else 12.0
    if sb - sa > step_span:
        body_steps = max(2, int(math.ceil((sb - sa) / step_span)))
        for k in range(1, body_steps):
            raw_s.append(sa + (sb - sa) * (float(k) / float(body_steps)))

    for vs in _polyline_vertex_stations(edge_pts):
        if s_ts + 1e-3 < vs < s_te - 1e-3:
            raw_s.append(vs)
    raw_s.sort()

    sample_s = []
    for val in raw_s:
        if not sample_s or val - sample_s[-1] > 1e-3:
            sample_s.append(val)
    if len(sample_s) < 2:
        return {}

    inner_edge = []
    center_pts_sub = []
    dws = []
    for s in sample_s:
        ex, ey, cx, cy, _etx, _ety, _hw = _kerb_edge_at_station(kerb_chain, s)
        inner_edge.append((ex, ey))
        center_pts_sub.append((cx, cy))
        dws.append(compute_layby_extra_width_at_station(s, s_ts, sa, sb, s_te, ew, width_start_m=ws, width_end_m=we))

    # Compute smooth clamped-miter exterior normals along inner_edge (exterior = LEFT = (-ty, tx))
    n_s = len(inner_edge)
    seg_n = []
    for i in range(n_s - 1):
        dx = inner_edge[i + 1][0] - inner_edge[i][0]
        dy = inner_edge[i + 1][1] - inner_edge[i][1]
        l = math.hypot(dx, dy)
        if l > 1e-6:
            seg_n.append((-dy / l, dx / l))
        else:
            seg_n.append((0.0, 1.0))

    outer_edge = []
    for i in range(n_s):
        dw = dws[i]
        if i == 0:
            nx, ny = seg_n[0]
            miter = 1.0
        elif i == n_s - 1:
            nx, ny = seg_n[-1]
            miter = 1.0
        else:
            n0x, n0y = seg_n[i - 1]
            n1x, n1y = seg_n[i]
            bx, by = n0x + n1x, n0y + n1y
            bl = math.hypot(bx, by)
            if bl > 1e-6:
                nx, ny = bx / bl, by / bl
                denom = max(0.5, nx * n0x + ny * n0y)
                miter = min(1.5, 1.0 / denom)
            else:
                nx, ny = n0x, n0y
                miter = 1.0
        outer_edge.append((
            inner_edge[i][0] + nx * dw * miter,
            inner_edge[i][1] + ny * dw * miter,
        ))

    outer_edge = _clean_concave_offset_fold(outer_edge)

    # Build clean simple polygon ring without duplicate vertices
    ring = []
    for pt in inner_edge:
        if not ring or math.hypot(pt[0] - ring[-1][0], pt[1] - ring[-1][1]) > 1e-4:
            ring.append(pt)
    for pt in reversed(outer_edge):
        if not ring or math.hypot(pt[0] - ring[-1][0], pt[1] - ring[-1][1]) > 1e-4:
            ring.append(pt)
    if len(ring) >= 2 and math.hypot(ring[0][0] - ring[-1][0], ring[0][1] - ring[-1][1]) <= 1e-4:
        ring.pop()
    if len(ring) >= 3:
        ring.append(ring[0])
    else:
        return {}

    # Build continuous oriented outer boundary polyline (from inner_edge[0] -> outer_edge -> inner_edge[-1])
    outer_boundary = []
    outer_boundary_ctr = []
    if square_start and inner_edge:
        outer_boundary.append(inner_edge[0])
        outer_boundary_ctr.append(center_pts_sub[0])
    for pt, cpt in zip(outer_edge, center_pts_sub):
        if not outer_boundary or math.hypot(pt[0] - outer_boundary[-1][0], pt[1] - outer_boundary[-1][1]) > 1e-4:
            outer_boundary.append(pt)
            outer_boundary_ctr.append(cpt)
    if square_end and inner_edge:
        if not outer_boundary or math.hypot(inner_edge[-1][0] - outer_boundary[-1][0], inner_edge[-1][1] - outer_boundary[-1][1]) > 1e-4:
            outer_boundary.append(inner_edge[-1])
            outer_boundary_ctr.append(center_pts_sub[-1])

    def _square_cap_geom_k(p_in, p_out, p_adj_in):
        dx_c = float(p_out[0]) - float(p_in[0])
        dy_c = float(p_out[1]) - float(p_in[1])
        cl = math.hypot(dx_c, dy_c)
        if cl <= 1e-6:
            return None, None, 0.0
        mid = (0.5 * (float(p_in[0]) + float(p_out[0])), 0.5 * (float(p_in[1]) + float(p_out[1])))
        tx = -dy_c / cl
        ty = dx_c / cl
        ref_x = float(p_in[0]) - float(p_adj_in[0])
        ref_y = float(p_in[1]) - float(p_adj_in[1])
        if tx * ref_x + ty * ref_y < 0.0:
            tx, ty = -tx, -ty
        return mid, (tx, ty), cl

    cap_start_mid_pt, cap_start_out_dir, cap_start_w = (
        _square_cap_geom_k(inner_edge[0], outer_edge[0], inner_edge[1])
        if (square_start and len(inner_edge) >= 2 and len(outer_edge) >= 2)
        else (None, None, 0.0)
    )
    cap_end_mid_pt, cap_end_out_dir, cap_end_w = (
        _square_cap_geom_k(inner_edge[-1], outer_edge[-1], inner_edge[-2])
        if (square_end and len(inner_edge) >= 2 and len(outer_edge) >= 2)
        else (None, None, 0.0)
    )

    return {
        'kerb_mode': True,
        's_taper_start': s_ts,
        's_bay_start': sa,
        's_bay_end': sb,
        's_taper_end': s_te,
        'side_sign': 1.0,
        'extra_width_m': ew,
        'width_start_m': ws,
        'width_end_m': we,
        'taper_length_m': 0.5 * (taper_s + taper_e),
        'taper_start_m': taper_s,
        'taper_end_m': taper_e,
        'square_start': square_start,
        'square_end': square_end,
        'cap_start_mid_pt': cap_start_mid_pt,
        'cap_end_mid_pt': cap_end_mid_pt,
        'cap_start_out_dir': cap_start_out_dir,
        'cap_end_out_dir': cap_end_out_dir,
        'cap_start_inner_pt': inner_edge[0] if (square_start and inner_edge) else None,
        'cap_start_outer_pt': outer_edge[0] if (square_start and outer_edge) else None,
        'cap_end_inner_pt': inner_edge[-1] if (square_end and inner_edge) else None,
        'cap_end_outer_pt': outer_edge[-1] if (square_end and outer_edge) else None,
        'cap_start_width_m': cap_start_w if square_start else 0.0,
        'cap_end_width_m': cap_end_w if square_end else 0.0,
        'sample_stations': sample_s,
        'center_pts': center_pts_sub,
        'inner_edge': inner_edge,
        'outer_edge': outer_edge,
        'outer_boundary_pts': outer_boundary,
        'outer_boundary_center_pts': outer_boundary_ctr,
        'polygon_ring': ring,
    }


# ==============================================================================
# 5. PRE-CDT SPATIAL VERTEX WELDING & OVERLAPPING SEAM EDGE CLEANUP
# ==============================================================================
def weld_mesh_vertices_and_constraints(
    vx: list,
    vy: list,
    vz: list,
    constraints: list,
    priority_flags: list = None,
    weld_tol_m: float = 0.35,
    return_remap: bool = False,
) -> tuple:
    """
    Eliminate very-close-together seam vertices and overlapping/duplicate constrained
    edges before Constrained Delaunay Triangulation.
      1. Spatial-grid vertex weld merges any pair of vertices closer than weld_tol_m,
         prioritizing anchor/priority vertices so junction & roundabout corners hold exact XY/Z.
      2. Remaps all constrained edges, drops degenerate/duplicate edges.
      3. Splits any constrained edge (a, b) that passes within 0.45 * weld_tol_m of an
         intermediate welded vertex c into (a, c) + (c, b) so Sloan edge recovery never
         fights overlapping corridor/junction cap edges.
    Returns (new_vx, new_vy, new_vz, new_constraints, welded_count) or 6-tuple with
    vertex remap array when return_remap=True.
    """
    n = len(vx)
    tol = float(weld_tol_m)
    if n == 0 or tol <= 1e-6:
        if return_remap:
            return list(vx), list(vy), list(vz), list(constraints), 0, list(range(n))
        return list(vx), list(vy), list(vz), list(constraints), 0

    tol2 = tol * tol
    inv_cell = 1.0 / tol
    if priority_flags is None or len(priority_flags) != n:
        order = list(range(n))
    else:
        order = [i for i in range(n) if priority_flags[i]] + [i for i in range(n) if not priority_flags[i]]

    grid = {}
    new_vx = []
    new_vy = []
    new_vz = []
    remap = [0] * n
    welded_count = 0

    for old_i in order:
        x = vx[old_i]
        y = vy[old_i]
        z = vz[old_i]
        gx = int(math.floor(x * inv_cell))
        gy = int(math.floor(y * inv_cell))
        match_id = None
        best_d2 = tol2
        for ox in (-1, 0, 1):
            for oy in (-1, 0, 1):
                bucket = grid.get((gx + ox, gy + oy))
                if not bucket:
                    continue
                for cand in bucket:
                    dx = x - new_vx[cand]
                    dy = y - new_vy[cand]
                    d2 = dx * dx + dy * dy
                    if d2 <= best_d2:
                        best_d2 = d2
                        match_id = cand
        if match_id is not None:
            remap[old_i] = match_id
            welded_count += 1
        else:
            nid = len(new_vx)
            new_vx.append(x)
            new_vy.append(y)
            new_vz.append(z)
            grid.setdefault((gx, gy), []).append(nid)
            remap[old_i] = nid

    # Remap & deduplicate constrained edges
    raw_edges = []
    seen = set()
    for (ua, ub) in constraints:
        a = remap[ua]
        b = remap[ub]
        if a == b:
            continue
        key = (a, b) if a < b else (b, a)
        if key in seen:
            continue
        seen.add(key)
        raw_edges.append((a, b))

    # Split constrained edges that nearly graze an intermediate constrained vertex (T-seam cleanup)
    used_verts = set()
    for (a, b) in raw_edges:
        used_verts.add(a)
        used_verts.add(b)
    c_grid = {}
    for vid in used_verts:
        gx = int(math.floor(new_vx[vid] * inv_cell))
        gy = int(math.floor(new_vy[vid] * inv_cell))
        c_grid.setdefault((gx, gy), []).append(vid)

    graze_tol = tol * 0.45
    final_edges = []
    final_seen = set()

    def _emit_edge(a, b):
        if a == b:
            return
        k = (a, b) if a < b else (b, a)
        if k not in final_seen:
            final_seen.add(k)
            final_edges.append((a, b))

    for (a, b) in raw_edges:
        ax, ay = new_vx[a], new_vy[a]
        bx, by = new_vx[b], new_vy[b]
        seg_len = math.hypot(bx - ax, by - ay)
        if seg_len < tol * 0.25:
            continue
        gx0 = int(math.floor(min(ax, bx) * inv_cell)) - 1
        gx1 = int(math.floor(max(ax, bx) * inv_cell)) + 1
        gy0 = int(math.floor(min(ay, by) * inv_cell)) - 1
        gy1 = int(math.floor(max(ay, by) * inv_cell)) + 1

        # Cap bounding box scan for very long edges
        mids = []
        if (gx1 - gx0) * (gy1 - gy0) <= 400:
            for gx in range(gx0, gx1 + 1):
                for gy in range(gy0, gy1 + 1):
                    bucket = c_grid.get((gx, gy))
                    if not bucket:
                        continue
                    for cand in bucket:
                        if cand == a or cand == b:
                            continue
                        _fx, _fy, t_seg, d_seg = _project_point_onto_segment(
                            new_vx[cand], new_vy[cand], (ax, ay), (bx, by)
                        )
                        if 0.02 < t_seg < 0.98 and d_seg <= graze_tol:
                            mids.append((t_seg, cand))
        if not mids:
            _emit_edge(a, b)
        else:
            mids.sort(key=lambda it: it[0])
            chain = [a] + [m[1] for m in mids] + [b]
            for i in range(len(chain) - 1):
                _emit_edge(chain[i], chain[i + 1])

    if return_remap:
        return new_vx, new_vy, new_vz, final_edges, welded_count, remap
    return new_vx, new_vy, new_vz, final_edges, welded_count


# ==============================================================================
# 6. SAME-TYPE CORRIDOR JUNCTION AUTO-DETECTOR (T / Y / SLIP-LANE / CROSSROAD)
# ==============================================================================
def detect_same_type_junctions(
    corridors: list,
    snap_multiplier: float = 0.75,
    default_fillet_radius_m: float = 8.0,
    default_taper_length_m: float = 18.0,
    default_arc_segments: int = 6,
) -> list:
    """
    Automatically detect where same-type corridors join, end close to, or cross each
    other, returning a list of parametric junction / slip-lane specs with explicit
    fillet_left_m, fillet_right_m, and stem_length_m.
    """
    detected = []
    seen_pairs = set()

    by_type = {}
    for c in corridors:
        pts = c.get('pts') or []
        if len(pts) < 2:
            continue
        ctype = str(c.get('corridor_type') or 'road').strip().lower()
        by_type.setdefault(ctype, []).append(c)

    for ctype, group in by_type.items():
        if len(group) < 2:
            continue

        # A. Endpoint-to-Corridor T-junctions, Y-junctions & Slip-Lane merges
        for bi, branch in enumerate(group):
            b_pts = branch['pts']
            b_w = max(0.5, float(branch.get('width_m', 12.0)))
            b_len = polyline_length(b_pts)
            if b_len < 1.5:
                continue

            for which_end in ('start', 'end'):
                ep = b_pts[0] if which_end == 'start' else b_pts[-1]
                if which_end == 'start':
                    _x, _y, btx, bty = polyline_point_and_tangent_at_station(b_pts, min(2.0, b_len * 0.25))
                else:
                    _x, _y, tx_e, ty_e = polyline_point_and_tangent_at_station(
                        b_pts, max(0.0, b_len - min(2.0, b_len * 0.25))
                    )
                    btx, bty = -tx_e, -ty_e

                best_hit = None
                best_d = float('inf')

                for mi, main in enumerate(group):
                    if mi == bi:
                        continue
                    m_pts = main['pts']
                    m_w = max(0.5, float(main.get('width_m', 12.0)))
                    proj = project_point_onto_polyline(m_pts, ep[0], ep[1])
                    snap_tol = max(4.0, float(snap_multiplier) * (m_w + b_w))
                    end_margin = max(1.0, m_w * 0.25)
                    if proj['dist'] <= snap_tol and end_margin <= proj['station'] <= max(end_margin, proj['total_len'] - end_margin):
                        if proj['dist'] < best_d:
                            best_d = proj['dist']
                            best_hit = (mi, main, proj)

                if best_hit is None:
                    continue

                mi, main, proj = best_hit
                pair_key = (ctype, branch['id'], which_end, main['id'])
                if pair_key in seen_pairs:
                    continue
                seen_pairs.add(pair_key)

                m_w = max(0.5, float(main.get('width_m', 12.0)))
                dot_mb = abs(btx * proj['tx'] + bty * proj['ty'])
                ang_deg = math.degrees(math.acos(max(0.0, min(1.0, dot_mb))))
                if ang_deg < 12.0:
                    continue

                j_kind = 'slip_lane' if ang_deg < 38.0 else 'junction'
                fillet_r = max(2.0, min(float(default_fillet_radius_m), max(m_w, b_w) * 0.85))
                taper_l = max(fillet_r * 1.5, float(default_taper_length_m))
                # If branch endpoint stopped short of main centerline, extend stem to meet it flush
                gap_to_ep = max(0.0, (ep[0] - proj['foot_x']) * btx + (ep[1] - proj['foot_y']) * bty)

                apron = build_junction_apron(
                    join_x=proj['foot_x'],
                    join_y=proj['foot_y'],
                    main_tx=proj['tx'],
                    main_ty=proj['ty'],
                    branch_out_tx=btx,
                    branch_out_ty=bty,
                    main_width_m=m_w,
                    branch_width_m=b_w,
                    fillet_radius_m=fillet_r,
                    taper_length_m=taper_l,
                    arc_segments=default_arc_segments,
                    junction_kind=j_kind,
                    fillet_left_m=fillet_r,
                    fillet_right_m=fillet_r,
                    stem_length_m=gap_to_ep,
                )
                if not apron or not apron.get('polygon_ring'):
                    continue

                meta = {
                    'auto_generated': True,
                    'anchor_kind': 'corridor',
                    'main_id': main['id'],
                    'branch_id': branch['id'],
                    'branch_end': which_end,
                    'join_x': proj['foot_x'],
                    'join_y': proj['foot_y'],
                    'main_station': proj['station'],
                    'main_tx': proj['tx'],
                    'main_ty': proj['ty'],
                    'branch_out_tx': btx,
                    'branch_out_ty': bty,
                    'main_width_m': m_w,
                    'branch_width_m': b_w,
                    'stem_length_m': apron['stem_length_m'],
                    'side_sign': apron['main_side_sign'],
                }
                detected.append({
                    'junction_kind': j_kind,
                    'corridor_type': ctype,
                    'fillet_radius_m': fillet_r,
                    'fillet_left_m': fillet_r,
                    'fillet_right_m': fillet_r,
                    'stem_length_m': apron['stem_length_m'],
                    'taper_length_m': taper_l,
                    'extra_width_m': b_w,
                    'outer_radius_m': 0.0,
                    'arc_segments': int(default_arc_segments),
                    'z_rule': 'blend',
                    'island_surface': 'dsm',
                    'apron': apron,
                    'polygon_ring': apron['polygon_ring'],
                    'anchor_meta': meta,
                })

        # B. Interior-to-Interior Crossroad (X-Intersection) Detection
        for i in range(len(group)):
            c_a = group[i]
            pts_a = c_a['pts']
            w_a = max(0.5, float(c_a.get('width_m', 12.0)))
            len_a = polyline_length(pts_a)
            for j in range(i + 1, len(group)):
                c_b = group[j]
                pts_b = c_b['pts']
                w_b = max(0.5, float(c_b.get('width_m', 12.0)))
                len_b = polyline_length(pts_b)
                found_cross = False
                for sa in range(len(pts_a) - 1):
                    if found_cross:
                        break
                    for sb in range(len(pts_b) - 1):
                        hit = _segment_intersection_2d(pts_a[sa], pts_a[sa + 1], pts_b[sb], pts_b[sb + 1])
                        if hit is None:
                            continue
                        ix, iy, _ua, _ub = hit
                        proj_a = project_point_onto_polyline(pts_a, ix, iy)
                        proj_b = project_point_onto_polyline(pts_b, ix, iy)
                        m_a = max(w_b * 0.75, 4.0)
                        m_b = max(w_a * 0.75, 4.0)
                        if not (m_a < proj_a['station'] < len_a - m_a and m_b < proj_b['station'] < len_b - m_b):
                            continue
                        found_cross = True

                        main_c, branch_c = (c_a, c_b) if w_a >= w_b else (c_b, c_a)
                        p_main, p_branch = (proj_a, proj_b) if w_a >= w_b else (proj_b, proj_a)
                        mw = max(0.5, float(main_c.get('width_m', 12.0)))
                        bw = max(0.5, float(branch_c.get('width_m', 12.0)))
                        fillet_r = max(2.0, min(float(default_fillet_radius_m), max(mw, bw) * 0.85))
                        for b_dir_sign, tag in ((1.0, 'cross_pos'), (-1.0, 'cross_neg')):
                            btx = b_dir_sign * p_branch['tx']
                            bty = b_dir_sign * p_branch['ty']
                            apron = build_junction_apron(
                                join_x=ix,
                                join_y=iy,
                                main_tx=p_main['tx'],
                                main_ty=p_main['ty'],
                                branch_out_tx=btx,
                                branch_out_ty=bty,
                                main_width_m=mw,
                                branch_width_m=bw,
                                fillet_radius_m=fillet_r,
                                taper_length_m=float(default_taper_length_m),
                                arc_segments=default_arc_segments,
                                junction_kind='junction',
                                fillet_left_m=fillet_r,
                                fillet_right_m=fillet_r,
                            )
                            if not apron or not apron.get('polygon_ring'):
                                continue
                            meta = {
                                'auto_generated': True,
                                'anchor_kind': 'corridor',
                                'is_crossing': True,
                                'main_id': main_c['id'],
                                'branch_id': branch_c['id'],
                                'branch_end': tag,
                                'branch_station': p_branch['station'],
                                'join_x': ix,
                                'join_y': iy,
                                'main_station': p_main['station'],
                                'main_tx': p_main['tx'],
                                'main_ty': p_main['ty'],
                                'branch_out_tx': btx,
                                'branch_out_ty': bty,
                                'main_width_m': mw,
                                'branch_width_m': bw,
                                'stem_length_m': apron['stem_length_m'],
                                'side_sign': apron['main_side_sign'],
                            }
                            detected.append({
                                'junction_kind': 'junction',
                                'corridor_type': ctype,
                                'fillet_radius_m': fillet_r,
                                'fillet_left_m': fillet_r,
                                'fillet_right_m': fillet_r,
                                'stem_length_m': apron['stem_length_m'],
                                'taper_length_m': float(default_taper_length_m),
                                'extra_width_m': bw,
                                'outer_radius_m': 0.0,
                                'arc_segments': int(default_arc_segments),
                                'z_rule': 'blend',
                                'island_surface': 'dsm',
                                'apron': apron,
                                'polygon_ring': apron['polygon_ring'],
                                'anchor_meta': meta,
                            })
                        break

    # C. Special Case: Footpath corridors junctioning onto Road corridors
    fp_group = by_type.get('footpath') or []
    rd_group = by_type.get('road') or []
    if fp_group and rd_group:
        for branch in fp_group:
            b_pts = branch['pts']
            b_w = max(0.5, float(branch.get('width_m', 2.5)))
            b_len = polyline_length(b_pts)
            if b_len < 1.5:
                continue
            for which_end in ('start', 'end'):
                ep = b_pts[0] if which_end == 'start' else b_pts[-1]
                if which_end == 'start':
                    _x, _y, btx, bty = polyline_point_and_tangent_at_station(b_pts, min(2.0, b_len * 0.25))
                else:
                    _x, _y, tx_e, ty_e = polyline_point_and_tangent_at_station(
                        b_pts, max(0.0, b_len - min(2.0, b_len * 0.25))
                    )
                    btx, bty = -tx_e, -ty_e

                best_hit = None
                best_d = float('inf')
                for main in rd_group:
                    m_pts = main['pts']
                    m_w = max(0.5, float(main.get('width_m', 12.0)))
                    proj = project_point_onto_polyline(m_pts, ep[0], ep[1])
                    snap_tol = max(4.0, float(snap_multiplier) * (m_w + b_w))
                    end_margin = max(1.0, m_w * 0.25)
                    if proj['dist'] <= snap_tol and end_margin <= proj['station'] <= max(end_margin, proj['total_len'] - end_margin):
                        if proj['dist'] < best_d:
                            best_d = proj['dist']
                            best_hit = (main, proj)

                if best_hit is None:
                    continue
                main, proj = best_hit
                pair_key = ('footpath_on_road', branch['id'], which_end, main['id'])
                if pair_key in seen_pairs:
                    continue
                seen_pairs.add(pair_key)

                m_w = max(0.5, float(main.get('width_m', 12.0)))
                dot_mb = abs(btx * proj['tx'] + bty * proj['ty'])
                ang_deg = math.degrees(math.acos(max(0.0, min(1.0, dot_mb))))
                if ang_deg < 12.0:
                    continue

                j_kind = 'slip_lane' if ang_deg < 38.0 else 'junction'
                fillet_r = max(1.0, min(float(default_fillet_radius_m), max(b_w * 1.25, 2.5)))
                taper_l = max(fillet_r * 1.5, min(float(default_taper_length_m), max(6.0, b_w * 3.0)))
                gap_to_ep = max(0.0, (ep[0] - proj['foot_x']) * btx + (ep[1] - proj['foot_y']) * bty)

                apron = build_junction_apron(
                    join_x=proj['foot_x'],
                    join_y=proj['foot_y'],
                    main_tx=proj['tx'],
                    main_ty=proj['ty'],
                    branch_out_tx=btx,
                    branch_out_ty=bty,
                    main_width_m=m_w,
                    branch_width_m=b_w,
                    fillet_radius_m=fillet_r,
                    taper_length_m=taper_l,
                    arc_segments=default_arc_segments,
                    junction_kind=j_kind,
                    fillet_left_m=fillet_r,
                    fillet_right_m=fillet_r,
                    stem_length_m=gap_to_ep,
                )
                if not apron or not apron.get('polygon_ring'):
                    continue

                meta = {
                    'auto_generated': True,
                    'anchor_kind': 'corridor',
                    'corridor_type': 'footpath',
                    'host_corridor_type': 'road',
                    'main_id': main['id'],
                    'branch_id': branch['id'],
                    'branch_end': which_end,
                    'join_x': proj['foot_x'],
                    'join_y': proj['foot_y'],
                    'main_station': proj['station'],
                    'main_tx': proj['tx'],
                    'main_ty': proj['ty'],
                    'branch_out_tx': btx,
                    'branch_out_ty': bty,
                    'main_width_m': m_w,
                    'branch_width_m': b_w,
                    'stem_length_m': apron['stem_length_m'],
                    'side_sign': apron['main_side_sign'],
                }
                detected.append({
                    'junction_kind': j_kind,
                    'corridor_type': 'footpath',
                    'host_corridor_type': 'road',
                    'fillet_radius_m': fillet_r,
                    'fillet_left_m': fillet_r,
                    'fillet_right_m': fillet_r,
                    'stem_length_m': apron['stem_length_m'],
                    'taper_length_m': taper_l,
                    'extra_width_m': b_w,
                    'outer_radius_m': 0.0,
                    'arc_segments': int(default_arc_segments),
                    'z_rule': 'blend',
                    'island_surface': 'dsm',
                    'apron': apron,
                    'polygon_ring': apron['polygon_ring'],
                    'anchor_meta': meta,
                })

    return detected


# ======================================================================
# v4.0 ALIGNMENT-DRIVEN PAIR JUNCTION & DUAL ROUNDABOUT-SLIP SOLVERS
# ======================================================================


def _eval_cubic_bezier(p0: tuple, p1: tuple, p2: tuple, p3: tuple, t: float) -> tuple:
    u = 1.0 - t
    x = u * u * u * p0[0] + 3.0 * u * u * t * p1[0] + 3.0 * u * t * t * p2[0] + t * t * t * p3[0]
    y = u * u * u * p0[1] + 3.0 * u * u * t * p1[1] + 3.0 * u * t * t * p2[1] + t * t * t * p3[1]
    return x, y


def _eval_cubic_bezier_tan(p0: tuple, p1: tuple, p2: tuple, p3: tuple, t: float) -> tuple:
    u = 1.0 - t
    dx = 3.0 * u * u * (p1[0] - p0[0]) + 6.0 * u * t * (p2[0] - p1[0]) + 3.0 * t * t * (p3[0] - p2[0])
    dy = 3.0 * u * u * (p1[1] - p0[1]) + 6.0 * u * t * (p2[1] - p1[1]) + 3.0 * t * t * (p3[1] - p2[1])
    dl = math.hypot(dx, dy)
    return (dx / dl, dy / dl) if dl > 1e-9 else (1.0, 0.0)


def _sample_cubic_bezier_by_spacing(
    p0: tuple,
    p1: tuple,
    p2: tuple,
    p3: tuple,
    step_m: float,
    min_segs: int = 4,
    max_segs: int = 120,
) -> tuple:
    """
    Sample a cubic Bezier curve uniformly by arc-length at spacing step_m.
    Returns (pts, tangents, u_norm_list) all of length N+1.
    """
    dense_n = 48
    dense_pts = [_eval_cubic_bezier(p0, p1, p2, p3, float(k) / float(dense_n)) for k in range(dense_n + 1)]
    cum = [0.0]
    for i in range(dense_n):
        cum.append(cum[-1] + math.hypot(dense_pts[i + 1][0] - dense_pts[i][0], dense_pts[i + 1][1] - dense_pts[i][1]))
    total = cum[-1]
    step = max(0.4, float(step_m))
    n_seg = max(int(min_segs), min(int(max_segs), int(math.ceil(total / step))))

    pts = []
    tans = []
    us = []
    for k in range(n_seg + 1):
        frac = float(k) / float(n_seg)
        target_s = frac * total
        # Binary/linear lookup in dense table to invert arc-length -> Bezier parameter t
        t_param = frac
        if total > 1e-6:
            for idx in range(dense_n):
                if cum[idx + 1] >= target_s - 1e-9:
                    seg_s = max(1e-9, cum[idx + 1] - cum[idx])
                    local_u = max(0.0, min(1.0, (target_s - cum[idx]) / seg_s))
                    t_param = (idx + local_u) / float(dense_n)
                    break
        pts.append(_eval_cubic_bezier(p0, p1, p2, p3, t_param))
        tans.append(_eval_cubic_bezier_tan(p0, p1, p2, p3, t_param))
        us.append(frac)
    return pts, tans, us


def _sample_cubic_bezier_at_u(p0: tuple, p1: tuple, p2: tuple, p3: tuple, u_list: list) -> list:
    return [_eval_cubic_bezier(p0, p1, p2, p3, max(0.0, min(1.0, float(u)))) for u in u_list]


def _find_first_polyline_intersection(poly_a: list, poly_b: list):
    """
    Find the first 2D intersection between polylines poly_a and poly_b.
    Returns (ix, iy, seg_a, ua, seg_b, ub) or None.
    """
    na = len(poly_a)
    nb = len(poly_b)
    if na < 2 or nb < 2:
        return None
    for ia in range(na - 1):
        a0, a1 = poly_a[ia], poly_a[ia + 1]
        for ib in range(nb - 1):
            b0, b1 = poly_b[ib], poly_b[ib + 1]
            hit = _segment_intersection_2d(a0, a1, b0, b1)
            if hit is not None:
                return hit[0], hit[1], ia, hit[2], ib, hit[3]
    return None


def _signed_angle_diff(target: float, ref: float) -> float:
    """Return signed smallest angle (target - ref) in (-pi, pi]."""
    d = (target - ref + math.pi) % (2.0 * math.pi) - math.pi
    return d


def _sample_circle_arc_pts(cx: float, cy: float, r: float, ang_start: float, ang_end: float, step_m: float = 2.0) -> list:
    """Sample circular arc along radius r from ang_start to ang_end (following shortest or explicit delta)."""
    delta = ang_end - ang_start
    arc_len = abs(delta) * max(1.0, r)
    n = max(2, min(48, int(math.ceil(arc_len / max(0.5, step_m)))))
    return [
        (cx + r * math.cos(ang_start + delta * (float(k) / float(n))),
         cy + r * math.sin(ang_start + delta * (float(k) / float(n))))
        for k in range(n + 1)
    ]


def _host_edge_point_at_station(host_pts: list, station: float, half_host: float, side_sign: float) -> tuple:
    """Return (ex, ey, hx, hy, tx, ty) on host corridor offset edge at arc station."""
    tot = polyline_length(host_pts)
    s = max(0.0, min(tot, float(station)))
    hx, hy, tx, ty = polyline_point_and_tangent_at_station(host_pts, s)
    nx, ny = side_sign * (-ty), side_sign * tx
    return hx + nx * half_host, hy + ny * half_host, hx, hy, tx, ty


def _sample_host_edge_arc(host_pts: list, s_from: float, s_to: float, half_host: float, side_sign: float, step_m: float = 3.0) -> list:
    """Sample points strictly along the curved host corridor's offset edge from station s_from to s_to."""
    span = abs(s_to - s_from)
    n = max(2, min(40, int(math.ceil(span / max(0.5, step_m)))))
    out = []
    for k in range(n + 1):
        s = s_from + (s_to - s_from) * (float(k) / float(n))
        ex, ey, *_ = _host_edge_point_at_station(host_pts, s, half_host, side_sign)
        out.append((ex, ey))
    return out


def _pair_types_compatible(
    type_a: str,
    type_b: str,
    kind_a: str = 'corridor',
    kind_b: str = 'corridor',
    junction_kind: str = 'junction',
) -> bool:
    """
    Validate corridor-type compatibility for pair connections:
      - Matching corridor types are always compatible.
      - Special case (v4.7): a 'footpath' corridor can junction onto any 'road' host
        element (corridor, bend, taper, layby, junction, or roundabout) in either click order.
      - Tapered connectors & corridor bends remain strictly same-type only.
    """
    ta = str(type_a or 'road').strip().lower()
    tb = str(type_b or 'road').strip().lower()
    if ta == 'common_area' or tb == 'common_area':
        return False
    if ta == tb:
        return True
    if junction_kind in ('taper_connector', 'corridor_bend'):
        return False
    if ta == 'road' and tb == 'footpath' and kind_b == 'corridor':
        return True
    if tb == 'road' and ta == 'footpath' and kind_a == 'corridor':
        return True
    return False


def detect_pair_roles(elem_a: dict, elem_b: dict) -> dict:
    """
    Intelligently assign Host vs Branch roles from any two selected elements:
      - Corridor + Corridor (special case: footpath + road ALWAYS assigns road=Host, footpath=Branch)
      - Bend / Taper / Layby / Junction + Corridor (in either click order; non-corridor is always Host)
      - Roundabout + Corridor (in either click order; Roundabout is always Host)
    Each element dict has: {'kind': 'corridor'|'roundabout'|'bend'|'taper'|'layby'|'junction', ...}.
    """
    ka = elem_a.get('kind', 'corridor')
    kb = elem_b.get('kind', 'corridor')
    ta = str(elem_a.get('corridor_type', 'road')).strip().lower()
    tb = str(elem_b.get('corridor_type', 'road')).strip().lower()
    if ta != tb and not _pair_types_compatible(ta, tb, ka, kb, junction_kind='junction'):
        return {}
    _host_only_kinds = ('bend', 'taper', 'layby', 'junction')

    if ka == 'roundabout' and kb == 'corridor':
        rb, br = elem_a, elem_b
    elif kb == 'roundabout' and ka == 'corridor':
        rb, br = elem_b, elem_a
    elif (ka in _host_only_kinds and kb == 'corridor') or (kb in _host_only_kinds and ka == 'corridor'):
        host_e, br_e = (elem_a, elem_b) if ka in _host_only_kinds else (elem_b, elem_a)
        h_pts = (
            host_e.get('outer_boundary_pts')
            or host_e.get('center_pts')
            or host_e.get('pts')
            or host_e.get('lhs_pts')
            or []
        )
        b_pts = br_e.get('pts') or []
        if len(h_pts) < 2 or len(b_pts) < 2:
            return {}
        # For junctions with both lhs_pts and rhs_pts, check distance to both kerbs & centreline
        cand_polylines = [h_pts]
        if host_e.get('kind') == 'junction':
            for key in ('lhs_pts', 'rhs_pts', 'center_pts'):
                p_k = host_e.get(key)
                if p_k and len(p_k) >= 2:
                    cand_polylines.append(p_k)
        best_d0 = float('inf')
        best_s0 = 0.0
        best_d1 = float('inf')
        best_s1 = 0.0
        for pl in cand_polylines:
            p0 = project_point_onto_polyline(pl, b_pts[0][0], b_pts[0][1])
            p1 = project_point_onto_polyline(pl, b_pts[-1][0], b_pts[-1][1])
            if p0['dist'] < best_d0:
                best_d0, best_s0 = p0['dist'], p0['station']
            if p1['dist'] < best_d1:
                best_d1, best_s1 = p1['dist'], p1['station']
        if best_d0 <= best_d1:
            we, init_st = 'start', best_s0
        else:
            we, init_st = 'end', best_s1
        return {
            'pair_type': 'corridor_pair',
            'host': host_e,
            'branch': br_e,
            'branch_end': we,
            'initial_landing_station': float(init_st),
            'conn_elem_a': host_e,
            'conn_elem_b': br_e,
            'conn_end_a': 'end',
            'conn_end_b': we,
        }
    elif ka == 'corridor' and kb == 'corridor':
        pa_pts = elem_a['pts']
        pb_pts = elem_b['pts']
        # Special case: Footpath joining Road ALWAYS treats Road as Host and Footpath as Branch
        if ta != tb and {ta, tb} == {'road', 'footpath'}:
            host_e, br_e = (elem_a, elem_b) if ta == 'road' else (elem_b, elem_a)
            b_pts = br_e['pts']
            h_pts = host_e['pts']
            p0 = project_point_onto_polyline(h_pts, b_pts[0][0], b_pts[0][1])
            p1 = project_point_onto_polyline(h_pts, b_pts[-1][0], b_pts[-1][1])
            we, init_st = ('start', p0['station']) if p0['dist'] <= p1['dist'] else ('end', p1['station'])
            return {
                'pair_type': 'corridor_pair',
                'host': host_e,
                'branch': br_e,
                'branch_end': we,
                'initial_landing_station': float(init_st),
                'conn_elem_a': host_e,
                'conn_elem_b': br_e,
                'conn_end_a': 'end',
                'conn_end_b': we,
            }
        # Same-type corridors: check which corridor has an endpoint closest to the other corridor's body
        candidates = []
        for host_e, br_e in ((elem_a, elem_b), (elem_b, elem_a)):
            b_pts = br_e['pts']
            h_pts = host_e['pts']
            h_tot = max(1e-6, polyline_length(h_pts))
            for we, ep in (('start', b_pts[0]), ('end', b_pts[-1])):
                proj = project_point_onto_polyline(h_pts, ep[0], ep[1])
                # Slight bonus if projection lands on interior of host (classic T/Y) rather than endpoint
                interior_bonus = 0.0 if (0.05 * h_tot < proj['station'] < 0.95 * h_tot) else 1.5
                candidates.append((proj['dist'] + interior_bonus, host_e, br_e, we, proj['station']))
        candidates.sort(key=lambda item: item[0])
        _, host_e, br_e, we, init_st = candidates[0]

        # Also compute closest endpoint-to-endpoint pair for Tapered Connector / Bend mode
        end_pairs = []
        for ea, pta in (('start', pa_pts[0]), ('end', pa_pts[-1])):
            for eb, ptb in (('start', pb_pts[0]), ('end', pb_pts[-1])):
                end_pairs.append((math.hypot(pta[0] - ptb[0], pta[1] - ptb[1]), ea, eb))
        end_pairs.sort(key=lambda item: item[0])
        _, conn_end_a, conn_end_b = end_pairs[0]

        return {
            'pair_type': 'corridor_pair',
            'host': host_e,
            'branch': br_e,
            'branch_end': we,
            'initial_landing_station': float(init_st),
            'conn_elem_a': elem_a,
            'conn_elem_b': elem_b,
            'conn_end_a': conn_end_a,
            'conn_end_b': conn_end_b,
        }
    else:
        return {}

    # Roundabout + Corridor
    b_pts = br['pts']
    cx, cy = float(rb['cx']), float(rb['cy'])
    d0 = math.hypot(b_pts[0][0] - cx, b_pts[0][1] - cy)
    d1 = math.hypot(b_pts[-1][0] - cx, b_pts[-1][1] - cy)
    we = 'start' if d0 <= d1 else 'end'
    # Probe point slightly along branch outside R_out for clean initial landing angle
    tot_b = polyline_length(b_pts)
    probe_s = min(tot_b, max(2.0, float(rb['outer_radius_m']) * 0.5))
    if we == 'start':
        px, py, _, _ = polyline_point_and_tangent_at_station(b_pts, probe_s)
    else:
        px, py, _, _ = polyline_point_and_tangent_at_station(b_pts, max(0.0, tot_b - probe_s))
    init_ang = math.atan2(py - cy, px - cx)
    return {
        'pair_type': 'roundabout_pair',
        'host': rb,
        'branch': br,
        'branch_end': we,
        'initial_landing_angle_rad': float(init_ang),
    }


def _compute_branch_seam_for_host_polyline(
    host_pts: list,
    half_host: float,
    branch_pts: list,
    branch_end: str,
    min_clearance_m: float,
    host_widths: list = None,
) -> tuple:
    """
    Determine branch_clip_dist, branch_seam_pt (bx, by), and outgoing tangent (btx, bty)
    pointing AWAY from the host along the branch corridor.
    Clips branch back ONLY if the endpoint sits inside or closer than min_clearance_m
    from the host corridor's (or composite host chain's) outer edge.
    """
    tot_b = polyline_length(branch_pts)
    if tot_b < 1e-6:
        return 0.0, (0.0, 0.0), (1.0, 0.0)

    def _local_half_h(station: float) -> float:
        if host_widths is not None and len(host_widths) == len(host_pts):
            *_rest, hw_loc = _composite_width_and_edge_at_station(
                host_pts, station, half_host * 2.0, 1.0, widths=host_widths
            )
            return hw_loc
        return half_host

    def _pt_at_from_end(d_from_end: float):
        d = max(0.0, min(tot_b, d_from_end))
        if branch_end == 'start':
            x, y, tx, ty = polyline_point_and_tangent_at_station(branch_pts, d)
            return x, y, tx, ty
        x, y, tx, ty = polyline_point_and_tangent_at_station(branch_pts, tot_b - d)
        return x, y, -tx, -ty

    # Check endpoint clearance from host edge
    ex0, ey0, tx0, ty0 = _pt_at_from_end(0.0)
    p0 = project_point_onto_polyline(host_pts, ex0, ey0)
    edge_dist0 = p0['dist'] - _local_half_h(p0['station'])
    if edge_dist0 >= min_clearance_m:
        return 0.0, (ex0, ey0), (tx0, ty0)

    # Walk outward along branch until edge clearance reaches min_clearance_m
    max_clip = max(0.0, tot_b - 1.5)
    step = max(0.5, min(2.0, min_clearance_m * 0.15))
    best_d = 0.0
    d_cur = 0.0
    while d_cur <= max_clip:
        px, py, ptx, pty = _pt_at_from_end(d_cur)
        pr = project_point_onto_polyline(host_pts, px, py)
        if pr['dist'] - _local_half_h(pr['station']) >= min_clearance_m:
            best_d = d_cur
            return best_d, (px, py), (ptx, pty)
        best_d = d_cur
        d_cur += step
    px, py, ptx, pty = _pt_at_from_end(best_d)
    return best_d, (px, py), (ptx, pty)


def _compute_branch_seam_for_roundabout(
    cx: float,
    cy: float,
    outer_radius_m: float,
    branch_pts: list,
    branch_end: str,
    min_clearance_m: float,
) -> tuple:
    """
    Determine branch_clip_dist, branch_seam_pt (bx, by), and outgoing tangent (btx, bty)
    pointing AWAY from the roundabout along the branch corridor.
    """
    tot_b = polyline_length(branch_pts)
    if tot_b < 1e-6:
        return 0.0, (cx + outer_radius_m + 5.0, cy), (1.0, 0.0)

    def _pt_at_from_end(d_from_end: float):
        d = max(0.0, min(tot_b, d_from_end))
        if branch_end == 'start':
            x, y, tx, ty = polyline_point_and_tangent_at_station(branch_pts, d)
            return x, y, tx, ty
        x, y, tx, ty = polyline_point_and_tangent_at_station(branch_pts, tot_b - d)
        return x, y, -tx, -ty

    target_r = outer_radius_m + max(2.0, float(min_clearance_m))
    ex0, ey0, tx0, ty0 = _pt_at_from_end(0.0)
    if math.hypot(ex0 - cx, ey0 - cy) >= target_r:
        return 0.0, (ex0, ey0), (tx0, ty0)

    max_clip = max(0.0, tot_b - 1.5)
    step = max(0.5, min(2.0, min_clearance_m * 0.15))
    d_cur = 0.0
    best_d = 0.0
    while d_cur <= max_clip:
        px, py, ptx, pty = _pt_at_from_end(d_cur)
        if math.hypot(px - cx, py - cy) >= target_r:
            return d_cur, (px, py), (ptx, pty)
        best_d = d_cur
        d_cur += step
    px, py, ptx, pty = _pt_at_from_end(best_d)
    return best_d, (px, py), (ptx, pty)


def solve_corridor_pair_junction(
    host_pts: list,
    host_width_m: float,
    branch_pts: list,
    branch_width_m: float,
    branch_end: str = 'start',
    landing_station: float = None,
    fillet_left_m: float = 8.0,
    fillet_right_m: float = 8.0,
    branch_sample_gap_m: float = 12.0,
    junction_kind: str = 'junction',
    host_widths: list = None,
    host_lhs_pts: list = None,
    host_rhs_pts: list = None,
) -> dict:
    """
    Build an alignment-driven Corridor-to-Host junction (T, Y, or Slip-Lane) joining
    a branch corridor onto a single host corridor OR a multi-element composite host
    chain (Corridor + Bend + Taper) with:
      - Draggable landing_station along the entire joined host edge
      - Draggable tee-end branch seam anchored directly at the branch endpoint
      - Width adopted from the Branch corridor
      - Route-alignment centreline & synchronized LHS/RHS edges sampled at 0.5 * branch_sample_gap_m
      - Independent Left & Right kerb fillet radii hugging the exact host edge across bends/tapers
      - Clean u_params [0..1] for independent LHS / Centre / RHS Z-interpolation
    """
    if len(host_pts) < 2 or len(branch_pts) < 2:
        return {}

    host_tot = polyline_length(host_pts)
    if host_tot < 1.0:
        return {}

    half_h = max(0.5, float(host_width_m) * 0.5)
    half_b = max(0.5, float(branch_width_m) * 0.5)
    rl = max(0.5, float(fillet_left_m))
    rr = max(0.5, float(fillet_right_m))
    step_m = max(0.5, 0.5 * max(1.0, float(branch_sample_gap_m)))

    # Keep the tee-end seam anchored directly at the parent branch corridor's endpoint
    # whenever that endpoint is already outside the host carriageway edge + 1.5 m (so
    # dragging the orange tee-end handle or tuning fillet radii never jumps the seam).
    raw_end_pt = branch_pts[0] if branch_end == 'start' else branch_pts[-1]
    raw_proj = project_point_onto_polyline(host_pts, raw_end_pt[0], raw_end_pt[1])
    if host_widths is not None and len(host_widths) == len(host_pts):
        *_r0, raw_half_h = _composite_width_and_edge_at_station(
            host_pts, raw_proj['station'], host_width_m, 1.0, widths=host_widths
        )
    else:
        raw_half_h = half_h
    if raw_proj['dist'] >= raw_half_h + 1.5:
        min_clear = 1.5
    else:
        min_clear = max(3.5, max(rl, rr) * 0.72)

    clip_d, p_branch, b_out = _compute_branch_seam_for_host_polyline(
        host_pts, half_h, branch_pts, branch_end, min_clear, host_widths=host_widths
    )
    btx, bty = b_out
    b_left_n = (-bty, btx)
    b_right_n = (bty, -btx)
    p_branch_l = (p_branch[0] + b_left_n[0] * half_b, p_branch[1] + b_left_n[1] * half_b)
    p_branch_r = (p_branch[0] + b_right_n[0] * half_b, p_branch[1] + b_right_n[1] * half_b)

    # Resolve landing_station along host alignment (single corridor or composite chain)
    proj_b = project_point_onto_polyline(host_pts, p_branch[0], p_branch[1])
    if landing_station is None:
        s_land = proj_b['station']
    else:
        s_land = max(0.0, min(host_tot, float(landing_station)))

    # Determine which side of host the branch sits on using p_branch (strictly outside host)
    hx_l, hy_l, htx_l, hty_l = polyline_point_and_tangent_at_station(host_pts, s_land)
    cross_side = (p_branch[0] - hx_l) * (-hty_l) + (p_branch[1] - hy_l) * htx_l
    side_sign = 1.0 if cross_side >= 0.0 else -1.0

    ex_land, ey_land, _cx_l, _cy_l, etx_l, ety_l, local_half_h = _composite_width_and_edge_at_station(
        host_pts,
        s_land,
        host_width_m,
        side_sign,
        widths=host_widths,
        lhs_pts=host_lhs_pts,
        rhs_pts=host_rhs_pts,
    )
    hn_x, hn_y = side_sign * (-ety_l), side_sign * etx_l
    p_land = (ex_land, ey_land)

    # Chord from host edge landing point -> branch seam
    vx = p_branch[0] - p_land[0]
    vy = p_branch[1] - p_land[1]
    chord_l = math.hypot(vx, vy)
    if chord_l < 0.5:
        vx, vy = hn_x * 4.0, hn_y * 4.0
        chord_l = 4.0
    cx_u, cy_u = vx / chord_l, vy / chord_l

    # Smooth route-alignment departure tangent at P_land (adapts smoothly from T -> Y -> Slip)
    t0x = 0.38 * hn_x + 0.62 * cx_u
    t0y = 0.38 * hn_y + 0.62 * cy_u
    t0l = math.hypot(t0x, t0y)
    t0 = (t0x / t0l, t0y / t0l) if t0l > 1e-6 else (hn_x, hn_y)
    # Keep departure strictly on the branch side of the host edge
    if t0[0] * hn_x + t0[1] * hn_y < 0.22:
        t0x = 0.30 * hn_x + 0.70 * cx_u
        t0y = 0.30 * hn_y + 0.70 * cy_u
        t0l = max(1e-6, math.hypot(t0x, t0y))
        t0 = (t0x / t0l, t0y / t0l)

    handle_len = max(1.2, chord_l * 0.38)
    c0 = p_land
    c1 = (p_land[0] + t0[0] * handle_len, p_land[1] + t0[1] * handle_len)
    c2 = (p_branch[0] - btx * handle_len, p_branch[1] - bty * handle_len)
    c3 = p_branch

    center_pts, _center_tans, u_params = _sample_cubic_bezier_by_spacing(c0, c1, c2, c3, step_m=step_m, min_segs=4)

    # Which host direction (+edge_t or -edge_t) corresponds to LHS vs RHS looking from Host -> Branch?
    left_at_0 = (-t0[1], t0[0])
    sgn_left_host = 1.0 if (left_at_0[0] * etx_l + left_at_0[1] * ety_l) >= 0.0 else -1.0
    sgn_right_host = -sgn_left_host

    sin_oblique = max(0.38, abs(t0[0] * hn_x + t0[1] * hn_y))
    half_b_on_host = half_b / sin_oblique

    # Extra slip-lane taper multiplier on acute side
    slip_boost = 1.35 if junction_kind == 'slip_lane' else 1.0
    s_host_l = max(0.0, min(host_tot, s_land + sgn_left_host * (half_b_on_host + rl * slip_boost)))
    s_host_r = max(0.0, min(host_tot, s_land + sgn_right_host * (half_b_on_host + rr * slip_boost)))

    h_lx, h_ly, _, _, h_ltx, h_lty, _ = _composite_width_and_edge_at_station(
        host_pts,
        s_host_l,
        host_width_m,
        side_sign,
        widths=host_widths,
        lhs_pts=host_lhs_pts,
        rhs_pts=host_rhs_pts,
    )
    h_rx, h_ry, _, _, h_rtx, h_rty, _ = _composite_width_and_edge_at_station(
        host_pts,
        s_host_r,
        host_width_m,
        side_sign,
        widths=host_widths,
        lhs_pts=host_lhs_pts,
        rhs_pts=host_rhs_pts,
    )
    h_l = (h_lx, h_ly)
    h_r = (h_rx, h_ry)

    # Inward tangent along host edge pointing from H_L/H_R toward P_land (guarantees C1 kerb tangency!)
    in_l_dir = (-sgn_left_host * h_ltx, -sgn_left_host * h_lty)
    in_r_dir = (-sgn_right_host * h_rtx, -sgn_right_host * h_rty)

    def _build_side_edge_bezier(h_pt, in_dir, b_pt, r_side):
        span_d = math.hypot(b_pt[0] - h_pt[0], b_pt[1] - h_pt[1])
        # Intersect host edge tangent with branch edge line for crisp circular-like fillet control
        hit = _line_intersection_2d(h_pt, in_dir, b_pt, (-btx, -bty))
        if hit is not None and 0.1 < hit[2] < span_d * 1.45 and 0.1 < hit[3] < span_d * 1.45:
            corner = (hit[0], hit[1])
            q1 = (h_pt[0] + 0.58 * (corner[0] - h_pt[0]), h_pt[1] + 0.58 * (corner[1] - h_pt[1]))
            q2 = (b_pt[0] + 0.58 * (corner[0] - b_pt[0]), b_pt[1] + 0.58 * (corner[1] - b_pt[1]))
        else:
            k_h = max(0.8, min(span_d * 0.48, r_side * 0.75))
            k_b = max(0.8, min(span_d * 0.48, span_d * 0.36))
            q1 = (h_pt[0] + in_dir[0] * k_h, h_pt[1] + in_dir[1] * k_h)
            q2 = (b_pt[0] - btx * k_b, b_pt[1] - bty * k_b)
        return _sample_cubic_bezier_at_u(h_pt, q1, q2, b_pt, u_params)

    lhs_pts = _build_side_edge_bezier(h_l, in_l_dir, p_branch_l, rl)
    rhs_pts = _build_side_edge_bezier(h_r, in_r_dir, p_branch_r, rr)

    # Host edge arc from H_R -> H_L so polygon outline hugs curved corridors, bends & tapers cleanly
    host_edge_pts = _sample_composite_edge_arc(
        host_pts,
        s_host_r,
        s_host_l,
        host_width_m,
        side_sign,
        step_m=step_m,
        widths=host_widths,
        lhs_pts=host_lhs_pts,
        rhs_pts=host_rhs_pts,
    )
    poly_ring = list(host_edge_pts) + list(lhs_pts[1:]) + list(reversed(rhs_pts))
    if poly_ring and poly_ring[0] != poly_ring[-1]:
        poly_ring.append(poly_ring[0])

    s_lo = min(s_host_l, s_host_r)
    s_hi = max(s_host_l, s_host_r)
    fl_h = polyline_point_and_tangent_at_station(lhs_pts, polyline_length(lhs_pts) * 0.5)[:2] if len(lhs_pts) >= 2 else p_land
    fr_h = polyline_point_and_tangent_at_station(rhs_pts, polyline_length(rhs_pts) * 0.5)[:2] if len(rhs_pts) >= 2 else p_land
    return {
        'mode': 'corridor_pair',
        'junction_kind': junction_kind,
        'polygon_ring': poly_ring,
        'holes': [],
        'center_pts': center_pts,
        'lhs_pts': lhs_pts,
        'rhs_pts': rhs_pts,
        'u_params': u_params,
        'sample_step_m': step_m,
        'landing_station': s_land,
        'landing_pt': p_land,
        'local_host_width_m': float(local_half_h * 2.0),
        'host_s_left': s_host_l,
        'host_s_right': s_host_r,
        'host_s_lo': s_lo,
        'host_s_hi': s_hi,
        'host_side_sign': side_sign,
        'host_edge_pts': host_edge_pts,
        'branch_clip_dist': clip_d,
        'branch_end': branch_end,
        'branch_seam_pt': p_branch,
        'branch_width_m': float(branch_width_m),
        'fillet_left_m': rl,
        'fillet_right_m': rr,
        'fillet_left_handle_pt': fl_h,
        'fillet_right_handle_pt': fr_h,
        'handle_pts': [p_land, p_branch],
    }


def _compute_branch_seam_for_kerb_chain(
    kerb_chain: dict,
    branch_pts: list,
    branch_end: str,
    min_clearance_m: float,
) -> tuple:
    """
    Determine branch_clip_dist, branch_seam_pt (bx, by), and outgoing tangent (btx, bty)
    pointing AWAY from the oriented kerb chain along the branch corridor.
    Road is on the RIGHT of kerb_chain['edge_pts']; exterior is on the LEFT (-ty, tx).
    """
    edge_pts = (kerb_chain or {}).get('edge_pts') or []
    tot_b = polyline_length(branch_pts)
    if tot_b < 1e-6 or len(edge_pts) < 2:
        return 0.0, (0.0, 0.0), (1.0, 0.0)

    def _pt_at_from_end(d_from_end: float):
        d = max(0.0, min(tot_b, d_from_end))
        if branch_end == 'start':
            x, y, tx, ty = polyline_point_and_tangent_at_station(branch_pts, d)
            return x, y, tx, ty
        x, y, tx, ty = polyline_point_and_tangent_at_station(branch_pts, tot_b - d)
        return x, y, -tx, -ty

    def _signed_kerb_clear(px: float, py: float) -> float:
        pr = project_point_onto_polyline(edge_pts, px, py)
        out_dot = (px - pr['foot_x']) * (-pr['ty']) + (py - pr['foot_y']) * pr['tx']
        # If projected onto a convex corner vertex, out_dot may be smaller than dist even though outside;
        # check signed orientation cleanly while respecting true exterior distance.
        if out_dot >= 0.0:
            return float(pr['dist'])
        return -float(pr['dist'])

    ex0, ey0, tx0, ty0 = _pt_at_from_end(0.0)
    if _signed_kerb_clear(ex0, ey0) >= min_clearance_m:
        return 0.0, (ex0, ey0), (tx0, ty0)

    max_clip = max(0.0, tot_b - 1.5)
    step = max(0.5, min(2.0, min_clearance_m * 0.15))
    best_d = 0.0
    d_cur = 0.0
    while d_cur <= max_clip:
        px, py, ptx, pty = _pt_at_from_end(d_cur)
        if _signed_kerb_clear(px, py) >= min_clearance_m:
            return d_cur, (px, py), (ptx, pty)
        best_d = d_cur
        d_cur += step
    px, py, ptx, pty = _pt_at_from_end(best_d)
    return best_d, (px, py), (ptx, pty)


def solve_corridor_pair_junction_on_kerb(
    kerb_chain: dict,
    branch_pts: list,
    branch_width_m: float,
    branch_end: str = 'start',
    landing_station: float = None,
    fillet_left_m: float = 8.0,
    fillet_right_m: float = 8.0,
    branch_sample_gap_m: float = 12.0,
    junction_kind: str = 'junction',
) -> dict:
    """
    Build an alignment-driven Junction / Slip-Lane joining a branch corridor onto ANY
    continuous oriented kerb boundary chain (Corridors + Bends + Tapers + Laybys +
    neighbouring Pair Junctions):
      - Landing point & LHS/RHS fillet anchors ride strictly along kerb_chain['edge_pts']
      - Outward road normal is ALWAYS (-ety, etx)
      - Host edge arc hugs Layby outer boundaries (tapers & square caps) and adjacent
        Junction kerb fillets with zero gap
      - Branch seam stays anchored directly at the branch endpoint whenever outside kerb + 1.5 m
    """
    edge_pts = (kerb_chain or {}).get('edge_pts') or []
    if len(edge_pts) < 2 or len(branch_pts) < 2:
        return {}
    kerb_tot = polyline_length(edge_pts)
    if kerb_tot < 1.0:
        return {}

    half_b = max(0.5, float(branch_width_m) * 0.5)
    rl = max(0.5, float(fillet_left_m))
    rr = max(0.5, float(fillet_right_m))
    step_m = max(0.5, 0.5 * max(1.0, float(branch_sample_gap_m)))

    raw_end_pt = branch_pts[0] if branch_end == 'start' else branch_pts[-1]
    raw_proj = project_point_onto_polyline(edge_pts, raw_end_pt[0], raw_end_pt[1])
    raw_out_dot = (raw_end_pt[0] - raw_proj['foot_x']) * (-raw_proj['ty']) + (raw_end_pt[1] - raw_proj['foot_y']) * raw_proj['tx']
    if raw_out_dot >= 0.0 and raw_proj['dist'] >= 1.5:
        min_clear = 1.5
    else:
        min_clear = max(3.5, max(rl, rr) * 0.72)

    clip_d, p_branch, b_out = _compute_branch_seam_for_kerb_chain(
        kerb_chain, branch_pts, branch_end, min_clear
    )
    btx, bty = b_out
    b_left_n = (-bty, btx)
    b_right_n = (bty, -btx)
    p_branch_l = (p_branch[0] + b_left_n[0] * half_b, p_branch[1] + b_left_n[1] * half_b)
    p_branch_r = (p_branch[0] + b_right_n[0] * half_b, p_branch[1] + b_right_n[1] * half_b)

    proj_b = project_point_onto_polyline(edge_pts, p_branch[0], p_branch[1])
    if landing_station is None:
        s_land = float(proj_b['station'])
    else:
        s_land = max(0.0, min(kerb_tot, float(landing_station)))

    ex_land, ey_land, _cx_l, _cy_l, etx_l, ety_l, local_half_h = _kerb_edge_at_station(kerb_chain, s_land)
    hn_x, hn_y = -ety_l, etx_l
    p_land = (ex_land, ey_land)

    vx = p_branch[0] - p_land[0]
    vy = p_branch[1] - p_land[1]
    chord_l = math.hypot(vx, vy)
    if chord_l < 0.5:
        vx, vy = hn_x * 4.0, hn_y * 4.0
        chord_l = 4.0
    cx_u, cy_u = vx / chord_l, vy / chord_l

    # Smooth route-alignment departure tangent strictly on exterior side of kerb edge
    t0x = 0.38 * hn_x + 0.62 * cx_u
    t0y = 0.38 * hn_y + 0.62 * cy_u
    t0l = math.hypot(t0x, t0y)
    t0 = (t0x / t0l, t0y / t0l) if t0l > 1e-6 else (hn_x, hn_y)
    if t0[0] * hn_x + t0[1] * hn_y < 0.22:
        t0x = 0.30 * hn_x + 0.70 * cx_u
        t0y = 0.30 * hn_y + 0.70 * cy_u
        t0l = max(1e-6, math.hypot(t0x, t0y))
        t0 = (t0x / t0l, t0y / t0l)

    handle_len = max(1.2, chord_l * 0.38)
    c0 = p_land
    c1 = (p_land[0] + t0[0] * handle_len, p_land[1] + t0[1] * handle_len)
    c2 = (p_branch[0] - btx * handle_len, p_branch[1] - bty * handle_len)
    c3 = p_branch
    center_pts, _center_tans, u_params = _sample_cubic_bezier_by_spacing(c0, c1, c2, c3, step_m=step_m, min_segs=4)

    # Looking from kerb -> branch along t0, left_at_0 = (-t0y, t0x) aligns with -et (-1.0)
    left_at_0 = (-t0[1], t0[0])
    sgn_left_host = 1.0 if (left_at_0[0] * etx_l + left_at_0[1] * ety_l) >= 0.0 else -1.0
    sgn_right_host = -sgn_left_host

    sin_oblique = max(0.38, abs(t0[0] * hn_x + t0[1] * hn_y))
    half_b_on_host = half_b / sin_oblique
    slip_boost = 1.35 if junction_kind == 'slip_lane' else 1.0
    s_host_l = max(0.0, min(kerb_tot, s_land + sgn_left_host * (half_b_on_host + rl * slip_boost)))
    s_host_r = max(0.0, min(kerb_tot, s_land + sgn_right_host * (half_b_on_host + rr * slip_boost)))

    h_lx, h_ly, _, _, h_ltx, h_lty, _ = _kerb_edge_at_station(kerb_chain, s_host_l)
    h_rx, h_ry, _, _, h_rtx, h_rty, _ = _kerb_edge_at_station(kerb_chain, s_host_r)
    h_l = (h_lx, h_ly)
    h_r = (h_rx, h_ry)

    # Inward tangent along kerb pointing from H_L/H_R toward P_land (C1 tangency along layby/junction kerb!)
    in_l_dir = (-sgn_left_host * h_ltx, -sgn_left_host * h_lty)
    in_r_dir = (-sgn_right_host * h_rtx, -sgn_right_host * h_rty)

    def _build_side_edge_bezier(h_pt, in_dir, b_pt, r_side):
        span_d = math.hypot(b_pt[0] - h_pt[0], b_pt[1] - h_pt[1])
        hit = _line_intersection_2d(h_pt, in_dir, b_pt, (-btx, -bty))
        if hit is not None and 0.1 < hit[2] < span_d * 1.45 and 0.1 < hit[3] < span_d * 1.45:
            corner = (hit[0], hit[1])
            q1 = (h_pt[0] + 0.58 * (corner[0] - h_pt[0]), h_pt[1] + 0.58 * (corner[1] - h_pt[1]))
            q2 = (b_pt[0] + 0.58 * (corner[0] - b_pt[0]), b_pt[1] + 0.58 * (corner[1] - b_pt[1]))
        else:
            k_h = max(0.8, min(span_d * 0.48, r_side * 0.75))
            k_b = max(0.8, min(span_d * 0.48, span_d * 0.36))
            q1 = (h_pt[0] + in_dir[0] * k_h, h_pt[1] + in_dir[1] * k_h)
            q2 = (b_pt[0] - btx * k_b, b_pt[1] - bty * k_b)
        return _sample_cubic_bezier_at_u(h_pt, q1, q2, b_pt, u_params)

    lhs_pts = _build_side_edge_bezier(h_l, in_l_dir, p_branch_l, rl)
    rhs_pts = _build_side_edge_bezier(h_r, in_r_dir, p_branch_r, rr)

    host_edge_pts = _sample_kerb_edge_arc(kerb_chain, s_host_r, s_host_l, step_m=step_m)
    poly_ring = list(host_edge_pts) + list(lhs_pts[1:]) + list(reversed(rhs_pts))
    if poly_ring and poly_ring[0] != poly_ring[-1]:
        poly_ring.append(poly_ring[0])

    s_lo = min(s_host_l, s_host_r)
    s_hi = max(s_host_l, s_host_r)
    fl_h = polyline_point_and_tangent_at_station(lhs_pts, polyline_length(lhs_pts) * 0.5)[:2] if len(lhs_pts) >= 2 else p_land
    fr_h = polyline_point_and_tangent_at_station(rhs_pts, polyline_length(rhs_pts) * 0.5)[:2] if len(rhs_pts) >= 2 else p_land
    return {
        'mode': 'corridor_pair',
        'kerb_mode': True,
        'junction_kind': junction_kind,
        'polygon_ring': poly_ring,
        'holes': [],
        'center_pts': center_pts,
        'lhs_pts': lhs_pts,
        'rhs_pts': rhs_pts,
        'u_params': u_params,
        'sample_step_m': step_m,
        'landing_station': s_land,
        'landing_pt': p_land,
        'local_host_width_m': float(local_half_h * 2.0),
        'host_s_left': s_host_l,
        'host_s_right': s_host_r,
        'host_s_lo': s_lo,
        'host_s_hi': s_hi,
        'host_side_sign': 1.0,
        'host_edge_pts': host_edge_pts,
        'branch_clip_dist': clip_d,
        'branch_end': branch_end,
        'branch_seam_pt': p_branch,
        'branch_width_m': float(branch_width_m),
        'fillet_left_m': rl,
        'fillet_right_m': rr,
        'fillet_left_handle_pt': fl_h,
        'fillet_right_handle_pt': fr_h,
        'handle_pts': [p_land, p_branch],
    }


def _closest_corridor_endpoints(pts_a: list, pts_b: list) -> tuple:
    """Return (end_a, end_b) for the closest endpoint pair between two corridor polylines."""
    best = (float('inf'), 'end', 'start')
    for ea, pta in (('start', pts_a[0]), ('end', pts_a[-1])):
        for eb, ptb in (('start', pts_b[0]), ('end', pts_b[-1])):
            d = math.hypot(pta[0] - ptb[0], pta[1] - ptb[1])
            if d < best[0]:
                best = (d, ea, eb)
    return best[1], best[2]


def solve_tapered_connector(
    pts_a: list,
    width_a_m: float,
    end_a: str,
    pts_b: list,
    width_b_m: float,
    end_b: str,
    sample_gap_a_m: float = 12.0,
    sample_gap_b_m: float = 12.0,
) -> dict:
    """
    Build a simple linear Tapered Connector joining two corridor endpoints (A -> B):
      - Auto-adopts exact width_a_m at End A and width_b_m at End B so both ends
        meet their parent corridors 100% flush.
      - Pure straight linear joins with no tangent matching and no filleted curvature:
          * Left edge of A  -> Left edge of B  (straight line)
          * Centre of A     -> Centre of B     (straight line)
          * Right edge of A -> Right edge of B (straight line)
      - Automatically prevents bowtie edge crossing when corridors face opposite directions.
    """
    if len(pts_a) < 2 or len(pts_b) < 2:
        return {}

    tot_a = polyline_length(pts_a)
    tot_b = polyline_length(pts_b)
    if tot_a < 1e-6 or tot_b < 1e-6:
        return {}

    w_a = max(0.5, float(width_a_m))
    w_b = max(0.5, float(width_b_m))
    half_a = 0.5 * w_a
    half_b = 0.5 * w_b
    step_m = max(0.5, 0.5 * min(max(1.0, float(sample_gap_a_m)), max(1.0, float(sample_gap_b_m))))

    # Direction-independent endpoint positions & forward travel tangents (A -> B)
    if end_a == 'end':
        ax, ay, atx, aty = polyline_point_and_tangent_at_station(pts_a, tot_a)
        p_a = (ax, ay)
        t_a = (atx, aty)
    else:
        ax, ay, atx, aty = polyline_point_and_tangent_at_station(pts_a, 0.0)
        p_a = (ax, ay)
        t_a = (-atx, -aty)

    if end_b == 'start':
        bx, by, btx, bty = polyline_point_and_tangent_at_station(pts_b, 0.0)
        p_b = (bx, by)
        t_b = (btx, bty)
    else:
        bx, by, btx, bty = polyline_point_and_tangent_at_station(pts_b, tot_b)
        p_b = (bx, by)
        t_b = (-btx, -bty)

    ln_a = (-t_a[1], t_a[0])
    rn_a = (t_a[1], -t_a[0])
    ln_b = (-t_b[1], t_b[0])
    rn_b = (t_b[1], -t_b[0])

    l_a = (p_a[0] + ln_a[0] * half_a, p_a[1] + ln_a[1] * half_a)
    r_a = (p_a[0] + rn_a[0] * half_a, p_a[1] + rn_a[1] * half_a)
    l_b = (p_b[0] + ln_b[0] * half_b, p_b[1] + ln_b[1] * half_b)
    r_b = (p_b[0] + rn_b[0] * half_b, p_b[1] + rn_b[1] * half_b)

    # Prevent bowtie twist if opposite-facing corridors would cross (l_a->l_b) with (r_a->r_b)
    def _seg_cross(a0, a1, b0, b1):
        def _ccw(p, q, r):
            return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
        d1 = _ccw(a0, a1, b0)
        d2 = _ccw(a0, a1, b1)
        d3 = _ccw(b0, b1, a0)
        d4 = _ccw(b0, b1, a1)
        return (d1 * d2 < -1e-9) and (d3 * d4 < -1e-9)

    if _seg_cross(l_a, l_b, r_a, r_b):
        l_b, r_b = r_b, l_b

    cross_ab = t_a[0] * t_b[1] - t_a[1] * t_b[0]
    dot_ab = max(-1.0, min(1.0, t_a[0] * t_b[0] + t_a[1] * t_b[1]))
    deflection_deg = math.degrees(math.atan2(cross_ab, dot_ab))

    chord = math.hypot(p_b[0] - p_a[0], p_b[1] - p_a[1])
    len_l = math.hypot(l_b[0] - l_a[0], l_b[1] - l_a[1])
    len_r = math.hypot(r_b[0] - r_a[0], r_b[1] - r_a[1])
    max_span = max(chord, len_l, len_r)
    n_seg = max(1, int(math.ceil(max_span / step_m)))

    center_pts = []
    lhs_pts = []
    rhs_pts = []
    u_params = []
    for k in range(n_seg + 1):
        u = float(k) / float(n_seg)
        om = 1.0 - u
        lhs_pts.append((om * l_a[0] + u * l_b[0], om * l_a[1] + u * l_b[1]))
        center_pts.append((om * p_a[0] + u * p_b[0], om * p_a[1] + u * p_b[1]))
        rhs_pts.append((om * r_a[0] + u * r_b[0], om * r_a[1] + u * r_b[1]))
        u_params.append(u)

    # Exact 4-corner straight-edged quadrilateral footprint
    poly_ring = [l_a, l_b, r_b, r_a, l_a]

    return {
        'mode': 'taper_connector',
        'junction_kind': 'taper_connector',
        'regime': 'linear',
        'polygon_ring': poly_ring,
        'holes': [],
        'center_pts': center_pts,
        'lhs_pts': lhs_pts,
        'rhs_pts': rhs_pts,
        'u_params': u_params,
        'sample_step_m': step_m,
        'handle_a_pt': p_a,
        'handle_b_pt': p_b,
        'end_a': end_a,
        'end_b': end_b,
        'width_a_m': w_a,
        'width_b_m': w_b,
        'length_m': float(chord),
        'outside_side': 'linear',
        'curve_radius_m': 0.0,
        'tangent_ext_a_m': 0.0,
        'tangent_ext_b_m': 0.0,
        'deflection_deg': deflection_deg,
        'branch_clip_dist': 0.0,
        'branch_end': end_b,
        'branch_seam_pt': p_b,
        'branch_width_m': w_b,
        'handle_pts': [p_a, p_b],
    }


def _collinear_run_length(pts: list, end_tag: str, out_dir: tuple) -> float:
    """Return total length of collinear end segments along out_dir available for safe trimming."""
    if not pts or len(pts) < 2:
        return 0.0
    work = list(pts) if end_tag == 'end' else list(reversed(pts))
    tx, ty = float(out_dir[0]), float(out_dir[1])
    total = 0.0
    for i in range(len(work) - 1, 0, -1):
        dx = float(work[i][0]) - float(work[i - 1][0])
        dy = float(work[i][1]) - float(work[i - 1][1])
        seg_l = math.hypot(dx, dy)
        if seg_l > 1e-6 and (dx * tx + dy * ty) / seg_l > 0.999:
            total += seg_l
        else:
            break
    return max(0.0, total - 0.5)


def adjust_corridor_end_to_point(
    orig_pts: list,
    end_tag: str,
    target_pt: tuple,
    out_dir: tuple,
) -> tuple:
    """
    Trim or extend a corridor's active endpoint along its straight end tangent out_dir
    so the endpoint meets target_pt flush without changing the end segment direction.
    Returns (adjusted_pts, actual_end_pt, clip_dist_m).
    """
    if not orig_pts or len(orig_pts) < 2:
        return list(orig_pts or []), target_pt, 0.0
    work = [(float(p[0]), float(p[1])) for p in (orig_pts if end_tag == 'end' else reversed(orig_pts))]
    p_end = work[-1]
    tx, ty = float(out_dir[0]), float(out_dir[1])
    delta = (float(target_pt[0]) - p_end[0]) * tx + (float(target_pt[1]) - p_end[1]) * ty

    if delta >= -1e-6:
        new_end = (p_end[0] + tx * delta, p_end[1] + ty * delta)
        work[-1] = new_end
        clip_dist = 0.0
    else:
        trim_d = -delta
        for i in range(len(work) - 1, 0, -1):
            dx = work[i][0] - work[i - 1][0]
            dy = work[i][1] - work[i - 1][1]
            seg_l = math.hypot(dx, dy)
            if seg_l > 1e-6 and (dx * tx + dy * ty) / seg_l > 0.999:
                if trim_d <= seg_l - 0.5:
                    new_end = (work[i][0] - tx * trim_d, work[i][1] - ty * trim_d)
                    work = work[:i] + [new_end]
                    break
                has_prev_collinear = False
                if i > 1:
                    pdx = work[i - 1][0] - work[i - 2][0]
                    pdy = work[i - 1][1] - work[i - 2][1]
                    pseg = math.hypot(pdx, pdy)
                    if pseg > 1e-6 and (pdx * tx + pdy * ty) / pseg > 0.999:
                        has_prev_collinear = True
                if has_prev_collinear:
                    trim_d -= seg_l
                    continue
                ux, uy = dx / seg_l, dy / seg_l
                new_end = (work[i - 1][0] + ux * 0.5, work[i - 1][1] + uy * 0.5)
                work = work[:i] + [new_end]
                break
            else:
                break
        actual_end = work[-1]
        clip_dist = max(0.0, (p_end[0] - actual_end[0]) * tx + (p_end[1] - actual_end[1]) * ty)

    actual_end = work[-1]
    if end_tag == 'start':
        work = list(reversed(work))
    return work, actual_end, clip_dist


def solve_corridor_bend(
    pts_a: list,
    width_a_m: float,
    end_a: str,
    pts_b: list,
    width_b_m: float,
    end_b: str,
    fillet_radius_m: float = 15.0,
    bend_segments: int = 8,
    lead_tangent_m=None,
    trail_tangent_m=None,
    sample_gap_a_m: float = 12.0,
    sample_gap_b_m: float = 12.0,
) -> dict:
    """
    Build a simple circular-fillet Corridor Bend between two corridor centrelines (A -> B):
      - Pure circular fillet arc of radius fillet_radius_m sampled into exact bend_segments
        straight chord segments (no spline/clothoid curvature model).
      - User-controlled Leading Tangent (S_A -> PC) and Trailing Tangent (PT -> S_B).
      - Uniform linear width taper along cumulative centreline distance so S_A matches
        width_a_m and S_B matches width_b_m flush.
      - Returns adjusted parent corridor polylines (adjusted_pts_a, adjusted_pts_b) and
        4 live map handle positions (Leading Tangent, Trailing Tangent, Fillet Radius, Segments).
    """
    if len(pts_a) < 2 or len(pts_b) < 2:
        return {}

    tot_a = polyline_length(pts_a)
    tot_b = polyline_length(pts_b)
    if tot_a < 1e-6 or tot_b < 1e-6:
        return {}

    w_a = max(0.5, float(width_a_m))
    w_b = max(0.5, float(width_b_m))
    n_bend = max(1, min(64, int(round(bend_segments))))
    step_m = max(0.5, 0.5 * min(max(1.0, float(sample_gap_a_m)), max(1.0, float(sample_gap_b_m))))

    # Direction-independent endpoint positions & unit tangents (A -> B)
    if end_a == 'end':
        ax, ay, atx, aty = polyline_point_and_tangent_at_station(pts_a, tot_a)
        p_a = (ax, ay)
        t_a = (atx, aty)
    else:
        ax, ay, atx, aty = polyline_point_and_tangent_at_station(pts_a, 0.0)
        p_a = (ax, ay)
        t_a = (-atx, -aty)

    if end_b == 'start':
        bx, by, btx, bty = polyline_point_and_tangent_at_station(pts_b, 0.0)
        p_b = (bx, by)
        t_b = (btx, bty)
    else:
        bx, by, btx, bty = polyline_point_and_tangent_at_station(pts_b, tot_b)
        p_b = (bx, by)
        t_b = (-btx, -bty)

    u_b = (-t_b[0], -t_b[1])
    ln_a = (-t_a[1], t_a[0])
    ln_b = (-t_b[1], t_b[0])

    max_trim_a = _collinear_run_length(pts_a, end_a, t_a)
    max_trim_b = _collinear_run_length(pts_b, end_b, u_b)

    cross_ab = t_a[0] * t_b[1] - t_a[1] * t_b[0]
    dot_ab = max(-1.0, min(1.0, t_a[0] * t_b[0] + t_a[1] * t_b[1]))
    theta = math.atan2(abs(cross_ab), dot_ab)
    deflection_deg = math.degrees(math.atan2(cross_ab, dot_ab))

    def _build_from_arc_params(
        s_a_pt,
        pc_pt,
        pt_pt,
        s_b_pt,
        ox,
        oy,
        r_use,
        ang0,
        turn_sign,
        sweep_rad,
        l_lead,
        l_trail,
        pi_pt,
        bis_dir,
        k_bis,
        r_cap,
        regime_name,
    ):
        arc_len = max(0.0, r_use * sweep_rad)
        total_len = max(1e-6, l_lead + arc_len + l_trail)

        stations = []
        # 1) Leading tangent S_A -> PC
        if l_lead > 1e-3:
            n_lead_sub = max(1, int(math.ceil(l_lead / step_m)))
            for k in range(n_lead_sub):
                s = l_lead * (float(k) / float(n_lead_sub))
                cx = s_a_pt[0] + s * t_a[0]
                cy = s_a_pt[1] + s * t_a[1]
                stations.append((cx, cy, ln_a[0], ln_a[1], s, False, 0, k == 0, 0.0, 0.0))

        # 2) Circular fillet arc PC -> PT in EXACT n_bend segments
        for j in range(n_bend + 1):
            frac = float(j) / float(n_bend)
            ang = ang0 + turn_sign * sweep_rad * frac
            ux, uy = math.cos(ang), math.sin(ang)
            cx = ox + r_use * ux
            cy = oy + r_use * uy
            nx, ny = -turn_sign * ux, -turn_sign * uy
            s = l_lead + arc_len * frac
            stations.append((cx, cy, nx, ny, s, True, j, True, ux, uy))

        # 3) Trailing tangent PT -> S_B
        if l_trail > 1e-3:
            n_trail_sub = max(1, int(math.ceil(l_trail / step_m)))
            for k in range(1, n_trail_sub + 1):
                ds = l_trail * (float(k) / float(n_trail_sub))
                s = l_lead + arc_len + ds
                cx = pt_pt[0] + ds * t_b[0]
                cy = pt_pt[1] + ds * t_b[1]
                stations.append((cx, cy, ln_b[0], ln_b[1], s, False, 0, k == n_trail_sub, 0.0, 0.0))

        center_pts = []
        lhs_pts = []
        rhs_pts = []
        u_params = []
        poly_lhs = []
        poly_rhs = []

        # Tight-radius inner-edge pinch guard: when centreline radius r_use is smaller
        # than the max half-width, a parallel inner circular arc would fold past the
        # arc centre and self-intersect. Replace the folded inner arc with the exact
        # inner-kerb miter intersection (or straight inner chord when tangents are
        # shorter than the miter), while preserving flush end widths and the exact
        # n_bend-segment circular outer kerb.
        inner_pinched = r_use < (max(0.5 * w_a, 0.5 * w_b) + 0.15)
        s_a_in = (
            s_a_pt[0] + turn_sign * ln_a[0] * (0.5 * w_a),
            s_a_pt[1] + turn_sign * ln_a[1] * (0.5 * w_a),
        )
        s_b_in = (
            s_b_pt[0] + turn_sign * ln_b[0] * (0.5 * w_b),
            s_b_pt[1] + turn_sign * ln_b[1] * (0.5 * w_b),
        )
        m_in_pt = None
        if inner_pinched and abs(cross_ab) >= 0.015:
            dx_in = s_b_in[0] - s_a_in[0]
            dy_in = s_b_in[1] - s_a_in[1]
            s_in = (dx_in * t_b[1] - dy_in * t_b[0]) / cross_ab
            t_in = (t_a[0] * dy_in - t_a[1] * dx_in) / cross_ab
            if s_in > 0.05 and t_in > 0.05:
                m_in_pt = (s_a_in[0] + s_in * t_a[0], s_a_in[1] + s_in * t_a[1])

        for cx, cy, nx, ny, s, is_arc, arc_j, is_key, ux, uy in stations:
            u = max(0.0, min(1.0, s / total_len))
            w_here = w_a + (w_b - w_a) * u
            half_w = 0.5 * w_here
            if inner_pinched:
                if m_in_pt is not None:
                    if is_arc:
                        ix, iy = m_in_pt
                    elif s < l_lead and l_lead > 1e-6:
                        f_in = max(0.0, min(1.0, s / l_lead))
                        ix = s_a_in[0] + (m_in_pt[0] - s_a_in[0]) * f_in
                        iy = s_a_in[1] + (m_in_pt[1] - s_a_in[1]) * f_in
                    elif l_trail > 1e-6:
                        f_in = max(0.0, min(1.0, (s - l_lead - arc_len) / l_trail))
                        ix = m_in_pt[0] + (s_b_in[0] - m_in_pt[0]) * f_in
                        iy = m_in_pt[1] + (s_b_in[1] - m_in_pt[1]) * f_in
                    else:
                        ix, iy = m_in_pt
                else:
                    ix = s_a_in[0] + (s_b_in[0] - s_a_in[0]) * u
                    iy = s_a_in[1] + (s_b_in[1] - s_a_in[1]) * u

                if turn_sign > 0.0:
                    lx, ly = ix, iy
                    rx, ry = cx - nx * half_w, cy - ny * half_w
                else:
                    lx, ly = cx + nx * half_w, cy + ny * half_w
                    rx, ry = ix, iy
            else:
                lx, ly = cx + nx * half_w, cy + ny * half_w
                rx, ry = cx - nx * half_w, cy - ny * half_w

            center_pts.append((cx, cy))
            lhs_pts.append((lx, ly))
            rhs_pts.append((rx, ry))
            u_params.append(u)
            if is_key:
                if not poly_lhs or math.hypot(lx - poly_lhs[-1][0], ly - poly_lhs[-1][1]) > 1e-5:
                    poly_lhs.append((lx, ly))
                if not poly_rhs or math.hypot(rx - poly_rhs[-1][0], ry - poly_rhs[-1][1]) > 1e-5:
                    poly_rhs.append((rx, ry))

        poly_ring = poly_lhs + list(reversed(poly_rhs)) + [poly_lhs[0]]

        # 4 live map handles
        ang_mid = ang0 + 0.5 * turn_sign * sweep_rad
        umx, umy = math.cos(ang_mid), math.sin(ang_mid)
        radius_handle_pt = (ox + r_use * umx, oy + r_use * umy)
        u_mid = max(0.0, min(1.0, (l_lead + 0.5 * arc_len) / total_len))
        w_mid = w_a + (w_b - w_a) * u_mid
        seg_tab = max(3.5, 0.35 * w_mid)
        seg_handle_pt = (
            ox + (r_use + 0.5 * w_mid + seg_tab) * umx,
            oy + (r_use + 0.5 * w_mid + seg_tab) * umy,
        )

        adj_pts_a, _act_a, host_clip = adjust_corridor_end_to_point(pts_a, end_a, s_a_pt, t_a)
        adj_pts_b, _act_b, branch_clip = adjust_corridor_end_to_point(pts_b, end_b, s_b_pt, u_b)

        return {
            'mode': 'corridor_bend',
            'junction_kind': 'corridor_bend',
            'regime': regime_name,
            'polygon_ring': poly_ring,
            'holes': [],
            'center_pts': center_pts,
            'lhs_pts': lhs_pts,
            'rhs_pts': rhs_pts,
            'u_params': u_params,
            'sample_step_m': step_m,
            'handle_a_pt': s_a_pt,
            'handle_b_pt': s_b_pt,
            'lead_handle_pt': s_a_pt,
            'trail_handle_pt': s_b_pt,
            'radius_handle_pt': radius_handle_pt,
            'seg_handle_pt': seg_handle_pt,
            'arc_center_pt': (ox, oy),
            'pc_pt': pc_pt,
            'pt_pt': pt_pt,
            'pi_pt': pi_pt,
            'bend_drag_frame': (pi_pt, bis_dir, k_bis, r_cap, pc_pt, pt_pt, t_a, t_b),
            'end_a': end_a,
            'end_b': end_b,
            'width_a_m': w_a,
            'width_b_m': w_b,
            'fillet_radius_m': float(r_use),
            'bend_segments': int(n_bend),
            'lead_tangent_m': float(l_lead),
            'trail_tangent_m': float(l_trail),
            'arc_length_m': float(arc_len),
            'length_m': float(total_len),
            'deflection_deg': float(deflection_deg),
            'adjusted_pts_a': adj_pts_a,
            'adjusted_pts_b': adj_pts_b,
            'host_clip_dist': float(host_clip),
            'branch_clip_dist': float(branch_clip),
            'branch_end': end_b,
            'branch_seam_pt': s_b_pt,
            'branch_width_m': w_b,
            'handle_pts': [s_a_pt, s_b_pt, radius_handle_pt, seg_handle_pt],
        }

    # Case 1: Standard intersecting centrelines (0.86 deg .. 179.14 deg)
    if abs(cross_ab) >= 0.015:
        dx_ab = p_b[0] - p_a[0]
        dy_ab = p_b[1] - p_a[1]
        s_pi = (dx_ab * t_b[1] - dy_ab * t_b[0]) / cross_ab
        t_pi = (t_a[0] * dy_ab - t_a[1] * dx_ab) / cross_ab
        pi_pt = (p_a[0] + s_pi * t_a[0], p_a[1] + s_pi * t_a[1])

        max_setback_a = s_pi + max_trim_a
        max_setback_b = t_pi + max_trim_b
        tan_half = max(1e-6, math.tan(0.5 * theta))

        if max_setback_a > 0.5 and max_setback_b > 0.5:
            r_cap = max(0.5, min(max_setback_a, max_setback_b) / tan_half)
            r_req = max(0.5, float(fillet_radius_m))

            if lead_tangent_m is None or trail_tangent_m is None:
                if s_pi > 2.0 and t_pi > 2.0:
                    if r_req * tan_half > min(s_pi, t_pi):
                        r_use = max(0.5, min(r_cap, round(0.75 * min(s_pi, t_pi) / tan_half, 1)))
                    else:
                        r_use = min(r_req, r_cap)
                    t_arc = r_use * tan_half
                    l_lead = (
                        max(0.0, s_pi - t_arc)
                        if lead_tangent_m is None
                        else max(0.0, min(float(lead_tangent_m), max(0.0, max_setback_a - t_arc)))
                    )
                    l_trail = (
                        max(0.0, t_pi - t_arc)
                        if trail_tangent_m is None
                        else max(0.0, min(float(trail_tangent_m), max(0.0, max_setback_b - t_arc)))
                    )
                else:
                    r_use = min(r_req, max(0.5, r_cap * 0.75))
                    t_arc = r_use * tan_half
                    l_lead = (
                        min(5.0, max(0.0, max_setback_a - t_arc))
                        if lead_tangent_m is None
                        else max(0.0, min(float(lead_tangent_m), max(0.0, max_setback_a - t_arc)))
                    )
                    l_trail = (
                        min(5.0, max(0.0, max_setback_b - t_arc))
                        if trail_tangent_m is None
                        else max(0.0, min(float(trail_tangent_m), max(0.0, max_setback_b - t_arc)))
                    )
            else:
                r_use = max(0.5, min(r_req, r_cap))
                t_arc = r_use * tan_half
                l_lead = max(0.0, min(float(lead_tangent_m), max(0.0, max_setback_a - t_arc)))
                l_trail = max(0.0, min(float(trail_tangent_m), max(0.0, max_setback_b - t_arc)))

            turn_sign = 1.0 if cross_ab > 0.0 else -1.0
            if r_use < (max(0.5 * w_a, 0.5 * w_b) + 0.15):
                # Ensure end caps S_A and S_B clear the inner-kerb miter intersection so
                # parent corridor caps never cross each other even at zero user tangents.
                p_a_in0 = (
                    pi_pt[0] + turn_sign * ln_a[0] * (0.5 * w_a),
                    pi_pt[1] + turn_sign * ln_a[1] * (0.5 * w_a),
                )
                p_b_in0 = (
                    pi_pt[0] + turn_sign * ln_b[0] * (0.5 * w_b),
                    pi_pt[1] + turn_sign * ln_b[1] * (0.5 * w_b),
                )
                dx0 = p_b_in0[0] - p_a_in0[0]
                dy0 = p_b_in0[1] - p_a_in0[1]
                s0 = (dx0 * t_b[1] - dy0 * t_b[0]) / cross_ab
                t0 = (t_a[0] * dy0 - t_a[1] * dx0) / cross_ab
                min_lead = max(0.0, (-s0) + 0.15 - t_arc)
                min_trail = max(0.0, (-t0) + 0.15 - t_arc)
                l_lead = max(l_lead, min(min_lead, max(0.0, max_setback_a - t_arc)))
                l_trail = max(l_trail, min(min_trail, max(0.0, max_setback_b - t_arc)))

            pc_pt = (pi_pt[0] - t_arc * t_a[0], pi_pt[1] - t_arc * t_a[1])
            pt_pt = (pi_pt[0] + t_arc * t_b[0], pi_pt[1] + t_arc * t_b[1])
            s_a_pt = (pc_pt[0] - l_lead * t_a[0], pc_pt[1] - l_lead * t_a[1])
            s_b_pt = (pt_pt[0] + l_trail * t_b[0], pt_pt[1] + l_trail * t_b[1])

            ox = pc_pt[0] + turn_sign * r_use * ln_a[0]
            oy = pc_pt[1] + turn_sign * r_use * ln_a[1]
            ang0 = math.atan2(pc_pt[1] - oy, pc_pt[0] - ox)
            ang_mid = ang0 + 0.5 * turn_sign * theta
            bis_dir = (-math.cos(ang_mid), -math.sin(ang_mid))
            k_bis = (1.0 / max(1e-4, math.cos(0.5 * theta))) - 1.0

            return _build_from_arc_params(
                s_a_pt=s_a_pt,
                pc_pt=pc_pt,
                pt_pt=pt_pt,
                s_b_pt=s_b_pt,
                ox=ox,
                oy=oy,
                r_use=r_use,
                ang0=ang0,
                turn_sign=turn_sign,
                sweep_rad=theta,
                l_lead=l_lead,
                l_trail=l_trail,
                pi_pt=pi_pt,
                bis_dir=bis_dir,
                k_bis=k_bis,
                r_cap=r_cap,
                regime_name='circular_fillet',
            )

    # Case 2: Near-180 deg U-turn hairpin (parallel opposite-facing corridors)
    if dot_ab < 0.0:
        dx_ab = p_b[0] - p_a[0]
        dy_ab = p_b[1] - p_a[1]
        lat = dx_ab * ln_a[0] + dy_ab * ln_a[1]
        along = dx_ab * t_a[0] + dy_ab * t_a[1]
        if abs(lat) >= 1.0:
            turn_sign = 1.0 if lat > 0.0 else -1.0
            r_use = 0.5 * abs(lat)
            l_lead_def = max(0.0, along)
            l_trail_def = max(0.0, -along)
            l_lead = l_lead_def if lead_tangent_m is None else max(0.0, float(lead_tangent_m))
            l_trail = l_trail_def if trail_tangent_m is None else max(0.0, float(trail_tangent_m))
            base_along = max(0.0, along)
            pc_pt = (p_a[0] + base_along * t_a[0], p_a[1] + base_along * t_a[1])
            ox = pc_pt[0] + turn_sign * r_use * ln_a[0]
            oy = pc_pt[1] + turn_sign * r_use * ln_a[1]
            pt_pt = (ox + turn_sign * r_use * ln_a[0], oy + turn_sign * r_use * ln_a[1])
            s_a_pt = (pc_pt[0] - l_lead * t_a[0], pc_pt[1] - l_lead * t_a[1])
            s_b_pt = (pt_pt[0] + l_trail * t_b[0], pt_pt[1] + l_trail * t_b[1])
            ang0 = math.atan2(pc_pt[1] - oy, pc_pt[0] - ox)
            return _build_from_arc_params(
                s_a_pt=s_a_pt,
                pc_pt=pc_pt,
                pt_pt=pt_pt,
                s_b_pt=s_b_pt,
                ox=ox,
                oy=oy,
                r_use=r_use,
                ang0=ang0,
                turn_sign=turn_sign,
                sweep_rad=math.pi,
                l_lead=l_lead,
                l_trail=l_trail,
                pi_pt=(ox + r_use * t_a[0], oy + r_use * t_a[1]),
                bis_dir=(-t_a[0], -t_a[1]),
                k_bis=1.0,
                r_cap=r_use,
                regime_name='hairpin_u_turn',
            )

    # Case 3: Collinear / near-parallel fallback
    fb = solve_tapered_connector(
        pts_a=pts_a,
        width_a_m=w_a,
        end_a=end_a,
        pts_b=pts_b,
        width_b_m=w_b,
        end_b=end_b,
        sample_gap_a_m=sample_gap_a_m,
        sample_gap_b_m=sample_gap_b_m,
    )
    if not fb:
        return {}
    fb.update({
        'mode': 'corridor_bend',
        'junction_kind': 'corridor_bend',
        'regime': 'parallel_fallback',
        'fillet_radius_m': float(fillet_radius_m),
        'bend_segments': int(n_bend),
        'lead_tangent_m': 0.0,
        'trail_tangent_m': 0.0,
        'arc_length_m': 0.0,
        'lead_handle_pt': fb['handle_a_pt'],
        'trail_handle_pt': fb['handle_b_pt'],
        'radius_handle_pt': None,
        'seg_handle_pt': None,
        'bend_drag_frame': None,
        'adjusted_pts_a': list(pts_a),
        'adjusted_pts_b': list(pts_b),
        'host_clip_dist': 0.0,
        'branch_clip_dist': 0.0,
    })
    return fb



def _circulating_exit_tangent(
    ang: float,
    r_out: float,
    r_mid: float,
    target_dir: tuple,
    preferred_sense: int = 0,
) -> tuple:
    """
    Compute the smooth tangential exit direction at angle ang on the roundabout outer
    circle R_out for a lane merging with / departing from the circulating carriageway
    centreline at radius R_mid (NOT perpendicular/radial to the circle).

    A tangent to the circulating circle R_mid crosses R_out with direction:
        t_exit = cos_a * t_circ + sin_a * rad,   where cos_a = R_mid / R_out.
    preferred_sense: +1 forces CW tangent (Left/CCW arm), -1 forces CCW tangent
    (Right/CW arm), 0 picks whichever circle tangent aligns with target_dir.
    """
    rad = (math.cos(ang), math.sin(ang))
    t_cw = (math.sin(ang), -math.cos(ang))
    t_ccw = (-math.sin(ang), math.cos(ang))
    tx, ty = target_dir

    if preferred_sense > 0:
        t_circ = t_cw
    elif preferred_sense < 0:
        t_circ = t_ccw
    else:
        dot_cw = t_cw[0] * tx + t_cw[1] * ty
        dot_ccw = t_ccw[0] * tx + t_ccw[1] * ty
        t_circ = t_cw if dot_cw >= dot_ccw else t_ccw

    cos_a = max(0.58, min(0.90, float(r_mid) / max(1.0, float(r_out))))
    sin_a = math.sqrt(max(0.01, 1.0 - cos_a * cos_a))
    t_tan = (cos_a * t_circ[0] + sin_a * rad[0], cos_a * t_circ[1] + sin_a * rad[1])

    if preferred_sense == 0:
        # Smoothly blend from tangential exit to direct chord only when dead-center radial
        tan_align = max(0.0, t_circ[0] * tx + t_circ[1] * ty)
        w = min(1.0, tan_align / 0.22)
        t_pref = (0.82 * t_tan[0] + 0.18 * tx, 0.82 * t_tan[1] + 0.18 * ty)
        rx = w * t_pref[0] + (1.0 - w) * tx
        ry = w * t_pref[1] + (1.0 - w) * ty
    else:
        align_t = t_tan[0] * tx + t_tan[1] * ty
        if align_t >= 0.45:
            w = 0.84
        else:
            w = max(0.40, 0.45 + align_t)
        rx = w * t_tan[0] + (1.0 - w) * tx
        ry = w * t_tan[1] + (1.0 - w) * ty

    rl = max(1e-6, math.hypot(rx, ry))
    ux, uy = rx / rl, ry / rl
    # Never dive back inside R_out: guarantee positive outward radial component
    r_dot = ux * rad[0] + uy * rad[1]
    if r_dot < 0.12:
        push = 0.14 - r_dot
        ux += rad[0] * push
        uy += rad[1] * push
        ul = max(1e-6, math.hypot(ux, uy))
        ux, uy = ux / ul, uy / ul
    return (ux, uy)


def solve_roundabout_single_slip(
    cx: float,
    cy: float,
    outer_radius_m: float,
    branch_pts: list,
    branch_width_m: float,
    branch_end: str = 'start',
    landing_angle_rad: float = None,
    fillet_left_m: float = 8.0,
    fillet_right_m: float = 8.0,
    branch_sample_gap_m: float = 12.0,
    slip_width_m: float = None,
    inner_radius_m: float = None,
) -> dict:
    """
    Build an alignment-driven Single Roundabout-Slip junction joining an existing Roundabout
    and Branch Corridor with:
      - Tangential circulating-carriageway merge alignment (NOT perpendicular/radial)
      - User-editable approach/exit slip_width_m at the roundabout rim (smoothly flaring to
        branch_width_m flush at the branch corridor end)
      - Obliquity-corrected mouth width on R_out and notch-free C1 outer kerb fillets
      - Half-interval LHS/Centre/RHS alignment sampling & exact circular base arc hugging R_out.
    """
    if len(branch_pts) < 2:
        return {}
    r_out = max(4.0, float(outer_radius_m))
    r_in = max(1.5, min(r_out - 2.0, float(inner_radius_m))) if (inner_radius_m is not None and float(inner_radius_m) > 0.5) else r_out * 0.56
    r_mid = 0.5 * (r_in + r_out)

    bw = max(1.0, float(branch_width_m))
    half_b = max(0.5, min(r_out * 0.85, bw * 0.5))
    w_slip = max(1.5, min(r_out * 1.4, float(slip_width_m))) if (slip_width_m is not None and float(slip_width_m) > 0.5) else bw
    half_slip = w_slip * 0.5

    rl = max(0.5, min(r_out * 1.6, float(fillet_left_m)))
    rr = max(0.5, min(r_out * 1.6, float(fillet_right_m)))
    step_m = max(0.5, 0.5 * max(1.0, float(branch_sample_gap_m)))

    raw_end_pt = branch_pts[0] if branch_end == 'start' else branch_pts[-1]
    raw_end_dist = math.hypot(raw_end_pt[0] - cx, raw_end_pt[1] - cy)
    if raw_end_dist >= r_out + 1.5:
        min_clear = 1.5
    else:
        min_clear = max(4.0, max(rl, rr) * 0.72)
    clip_d, p_branch, b_out = _compute_branch_seam_for_roundabout(
        cx, cy, r_out, branch_pts, branch_end, min_clear
    )
    btx, bty = b_out
    b_left_n = (-bty, btx)
    b_right_n = (bty, -btx)
    p_branch_l = (p_branch[0] + b_left_n[0] * half_b, p_branch[1] + b_left_n[1] * half_b)
    p_branch_r = (p_branch[0] + b_right_n[0] * half_b, p_branch[1] + b_right_n[1] * half_b)

    if landing_angle_rad is None:
        ang = math.atan2(p_branch[1] - cy, p_branch[0] - cx)
    else:
        ang = float(landing_angle_rad)

    rad_x, rad_y = math.cos(ang), math.sin(ang)
    p_land = (cx + r_out * rad_x, cy + r_out * rad_y)

    vx, vy = p_branch[0] - p_land[0], p_branch[1] - p_land[1]
    chord_l = max(1.0, math.hypot(vx, vy))
    cx_u, cy_u = vx / chord_l, vy / chord_l
    t0 = _circulating_exit_tangent(ang, r_out, r_mid, (cx_u, cy_u), preferred_sense=0)

    h_len = max(1.2, chord_l * 0.36)
    c0 = p_land
    c1 = (p_land[0] + t0[0] * h_len, p_land[1] + t0[1] * h_len)
    c2 = (p_branch[0] - btx * h_len, p_branch[1] - bty * h_len)
    c3 = p_branch
    center_pts, _ctans, u_params = _sample_cubic_bezier_by_spacing(c0, c1, c2, c3, step_m=step_m, min_segs=4)

    # Outer rim contact angles: obliquity-corrected so true perpendicular width == w_slip
    sin_ob = max(0.50, abs(t0[0] * rad_x + t0[1] * rad_y))
    da_half = min(math.pi * 0.28, (half_slip / sin_ob) / r_out)
    da_l = min(math.pi * 0.34, rl / r_out)
    da_r = min(math.pi * 0.34, rr / r_out)
    ang_left = ang + da_half + da_l
    ang_right = ang - da_half - da_r

    h_l = (cx + r_out * math.cos(ang_left), cy + r_out * math.sin(ang_left))
    h_r = (cx + r_out * math.cos(ang_right), cy + r_out * math.sin(ang_right))
    # Circle tangents pointing TOWARD the mouth
    tan_l = (math.sin(ang_left), -math.cos(ang_left))
    tan_r = (-math.sin(ang_right), math.cos(ang_right))

    def _side_curve(h_pt, ang_h, tan_d, b_pt, r_side):
        evx, evy = b_pt[0] - h_pt[0], b_pt[1] - h_pt[1]
        span_d = max(1.0, math.hypot(evx, evy))
        evu = (evx / span_d, evy / span_d)
        rad_h = (math.cos(ang_h), math.sin(ang_h))
        dot_t = tan_d[0] * evu[0] + tan_d[1] * evu[1]
        if dot_t >= 0.30:
            tan_eff = tan_d
            hit = _line_intersection_2d(h_pt, tan_eff, b_pt, (-btx, -bty))
            if hit is not None and 0.1 < hit[2] < span_d * 1.35 and 0.1 < hit[3] < span_d * 1.35:
                corner = (hit[0], hit[1])
                q1 = (h_pt[0] + 0.56 * (corner[0] - h_pt[0]), h_pt[1] + 0.56 * (corner[1] - h_pt[1]))
                q2 = (b_pt[0] + 0.56 * (corner[0] - b_pt[0]), b_pt[1] + 0.56 * (corner[1] - b_pt[1]))
                return _sample_cubic_bezier_at_u(h_pt, q1, q2, b_pt, u_params)
            k_h = max(0.8, min(span_d * 0.42, r_side * 0.65))
        else:
            # Skewed far side: smoothly aim out toward branch without any vertical notch
            tx_e = 0.32 * tan_d[0] + 0.68 * evu[0]
            ty_e = 0.32 * tan_d[1] + 0.68 * evu[1]
            tl_e = max(1e-6, math.hypot(tx_e, ty_e))
            tx_e, ty_e = tx_e / tl_e, ty_e / tl_e
            r_d = tx_e * rad_h[0] + ty_e * rad_h[1]
            if r_d < 0.08:
                push = 0.10 - r_d
                tx_e += rad_h[0] * push
                ty_e += rad_h[1] * push
                tl_e = max(1e-6, math.hypot(tx_e, ty_e))
                tx_e, ty_e = tx_e / tl_e, ty_e / tl_e
            tan_eff = (tx_e, ty_e)
            k_h = max(0.8, min(span_d * 0.30, r_side * 0.48))
        k_b = max(0.8, min(span_d * 0.42, span_d * 0.35))
        q1 = (h_pt[0] + tan_eff[0] * k_h, h_pt[1] + tan_eff[1] * k_h)
        q2 = (b_pt[0] - btx * k_b, b_pt[1] - bty * k_b)
        return _sample_cubic_bezier_at_u(h_pt, q1, q2, b_pt, u_params)

    lhs_pts = _side_curve(h_l, ang_left, tan_l, p_branch_l, rl)
    rhs_pts = _side_curve(h_r, ang_right, tan_r, p_branch_r, rr)

    base_arc = _sample_circle_arc_pts(cx, cy, r_out, ang_right, ang_left, step_m=step_m)
    poly_ring = list(base_arc) + list(lhs_pts[1:]) + list(reversed(rhs_pts))
    if poly_ring and poly_ring[0] != poly_ring[-1]:
        poly_ring.append(poly_ring[0])

    fl_h = polyline_point_and_tangent_at_station(lhs_pts, polyline_length(lhs_pts) * 0.5)[:2] if len(lhs_pts) >= 2 else h_l
    fr_h = polyline_point_and_tangent_at_station(rhs_pts, polyline_length(rhs_pts) * 0.5)[:2] if len(rhs_pts) >= 2 else h_r
    ang_w_h = ang + da_half
    wl_h = (cx + r_out * math.cos(ang_w_h), cy + r_out * math.sin(ang_w_h))
    return {
        'mode': 'roundabout_slip',
        'junction_kind': 'roundabout_slip',
        'polygon_ring': poly_ring,
        'holes': [],
        'center_pts': center_pts,
        'lhs_pts': lhs_pts,
        'rhs_pts': rhs_pts,
        'u_params': u_params,
        'sample_step_m': step_m,
        'landing_angle_rad': ang,
        'landing_pt': p_land,
        'ang_left': _norm_ang_2pi(ang_left),
        'ang_right': _norm_ang_2pi(ang_right),
        'ang_center': _norm_ang_2pi(ang),
        'open_mouths': [(_norm_ang_2pi(ang_right), _norm_ang_2pi(ang_left))],
        'base_circle_arc': base_arc,
        'branch_clip_dist': clip_d,
        'branch_end': branch_end,
        'branch_seam_pt': p_branch,
        'branch_width_m': bw,
        'slip_width_m': w_slip,
        'fillet_left_m': rl,
        'fillet_right_m': rr,
        'fillet_left_handle_pt': fl_h,
        'fillet_right_handle_pt': fr_h,
        'width_left_handle_pt': wl_h,
        'handle_pts': [p_land],
    }


def solve_roundabout_dual_slip(
    cx: float,
    cy: float,
    outer_radius_m: float,
    branch_pts: list,
    branch_width_m: float,
    branch_end: str = 'start',
    slip_width_m: float = 5.0,
    landing_angle_left_rad: float = None,
    landing_angle_right_rad: float = None,
    fillet_left_m: float = 8.0,
    fillet_right_m: float = 8.0,
    branch_sample_gap_m: float = 12.0,
    slip_width_right_m: float = None,
    inner_radius_m: float = None,
) -> dict:
    """
    Dedicated Dual Roundabout-Slip solver:
      - Anchors at the Branch Corridor end, aligning Left Slip's OUTSIDE edge flush to
        Branch LHS outer edge and Right Slip's OUTSIDE edge flush to Branch RHS outer edge.
      - Supports TWO independent slip widths: slip_width_m (Left/Green handle arm) and
        slip_width_right_m (Right/Pink handle arm; defaults to slip_width_m).
      - Both arms merge/depart TANGENTIALLY into the roundabout's circulating carriageway
        (R_mid = (R_in + R_out)/2) with obliquity-corrected rim mouths so true lane width
        is preserved up to the roundabout kerb.
      - Controlled by TWO independent draggable landing handles on the roundabout outer rim:
          * landing_angle_left_rad  -> Left Slip outside roundabout edge landing point
          * landing_angle_right_rad -> Right Slip outside roundabout edge landing point
      - Intersects and trims overlapping inner edges near the branch middle, cleanly
        incorporating any overlap into the splitter-island nose (polygon hole + retained
        DTM/DSM terrain island).
    """
    if len(branch_pts) < 2:
        return {}
    r_out = max(4.0, float(outer_radius_m))
    r_in = max(1.5, min(r_out - 2.0, float(inner_radius_m))) if (inner_radius_m is not None and float(inner_radius_m) > 0.5) else r_out * 0.56
    r_mid = 0.5 * (r_in + r_out)

    bw = max(1.0, float(branch_width_m))
    half_b = bw * 0.5
    sw_l = max(1.5, min(r_out * 0.95, float(slip_width_m)))
    sw_r = max(1.5, min(r_out * 0.95, float(slip_width_right_m))) if (slip_width_right_m is not None and float(slip_width_right_m) > 0.5) else sw_l
    rl = max(0.5, min(r_out * 4.0, float(fillet_left_m)))
    rr = max(0.5, min(r_out * 4.0, float(fillet_right_m)))
    step_m = max(0.5, 0.5 * max(1.0, float(branch_sample_gap_m)))

    # Keep the dual-slip seam anchored directly at the parent branch corridor's endpoint
    # whenever that endpoint is already outside R_out + 1.5 m (so dragging the orange
    # branch-end handle or tuning fillet radii never causes the branch seam to jump).
    # Only auto-clip if the raw branch endpoint sits inside/overlapping the roundabout rim.
    raw_end_pt = branch_pts[0] if branch_end == 'start' else branch_pts[-1]
    raw_end_dist = math.hypot(raw_end_pt[0] - cx, raw_end_pt[1] - cy)
    if raw_end_dist >= r_out + 1.5:
        min_clear = 1.5
    else:
        min_clear = max(5.0, max(sw_l, sw_r) * 0.95)
    clip_d, p_branch, b_out = _compute_branch_seam_for_roundabout(
        cx, cy, r_out, branch_pts, branch_end, min_clear
    )
    btx, bty = b_out
    b_left_n = (-bty, btx)
    b_right_n = (bty, -btx)

    # Branch end outer corners (each slip's outside edge aligns flush here!)
    b_out_l = (p_branch[0] + b_left_n[0] * half_b, p_branch[1] + b_left_n[1] * half_b)
    b_out_r = (p_branch[0] + b_right_n[0] * half_b, p_branch[1] + b_right_n[1] * half_b)

    # Left slip starts at B_out_L (outside) -> B_in_L (sw_l inward toward/across centreline)
    b_ctr_l = (b_out_l[0] - b_left_n[0] * (sw_l * 0.5), b_out_l[1] - b_left_n[1] * (sw_l * 0.5))
    b_in_l = (b_out_l[0] - b_left_n[0] * sw_l, b_out_l[1] - b_left_n[1] * sw_l)

    # Right slip starts at B_out_R (outside) -> B_in_R (sw_r inward toward/across centreline)
    b_ctr_r = (b_out_r[0] - b_right_n[0] * (sw_r * 0.5), b_out_r[1] - b_right_n[1] * (sw_r * 0.5))
    b_in_r = (b_out_r[0] - b_right_n[0] * sw_r, b_out_r[1] - b_right_n[1] * sw_r)

    ang_mid = math.atan2(p_branch[1] - cy, p_branch[0] - cx)
    # Obliquity factor where circulating tangent crosses R_out: keeps true perpendicular slip width
    cos_ob = max(0.58, min(0.90, r_mid / r_out))
    sin_ob = math.sqrt(max(0.25, 1.0 - cos_ob * cos_ob))
    da_sw_l = min(math.pi * 0.30, (sw_l / sin_ob) / r_out)
    da_sw_r = min(math.pi * 0.30, (sw_r / sin_ob) / r_out)

    default_splay = min(math.pi * 0.38, max(0.30, max(da_sw_l, da_sw_r) + 0.18))
    if landing_angle_left_rad is None:
        ang_l_out = ang_mid + default_splay
    else:
        ang_l_out = float(landing_angle_left_rad)
    if landing_angle_right_rad is None:
        ang_r_out = ang_mid - default_splay
    else:
        ang_r_out = float(landing_angle_right_rad)

    # Ensure unwrapped ordering: ang_l_out is CCW (+) from ang_mid, ang_r_out is CW (-) from ang_mid
    dl_mid = _signed_angle_diff(ang_l_out, ang_mid)
    dr_mid = _signed_angle_diff(ang_r_out, ang_mid)
    if dl_mid < dr_mid + 0.08:
        mid_avg = 0.5 * (dl_mid + dr_mid)
        dl_mid = max(dl_mid, mid_avg + 0.08)
        dr_mid = min(dr_mid, mid_avg - 0.08)
    ang_l_out = ang_mid + dl_mid
    ang_r_out = ang_mid + dr_mid

    # BOTH Green (Left) and Pink (Right) drag handles sit STRICTLY on their outside road kerb
    # rim contact points — zero flare offset away from either handle!
    ang_l_kerb = ang_l_out
    ang_l_ctr = ang_l_out - 0.5 * da_sw_l
    ang_l_in = ang_l_out - da_sw_l

    ang_r_kerb = ang_r_out
    ang_r_ctr = ang_r_out + 0.5 * da_sw_r
    ang_r_in = ang_r_out + da_sw_r

    handle_l_pt = (cx + r_out * math.cos(ang_l_out), cy + r_out * math.sin(ang_l_out))
    handle_r_pt = (cx + r_out * math.cos(ang_r_out), cy + r_out * math.sin(ang_r_out))

    h_l_kerb = handle_l_pt
    h_l_ctr = (cx + r_out * math.cos(ang_l_ctr), cy + r_out * math.sin(ang_l_ctr))
    h_l_in = (cx + r_out * math.cos(ang_l_in), cy + r_out * math.sin(ang_l_in))

    h_r_kerb = handle_r_pt
    h_r_ctr = (cx + r_out * math.cos(ang_r_ctr), cy + r_out * math.sin(ang_r_ctr))
    h_r_in = (cx + r_out * math.cos(ang_r_in), cy + r_out * math.sin(ang_r_in))

    def _dedup_and_param(raw_pts: list, max_seg_len: float):
        """
        Subdivide any long straight runs > max_seg_len while preserving all tight curved
        arc vertices verbatim, and return (pts, u_params) normalized by cumulative arc length.
        """
        if len(raw_pts) < 2:
            return list(raw_pts), [0.0, 1.0][:len(raw_pts)]
        clean = [raw_pts[0]]
        for pt in raw_pts[1:]:
            if math.hypot(pt[0] - clean[-1][0], pt[1] - clean[-1][1]) > 1e-4:
                clean.append(pt)
        if len(clean) < 2:
            return [raw_pts[0], raw_pts[-1]], [0.0, 1.0]

        sub = [clean[0]]
        lim = max(0.5, float(max_seg_len))
        for i in range(len(clean) - 1):
            p0, p1 = clean[i], clean[i + 1]
            d = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            if d > lim * 1.15:
                n_div = max(2, int(math.ceil(d / lim)))
                for k in range(1, n_div + 1):
                    t = float(k) / float(n_div)
                    sub.append((p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1])))
            else:
                sub.append(p1)

        cum = [0.0]
        for i in range(1, len(sub)):
            cum.append(cum[-1] + math.hypot(sub[i][0] - sub[i - 1][0], sub[i][1] - sub[i - 1][1]))
        total = max(1e-6, cum[-1])
        u_vals = [c / total for c in cum]
        u_vals[0] = 0.0
        u_vals[-1] = 1.0
        return sub, u_vals

    def _build_convex_outer(p0, p3, ang_p0: float, is_left: bool, r_fillet: float):
        """
        Smooth single-curvature (convex), overshoot-free cubic Bezier from p0 (exact
        Green/Pink drag handle on R_out) to p3 (branch outer corner), with smooth
        monotonic fillet responsiveness and exact drag-frame metadata for live
        Fillet handle dragging.
        """
        tan_p0 = (math.sin(ang_p0), -math.cos(ang_p0)) if is_left else (-math.sin(ang_p0), math.cos(ang_p0))
        rad_p0 = (math.cos(ang_p0), math.sin(ang_p0))
        ovx, ovy = p3[0] - p0[0], p3[1] - p0[1]
        span = max(1.0, math.hypot(ovx, ovy))
        vu = (ovx / span, ovy / span)

        dot_ev = max(-1.0, min(1.0, btx * vu[0] + bty * vu[1]))
        ax = 2.0 * dot_ev * vu[0] - btx
        ay = 2.0 * dot_ev * vu[1] - bty
        al = max(1e-6, math.hypot(ax, ay))
        t_arc = (ax / al, ay / al)

        ang_arc = math.atan2(vu[0] * t_arc[1] - vu[1] * t_arc[0], vu[0] * t_arc[0] + vu[1] * t_arc[1])
        ang_tan = math.atan2(vu[0] * tan_p0[1] - vu[1] * tan_p0[0], vu[0] * tan_p0[0] + vu[1] * tan_p0[1])

        max_dev = math.radians(68.0)
        if abs(ang_arc) < math.radians(2.5):
            cap = math.radians(10.0)
            ang_eff = max(-cap, min(cap, ang_tan * 0.40))
        elif ang_arc > 0.0:
            if 0.0 < ang_tan <= min(max_dev, ang_arc * 1.45):
                ang_eff = ang_tan
            else:
                lo = min(max_dev, ang_arc * 0.60)
                hi = min(max_dev, ang_arc * 1.15)
                ang_eff = max(lo, min(hi, ang_tan))
        else:
            if max(-max_dev, ang_arc * 1.45) <= ang_tan < 0.0:
                ang_eff = ang_tan
            else:
                hi = max(-max_dev, ang_arc * 0.60)
                lo = max(-max_dev, ang_arc * 1.15)
                ang_eff = max(lo, min(hi, ang_tan))

        ca, sa = math.cos(ang_eff), math.sin(ang_eff)
        tx = vu[0] * ca - vu[1] * sa
        ty = vu[0] * sa + vu[1] * ca

        r_dot = tx * rad_p0[0] + ty * rad_p0[1]
        if r_dot < 0.0:
            tx -= rad_p0[0] * r_dot
            ty -= rad_p0[1] * r_dot
            tl = max(1e-6, math.hypot(tx, ty))
            tx, ty = tx / tl, ty / tl

        t_eff = (tx, ty)
        k_scale = max(12.0, span * 0.55) * 0.65
        w = max(0.16, min(0.92, 0.14 + 0.80 / (1.0 + max(0.5, float(r_fillet)) / k_scale)))
        chord_mid = (0.5 * (p0[0] + p3[0]), 0.5 * (p0[1] + p3[1]))

        hit = _line_intersection_2d(p0, t_eff, p3, (-btx, -bty))
        if hit is not None and (0.04 * span) < hit[2] < (1.60 * span) and (0.04 * span) < hit[3] < (1.60 * span):
            co = (hit[0], hit[1])
            q1 = (p0[0] + w * (co[0] - p0[0]), p0[1] + w * (co[1] - p0[1]))
            q2 = (p3[0] + w * (co[0] - p3[0]), p3[1] + w * (co[1] - p3[1]))
            return q1, q2, (chord_mid, co, k_scale)

        v1x, v1y = t_eff[0] * (span * 0.62), t_eff[1] * (span * 0.62)
        v2x, v2y = -btx * (span * 0.56), -bty * (span * 0.56)
        q1 = (p0[0] + w * v1x, p0[1] + w * v1y)
        q2 = (p3[0] + w * v2x, p3[1] + w * v2y)
        co_virt = (chord_mid[0] + 0.5 * (v1x + v2x), chord_mid[1] + 0.5 * (v1y + v2y))
        return q1, q2, (chord_mid, co_virt, k_scale)

    def _clip_offset_curve_to_rim(raw_pts, target_step: float):
        """
        Clip (or extend backward) a parallel-offset slip curve so its first point lies
        cleanly on the roundabout outer circle R_out, preserving smooth curvature.
        """
        if len(raw_pts) < 2:
            return list(raw_pts), [0.0, 1.0][:len(raw_pts)]

        def _seg_circle_cross(a, b):
            ax, ay = a[0] - cx, a[1] - cy
            dx, dy = b[0] - a[0], b[1] - a[1]
            qa = dx * dx + dy * dy
            if qa < 1e-12:
                return None
            qb = 2.0 * (ax * dx + ay * dy)
            qc = ax * ax + ay * ay - r_out * r_out
            disc = qb * qb - 4.0 * qa * qc
            if disc < 0.0:
                return None
            sd = math.sqrt(disc)
            roots = [(-qb - sd) / (2.0 * qa), (-qb + sd) / (2.0 * qa)]
            valid = [t for t in roots if -1e-6 <= t <= 1.0 + 1e-6]
            if not valid:
                return None
            t_hit = max(0.0, min(1.0, max(valid)))
            return (a[0] + dx * t_hit, a[1] + dy * t_hit)

        r0 = math.hypot(raw_pts[0][0] - cx, raw_pts[0][1] - cy)
        clipped = list(raw_pts)
        if r0 < r_out - 0.02:
            exit_idx = -1
            exit_pt = None
            for i in range(len(raw_pts) - 1):
                ra = math.hypot(raw_pts[i][0] - cx, raw_pts[i][1] - cy)
                rb = math.hypot(raw_pts[i + 1][0] - cx, raw_pts[i + 1][1] - cy)
                if ra <= r_out + 1e-4 and rb >= r_out - 1e-4:
                    hit_pt = _seg_circle_cross(raw_pts[i], raw_pts[i + 1])
                    if hit_pt is not None:
                        exit_idx = i
                        exit_pt = hit_pt
            if exit_pt is not None and exit_idx >= 0:
                tail = [pt for pt in raw_pts[exit_idx + 1:] if math.hypot(pt[0] - exit_pt[0], pt[1] - exit_pt[1]) > 0.03]
                clipped = [exit_pt] + tail
            else:
                ang0 = math.atan2(raw_pts[0][1] - cy, raw_pts[0][0] - cx)
                clipped[0] = (cx + r_out * math.cos(ang0), cy + r_out * math.sin(ang0))
        elif r0 > r_out + 0.05:
            dx = raw_pts[1][0] - raw_pts[0][0]
            dy = raw_pts[1][1] - raw_pts[0][1]
            dl = max(1e-6, math.hypot(dx, dy))
            bx, by = -dx / dl, -dy / dl
            ax, ay = raw_pts[0][0] - cx, raw_pts[0][1] - cy
            qb = 2.0 * (ax * bx + ay * by)
            qc = ax * ax + ay * ay - r_out * r_out
            disc = qb * qb - 4.0 * qc
            ext_pt = None
            if disc >= 0.0:
                sd = math.sqrt(disc)
                pos_t = [t for t in ((-qb - sd) * 0.5, (-qb + sd) * 0.5) if 0.0 < t < r_out * 1.5]
                if pos_t:
                    t_min = min(pos_t)
                    ext_pt = (raw_pts[0][0] + bx * t_min, raw_pts[0][1] + by * t_min)
            if ext_pt is None:
                ang0 = math.atan2(raw_pts[0][1] - cy, raw_pts[0][0] - cx)
                ext_pt = (cx + r_out * math.cos(ang0), cy + r_out * math.sin(ang0))
            if math.hypot(ext_pt[0] - raw_pts[0][0], ext_pt[1] - raw_pts[0][1]) > 0.03:
                clipped = [ext_pt] + clipped
        else:
            ang0 = math.atan2(raw_pts[0][1] - cy, raw_pts[0][0] - cx)
            clipped[0] = (cx + r_out * math.cos(ang0), cy + r_out * math.sin(ang0))

        tot_l = polyline_length(clipped)
        n_seg = max(12, min(48, int(math.ceil(tot_l / max(0.5, target_step)))))
        out = []
        u_vals = []
        for k in range(n_seg + 1):
            frac = float(k) / float(n_seg)
            px, py, _tx, _ty = polyline_point_and_tangent_at_station(clipped, tot_l * frac)
            out.append((px, py))
            u_vals.append(frac)
        out[0] = clipped[0]
        out[-1] = clipped[-1]
        return out, u_vals

    def _build_slip_curves(handle_pt, ang_out, b_out_pt, is_left: bool, r_fillet: float, sw: float):
        """
        Build strictly smooth, constant-width slip curves anchored strictly to handle_pt -> b_out_pt
        using the smooth single-curvature cubic Bezier outer curve and exact perpendicular
        parallel-offset centreline & inner kerb curves clipped cleanly onto R_out.
        """
        span_o = max(1.0, math.hypot(b_out_pt[0] - handle_pt[0], b_out_pt[1] - handle_pt[1]))
        curve_step = min(step_m, max(1.0, span_o / 12.0))

        oq1, oq2, drag_frame = _build_convex_outer(handle_pt, b_out_pt, ang_out, is_left, r_fillet)
        out_pts, _otans, u_out = _sample_cubic_bezier_by_spacing(
            handle_pt, oq1, oq2, b_out_pt, step_m=curve_step, min_segs=16
        )
        fillet_handle_pt = _sample_cubic_bezier_at_u(handle_pt, oq1, oq2, b_out_pt, [0.5])[0]

        n_dense = 56
        u_dense = [float(i) / float(n_dense) for i in range(n_dense + 1)]
        nom_pts = _sample_cubic_bezier_at_u(handle_pt, oq1, oq2, b_out_pt, u_dense)
        in_raw_dense = []
        ctr_raw_dense = []
        for i in range(len(nom_pts)):
            if i == 0:
                tx = nom_pts[1][0] - nom_pts[0][0]
                ty = nom_pts[1][1] - nom_pts[0][1]
            elif i == len(nom_pts) - 1:
                tx, ty = btx, bty
            else:
                tx = nom_pts[i + 1][0] - nom_pts[i - 1][0]
                ty = nom_pts[i + 1][1] - nom_pts[i - 1][1]
            tl = max(1e-6, math.hypot(tx, ty))
            tx, ty = tx / tl, ty / tl
            inx, iny = (ty, -tx) if is_left else (-ty, tx)
            px, py = nom_pts[i]
            in_raw_dense.append((px + inx * sw, py + iny * sw))
            ctr_raw_dense.append((px + inx * (sw * 0.5), py + iny * (sw * 0.5)))

        in_pts, u_in = _clip_offset_curve_to_rim(in_raw_dense, curve_step)
        ctr_pts, u_ctr = _clip_offset_curve_to_rim(ctr_raw_dense, curve_step)
        ang_in_actual = math.atan2(in_pts[0][1] - cy, in_pts[0][0] - cx)
        return out_pts, u_out, ctr_pts, u_ctr, in_pts, u_in, ang_in_actual, fillet_handle_pt, drag_frame

    l_out_pts, u_l, l_ctr_pts, u_l_ctr, l_in_raw, u_l_in, ang_l_in_raw, fillet_l_h, fillet_l_frame = _build_slip_curves(
        handle_l_pt, ang_l_out, b_out_l, True, rl, sw_l
    )
    r_out_pts, u_r, r_ctr_pts, u_r_ctr, r_in_raw, u_r_in, ang_r_in_raw, fillet_r_h, fillet_r_frame = _build_slip_curves(
        handle_r_pt, ang_r_out, b_out_r, False, rr, sw_r
    )

    # Unwrap actual inner-kerb contact angles relative to ang_mid so island_arc & open_mouths match exactly
    ang_l_in = ang_mid + _signed_angle_diff(ang_l_in_raw, ang_mid)
    ang_r_in = ang_mid + _signed_angle_diff(ang_r_in_raw, ang_mid)
    ang_l_in = min(ang_l_kerb - 0.02, ang_l_in)
    ang_r_in = max(ang_r_kerb + 0.02, ang_r_in)

    # Check if a central splitter island opens between ang_r_in and ang_l_in on the roundabout rim
    has_island = (ang_l_in - ang_r_in) > max(0.06, 1.4 / r_out)
    island_ring = []
    l_in_trimmed = []
    l_in_u = []
    r_in_trimmed = []
    r_in_u = []
    island_arc = []
    nose_pt = None
    u_nose_l = 1.0
    u_nose_r = 1.0

    if has_island:
        hit = _find_first_polyline_intersection(l_in_raw, r_in_raw)
        if hit is not None:
            ix, iy, seg_l, ua_l, seg_r, ub_r = hit
            nose_pt = (ix, iy)
            u_nose_l = u_l_in[seg_l] + ua_l * (u_l_in[seg_l + 1] - u_l_in[seg_l])
            u_nose_r = u_r_in[seg_r] + ub_r * (u_r_in[seg_r + 1] - u_r_in[seg_r])
            l_in_trimmed = list(l_in_raw[:seg_l + 1]) + [nose_pt]
            l_in_u = list(u_l_in[:seg_l + 1]) + [u_nose_l]
            r_in_trimmed = list(r_in_raw[:seg_r + 1]) + [nose_pt]
            r_in_u = list(u_r_in[:seg_r + 1]) + [u_nose_r]
        else:
            # Slips don't cross before branch end: close nose cleanly at weighted branch midpoint
            w_sum = max(1e-6, sw_l + sw_r)
            frac_l = min(0.85, max(0.15, sw_l / w_sum))
            nose_pt = (
                b_out_l[0] + (b_out_r[0] - b_out_l[0]) * frac_l,
                b_out_l[1] + (b_out_r[1] - b_out_l[1]) * frac_l,
            )
            u_nose_l = 1.0
            u_nose_r = 1.0
            l_in_trimmed = list(l_in_raw) + ([nose_pt] if math.hypot(l_in_raw[-1][0] - nose_pt[0], l_in_raw[-1][1] - nose_pt[1]) > 0.25 else [])
            l_in_u = list(u_l_in) + ([1.0] if len(l_in_trimmed) > len(u_l_in) else [])
            r_in_trimmed = list(r_in_raw) + ([nose_pt] if math.hypot(r_in_raw[-1][0] - nose_pt[0], r_in_raw[-1][1] - nose_pt[1]) > 0.25 else [])
            r_in_u = list(u_r_in) + ([1.0] if len(r_in_trimmed) > len(u_r_in) else [])

        # Closed splitter-island kerb ring: nose -> reversed(l_in) -> arc(ang_l_in .. ang_r_in) -> r_in -> nose
        island_arc = _sample_circle_arc_pts(cx, cy, r_out, ang_l_in, ang_r_in, step_m=step_m)
        island_ring = list(reversed(l_in_trimmed)) + list(island_arc[1:]) + list(r_in_trimmed[1:])
        if island_ring and island_ring[0] != island_ring[-1]:
            island_ring.append(island_ring[0])
        if len(island_ring) < 4:
            has_island = False
            island_ring = []

    # Outer polygon perimeter hugging R_out from ang_r_kerb -> ang_l_kerb
    base_arc = _sample_circle_arc_pts(cx, cy, r_out, ang_r_kerb, ang_l_kerb, step_m=step_m)
    poly_ring = list(base_arc) + list(l_out_pts[1:]) + list(reversed(r_out_pts))
    if poly_ring and poly_ring[0] != poly_ring[-1]:
        poly_ring.append(poly_ring[0])

    # Roundabout outer ring openings (2 mouths when splitter island exists, 1 combined mouth otherwise)
    if has_island:
        open_mouths = [
            (_norm_ang_2pi(ang_r_kerb), _norm_ang_2pi(ang_r_in)),
            (_norm_ang_2pi(ang_l_in), _norm_ang_2pi(ang_l_kerb)),
        ]
    else:
        open_mouths = [(_norm_ang_2pi(ang_r_kerb), _norm_ang_2pi(ang_l_kerb))]

    # Trim slip centrelines so they don't overlap messily past the nose (keep clean Y-merge to p_branch)
    l_ctr_clean = [pt for pt, u in zip(l_ctr_pts, u_l_ctr) if u <= min(0.99, u_nose_l + 0.02)]
    l_ctr_u = [u for u in u_l_ctr if u <= min(0.99, u_nose_l + 0.02)]
    r_ctr_clean = [pt for pt, u in zip(r_ctr_pts, u_r_ctr) if u <= min(0.99, u_nose_r + 0.02)]
    r_ctr_u = [u for u in u_r_ctr if u <= min(0.99, u_nose_r + 0.02)]
    if nose_pt is not None and has_island:
        # Merge throat alignment from nose_pt -> p_branch
        throat_dist = math.hypot(p_branch[0] - nose_pt[0], p_branch[1] - nose_pt[1])
        n_th = max(1, int(math.ceil(throat_dist / step_m)))
        throat_pts = [
            (nose_pt[0] + (p_branch[0] - nose_pt[0]) * (float(k) / float(n_th)),
             nose_pt[1] + (p_branch[1] - nose_pt[1]) * (float(k) / float(n_th)))
            for k in range(n_th + 1)
        ]
        u_nose_avg = 0.5 * (u_nose_l + u_nose_r)
        throat_u = [u_nose_avg + (1.0 - u_nose_avg) * (float(k) / float(n_th)) for k in range(n_th + 1)]
    else:
        throat_pts = []
        throat_u = []

    ang_l_ctr_actual = math.atan2(l_ctr_pts[0][1] - cy, l_ctr_pts[0][0] - cx) if l_ctr_pts else ang_l_ctr
    ang_r_ctr_actual = math.atan2(r_ctr_pts[0][1] - cy, r_ctr_pts[0][0] - cx) if r_ctr_pts else ang_r_ctr

    # Width drag handle points on each inner kerb (always visible even if splitter island is closed)
    l_in_src = l_in_trimmed if (has_island and len(l_in_trimmed) >= 2) else l_in_raw
    r_in_src = r_in_trimmed if (has_island and len(r_in_trimmed) >= 2) else r_in_raw
    w_frac_l = 0.36 if (has_island and len(l_in_trimmed) >= 2) else 0.24
    w_frac_r = 0.36 if (has_island and len(r_in_trimmed) >= 2) else 0.24
    width_l_h = polyline_point_and_tangent_at_station(l_in_src, polyline_length(l_in_src) * w_frac_l)[:2] if len(l_in_src) >= 2 else h_l_in
    width_r_h = polyline_point_and_tangent_at_station(r_in_src, polyline_length(r_in_src) * w_frac_r)[:2] if len(r_in_src) >= 2 else h_r_in

    return {
        'mode': 'dual_roundabout_slip',
        'junction_kind': 'dual_roundabout_slip',
        'polygon_ring': poly_ring,
        'holes': [island_ring] if has_island else [],
        'has_island': has_island,
        'island_ring': island_ring,
        'island_arc': island_arc,
        'nose_pt': nose_pt,
        'u_nose_l': u_nose_l,
        'u_nose_r': u_nose_r,
        'l_out_pts': l_out_pts,
        'l_ctr_pts': l_ctr_clean if has_island else l_ctr_pts,
        'l_ctr_u': l_ctr_u if has_island else u_l_ctr,
        'l_in_pts': l_in_trimmed if has_island else [],
        'l_in_u': l_in_u,
        'u_l': u_l,
        'r_out_pts': r_out_pts,
        'r_ctr_pts': r_ctr_clean if has_island else r_ctr_pts,
        'r_ctr_u': r_ctr_u if has_island else u_r_ctr,
        'r_in_pts': r_in_trimmed if has_island else [],
        'r_in_u': r_in_u,
        'u_r': u_r,
        'throat_pts': throat_pts,
        'throat_u': throat_u,
        'center_pts': l_ctr_pts,
        'sample_step_m': step_m,
        'landing_angle_left_rad': ang_l_out,
        'landing_angle_right_rad': ang_r_out,
        'handle_left_pt': handle_l_pt,
        'handle_right_pt': handle_r_pt,
        'fillet_left_handle_pt': fillet_l_h,
        'fillet_right_handle_pt': fillet_r_h,
        'fillet_left_frame': fillet_l_frame,
        'fillet_right_frame': fillet_r_frame,
        'width_left_handle_pt': width_l_h,
        'width_right_handle_pt': width_r_h,
        'handle_pts': [handle_l_pt, handle_r_pt],
        'ang_l_kerb': _norm_ang_2pi(ang_l_kerb),
        'ang_l_ctr': _norm_ang_2pi(ang_l_ctr_actual),
        'ang_l_in': _norm_ang_2pi(ang_l_in),
        'ang_r_kerb': _norm_ang_2pi(ang_r_kerb),
        'ang_r_ctr': _norm_ang_2pi(ang_r_ctr_actual),
        'ang_r_in': _norm_ang_2pi(ang_r_in),
        'open_mouths': open_mouths,
        'base_circle_arc': base_arc,
        'branch_clip_dist': clip_d,
        'branch_end': branch_end,
        'branch_seam_pt': p_branch,
        'branch_width_m': bw,
        'slip_width_m': sw_l,
        'slip_width_right_m': sw_r,
        'fillet_left_m': rl,
        'fillet_right_m': rr,
    }


def regenerate_connection_geometry_from_meta(
    junction_kind: str,
    meta: dict,
    fillet_radius_m: float,
    taper_length_m: float,
    extra_width_m: float,
    outer_radius_m: float,
    arc_segments: int,
    corridor_pts_lookup: dict = None,
    fillet_left_m: float = None,
    fillet_right_m: float = None,
    stem_length_m: float = None,
    slip_width_m: float = None,
    slip_width_right_m: float = None,
    corridor_records_lookup: dict = None,
    roundabout_records_lookup: dict = None,
    lead_tangent_m: float = None,
    trail_tangent_m: float = None,
    width_start_m: float = None,
    width_end_m: float = None,
) -> dict:
    """
    Recompute exact polygon outer ring (and optional inner hole ring for roundabouts
    and dual roundabout-slip splitter islands) when the user edits a connection's
    attributes in the QGIS Attributes Palette.
    Returns {'outer_ring': [...], 'holes': [[...]]} or {}.
    """
    kind = (junction_kind or 'junction').strip().lower()
    rl = float(fillet_left_m) if fillet_left_m is not None else float(fillet_radius_m)
    rr = float(fillet_right_m) if fillet_right_m is not None else float(fillet_radius_m)
    stem_l = float(stem_length_m) if stem_length_m is not None else float(meta.get('stem_length_m', 0.0))
    sw = float(slip_width_m) if slip_width_m is not None else float(meta.get('slip_width_m', 5.0))
    sw_r = float(slip_width_right_m) if slip_width_right_m is not None else float(meta.get('slip_width_right_m', sw))

    if kind == 'roundabout':
        cx = float(meta.get('cx', 0.0))
        cy = float(meta.get('cy', 0.0))
        rb = build_roundabout_rings(
            cx=cx,
            cy=cy,
            outer_radius_m=outer_radius_m,
            carriageway_width_m=extra_width_m,
            arc_segments=arc_segments,
        )
        return {'outer_ring': rb['outer_ring'], 'holes': [rb['inner_ring']]}

    if kind == 'layby':
        ts_val = lead_tangent_m if lead_tangent_m is not None else meta.get('taper_start_m', taper_length_m)
        te_val = trail_tangent_m if trail_tangent_m is not None else meta.get('taper_end_m', taper_length_m)
        ws_val = width_start_m if width_start_m is not None else meta.get('width_start_m', extra_width_m)
        we_val = width_end_m if width_end_m is not None else meta.get('width_end_m', extra_width_m)
        k_pts = meta.get('parent_kerb_pts')
        if meta.get('kerb_mode') and k_pts and len(k_pts) >= 2:
            kc_pts = meta.get('parent_kerb_center_pts') or k_pts
            k_chain = {
                'edge_pts': [tuple(p) for p in k_pts],
                'center_pts': [tuple(p) for p in kc_pts],
                'widths': [float(meta.get('parent_width_m', 12.0))] * len(k_pts),
                'avg_width_m': float(meta.get('parent_width_m', 12.0)),
            }
            lb = build_layby_footprint_on_kerb(
                kerb_chain=k_chain,
                s_bay_start=float(meta.get('s_bay_start', 0.0)),
                s_bay_end=float(meta.get('s_bay_end', 20.0)),
                extra_width_m=extra_width_m,
                taper_length_m=taper_length_m,
                taper_start_m=ts_val,
                taper_end_m=te_val,
                width_start_m=ws_val,
                width_end_m=we_val,
            )
            if lb and lb.get('polygon_ring'):
                return {
                    'outer_ring': lb['polygon_ring'],
                    'holes': [],
                    'layby_solution': lb,
                }
        pts = meta.get('parent_pts')
        if not pts and corridor_pts_lookup and meta.get('parent_id') in corridor_pts_lookup:
            pts = corridor_pts_lookup[meta['parent_id']]
        if not pts or len(pts) < 2:
            return {}
        lb = build_layby_footprint(
            parent_pts=pts,
            parent_width_m=float(meta.get('parent_width_m', 12.0)),
            s_bay_start=float(meta.get('s_bay_start', 0.0)),
            s_bay_end=float(meta.get('s_bay_end', 20.0)),
            side_sign=float(meta.get('side_sign', 1.0)),
            extra_width_m=extra_width_m,
            taper_length_m=taper_length_m,
            parent_widths=meta.get('parent_widths'),
            parent_lhs_pts=meta.get('parent_lhs_pts'),
            parent_rhs_pts=meta.get('parent_rhs_pts'),
            taper_start_m=ts_val,
            taper_end_m=te_val,
            width_start_m=ws_val,
            width_end_m=we_val,
        )
        if not lb or not lb.get('polygon_ring'):
            return {}
        return {
            'outer_ring': lb['polygon_ring'],
            'holes': [],
            'layby_solution': lb,
        }

    # v4.0 Pair-Driven Dual Roundabout Slip
    if kind == 'dual_roundabout_slip' or (meta.get('solver_version') == '4.0' and meta.get('pair_mode') == 'dual_roundabout_slip'):
        b_pts = meta.get('branch_pts')
        if not b_pts and corridor_records_lookup and meta.get('branch_id') in corridor_records_lookup:
            b_pts = corridor_records_lookup[meta['branch_id']]['pts']
        if b_pts and len(b_pts) >= 2:
            res = solve_roundabout_dual_slip(
                cx=float(meta.get('rb_cx', meta.get('cx', 0.0))),
                cy=float(meta.get('rb_cy', meta.get('cy', 0.0))),
                outer_radius_m=float(meta.get('rb_outer_radius_m', outer_radius_m or 18.0)),
                branch_pts=b_pts,
                branch_width_m=float(meta.get('branch_width_m', extra_width_m or 8.0)),
                branch_end=str(meta.get('branch_end', 'start')),
                slip_width_m=sw,
                slip_width_right_m=sw_r,
                landing_angle_left_rad=meta.get('landing_angle_left_rad'),
                landing_angle_right_rad=meta.get('landing_angle_right_rad'),
                fillet_left_m=rl,
                fillet_right_m=rr,
                branch_sample_gap_m=float(meta.get('branch_sample_gap_m', 12.0)),
                inner_radius_m=meta.get('rb_inner_radius_m'),
            )
            if res and res.get('polygon_ring'):
                return {'outer_ring': res['polygon_ring'], 'holes': res.get('holes') or []}

    # v4.0 Pair-Driven Single Roundabout Slip
    if kind == 'roundabout_slip' or (meta.get('solver_version') == '4.0' and meta.get('pair_mode') == 'roundabout_slip'):
        b_pts = meta.get('branch_pts')
        if not b_pts and corridor_records_lookup and meta.get('branch_id') in corridor_records_lookup:
            b_pts = corridor_records_lookup[meta['branch_id']]['pts']
        if b_pts and len(b_pts) >= 2:
            res = solve_roundabout_single_slip(
                cx=float(meta.get('rb_cx', meta.get('cx', 0.0))),
                cy=float(meta.get('rb_cy', meta.get('cy', 0.0))),
                outer_radius_m=float(meta.get('rb_outer_radius_m', outer_radius_m or 18.0)),
                branch_pts=b_pts,
                branch_width_m=float(meta.get('branch_width_m', extra_width_m or 8.0)),
                branch_end=str(meta.get('branch_end', 'start')),
                landing_angle_rad=meta.get('landing_angle_rad'),
                fillet_left_m=rl,
                fillet_right_m=rr,
                branch_sample_gap_m=float(meta.get('branch_sample_gap_m', 12.0)),
                slip_width_m=sw,
                inner_radius_m=meta.get('rb_inner_radius_m'),
            )
            if res and res.get('polygon_ring'):
                return {'outer_ring': res['polygon_ring'], 'holes': []}

    # v4.0 Pair-Driven Tapered Connector (Corridor <-> Corridor)
    if kind == 'taper_connector' or (meta.get('solver_version') == '4.0' and meta.get('pair_mode') == 'taper_connector'):
        h_pts = meta.get('host_pts')
        b_pts = meta.get('branch_pts')
        w_a = float(meta.get('host_width_m', meta.get('width_a_m', 12.0)))
        w_b = float(meta.get('branch_width_m', meta.get('width_b_m', 8.0)))
        gap_a = float(meta.get('host_sample_gap_m', 12.0))
        gap_b = float(meta.get('branch_sample_gap_m', 12.0))
        if corridor_records_lookup:
            if meta.get('host_id') in corridor_records_lookup:
                rec_a = corridor_records_lookup[meta['host_id']]
                h_pts = rec_a['pts']
                w_a = float(rec_a.get('width_m', w_a))
                gap_a = float(rec_a.get('sample_gap_m', gap_a))
            if meta.get('branch_id') in corridor_records_lookup:
                rec_b = corridor_records_lookup[meta['branch_id']]
                b_pts = rec_b['pts']
                w_b = float(rec_b.get('width_m', w_b))
                gap_b = float(rec_b.get('sample_gap_m', gap_b))
        if h_pts and b_pts and len(h_pts) >= 2 and len(b_pts) >= 2:
            res = solve_tapered_connector(
                pts_a=h_pts,
                width_a_m=w_a,
                end_a=str(meta.get('host_end', meta.get('end_a', 'end'))),
                pts_b=b_pts,
                width_b_m=w_b,
                end_b=str(meta.get('branch_end', meta.get('end_b', 'start'))),
                sample_gap_a_m=gap_a,
                sample_gap_b_m=gap_b,
            )
            if res and res.get('polygon_ring'):
                return {'outer_ring': res['polygon_ring'], 'holes': []}

    # v4.4 Pair-Driven Filleted Corridor Bend (Corridor <-> Corridor)
    if kind == 'corridor_bend' or (meta.get('solver_version') == '4.0' and meta.get('pair_mode') == 'corridor_bend'):
        h_pts = meta.get('host_pts')
        b_pts = meta.get('branch_pts')
        w_a = float(meta.get('host_width_m', meta.get('width_a_m', 12.0)))
        w_b = float(meta.get('branch_width_m', meta.get('width_b_m', 8.0)))
        gap_a = float(meta.get('host_sample_gap_m', 12.0))
        gap_b = float(meta.get('branch_sample_gap_m', 12.0))
        if corridor_records_lookup:
            if meta.get('host_id') in corridor_records_lookup:
                rec_a = corridor_records_lookup[meta['host_id']]
                h_pts = rec_a['pts']
                w_a = float(rec_a.get('width_m', w_a))
                gap_a = float(rec_a.get('sample_gap_m', gap_a))
            if meta.get('branch_id') in corridor_records_lookup:
                rec_b = corridor_records_lookup[meta['branch_id']]
                b_pts = rec_b['pts']
                w_b = float(rec_b.get('width_m', w_b))
                gap_b = float(rec_b.get('sample_gap_m', gap_b))
        if h_pts and b_pts and len(h_pts) >= 2 and len(b_pts) >= 2:
            b_rad = float(fillet_radius_m if fillet_radius_m else meta.get('fillet_radius_m', 15.0))
            b_seg = max(1, int(arc_segments if arc_segments else meta.get('bend_segments', 8)))
            lt_m = lead_tangent_m if lead_tangent_m is not None else meta.get('lead_tangent_m')
            tt_m = trail_tangent_m if trail_tangent_m is not None else meta.get('trail_tangent_m')
            res = solve_corridor_bend(
                pts_a=h_pts,
                width_a_m=w_a,
                end_a=str(meta.get('host_end', meta.get('end_a', 'end'))),
                pts_b=b_pts,
                width_b_m=w_b,
                end_b=str(meta.get('branch_end', meta.get('end_b', 'start'))),
                fillet_radius_m=b_rad,
                bend_segments=b_seg,
                lead_tangent_m=lt_m,
                trail_tangent_m=tt_m,
                sample_gap_a_m=gap_a,
                sample_gap_b_m=gap_b,
            )
            if res and res.get('polygon_ring'):
                return {'outer_ring': res['polygon_ring'], 'holes': []}

    # v4.0/v4.6 Pair-Driven Corridor-to-Host Junction (Corridor/Bend/Taper/Layby/Junction kerb boundary)
    if meta.get('solver_version') == '4.0' and meta.get('pair_mode') == 'corridor_pair':
        b_pts = meta.get('branch_pts')
        if not b_pts and corridor_records_lookup and meta.get('branch_id') in corridor_records_lookup:
            b_pts = corridor_records_lookup[meta['branch_id']]['pts']
        hk_pts = meta.get('host_kerb_pts')
        if meta.get('kerb_mode') and hk_pts and len(hk_pts) >= 2 and b_pts and len(b_pts) >= 2:
            hk_ctr = meta.get('host_kerb_center_pts') or hk_pts
            k_chain = {
                'edge_pts': [tuple(p) for p in hk_pts],
                'center_pts': [tuple(p) for p in hk_ctr],
                'widths': [float(meta.get('host_width_m', meta.get('main_width_m', 12.0)))] * len(hk_pts),
                'avg_width_m': float(meta.get('host_width_m', meta.get('main_width_m', 12.0))),
            }
            res = solve_corridor_pair_junction_on_kerb(
                kerb_chain=k_chain,
                branch_pts=b_pts,
                branch_width_m=float(meta.get('branch_width_m', extra_width_m or 8.0)),
                branch_end=str(meta.get('branch_end', 'start')),
                landing_station=meta.get('landing_station'),
                fillet_left_m=rl,
                fillet_right_m=rr,
                branch_sample_gap_m=float(meta.get('branch_sample_gap_m', 12.0)),
                junction_kind=kind,
            )
            if res and res.get('polygon_ring'):
                return {'outer_ring': res['polygon_ring'], 'holes': []}
        h_pts = meta.get('host_pts')
        if not h_pts and corridor_records_lookup and meta.get('host_id') in corridor_records_lookup:
            h_pts = corridor_records_lookup[meta['host_id']]['pts']
        if h_pts and b_pts and len(h_pts) >= 2 and len(b_pts) >= 2:
            res = solve_corridor_pair_junction(
                host_pts=h_pts,
                host_width_m=float(meta.get('host_width_m', meta.get('main_width_m', 12.0))),
                branch_pts=b_pts,
                branch_width_m=float(meta.get('branch_width_m', extra_width_m or 8.0)),
                branch_end=str(meta.get('branch_end', 'start')),
                landing_station=meta.get('landing_station'),
                fillet_left_m=rl,
                fillet_right_m=rr,
                branch_sample_gap_m=float(meta.get('branch_sample_gap_m', 12.0)),
                junction_kind=kind,
                host_widths=meta.get('host_widths'),
                host_lhs_pts=meta.get('host_lhs_pts'),
                host_rhs_pts=meta.get('host_rhs_pts'),
            )
            if res and res.get('polygon_ring'):
                return {'outer_ring': res['polygon_ring'], 'holes': []}

    # Legacy v3.3 Curved Roundabout Arm anchored to a roundabout outer circle
    if kind == 'roundabout_arm' or meta.get('anchor_kind') == 'roundabout':
        arm = build_roundabout_arm_apron(
            cx=float(meta.get('rb_cx', meta.get('cx', 0.0))),
            cy=float(meta.get('rb_cy', meta.get('cy', 0.0))),
            outer_radius_m=float(meta.get('rb_outer_radius_m', outer_radius_m or 18.0)),
            anchor_x=float(meta.get('join_x', 0.0)),
            anchor_y=float(meta.get('join_y', 0.0)),
            branch_out_tx=float(meta.get('branch_out_tx', 1.0)),
            branch_out_ty=float(meta.get('branch_out_ty', 0.0)),
            branch_width_m=float(extra_width_m or meta.get('branch_width_m', 8.0)),
            fillet_left_m=rl,
            fillet_right_m=rr,
            stem_length_m=stem_l,
            arc_segments=arc_segments,
        )
        if not arm or not arm.get('polygon_ring'):
            return {}
        return {'outer_ring': arm['polygon_ring'], 'holes': []}

    # Legacy Straight Corridor Junction or Slip-Lane
    apron = build_junction_apron(
        join_x=float(meta.get('join_x', 0.0)),
        join_y=float(meta.get('join_y', 0.0)),
        main_tx=float(meta.get('main_tx', 1.0)),
        main_ty=float(meta.get('main_ty', 0.0)),
        branch_out_tx=float(meta.get('branch_out_tx', 0.0)),
        branch_out_ty=float(meta.get('branch_out_ty', 1.0)),
        main_width_m=float(meta.get('main_width_m', 12.0)),
        branch_width_m=float(extra_width_m or meta.get('branch_width_m', 8.0)),
        fillet_radius_m=fillet_radius_m,
        taper_length_m=taper_length_m,
        arc_segments=arc_segments,
        junction_kind=kind,
        fillet_left_m=rl,
        fillet_right_m=rr,
        stem_length_m=stem_l,
    )
    if not apron or not apron.get('polygon_ring'):
        return {}
    return {'outer_ring': apron['polygon_ring'], 'holes': []}


def parse_anchor_meta(raw) -> dict:
    if isinstance(raw, dict):
        return raw
    if not raw:
        return {}
    try:
        parsed = json.loads(str(raw))
        return parsed if isinstance(parsed, dict) else {}
    except Exception:
        return {}


def _poly_centroid_and_radius(pts: list) -> tuple:
    if not pts:
        return 0.0, 0.0, 0.0
    use = pts[:-1] if len(pts) > 2 and math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) < 1e-6 else pts
    n = max(1, len(use))
    cx = sum(float(p[0]) for p in use) / n
    cy = sum(float(p[1]) for p in use) / n
    rad = sum(math.hypot(float(p[0]) - cx, float(p[1]) - cy) for p in use) / n
    return cx, cy, rad


def promote_legacy_junction_record(
    j_kind: str,
    c_type: str,
    outer_pts: list,
    inner_pts: list,
    attrs: dict,
    meta: dict,
    corridors: list,
    roundabouts: list,
) -> tuple:
    """
    Spatially reconnect & promote a legacy pre-v4.0 connection record into a live
    v4.0+ editable jig record without modifying existing polygon geometry.

    Returns (changed: bool, new_j_kind: str, attr_updates: dict, new_meta: dict).
    """
    kind = (j_kind or 'junction').strip().lower()
    ctype = (c_type or 'road').strip().lower()
    attrs = dict(attrs or {})
    new_meta = dict(meta or {})
    attr_updates = {}
    changed = False

    def _flt(val, default):
        try:
            if val is None or str(val).strip() == '':
                return float(default)
            return float(val)
        except Exception:
            return float(default)

    # 1) Roundabout metadata recovery (for older roundabouts missing cx/cy or inner/outer radii)
    if kind == 'roundabout':
        cx, cy, r_out_est = _poly_centroid_and_radius(outer_pts)
        _, _, r_in_est = _poly_centroid_and_radius(inner_pts) if inner_pts else (cx, cy, 0.0)
        cur_cx = new_meta.get('cx')
        cur_cy = new_meta.get('cy')
        r_out = _flt(attrs.get('outer_radius_m'), _flt(new_meta.get('outer_radius_m'), r_out_est or 18.0))
        if r_out < 4.0 and r_out_est >= 4.0:
            r_out = round(r_out_est, 2)
        w_est = (r_out - r_in_est) if (r_in_est > 0.5 and r_out > r_in_est + 1.0) else 8.0
        cw_w = _flt(attrs.get('extra_width_m'), _flt(new_meta.get('carriageway_width_m'), w_est))
        cw_w = max(2.0, min(max(2.0, r_out - 1.5), cw_w))
        r_in = round(max(1.5, r_out - cw_w), 3)

        if cur_cx is None or cur_cy is None:
            new_meta['cx'] = round(cx, 3)
            new_meta['cy'] = round(cy, 3)
            changed = True
        if 'outer_radius_m' not in new_meta or _flt(new_meta.get('outer_radius_m'), 0.0) <= 0.0:
            new_meta['outer_radius_m'] = round(r_out, 3)
            changed = True
        if 'inner_radius_m' not in new_meta or _flt(new_meta.get('inner_radius_m'), 0.0) <= 0.0:
            new_meta['inner_radius_m'] = r_in
            changed = True
        if 'carriageway_width_m' not in new_meta or _flt(new_meta.get('carriageway_width_m'), 0.0) <= 0.0:
            new_meta['carriageway_width_m'] = round(cw_w, 3)
            changed = True
        if _flt(attrs.get('outer_radius_m'), 0.0) <= 0.0:
            attr_updates['outer_radius_m'] = round(r_out, 2)
            changed = True
        if _flt(attrs.get('extra_width_m'), 0.0) <= 0.0:
            attr_updates['extra_width_m'] = round(cw_w, 2)
            changed = True
        return changed, kind, attr_updates, new_meta

    # 2) Laybys keep their existing structure
    if kind == 'layby':
        return False, kind, {}, new_meta

    # 3) Backfill independent fillet & slip width columns on all junction types
    f_base = max(0.5, _flt(attrs.get('fillet_radius_m'), _flt(new_meta.get('fillet_radius_m'), 8.0)))
    fl_raw = attrs.get('fillet_left_m')
    fr_raw = attrs.get('fillet_right_m')
    fl = max(0.5, _flt(fl_raw, _flt(new_meta.get('fillet_left_m'), f_base)))
    fr = max(0.5, _flt(fr_raw, _flt(new_meta.get('fillet_right_m'), f_base)))
    if fl_raw is None or str(fl_raw).strip() == '' or _flt(fl_raw, 0.0) <= 0.0:
        attr_updates['fillet_left_m'] = round(fl, 2)
        changed = True
    if fr_raw is None or str(fr_raw).strip() == '' or _flt(fr_raw, 0.0) <= 0.0:
        attr_updates['fillet_right_m'] = round(fr, 2)
        changed = True

    # Already v4.0+ linked? Only return attribute backfills if any
    if str(new_meta.get('solver_version', '')) == '4.0' and new_meta.get('pair_mode') in (
        'corridor_pair', 'roundabout_slip', 'dual_roundabout_slip', 'taper_connector', 'corridor_bend'
    ):
        return changed, kind, attr_updates, new_meta

    # Determine anchor reference point from legacy meta or polygon centroid
    cent_x, cent_y, poly_r = _poly_centroid_and_radius(outer_pts)
    if 'join_x' in new_meta and 'join_y' in new_meta:
        ax, ay = _flt(new_meta['join_x'], cent_x), _flt(new_meta['join_y'], cent_y)
    elif 'px' in new_meta and 'py' in new_meta:
        ax, ay = _flt(new_meta['px'], cent_x), _flt(new_meta['py'], cent_y)
    else:
        ax, ay = cent_x, cent_y

    # Helper to rank candidate corridors (preferring same corridor_type)
    same_corrs = [c for c in (corridors or []) if (c.get('corridor_type') or 'road').lower() == ctype]
    cand_corrs = same_corrs if same_corrs else list(corridors or [])
    same_rbs = [r for r in (roundabouts or []) if (r.get('corridor_type') or 'road').lower() == ctype]
    cand_rbs = same_rbs if same_rbs else list(roundabouts or [])

    # 4) Legacy roundabout_arm / roundabout_slip -> promote to live v4.0 roundabout_slip
    if kind in ('roundabout_arm', 'roundabout_slip', 'dual_roundabout_slip'):
        best_rb = None
        best_rb_err = 1e18
        for rb in cand_rbs:
            rcx, rcy = float(rb['cx']), float(rb['cy'])
            ro = float(rb['outer_radius_m'])
            d_rim = abs(math.hypot(ax - rcx, ay - rcy) - ro)
            d_cent = abs(math.hypot(cent_x - rcx, cent_y - rcy) - ro)
            err = min(d_rim, d_cent)
            if err < best_rb_err and err <= max(35.0, ro * 1.4, poly_r * 1.6):
                best_rb_err = err
                best_rb = rb

        best_br = None
        best_br_end = 'start'
        best_br_d = 1e18
        for c in cand_corrs:
            pts = c.get('pts') or []
            if len(pts) < 2:
                continue
            d0 = min(math.hypot(pts[0][0] - ax, pts[0][1] - ay), math.hypot(pts[0][0] - cent_x, pts[0][1] - cent_y))
            d1 = min(math.hypot(pts[-1][0] - ax, pts[-1][1] - ay), math.hypot(pts[-1][0] - cent_x, pts[-1][1] - cent_y))
            d_min, end_k = (d0, 'start') if d0 <= d1 else (d1, 'end')
            tol = max(45.0, float(c.get('width_m', 10.0)) * 3.5 + poly_r * 1.5)
            if d_min < best_br_d and d_min <= tol:
                best_br_d = d_min
                best_br = c
                best_br_end = end_k

        if best_rb is not None and best_br is not None:
            rcx, rcy = float(best_rb['cx']), float(best_rb['cy'])
            ro = float(best_rb['outer_radius_m'])
            ri = float(best_rb.get('inner_radius_m', max(1.5, ro - 8.0)))
            b_pts = best_br['pts']
            b_ep = b_pts[0] if best_br_end == 'start' else b_pts[-1]
            ang_x = ax if (math.hypot(ax - rcx, ay - rcy) > 1e-3) else b_ep[0]
            ang_y = ay if (math.hypot(ax - rcx, ay - rcy) > 1e-3) else b_ep[1]
            landing_ang = math.atan2(ang_y - rcy, ang_x - rcx)
            bw = float(best_br.get('width_m', 8.0))
            sw = max(2.0, _flt(attrs.get('slip_width_m'), _flt(attrs.get('extra_width_m'), bw)))
            if attrs.get('slip_width_m') is None or _flt(attrs.get('slip_width_m'), 0.0) <= 0.0:
                attr_updates['slip_width_m'] = round(sw, 2)
            new_j_kind = 'dual_roundabout_slip' if kind == 'dual_roundabout_slip' else 'roundabout_slip'
            if new_j_kind != kind:
                attr_updates['junction_kind'] = new_j_kind
            new_meta.update({
                'solver_version': '4.0',
                'pair_mode': new_j_kind,
                'corridor_type': ctype,
                'rb_fid': int(best_rb.get('fid', -1)),
                'rb_cx': round(rcx, 3),
                'rb_cy': round(rcy, 3),
                'rb_outer_radius_m': round(ro, 3),
                'rb_inner_radius_m': round(ri, 3),
                'branch_id': best_br['id'],
                'branch_fid': int(best_br.get('fid', -1)),
                'branch_pts': [[round(p[0], 3), round(p[1], 3)] for p in b_pts],
                'branch_width_m': round(bw, 3),
                'branch_sample_gap_m': round(float(best_br.get('sample_gap_m', 12.0)), 3),
                'branch_end': best_br_end,
                'landing_angle_rad': round(landing_ang, 6),
                'slip_width_m': round(sw, 3),
                'fillet_left_m': round(fl, 3),
                'fillet_right_m': round(fr, 3),
                'migrated_from_legacy': True,
            })
            return True, new_j_kind, attr_updates, new_meta
        return changed, kind, attr_updates, new_meta

    # 5) Legacy corridor junction / slip_lane -> promote to live v4.0 corridor_pair
    if len(cand_corrs) < 2 and len(corridors or []) >= 2:
        cand_corrs = list(corridors)

    if len(cand_corrs) >= 2:
        f_max = max(fl, fr, f_base)
        scored = []
        for c in cand_corrs:
            pts = c.get('pts') or []
            if len(pts) < 2:
                continue
            cw = float(c.get('width_m', 10.0))
            d0 = min(math.hypot(pts[0][0] - ax, pts[0][1] - ay), math.hypot(pts[0][0] - cent_x, pts[0][1] - cent_y))
            d1 = min(math.hypot(pts[-1][0] - ax, pts[-1][1] - ay), math.hypot(pts[-1][0] - cent_x, pts[-1][1] - cent_y))
            ep_d, ep_end = (d0, 'start') if d0 <= d1 else (d1, 'end')
            proj = project_point_onto_polyline(pts, ax, ay)
            proj_c = project_point_onto_polyline(pts, cent_x, cent_y)
            line_d = min(float(proj['dist']), float(proj_c['dist']))
            tol = max(35.0, cw * 3.0 + f_max * 2.0 + poly_r * 1.4)
            if line_d <= tol or ep_d <= tol:
                scored.append((ep_d, line_d, ep_end, c))

        if len(scored) >= 2:
            # Pick Branch = corridor with closest start/end endpoint to junction anchor
            scored.sort(key=lambda item: (item[0], item[1]))
            br_ep_d, _, br_end, branch = scored[0]
            br_tol = max(35.0, float(branch.get('width_m', 10.0)) * 3.0 + f_max * 2.0 + poly_r * 1.4)
            # Pick Host = closest passing corridor among remaining distinct corridors
            others = [item for item in scored[1:] if item[3]['id'] != branch['id']]
            if others and br_ep_d <= br_tol:
                others.sort(key=lambda item: item[1])
                _, host_line_d, _, host = others[0]
                host_tol = max(35.0, float(host.get('width_m', 12.0)) * 3.0 + f_max * 2.0 + poly_r * 1.4)
                if host_line_d <= host_tol:
                    b_pts = branch['pts']
                    h_pts = host['pts']
                    b_ep = b_pts[0] if br_end == 'start' else b_pts[-1]
                    proj_h = project_point_onto_polyline(h_pts, b_ep[0], b_ep[1])
                    landing_st = float(proj_h['station'])
                    new_meta.update({
                        'solver_version': '4.0',
                        'pair_mode': 'corridor_pair',
                        'corridor_type': ctype,
                        'host_id': host['id'],
                        'host_fid': int(host.get('fid', -1)),
                        'host_pts': [[round(p[0], 3), round(p[1], 3)] for p in h_pts],
                        'host_width_m': round(float(host.get('width_m', 12.0)), 3),
                        'host_sample_gap_m': round(float(host.get('sample_gap_m', 12.0)), 3),
                        'branch_id': branch['id'],
                        'branch_fid': int(branch.get('fid', -1)),
                        'branch_pts': [[round(p[0], 3), round(p[1], 3)] for p in b_pts],
                        'branch_width_m': round(float(branch.get('width_m', 8.0)), 3),
                        'branch_sample_gap_m': round(float(branch.get('sample_gap_m', 12.0)), 3),
                        'branch_end': br_end,
                        'landing_station': round(landing_st, 3),
                        'fillet_left_m': round(fl, 3),
                        'fillet_right_m': round(fr, 3),
                        'migrated_from_legacy': True,
                    })
                    return True, kind, attr_updates, new_meta

    return changed, kind, attr_updates, new_meta
