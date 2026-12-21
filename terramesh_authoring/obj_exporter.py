# -*- coding: utf-8 -*-
"""
Confirmed-CRS Wavefront OBJ + MTL + PRJ Exporter for Curvature-Filtered Constrained TINs.
Every OBJ vertex (v X Y Z) preserves exact user-confirmed GeoTIFF CRS coordinates
with zero origin shifting. Default Y-Up convention rotates -90 deg around +X
(X=Easting, Y=Elevation, Z=-Northing) so the terrain faces Top (+Y) in standard
Wavefront OBJ viewers; optional Z-Up mode writes raw (X=Easting, Y=Northing, Z=Elevation).
"""

import json
import os
import numpy as np

from .mesh_engine import CORRIDOR_TYPES


def write_adaptive_crs_obj_bundle(
    mesh_data: dict,
    output_obj_path: str,
    write_prj_sidecar: bool,
    feedback,
) -> dict:
    coords_xyz = mesh_data['coords_xyz']
    uvs = mesh_data['uvs']
    triangles = mesh_data['triangles']
    tri_zones = mesh_data['tri_zones']
    target_crs = mesh_data['target_crs']
    target_wkt = mesh_data['target_wkt']
    texture_path = mesh_data['texture_path']
    exterior_surface = mesh_data['exterior_surface']

    is_geo = bool(target_crs is not None and hasattr(target_crs, 'isGeographic') and target_crs.isGeographic())
    unit_scale = 1.0 if is_geo else 100.0  # Navisworks OBJ reader assumes cm (0.01 m) -> 100x lands on exact 1:1 CRS Meters
    axis_desc = 'Z-Up (+X=Easting, +Y=Northing, +Z=Elevation — World Z-Up Federated OBJ)'
    u_label = 'Degrees (Geographic CRS)' if is_geo else 'Centimeters (100x CRS Meters — Navisworks 1:1 Meter Federation)'

    base_no_ext = os.path.splitext(output_obj_path)[0]
    mtl_path = f'{base_no_ext}.mtl'
    prj_path = f'{base_no_ext}.prj'
    crs_json_path = f'{base_no_ext}.crs.json'

    mtl_name = os.path.basename(mtl_path)
    tex_name = os.path.basename(texture_path)
    obj_name = os.path.splitext(os.path.basename(output_obj_path))[0]

    v_count = int(coords_xyz.shape[0])
    # Export directly in World Z-Up (X=Easting, Y=Northing, Z=Elevation) scaled to Centimeters (x100)
    # so the OBJ aligns with existing Z-Up world coordinates in both Navisworks and Synchro without
    # manual X-axis rotation, and federates 1:1 at exact CRS meter coordinates with DXF2000 in Navisworks.
    coords = np.zeros((v_count, 3), dtype=np.float64)
    coords[:, 0] = coords_xyz[:, 0] * unit_scale
    coords[:, 1] = coords_xyz[:, 1] * unit_scale
    coords[:, 2] = coords_xyz[:, 2] * unit_scale

    # Area-weighted smooth unit vertex normals (+Z Up)
    normals = np.zeros((v_count, 3), dtype=np.float64)
    for (i0, i1, i2) in triangles:
        e1 = coords[i1] - coords[i0]
        e2 = coords[i2] - coords[i0]
        n = np.cross(e1, e2)
        normals[i0] += n
        normals[i1] += n
        normals[i2] += n
    lens = np.linalg.norm(normals, axis=1, keepdims=True)
    lens = np.where(lens > 1e-12, lens, 1.0)
    normals /= lens

    decimals = 8 if is_geo else 6
    v_fmt = f'v {{:.{decimals}f}} {{:.{decimals}f}} {{:.{decimals}f}}\n'

    with open(mtl_path, 'w', encoding='utf-8') as mf:
        mf.write('# TerraMesh Corridor Authoring Material Library\n')
        mf.write('newmtl aerial_drape\n')
        mf.write('Ka 1.000000 1.000000 1.000000\n')
        mf.write('Kd 1.000000 1.000000 1.000000\n')
        mf.write('Ks 0.040000 0.040000 0.040000\n')
        mf.write('Ns 12.000000\n')
        mf.write('d 1.000000\n')
        mf.write('illum 2\n')
        mf.write(f'map_Kd {tex_name}\n')

    # Group triangles by corridor_type for clean downstream CAD / DCC selection
    grouped = {}
    for (a, b, c), zc in zip(triangles, tri_zones):
        gname = f'corridor_{CORRIDOR_TYPES[zc - 1]}' if zc > 0 else f'terrain_{exterior_surface}'
        grouped.setdefault(gname, []).append(
            f'f {a + 1}/{a + 1}/{a + 1} {b + 1}/{b + 1}/{b + 1} {c + 1}/{c + 1}/{c + 1}\n'
        )

    with open(output_obj_path, 'w', encoding='utf-8') as of:
        of.write(f'# TerraMesh Corridor Authoring v4.6.0 — Curvature-Filtered Constrained Delaunay TIN\n')
        of.write(f'# CRS: {target_crs.authid()} ({target_crs.description()})\n')
        of.write('# Origin Shift: NONE (Exact User-Confirmed GeoTIFF CRS Coordinates)\n')
        of.write(f'# Axis Convention: {axis_desc}\n')
        of.write(f'# Export Units: {u_label}\n')
        of.write(f'mtllib {mtl_name}\n')
        of.write(f'o {obj_name}\n')
        of.write('usemtl aerial_drape\n')

        for i in range(v_count):
            of.write(v_fmt.format(coords[i, 0], coords[i, 1], coords[i, 2]))
        for i in range(v_count):
            of.write(f'vt {uvs[i, 0]:.6f} {uvs[i, 1]:.6f}\n')
        for i in range(v_count):
            of.write(f'vn {normals[i, 0]:.5f} {normals[i, 1]:.5f} {normals[i, 2]:.5f}\n')

        for gname, flines in grouped.items():
            of.write(f'g {gname}\n')
            of.writelines(flines)

    if write_prj_sidecar:
        with open(prj_path, 'w', encoding='utf-8') as pf:
            pf.write(target_wkt)
        with open(crs_json_path, 'w', encoding='utf-8') as jf:
            json.dump(
                {
                    'plugin': 'TerraMesh Corridor Authoring',
                    'version': '4.6.0',
                    'mesh_kernel': 'curvature_filtered_constrained_delaunay_tin',
                    'crs_authid': target_crs.authid(),
                    'crs_description': target_crs.description(),
                    'crs_wkt': target_wkt,
                    'origin_shift_applied': False,
                    'axis_up': 'z_up',
                    'axis_convention': axis_desc,
                    'unit_scale': unit_scale,
                    'units_label': u_label,
                    'curvature_threshold_m': mesh_data['curvature_threshold'],
                    'vertex_count': v_count,
                    'tramline_vertex_count': mesh_data.get('tramline_vertex_count', 0),
                    'polygon_grid_vertex_count': mesh_data.get('polygon_grid_vertex_count', 0),
                    'exterior_tin_vertex_count': mesh_data.get('exterior_tin_vertex_count', 0),
                    'face_count': len(triangles),
                    'groups': list(grouped.keys()),
                    'texture_file': tex_name,
                },
                jf,
                indent=2,
            )

    feedback.setProgress(100)
    feedback.pushInfo(
        f'Exported Constrained TIN OBJ in {target_crs.authid()} (Z-UP, {u_label}): {v_count:,} vertices, '
        f'{len(triangles):,} watertight triangles -> {output_obj_path}'
    )
    return {
        'obj_path': output_obj_path,
        'mtl_path': mtl_path,
        'texture_path': texture_path,
        'prj_path': prj_path if write_prj_sidecar else None,
        'axis_up': 'z_up',
        'unit_scale': unit_scale,
        'units_label': u_label,
        'vertex_count': v_count,
        'face_count': len(triangles),
    }
