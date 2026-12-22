# -*- coding: utf-8 -*-
"""
GeoPackage Layer Creator, Existing-Layer Field Mapper, and Interactive
Digitizing Launcher for TerraMesh inside QGIS.
"""

import json
import os
from qgis.PyQt.QtCore import QVariant
from qgis.core import (
    QgsCoordinateReferenceSystem,
    QgsCoordinateTransform,
    QgsDefaultValue,
    QgsFeature,
    QgsField,
    QgsFields,
    QgsGeometry,
    QgsPointXY,
    QgsProject,
    QgsRasterLayer,
    QgsVectorFileWriter,
    QgsVectorLayer,
    QgsWkbTypes,
)

from .junction_solver import parse_anchor_meta, promote_legacy_junction_record
from .styles import (
    apply_corridor_map_unit_style,
    apply_junction_style,
    apply_polygon_area_style,
    configure_attribute_form_widgets,
)


def _schema_fields():
    fields = QgsFields()
    fields.append(QgsField('label', QVariant.String))
    fields.append(QgsField('corridor_type', QVariant.String))
    fields.append(QgsField('width_m', QVariant.Double))
    fields.append(QgsField('sample_gap_m', QVariant.Double))
    fields.append(QgsField('z_rule', QVariant.String))
    fields.append(QgsField('fixed_z', QVariant.Double))
    fields.append(QgsField('grid_density_m', QVariant.Double))
    fields.append(QgsField('grid_rotation_deg', QVariant.Double))
    fields.append(QgsField('blend_width_m', QVariant.Double))
    return fields


def _junction_schema_fields():
    fields = QgsFields()
    fields.append(QgsField('label', QVariant.String))
    fields.append(QgsField('junction_kind', QVariant.String))
    fields.append(QgsField('corridor_type', QVariant.String))
    fields.append(QgsField('fillet_radius_m', QVariant.Double))
    fields.append(QgsField('fillet_left_m', QVariant.Double))
    fields.append(QgsField('fillet_right_m', QVariant.Double))
    fields.append(QgsField('slip_width_m', QVariant.Double))
    fields.append(QgsField('slip_width_right_m', QVariant.Double))
    fields.append(QgsField('stem_length_m', QVariant.Double))
    fields.append(QgsField('taper_length_m', QVariant.Double))
    fields.append(QgsField('lead_tangent_m', QVariant.Double))
    fields.append(QgsField('trail_tangent_m', QVariant.Double))
    fields.append(QgsField('extra_width_m', QVariant.Double))
    fields.append(QgsField('outer_radius_m', QVariant.Double))
    fields.append(QgsField('arc_segments', QVariant.Int))
    fields.append(QgsField('z_rule', QVariant.String))
    fields.append(QgsField('fixed_z', QVariant.Double))
    fields.append(QgsField('island_surface', QVariant.String))
    fields.append(QgsField('anchor_meta', QVariant.String))
    return fields


def ensure_junction_schema_fields(layer: QgsVectorLayer) -> list:
    """
    Non-destructively append any missing v3.3/v4.0/v4.1 junction fields without
    modifying existing QGIS symbology or feature geometry. Returns added column names.
    """
    if layer is None or not layer.isValid():
        return []
    existing = set(layer.fields().names())
    missing = [f for f in _junction_schema_fields() if f.name() not in existing]
    if not missing:
        return []
    was_editing = layer.isEditable()
    if not was_editing:
        if not layer.startEditing():
            return []
    layer.dataProvider().addAttributes(missing)
    layer.updateFields()
    if not was_editing:
        layer.commitChanges()
    return [f.name() for f in missing]


def ensure_vector_schema_fields(
    layer: QgsVectorLayer,
    type_field: str = 'corridor_type',
    width_field: str = 'width_m',
    sample_gap_field: str = 'sample_gap_m',
    z_rule_field: str = 'z_rule',
    fixed_z_field: str = 'fixed_z',
    grid_density_field: str = 'grid_density_m',
    grid_rotation_field: str = 'grid_rotation_deg',
    blend_width_field: str = 'blend_width_m',
) -> list:
    """
    Non-destructively append any missing TerraMesh corridor/polygon attribute columns
    WITHOUT altering existing QGIS layer styling/renderer. Returns added column names.
    """
    if layer is None or not layer.isValid():
        return []
    existing = set(layer.fields().names())
    desired = [
        ('label', QVariant.String),
        (type_field, QVariant.String),
        (width_field, QVariant.Double),
        (sample_gap_field, QVariant.Double),
        (z_rule_field, QVariant.String),
        (fixed_z_field, QVariant.Double),
        (grid_density_field, QVariant.Double),
        (grid_rotation_field, QVariant.Double),
        (blend_width_field, QVariant.Double),
    ]
    missing = [QgsField(name, qtype) for name, qtype in desired if name and name not in existing]
    if not missing:
        return []
    was_editing = layer.isEditable()
    if not was_editing:
        if not layer.startEditing():
            return []
    layer.dataProvider().addAttributes(missing)
    layer.updateFields()
    if not was_editing:
        layer.commitChanges()
    return [f.name() for f in missing]


def create_styled_geopackage_layers(
    gpkg_path: str,
    target_crs: QgsCoordinateReferenceSystem,
    iface=None,
) -> tuple:
    """
    Create a GeoPackage containing 'terramesh_corridors' (LineString),
    'terramesh_polygons' (Polygon), and 'terramesh_junctions' (Polygon) in the
    confirmed GeoTIFF CRS, add them to the active QGIS project, and apply styling.
    """
    if not gpkg_path.lower().endswith('.gpkg'):
        gpkg_path += '.gpkg'

    os.makedirs(os.path.dirname(os.path.abspath(gpkg_path)), exist_ok=True)
    fields = _schema_fields()
    j_fields = _junction_schema_fields()
    t_context = QgsProject.instance().transformContext()

    # 1. Create LineString corridor layer
    opts_line = QgsVectorFileWriter.SaveVectorOptions()
    opts_line.driverName = 'GPKG'
    opts_line.layerName = 'terramesh_corridors'
    opts_line.actionOnExistingFile = QgsVectorFileWriter.CreateOrOverwriteFile

    writer_line = QgsVectorFileWriter.create(
        gpkg_path,
        fields,
        QgsWkbTypes.LineString,
        target_crs,
        t_context,
        opts_line,
    )
    del writer_line

    # 2. Append Polygon common-area layer into the same GeoPackage
    opts_poly = QgsVectorFileWriter.SaveVectorOptions()
    opts_poly.driverName = 'GPKG'
    opts_poly.layerName = 'terramesh_polygons'
    opts_poly.actionOnExistingFile = QgsVectorFileWriter.CreateOrOverwriteLayer

    writer_poly = QgsVectorFileWriter.create(
        gpkg_path,
        fields,
        QgsWkbTypes.Polygon,
        target_crs,
        t_context,
        opts_poly,
    )
    del writer_poly

    # 3. Append Polygon connections layer (junctions, slip-lanes, roundabouts, laybys)
    opts_junc = QgsVectorFileWriter.SaveVectorOptions()
    opts_junc.driverName = 'GPKG'
    opts_junc.layerName = 'terramesh_junctions'
    opts_junc.actionOnExistingFile = QgsVectorFileWriter.CreateOrOverwriteLayer

    writer_junc = QgsVectorFileWriter.create(
        gpkg_path,
        j_fields,
        QgsWkbTypes.Polygon,
        target_crs,
        t_context,
        opts_junc,
    )
    del writer_junc

    line_layer = QgsVectorLayer(
        f'{gpkg_path}|layername=terramesh_corridors',
        'TerraMesh Corridors',
        'ogr',
    )
    poly_layer = QgsVectorLayer(
        f'{gpkg_path}|layername=terramesh_polygons',
        'TerraMesh Common Areas',
        'ogr',
    )
    junc_layer = QgsVectorLayer(
        f'{gpkg_path}|layername=terramesh_junctions',
        'TerraMesh Connections',
        'ogr',
    )

    QgsProject.instance().addMapLayer(poly_layer)
    QgsProject.instance().addMapLayer(junc_layer)
    QgsProject.instance().addMapLayer(line_layer)

    apply_corridor_map_unit_style(line_layer, iface=iface)
    apply_polygon_area_style(poly_layer, iface=iface)
    apply_junction_style(junc_layer, iface=iface)

    return line_layer, poly_layer, junc_layer


def ensure_junction_layer(
    corridor_layer,
    target_crs: QgsCoordinateReferenceSystem,
    fallback_gpkg_path: str = '',
    iface=None,
) -> QgsVectorLayer:
    """
    Ensure a styled 'terramesh_junctions' layer exists: if corridor_layer comes from
    a GeoPackage, append/open terramesh_junctions inside that same GeoPackage; otherwise
    create it inside fallback_gpkg_path or as a styled memory layer.
    """
    gpkg_path = ''
    if corridor_layer is not None and corridor_layer.isValid():
        src = corridor_layer.source().split('|')[0]
        if src.lower().endswith('.gpkg') and os.path.exists(src):
            gpkg_path = src
    if not gpkg_path and fallback_gpkg_path:
        gpkg_path = fallback_gpkg_path if fallback_gpkg_path.lower().endswith('.gpkg') else f'{fallback_gpkg_path}.gpkg'

    crs = target_crs if (target_crs is not None and target_crs.isValid()) else (
        corridor_layer.crs() if corridor_layer is not None else QgsCoordinateReferenceSystem()
    )

    if gpkg_path:
        existing = QgsVectorLayer(f'{gpkg_path}|layername=terramesh_junctions', 'TerraMesh Connections', 'ogr')
        if existing.isValid():
            ensure_junction_schema_fields(existing)
            QgsProject.instance().addMapLayer(existing)
            apply_junction_style(existing, iface=iface)
            return existing

        os.makedirs(os.path.dirname(os.path.abspath(gpkg_path)), exist_ok=True)
        opts = QgsVectorFileWriter.SaveVectorOptions()
        opts.driverName = 'GPKG'
        opts.layerName = 'terramesh_junctions'
        opts.actionOnExistingFile = (
            QgsVectorFileWriter.CreateOrOverwriteLayer
            if os.path.exists(gpkg_path)
            else QgsVectorFileWriter.CreateOrOverwriteFile
        )
        writer = QgsVectorFileWriter.create(
            gpkg_path,
            _junction_schema_fields(),
            QgsWkbTypes.Polygon,
            crs,
            QgsProject.instance().transformContext(),
            opts,
        )
        del writer
        junc_layer = QgsVectorLayer(f'{gpkg_path}|layername=terramesh_junctions', 'TerraMesh Connections', 'ogr')
        if junc_layer.isValid():
            QgsProject.instance().addMapLayer(junc_layer)
            apply_junction_style(junc_layer, iface=iface)
            return junc_layer

    auth = crs.authid() if crs.isValid() else 'EPSG:3857'
    mem = QgsVectorLayer(f'Polygon?crs={auth}', 'TerraMesh Connections', 'memory')
    mem.dataProvider().addAttributes(_junction_schema_fields().toList())
    mem.updateFields()
    QgsProject.instance().addMapLayer(mem)
    apply_junction_style(mem, iface=iface)
    return mem


def ensure_fields_and_style_existing_layer(
    layer: QgsVectorLayer,
    type_field: str,
    width_field: str,
    z_rule_field: str,
    fixed_z_field: str,
    grid_density_field: str,
    blend_width_field: str,
    sample_gap_field: str = 'sample_gap_m',
    grid_rotation_field: str = 'grid_rotation_deg',
    add_missing_fields: bool = True,
    iface=None,
) -> dict:
    """
    Bind an existing LineString or Polygon layer, optionally append any missing
    TerraMesh attribute fields non-destructively, and apply map-unit categorized styling.
    """
    existing = set(layer.fields().names())
    missing = []
    desired = [
        (type_field, QVariant.String),
        (width_field, QVariant.Double),
        (sample_gap_field, QVariant.Double),
        (z_rule_field, QVariant.String),
        (fixed_z_field, QVariant.Double),
        (grid_density_field, QVariant.Double),
        (grid_rotation_field, QVariant.Double),
        (blend_width_field, QVariant.Double),
    ]
    for name, qtype in desired:
        if name and name not in existing:
            missing.append(QgsField(name, qtype))

    if add_missing_fields and missing:
        was_editing = layer.isEditable()
        if not was_editing:
            layer.startEditing()
        layer.dataProvider().addAttributes(missing)
        layer.updateFields()
        if not was_editing:
            layer.commitChanges()

    if layer.geometryType() == QgsWkbTypes.LineGeometry:
        apply_corridor_map_unit_style(
            layer,
            type_field=type_field,
            width_field=width_field,
            iface=iface,
        )
    elif layer.geometryType() == QgsWkbTypes.PolygonGeometry:
        apply_polygon_area_style(
            layer,
            type_field=type_field,
            grid_density_field=grid_density_field,
            grid_rotation_field=grid_rotation_field,
            iface=iface,
        )
    configure_attribute_form_widgets(layer, type_field=type_field, z_rule_field=z_rule_field)

    return {
        'added_fields': [f.name() for f in missing] if add_missing_fields else [],
        'geometry_type': layer.geometryType(),
    }


def launch_digitize_tool(
    layer: QgsVectorLayer,
    corridor_type: str,
    width_m: float,
    z_rule: str,
    fixed_z: float,
    grid_density_m: float,
    blend_width_m: float,
    sample_gap_m: float = 12.0,
    grid_rotation_deg: float = 0.0,
    type_field: str = 'corridor_type',
    width_field: str = 'width_m',
    sample_gap_field: str = 'sample_gap_m',
    z_rule_field: str = 'z_rule',
    fixed_z_field: str = 'fixed_z',
    grid_density_field: str = 'grid_density_m',
    grid_rotation_field: str = 'grid_rotation_deg',
    blend_width_field: str = 'blend_width_m',
    iface=None,
):
    """
    Pre-configure default attribute expressions on the target layer, enable editing,
    and activate QGIS's native Add Feature digitizing tool right over the aerial map.
    """
    if layer is None or iface is None:
        return

    defaults = {
        type_field: f"'{corridor_type}'",
        width_field: str(float(width_m)),
        sample_gap_field: str(float(sample_gap_m)),
        z_rule_field: f"'{z_rule}'",
        fixed_z_field: str(float(fixed_z)),
        grid_density_field: str(float(grid_density_m)),
        grid_rotation_field: str(float(grid_rotation_deg)),
        blend_width_field: str(float(blend_width_m)),
    }
    fields = layer.fields()
    for fname, expr in defaults.items():
        idx = fields.indexOf(fname)
        if idx >= 0:
            layer.setDefaultValueDefinition(idx, QgsDefaultValue(expr))

    iface.setActiveLayer(layer)
    if not layer.isEditable():
        layer.startEditing()
    iface.actionAddFeature().trigger()


def suggest_default_gpkg_path(default_filename: str = 'terramesh_corridors.gpkg') -> str:
    """Return a sensible default GeoPackage path inside the current QGIS project folder."""
    proj = QgsProject.instance()
    home = proj.homePath() if proj is not None else ''
    if not home and proj is not None and proj.fileName():
        home = os.path.dirname(proj.fileName())
    if not home:
        home = os.path.expanduser('~')
    fname = default_filename if default_filename.lower().endswith('.gpkg') else f'{default_filename}.gpkg'
    return os.path.join(home, fname)


def commit_new_feature(
    layer: QgsVectorLayer,
    geometry: QgsGeometry,
    attributes: dict,
) -> int:
    """
    Insert a newly digitized feature into layer with the supplied attribute map and
    immediately commit changes to disk so users never need QGIS's edit toolbar.
    Returns the committed feature ID.
    """
    if layer is None or not layer.isValid():
        raise RuntimeError('Target vector layer is not valid.')
    if geometry is None or geometry.isNull() or geometry.isEmpty():
        raise RuntimeError('Cannot commit an empty geometry.')

    geom = QgsGeometry(geometry)
    if QgsWkbTypes.isMultiType(layer.wkbType()) and not geom.isMultipart():
        geom.convertToMultiType()

    if not layer.isEditable():
        if not layer.startEditing():
            raise RuntimeError(f'Could not start editing layer: {layer.name()}')

    feat = QgsFeature(layer.fields())
    feat.setGeometry(geom)
    fields = layer.fields()
    for fname, val in (attributes or {}).items():
        idx = fields.indexOf(fname)
        if idx >= 0:
            feat.setAttribute(idx, val)

    ok_add = layer.addFeature(feat)
    if not ok_add:
        layer.rollBack()
        raise RuntimeError(f'Failed to add feature to layer: {layer.name()}')

    if not layer.commitChanges():
        errs = '; '.join(layer.commitErrors())
        layer.rollBack()
        raise RuntimeError(f'Failed to commit changes to {layer.name()}: {errs}')

    layer.triggerRepaint()
    return int(feat.id())


def update_existing_feature_attributes(
    layer: QgsVectorLayer,
    feature_id: int,
    attributes: dict,
    new_geometry: QgsGeometry = None,
) -> None:
    """
    Update attributes (and optionally regenerated parametric geometry) on an existing
    feature and immediately commit to disk without touching QGIS's edit toolbar.
    """
    if layer is None or not layer.isValid():
        raise RuntimeError('Target vector layer is not valid.')

    if not layer.isEditable():
        if not layer.startEditing():
            raise RuntimeError(f'Could not start editing layer: {layer.name()}')

    fields = layer.fields()
    for fname, val in (attributes or {}).items():
        idx = fields.indexOf(fname)
        if idx >= 0:
            layer.changeAttributeValue(int(feature_id), idx, val)

    if new_geometry is not None and not new_geometry.isNull() and not new_geometry.isEmpty():
        geom = QgsGeometry(new_geometry)
        if QgsWkbTypes.isMultiType(layer.wkbType()) and not geom.isMultipart():
            geom.convertToMultiType()
        layer.changeGeometry(int(feature_id), geom)

    if not layer.commitChanges():
        errs = '; '.join(layer.commitErrors())
        layer.rollBack()
        raise RuntimeError(f'Failed to save feature #{feature_id} on {layer.name()}: {errs}')

    layer.triggerRepaint()


def replace_auto_detected_junctions(
    junction_layer: QgsVectorLayer,
    detected_specs: list,
    type_field: str = 'corridor_type',
    z_rule_field: str = 'z_rule',
    fixed_z_field: str = 'fixed_z',
) -> tuple:
    """
    Atomically refresh auto-detected same-type junctions & slip-lanes inside
    junction_layer while preserving all manually placed or user-edited features
    (roundabouts, laybys, and customized junctions).
    Returns (added_count, preserved_manual_count).
    """
    if junction_layer is None or not junction_layer.isValid():
        raise RuntimeError('Connections layer is not valid.')

    ensure_junction_schema_fields(junction_layer)
    if not junction_layer.isEditable():
        if not junction_layer.startEditing():
            raise RuntimeError(f'Could not start editing layer: {junction_layer.name()}')

    names = set(junction_layer.fields().names())
    delete_ids = []
    preserved_manual = 0
    for feat in junction_layer.getFeatures():
        meta = parse_anchor_meta(feat['anchor_meta'] if 'anchor_meta' in names else '')
        if meta.get('auto_generated', False):
            delete_ids.append(feat.id())
        else:
            preserved_manual += 1

    if delete_ids:
        junction_layer.deleteFeatures(delete_ids)

    fields = junction_layer.fields()
    is_multi = QgsWkbTypes.isMultiType(junction_layer.wkbType())
    added = 0
    for spec in detected_specs:
        ring = spec.get('polygon_ring') or []
        if len(ring) < 4:
            continue
        geom = QgsGeometry.fromPolygonXY([[QgsPointXY(float(p[0]), float(p[1])) for p in ring]])
        if is_multi and not geom.isMultipart():
            geom.convertToMultiType()
        feat = QgsFeature(fields)
        feat.setGeometry(geom)
        attrs = {
            'label': f"Auto {spec['junction_kind'].replace('_', ' ').title()}",
            'junction_kind': spec['junction_kind'],
            type_field: spec['corridor_type'],
            'fillet_radius_m': float(spec.get('fillet_radius_m', 8.0)),
            'fillet_left_m': float(spec.get('fillet_left_m', spec.get('fillet_radius_m', 8.0))),
            'fillet_right_m': float(spec.get('fillet_right_m', spec.get('fillet_radius_m', 8.0))),
            'stem_length_m': float(spec.get('stem_length_m', 0.0)),
            'taper_length_m': float(spec.get('taper_length_m', 18.0)),
            'extra_width_m': float(spec.get('extra_width_m', 8.0)),
            'outer_radius_m': float(spec.get('outer_radius_m', 0.0)),
            'arc_segments': int(spec.get('arc_segments', 6)),
            z_rule_field: spec.get('z_rule', 'blend'),
            fixed_z_field: 0.0,
            'island_surface': spec.get('island_surface', 'dsm'),
            'anchor_meta': json.dumps(spec.get('anchor_meta') or {}),
        }
        for k, v in attrs.items():
            idx = fields.indexOf(k)
            if idx >= 0:
                feat.setAttribute(idx, v)
        if junction_layer.addFeature(feat):
            added += 1

    if not junction_layer.commitChanges():
        errs = '; '.join(junction_layer.commitErrors())
        junction_layer.rollBack()
        raise RuntimeError(f'Failed saving auto-detected junctions: {errs}')

    junction_layer.triggerRepaint()
    return added, preserved_manual


def delete_existing_feature(layer: QgsVectorLayer, feature_id: int) -> None:
    """
    Atomically delete a single feature by FID from layer and immediately commit
    to disk without requiring QGIS's native layer editing toolbar.
    """
    if layer is None or not layer.isValid():
        raise RuntimeError('Target vector layer is not valid.')

    if not layer.isEditable():
        if not layer.startEditing():
            raise RuntimeError(f'Could not start editing layer: {layer.name()}')

    ok_del = layer.deleteFeature(int(feature_id))
    if not ok_del:
        layer.rollBack()
        raise RuntimeError(f'Failed to delete feature #{feature_id} from {layer.name()}.')

    if not layer.commitChanges():
        errs = '; '.join(layer.commitErrors())
        layer.rollBack()
        raise RuntimeError(f'Failed to commit deletion of #{feature_id} on {layer.name()}: {errs}')

    layer.triggerRepaint()


def _norm_layer_src(layer) -> str:
    if layer is None:
        return ''
    try:
        return str(layer.source() or '').strip().replace('\\', '/').lower()
    except Exception:
        return ''


def save_project_layer_bindings(
    line_layer=None,
    poly_layer=None,
    junc_layer=None,
    dtm_layer=None,
    dsm_layer=None,
    aerial_layer=None,
    project=None,
) -> None:
    """Persist bound TerraMesh layer IDs and source URIs inside the active .qgz project."""
    proj = project or QgsProject.instance()
    if proj is None:
        return
    slots = {
        'line': line_layer,
        'poly': poly_layer,
        'junc': junc_layer,
        'dtm': dtm_layer,
        'dsm': dsm_layer,
        'aerial': aerial_layer,
    }
    for key, lyr in slots.items():
        lid = lyr.id() if (lyr is not None and lyr.isValid()) else ''
        lsrc = _norm_layer_src(lyr) if lid else ''
        try:
            proj.writeEntry('terramesh', f'{key}_layer_id', lid)
            proj.writeEntry('terramesh', f'{key}_layer_src', lsrc)
        except Exception:
            pass


def _read_proj_entry(proj, key: str) -> str:
    try:
        res = proj.readEntry('terramesh', key, '')
        if isinstance(res, tuple):
            return str(res[0] or '').strip() if res[1] else ''
        return str(res or '').strip()
    except Exception:
        return ''


def _resolve_saved_layer(proj, key: str, expected_kind: str):
    """
    Resolve a previously saved layer slot by exact ID first, then by normalized source URI.
    expected_kind: 'line' | 'polygon' | 'raster'
    """
    layers_dict = proj.mapLayers() if proj is not None else {}
    saved_id = _read_proj_entry(proj, f'{key}_layer_id')
    saved_src = _read_proj_entry(proj, f'{key}_layer_src').lower()

    def _matches_kind(lyr) -> bool:
        if lyr is None or not lyr.isValid():
            return False
        if expected_kind == 'raster':
            return isinstance(lyr, QgsRasterLayer)
        if not isinstance(lyr, QgsVectorLayer):
            return False
        if expected_kind == 'line':
            return lyr.geometryType() == QgsWkbTypes.LineGeometry
        if expected_kind == 'polygon':
            return lyr.geometryType() == QgsWkbTypes.PolygonGeometry
        return False

    if saved_id and saved_id in layers_dict and _matches_kind(layers_dict[saved_id]):
        return layers_dict[saved_id]
    if saved_src:
        for lyr in layers_dict.values():
            if _matches_kind(lyr) and _norm_layer_src(lyr) == saved_src:
                return lyr
    return None


def discover_terramesh_project_layers(project=None, field_map: dict = None) -> dict:
    """
    Discover existing TerraMesh vector layers (Corridors, Common Areas, Connections)
    and rasters (DTM, DSM, Aerial) inside the active QGIS project.
    Tier A: Saved .qgz bindings (layer ID or normalized source URI).
    Tier B: Scored heuristic matching across layer source table names, TerraMesh
            attribute columns, geometry type, and layer display names.
    """
    proj = project or QgsProject.instance()
    if proj is None:
        return {'line': None, 'poly': None, 'junc': None, 'dtm': None, 'dsm': None, 'aerial': None}

    fm = field_map or {}
    type_f = fm.get('type', 'corridor_type')
    width_f = fm.get('width', 'width_m')
    gap_f = fm.get('sample_gap', 'sample_gap_m')
    dens_f = fm.get('grid_density', 'grid_density_m')
    zrule_f = fm.get('z_rule', 'z_rule')

    found = {
        'line': _resolve_saved_layer(proj, 'line', 'line'),
        'poly': _resolve_saved_layer(proj, 'poly', 'polygon'),
        'junc': _resolve_saved_layer(proj, 'junc', 'polygon'),
        'dtm': _resolve_saved_layer(proj, 'dtm', 'raster'),
        'dsm': _resolve_saved_layer(proj, 'dsm', 'raster'),
        'aerial': _resolve_saved_layer(proj, 'aerial', 'raster'),
    }

    all_layers = list(proj.mapLayers().values())
    vec_lines = [l for l in all_layers if isinstance(l, QgsVectorLayer) and l.isValid() and l.geometryType() == QgsWkbTypes.LineGeometry]
    vec_polys = [l for l in all_layers if isinstance(l, QgsVectorLayer) and l.isValid() and l.geometryType() == QgsWkbTypes.PolygonGeometry]
    rasters = [l for l in all_layers if isinstance(l, QgsRasterLayer) and l.isValid()]

    # Tier B1: Corridor LineStrings
    if found['line'] is None and vec_lines:
        best_l, best_s = None, 0
        for lyr in vec_lines:
            src = _norm_layer_src(lyr)
            nm = (lyr.name() or '').lower()
            cols = set(lyr.fields().names())
            sc = 0
            if 'layername=terramesh_corridors' in src:
                sc += 100
            if 'terramesh' in src or 'terramesh' in nm:
                sc += 25
            if 'corridor' in nm:
                sc += 20
            if type_f in cols:
                sc += 25
            if width_f in cols:
                sc += 20
            if gap_f in cols:
                sc += 10
            if zrule_f in cols:
                sc += 10
            if sc > best_s:
                best_s, best_l = sc, lyr
        if best_s >= 25:
            found['line'] = best_l

    # Tier B2: Connections / Junctions Polygons
    if found['junc'] is None and vec_polys:
        best_j, best_s = None, 0
        for lyr in vec_polys:
            src = _norm_layer_src(lyr)
            nm = (lyr.name() or '').lower()
            cols = set(lyr.fields().names())
            sc = 0
            if 'layername=terramesh_junctions' in src:
                sc += 100
            if 'junction_kind' in cols:
                sc += 55
            if 'anchor_meta' in cols:
                sc += 35
            if 'fillet_radius_m' in cols or 'fillet_left_m' in cols or 'outer_radius_m' in cols:
                sc += 20
            if 'connection' in nm or 'junction' in nm:
                sc += 20
            if 'terramesh' in nm or 'terramesh' in src:
                sc += 10
            if sc > best_s:
                best_s, best_j = sc, lyr
        if best_s >= 30:
            found['junc'] = best_j

    # Tier B3: Common-Area Polygons (explicitly excluding the Connections layer)
    if found['poly'] is None and vec_polys:
        best_p, best_s = None, 0
        for lyr in vec_polys:
            if found['junc'] is not None and lyr.id() == found['junc'].id():
                continue
            src = _norm_layer_src(lyr)
            nm = (lyr.name() or '').lower()
            cols = set(lyr.fields().names())
            if 'junction_kind' in cols or 'layername=terramesh_junctions' in src:
                continue
            sc = 0
            if 'layername=terramesh_polygons' in src:
                sc += 100
            if 'terramesh' in src or 'terramesh' in nm:
                sc += 25
            if 'common' in nm or 'polygon' in nm or 'area' in nm:
                sc += 15
            if type_f in cols:
                sc += 25
            if dens_f in cols:
                sc += 20
            if zrule_f in cols:
                sc += 10
            if sc > best_s:
                best_s, best_p = sc, lyr
        if best_s >= 25:
            found['poly'] = best_p

    # Tier B4: Rasters (DTM / DSM / Aerial)
    if rasters:
        used_r = {l.id() for k in ('dtm', 'dsm', 'aerial') for l in (found[k],) if l is not None}

        def _pick_raster(pos_tokens, neg_tokens):
            best_r, best_s = None, 0
            for r in rasters:
                if r.id() in used_r:
                    continue
                txt = ((r.name() or '') + ' ' + _norm_layer_src(r)).lower()
                sc = sum(20 for t in pos_tokens if t in txt)
                sc -= sum(15 for t in neg_tokens if t in txt)
                if sc > best_s:
                    best_s, best_r = sc, r
            if best_r is not None and best_s > 0:
                used_r.add(best_r.id())
                return best_r
            return None

        if found['dtm'] is None:
            found['dtm'] = _pick_raster(('dtm', 'bare_earth', 'bare-earth', 'bare earth', 'dem', 'terrain'), ('dsm', 'aerial', 'ortho', 'satellite', 'xyz', 'wms'))
        if found['dsm'] is None:
            found['dsm'] = _pick_raster(('dsm', 'surface'), ('dtm', 'aerial', 'ortho', 'satellite', 'xyz', 'wms'))
        if found['aerial'] is None:
            found['aerial'] = _pick_raster(('aerial', 'ortho', 'imagery', 'satellite', 'rgb', 'google', 'bing', 'xyz', 'wms', 'tile'), ('dtm', 'dsm'))

    return found


def _extract_corridors_and_roundabouts_for_migration(junc_layer, corridor_layer, field_map: dict = None) -> tuple:
    """Build lightweight corridor & roundabout tables in junc_layer CRS for spatial legacy promotion."""
    fm = field_map or {}
    type_f = fm.get('type', 'corridor_type')
    width_f = fm.get('width', 'width_m')
    gap_f = fm.get('sample_gap', 'sample_gap_m')
    j_crs = junc_layer.crs() if junc_layer is not None else QgsCoordinateReferenceSystem()

    corridors = []
    if corridor_layer is not None and corridor_layer.isValid():
        c_crs = corridor_layer.crs()
        xf = (
            QgsCoordinateTransform(c_crs, j_crs, QgsProject.instance())
            if j_crs.isValid() and c_crs.isValid() and c_crs != j_crs
            else None
        )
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
            ct = str(feat[type_f]).strip().lower() if type_f in names and feat[type_f] else 'road'
            try:
                w = float(feat[width_f]) if width_f in names and feat[width_f] is not None else 12.0
            except Exception:
                w = 12.0
            try:
                gap = float(feat[gap_f]) if gap_f in names and feat[gap_f] is not None else 12.0
            except Exception:
                gap = 12.0
            parts = g.asMultiPolyline() if g.isMultipart() else [g.asPolyline()]
            for p_idx, part in enumerate(parts):
                pts = [(p.x(), p.y()) for p in part]
                if len(pts) >= 2:
                    corridors.append({
                        'id': f'{feat.id()}_{p_idx}',
                        'fid': int(feat.id()),
                        'corridor_type': ct,
                        'width_m': max(0.5, w),
                        'sample_gap_m': max(0.5, gap),
                        'pts': pts,
                    })

    roundabouts = []
    if junc_layer is not None and junc_layer.isValid():
        for feat in junc_layer.getFeatures():
            names = set(feat.fields().names())
            jk = str(feat['junction_kind']).strip().lower() if 'junction_kind' in names and feat['junction_kind'] else ''
            if jk != 'roundabout':
                continue
            meta = parse_anchor_meta(feat['anchor_meta'] if 'anchor_meta' in names else '')
            ct = str(feat[type_f]).strip().lower() if type_f in names and feat[type_f] else 'road'
            g = feat.geometry()
            outer_pts, inner_pts = [], []
            if g is not None and not g.isNull() and not g.isEmpty():
                polys = g.asMultiPolygon() if g.isMultipart() else [g.asPolygon()]
                if polys and polys[0]:
                    outer_pts = [(p.x(), p.y()) for p in polys[0][0]]
                    if len(polys[0]) > 1:
                        inner_pts = [(p.x(), p.y()) for p in polys[0][1]]
            attrs = {col: feat[col] for col in names}
            _, _, _, rb_meta = promote_legacy_junction_record(
                'roundabout', ct, outer_pts, inner_pts, attrs, meta, [], []
            )
            if 'cx' in rb_meta and 'cy' in rb_meta and 'outer_radius_m' in rb_meta:
                roundabouts.append({
                    'fid': int(feat.id()),
                    'corridor_type': ct,
                    'cx': float(rb_meta['cx']),
                    'cy': float(rb_meta['cy']),
                    'outer_radius_m': float(rb_meta['outer_radius_m']),
                    'inner_radius_m': float(rb_meta.get('inner_radius_m', max(1.5, float(rb_meta['outer_radius_m']) - 8.0))),
                })
    return corridors, roundabouts


_VALID_CONN_KINDS = {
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


def promote_single_junction_feature(
    junc_layer: QgsVectorLayer,
    feat: QgsFeature,
    corridor_layer=None,
    field_map: dict = None,
) -> tuple:
    """
    On-the-fly promotion for a single picked legacy connection feature in Select / Edit.
    Returns (changed: bool, new_j_kind: str, attr_updates: dict, new_meta: dict).
    """
    if junc_layer is None or not junc_layer.isValid() or feat is None:
        return False, '', {}, {}
    fm = field_map or {}
    type_f = fm.get('type', 'corridor_type')
    names = set(feat.fields().names())
    jk = str(feat['junction_kind']).strip().lower() if 'junction_kind' in names and feat['junction_kind'] else ''
    ct = str(feat[type_f]).strip().lower() if type_f in names and feat[type_f] else 'road'
    # Never promote common-area polygons or polygon features lacking an explicit valid junction_kind
    if ct == 'common_area' or jk not in _VALID_CONN_KINDS:
        return False, '', {}, {}
    meta = parse_anchor_meta(feat['anchor_meta'] if 'anchor_meta' in names else '')
    g = feat.geometry()
    outer_pts, inner_pts = [], []
    if g is not None and not g.isNull() and not g.isEmpty():
        polys = g.asMultiPolygon() if g.isMultipart() else [g.asPolygon()]
        if polys and polys[0]:
            outer_pts = [(p.x(), p.y()) for p in polys[0][0]]
            if len(polys[0]) > 1:
                inner_pts = [(p.x(), p.y()) for p in polys[0][1]]
    attrs = {col: feat[col] for col in names}
    corridors, roundabouts = _extract_corridors_and_roundabouts_for_migration(junc_layer, corridor_layer, fm)
    return promote_legacy_junction_record(jk, ct, outer_pts, inner_pts, attrs, meta, corridors, roundabouts)


def upgrade_legacy_junction_features(
    junc_layer: QgsVectorLayer,
    corridor_layer=None,
    field_map: dict = None,
) -> dict:
    """
    Non-destructively promote legacy pre-v4.0 junctions, roundabout arms, and roundabouts
    inside junc_layer so they open directly into live draggable jigs on Select / Edit.
    Preserves existing polygon geometries and custom QGIS layer symbology.
    """
    stats = {'upgraded_junctions': 0, 'upgraded_roundabouts': 0, 'unmatched_legacy': 0}
    if junc_layer is None or not junc_layer.isValid():
        return stats

    fm = field_map or {}
    type_f = fm.get('type', 'corridor_type')
    corridors, roundabouts = _extract_corridors_and_roundabouts_for_migration(junc_layer, corridor_layer, fm)

    pending_updates = []
    for feat in junc_layer.getFeatures():
        names = set(feat.fields().names())
        jk = str(feat['junction_kind']).strip().lower() if 'junction_kind' in names and feat['junction_kind'] else ''
        ct = str(feat[type_f]).strip().lower() if type_f in names and feat[type_f] else 'road'
        if ct == 'common_area' or jk not in _VALID_CONN_KINDS:
            continue
        meta = parse_anchor_meta(feat['anchor_meta'] if 'anchor_meta' in names else '')
        was_v4 = str(meta.get('solver_version', '')) == '4.0'
        g = feat.geometry()
        outer_pts, inner_pts = [], []
        if g is not None and not g.isNull() and not g.isEmpty():
            polys = g.asMultiPolygon() if g.isMultipart() else [g.asPolygon()]
            if polys and polys[0]:
                outer_pts = [(p.x(), p.y()) for p in polys[0][0]]
                if len(polys[0]) > 1:
                    inner_pts = [(p.x(), p.y()) for p in polys[0][1]]
        attrs = {col: feat[col] for col in names}
        changed, new_jk, attr_up, new_meta = promote_legacy_junction_record(
            jk, ct, outer_pts, inner_pts, attrs, meta, corridors, roundabouts
        )
        if changed:
            updates = dict(attr_up)
            updates['anchor_meta'] = json.dumps(new_meta)
            pending_updates.append((int(feat.id()), updates))
            if jk == 'roundabout':
                stats['upgraded_roundabouts'] += 1
            elif not was_v4 and str(new_meta.get('solver_version', '')) == '4.0':
                stats['upgraded_junctions'] += 1
        elif jk not in ('roundabout', 'layby') and not was_v4:
            stats['unmatched_legacy'] += 1

    if pending_updates:
        was_editing = junc_layer.isEditable()
        if not was_editing:
            if not junc_layer.startEditing():
                return stats
        fields = junc_layer.fields()
        for fid, updates in pending_updates:
            for col, val in updates.items():
                idx = fields.indexOf(col)
                if idx >= 0:
                    junc_layer.changeAttributeValue(fid, idx, val)
        if not was_editing:
            junc_layer.commitChanges()

    return stats
