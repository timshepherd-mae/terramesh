# -*- coding: utf-8 -*-
"""
Native QGIS Categorized Map-Unit Symbology Engine.

Styles corridor LineStrings with real-world CRS map-unit stroke widths bound
dynamically to the feature's width attribute (QgsProperty.fromField), colored
by corridor_type (road, rail, water, utility, footpath, common_area).
"""

from qgis.PyQt.QtCore import Qt
from qgis.PyQt.QtGui import QColor
from qgis.core import (
    Qgis,
    QgsCategorizedSymbolRenderer,
    QgsEditorWidgetSetup,
    QgsFillSymbol,
    QgsLineSymbol,
    QgsMarkerSymbol,
    QgsProperty,
    QgsRendererCategory,
    QgsSimpleFillSymbolLayer,
    QgsSimpleLineSymbolLayer,
    QgsSimpleMarkerSymbolLayer,
    QgsSymbolLayer,
    QgsUnitTypes,
)
try:
    from qgis.core import QgsGeometryGeneratorSymbolLayer
except Exception:
    QgsGeometryGeneratorSymbolLayer = None

# 6 confirmed corridor & common-area categories:
# (key, label, fill_hex, accent_hex, default_width_m, line_style, default_z_rule, default_poly_grid_m, default_sample_gap_m)
CORRIDOR_CATEGORIES = [
    ('road', 'Road', '#475569', '#F59E0B', 14.0, 'solid', 'dtm', 8.0, 12.0),
    ('rail', 'Rail', '#9F1239', '#FB7185', 10.0, 'dash', 'dtm', 6.0, 10.0),
    ('water', 'Water', '#0369A1', '#38BDF8', 12.0, 'solid', 'fixed_z', 8.0, 12.0),
    ('utility', 'Utility', '#6D28D9', '#A78BFA', 6.0, 'dash', 'dtm', 10.0, 15.0),
    ('footpath', 'Footpath', '#047857', '#34D399', 4.0, 'dot', 'dtm', 6.0, 8.0),
    ('common_area', 'Common Area', '#B45309', '#F59E0B', 18.0, 'solid', 'dtm', 10.0, 12.0),
]

DEFAULT_SAMPLE_GAPS = {row[0]: float(row[8]) for row in CORRIDOR_CATEGORIES}
DEFAULT_CORRIDOR_WIDTHS = {row[0]: float(row[4]) for row in CORRIDOR_CATEGORIES}
DEFAULT_POLY_DENSITIES = {row[0]: float(row[7]) for row in CORRIDOR_CATEGORIES}

# Default flat type colours for ByCorridorType texture bake & Auto-by-type 3D DXF breaklines
DEFAULT_TYPE_BAKE_COLORS = {
    'road': '#475569',
    'footpath': '#D2B48C',
    'water': '#0369A1',
    'rail': '#FF4500',
    'utility': '#A78BFA',
    'common_area': '#B45309',
}

# Standard CSS3 named colours reference table (name, r, g, b)
_CSS3_NAMED_COLORS = (
    ('black', 0, 0, 0),
    ('dimgray', 105, 105, 105),
    ('gray', 128, 128, 128),
    ('darkgray', 169, 169, 169),
    ('silver', 192, 192, 192),
    ('lightgray', 211, 211, 211),
    ('white', 255, 255, 255),
    ('darkslategray', 47, 79, 79),
    ('slategray', 112, 128, 144),
    ('lightslategray', 119, 136, 153),
    ('steelblue', 70, 130, 180),
    ('dodgerblue', 30, 144, 255),
    ('deepskyblue', 0, 191, 255),
    ('skyblue', 135, 206, 235),
    ('royalblue', 65, 105, 225),
    ('blue', 0, 0, 255),
    ('mediumblue', 0, 0, 205),
    ('navy', 0, 0, 128),
    ('teal', 0, 128, 128),
    ('darkcyan', 0, 139, 139),
    ('cyan', 0, 255, 255),
    ('turquoise', 64, 224, 208),
    ('seagreen', 46, 139, 87),
    ('mediumseagreen', 60, 179, 113),
    ('forestgreen', 34, 139, 34),
    ('green', 0, 128, 0),
    ('limegreen', 50, 205, 50),
    ('olive', 128, 128, 0),
    ('olivedrab', 107, 142, 35),
    ('yellowgreen', 154, 205, 50),
    ('gold', 255, 215, 0),
    ('yellow', 255, 255, 0),
    ('khaki', 240, 230, 140),
    ('wheat', 245, 222, 179),
    ('tan', 210, 180, 140),
    ('burlywood', 222, 184, 135),
    ('sandybrown', 244, 164, 96),
    ('peru', 205, 133, 63),
    ('chocolate', 210, 105, 30),
    ('sienna', 160, 82, 45),
    ('saddlebrown', 139, 69, 19),
    ('brown', 165, 42, 42),
    ('maroon', 128, 0, 0),
    ('darkorange', 255, 140, 0),
    ('orange', 255, 165, 0),
    ('coral', 255, 127, 80),
    ('tomato', 255, 99, 71),
    ('orangered', 255, 69, 0),
    ('red', 255, 0, 0),
    ('crimson', 220, 20, 60),
    ('firebrick', 178, 34, 34),
    ('deeppink', 255, 20, 147),
    ('hotpink', 255, 105, 180),
    ('magenta', 255, 0, 255),
    ('orchid', 218, 112, 214),
    ('plum', 221, 160, 221),
    ('violet', 238, 130, 238),
    ('mediumpurple', 147, 112, 219),
    ('mediumslateblue', 123, 104, 238),
    ('slateblue', 106, 90, 205),
    ('blueviolet', 138, 43, 226),
    ('darkviolet', 148, 0, 211),
    ('purple', 128, 0, 128),
    ('indigo', 75, 0, 130),
    ('lavender', 230, 230, 250),
)


def parse_hex_rgb(hex_color: str) -> tuple:
    """Parse #RRGGBB or #RGB to (normalized_hex, r, g, b)."""
    s = str(hex_color or '#475569').strip().lstrip('#')
    if len(s) == 3:
        s = ''.join(ch * 2 for ch in s)
    if len(s) != 6:
        return ('#475569', 71, 85, 105)
    try:
        r = int(s[0:2], 16)
        g = int(s[2:4], 16)
        b = int(s[4:6], 16)
        return (f'#{s.upper()}', r, g, b)
    except Exception:
        return ('#475569', 71, 85, 105)


def css_color_name_for_hex(hex_color: str) -> tuple:
    """Return (css_name, is_exact_match) for a hex colour against standard CSS3 named colours."""
    _hx, r, g, b = parse_hex_rgb(hex_color)
    best_name = 'slategray'
    best_d2 = float('inf')
    for name, cr, cg, cb in _CSS3_NAMED_COLORS:
        dr = r - cr
        dg = g - cg
        db = b - cb
        d2 = 2 * dr * dr + 4 * dg * dg + 3 * db * db
        if d2 == 0:
            return (name, True)
        if d2 < best_d2:
            best_d2 = d2
            best_name = name
    return (best_name, False)


def format_css_color_label(hex_color: str) -> str:
    """Return a concise reference string containing both Hex and CSS colour codes."""
    hx, r, g, b = parse_hex_rgb(hex_color)
    css_name, exact = css_color_name_for_hex(hx)
    name_tag = css_name if exact else f'~{css_name}'
    return f'{hx} | {name_tag} | rgb({r},{g},{b})'


def contrast_text_hex(hex_color: str) -> str:
    """Pick dark or white button text for high contrast against hex_color."""
    _hx, r, g, b = parse_hex_rgb(hex_color)
    lum = 0.299 * r + 0.587 * g + 0.114 * b
    return '#0F172A' if lum > 142 else '#FFFFFF'


def _map_units_enum():
    if hasattr(Qgis, 'RenderUnit') and hasattr(Qgis.RenderUnit, 'MapUnits'):
        return Qgis.RenderUnit.MapUnits
    return QgsUnitTypes.RenderMapUnits


def _mm_units_enum():
    if hasattr(Qgis, 'RenderUnit') and hasattr(Qgis.RenderUnit, 'Millimeters'):
        return Qgis.RenderUnit.Millimeters
    return QgsUnitTypes.RenderMillimeters


def _stroke_width_property():
    if hasattr(QgsSymbolLayer, 'Property') and hasattr(QgsSymbolLayer.Property, 'StrokeWidth'):
        return QgsSymbolLayer.Property.StrokeWidth
    return QgsSymbolLayer.PropertyStrokeWidth


def _pen_style(name: str):
    pen_enum = getattr(Qt, 'PenStyle', Qt)
    if name == 'dash':
        return getattr(pen_enum, 'DashLine')
    if name == 'dot':
        return getattr(pen_enum, 'DotLine')
    return getattr(pen_enum, 'SolidLine')


def _cap_flat():
    cap_enum = getattr(Qt, 'PenCapStyle', Qt)
    return getattr(cap_enum, 'FlatCap')


def _join_round():
    join_enum = getattr(Qt, 'PenJoinStyle', Qt)
    return getattr(join_enum, 'RoundJoin')


def configure_attribute_form_widgets(layer, type_field='corridor_type', z_rule_field='z_rule'):
    """Attach clean dropdown ValueMap editors for corridor_type and z_rule in QGIS forms."""
    fields = layer.fields()

    type_idx = fields.indexOf(type_field)
    if type_idx >= 0:
        value_map = {label: key for (key, label, *_rest) in CORRIDOR_CATEGORIES}
        layer.setEditorWidgetSetup(
            type_idx,
            QgsEditorWidgetSetup('ValueMap', {'map': value_map}),
        )

    z_idx = fields.indexOf(z_rule_field)
    if z_idx >= 0:
        z_map = {
            'Bare-Earth DTM': 'dtm',
            'Surface DSM': 'dsm',
            'Fixed Constant Z': 'fixed_z',
        }
        layer.setEditorWidgetSetup(
            z_idx,
            QgsEditorWidgetSetup('ValueMap', {'map': z_map}),
        )


def apply_corridor_map_unit_style(
    layer,
    type_field: str = 'corridor_type',
    width_field: str = 'width_m',
    iface=None,
):
    """
    Apply a QgsCategorizedSymbolRenderer to a LineString layer so every corridor
    draws at its exact real-world map-unit width (driven by width_field) and is
    colored by corridor_type over the aerial map canvas.
    """
    map_units = _map_units_enum()
    mm_units = _mm_units_enum()
    prop_stroke = _stroke_width_property()
    categories = []

    for key, label, fill_hex, accent_hex, default_w, line_style, _zr, _gd, _gap in CORRIDOR_CATEGORIES:
        symbol = QgsLineSymbol()
        symbol.deleteSymbolLayer(0)

        # Layer 0: Real-world map-unit corridor strip bound to width_field
        body = QgsSimpleLineSymbolLayer()
        fill_col = QColor(fill_hex)
        fill_col.setAlpha(185)
        body.setColor(fill_col)
        body.setWidth(default_w)
        body.setWidthUnit(map_units)
        body.setPenCapStyle(_cap_flat())
        body.setPenJoinStyle(_join_round())
        body.setDataDefinedProperty(prop_stroke, QgsProperty.fromField(width_field))
        symbol.appendSymbolLayer(body)

        # Layer 1: Crisp accent centerline for visual type identification at any zoom
        center = QgsSimpleLineSymbolLayer()
        center.setColor(QColor(accent_hex))
        center.setWidth(0.6)
        center.setWidthUnit(mm_units)
        center.setPenStyle(_pen_style(line_style))
        symbol.appendSymbolLayer(center)

        categories.append(QgsRendererCategory(key, symbol, label))

    # Fallback category for custom user types
    fallback = QgsLineSymbol()
    fb_layer = fallback.symbolLayer(0)
    fb_col = QColor('#64748B')
    fb_col.setAlpha(165)
    fb_layer.setColor(fb_col)
    fb_layer.setWidth(8.0)
    fb_layer.setWidthUnit(map_units)
    fb_layer.setDataDefinedProperty(prop_stroke, QgsProperty.fromField(width_field))
    categories.append(QgsRendererCategory('', fallback, 'Other Corridor'))

    renderer = QgsCategorizedSymbolRenderer(type_field, categories)
    layer.setRenderer(renderer)
    configure_attribute_form_widgets(layer, type_field=type_field)
    layer.triggerRepaint()
    if iface is not None and hasattr(iface, 'layerTreeView'):
        iface.layerTreeView().refreshLayerSymbology(layer.id())


def _build_polygon_grid_indicator_expression(
    grid_density_field: str = 'grid_density_m',
    grid_rotation_field: str = 'grid_rotation_deg',
) -> str:
    """
    Build a QGIS 3.28+ Geometry Generator expression that renders a compact
    indicative patch of rotated grid points in one corner of each common-area
    polygon to visually describe its grid spacing and rotation angle.
    """
    df = str(grid_density_field or 'grid_density_m').replace('"', '')
    rf = str(grid_rotation_field or 'grid_rotation_deg').replace('"', '')
    return (
        f"""with_variable('step', max(0.5, coalesce("{df}", 10.0)), """
        f"""with_variable('th', radians(coalesce("{rf}", 0.0) % 180.0), """
        """with_variable('ct', cos(@th), """
        """with_variable('st', sin(@th), """
        """with_variable('c0', make_point(x_min($geometry), y_min($geometry)), """
        """with_variable('org', coalesce(closest_point(buffer($geometry, -@step * 0.35), @c0), """
        """closest_point($geometry, @c0), point_on_surface($geometry), centroid($geometry)), """
        """collect_geometries(array_slice(array_filter(array_foreach(generate_series(0, 48), """
        """with_variable('iu', (@element % 7) - 3, """
        """with_variable('iv', floor(@element / 7) - 3, """
        """make_point(x(@org) + (@iu * @step) * @ct - (@iv * @step) * @st, """
        """y(@org) + (@iu * @step) * @st + (@iv * @step) * @ct)))), """
        """contains($geometry, @element)), 0, 15)))))))"""
    )


def apply_polygon_area_style(
    layer,
    type_field: str = 'corridor_type',
    grid_density_field: str = 'grid_density_m',
    grid_rotation_field: str = 'grid_rotation_deg',
    iface=None,
):
    """
    Apply semi-transparent categorized fill + crisp outline + corner indicative
    rotated grid dots to Polygon common-area layers so the underlying aerial
    image stays clearly visible while grid spacing and rotation are immediately legible.
    """
    mm_units = _mm_units_enum()
    grid_expr = _build_polygon_grid_indicator_expression(
        grid_density_field=grid_density_field,
        grid_rotation_field=grid_rotation_field,
    )
    categories = []

    for key, label, fill_hex, accent_hex, *_rest in CORRIDOR_CATEGORIES:
        symbol = QgsFillSymbol()
        symbol.deleteSymbolLayer(0)

        fill_layer = QgsSimpleFillSymbolLayer()
        fill_col = QColor(fill_hex)
        fill_col.setAlpha(95)
        fill_layer.setFillColor(fill_col)
        fill_layer.setStrokeColor(QColor(accent_hex))
        fill_layer.setStrokeWidth(0.75)
        fill_layer.setStrokeWidthUnit(mm_units)
        symbol.appendSymbolLayer(fill_layer)

        if QgsGeometryGeneratorSymbolLayer is not None:
            try:
                gg_layer = QgsGeometryGeneratorSymbolLayer.create({
                    'geometryModifier': grid_expr,
                    'SymbolType': 'Marker',
                })
                if gg_layer is not None:
                    mk_sym = QgsMarkerSymbol()
                    mk_sym.deleteSymbolLayer(0)
                    dot = QgsSimpleMarkerSymbolLayer()
                    dot.setColor(QColor(accent_hex))
                    dot.setStrokeColor(QColor('#FFFFFF'))
                    dot.setStrokeWidth(0.35)
                    dot.setSize(1.8)
                    dot.setSizeUnit(mm_units)
                    mk_sym.appendSymbolLayer(dot)
                    gg_layer.setSubSymbol(mk_sym)
                    symbol.appendSymbolLayer(gg_layer)
            except Exception:
                pass

        categories.append(QgsRendererCategory(key, symbol, label))

    renderer = QgsCategorizedSymbolRenderer(type_field, categories)
    layer.setRenderer(renderer)
    configure_attribute_form_widgets(layer, type_field=type_field)
    layer.triggerRepaint()
    if iface is not None and hasattr(iface, 'layerTreeView'):
        iface.layerTreeView().refreshLayerSymbology(layer.id())


def apply_junction_style(
    layer,
    type_field: str = 'corridor_type',
    iface=None,
):
    """
    Apply categorized semi-transparent fill + crisp accent stroke to the
    terramesh_junctions Polygon layer (T/X-junctions, slip-lanes, roundabouts, laybys).
    """
    mm_units = _mm_units_enum()
    categories = []

    for key, label, fill_hex, accent_hex, *_rest in CORRIDOR_CATEGORIES:
        symbol = QgsFillSymbol()
        symbol.deleteSymbolLayer(0)

        fill_layer = QgsSimpleFillSymbolLayer()
        fill_col = QColor(fill_hex)
        fill_col.setAlpha(150)
        fill_layer.setFillColor(fill_col)
        fill_layer.setStrokeColor(QColor(accent_hex))
        fill_layer.setStrokeWidth(0.65)
        fill_layer.setStrokeWidthUnit(mm_units)
        symbol.appendSymbolLayer(fill_layer)

        categories.append(QgsRendererCategory(key, symbol, f'{label} Connection'))

    renderer = QgsCategorizedSymbolRenderer(type_field, categories)
    layer.setRenderer(renderer)
    configure_attribute_form_widgets(layer, type_field=type_field)

    fields = layer.fields()
    jk_idx = fields.indexOf('junction_kind')
    if jk_idx >= 0:
        layer.setEditorWidgetSetup(
            jk_idx,
            QgsEditorWidgetSetup(
                'ValueMap',
                {
                    'map': {
                        'Curved Junction (T / Y)': 'junction',
                        'Tapered Slip-Lane': 'slip_lane',
                        'Tapered Connector (Corridor <-> Corridor)': 'taper_connector',
                        'Corridor Bend (Filleted Curve)': 'corridor_bend',
                        'Roundabout Slip (Single)': 'roundabout_slip',
                        'Dual Roundabout Slip': 'dual_roundabout_slip',
                        'Roundabout Arm (Legacy)': 'roundabout_arm',
                        'Roundabout': 'roundabout',
                        'Layby / Passing Bay': 'layby',
                    }
                },
            ),
        )
    is_idx = fields.indexOf('island_surface')
    if is_idx >= 0:
        layer.setEditorWidgetSetup(
            is_idx,
            QgsEditorWidgetSetup('ValueMap', {'map': {'Surface DSM': 'dsm', 'Bare-Earth DTM': 'dtm'}}),
        )
    zr_idx = fields.indexOf('z_rule')
    if zr_idx >= 0:
        layer.setEditorWidgetSetup(
            zr_idx,
            QgsEditorWidgetSetup(
                'ValueMap',
                {
                    'map': {
                        'Smooth Blend to Main Edge': 'blend',
                        'Bare-Earth DTM': 'dtm',
                        'Surface DSM': 'dsm',
                        'Fixed Constant Z': 'fixed_z',
                    }
                },
            ),
        )

    layer.triggerRepaint()
    if iface is not None and hasattr(iface, 'layerTreeView'):
        iface.layerTreeView().refreshLayerSymbology(layer.id())
