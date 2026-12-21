# -*- coding: utf-8 -*-
"""
Stateless QGIS Processing Algorithm: Build Curvature-Adaptive Corridor Mesh (OBJ).
"""

import json
import os
from qgis.PyQt.QtCore import QCoreApplication
from qgis.core import (
    Qgis,
    QgsProcessing,
    QgsProcessingAlgorithm,
    QgsProcessingException,
    QgsProcessingParameterBoolean,
    QgsProcessingParameterCrs,
    QgsProcessingParameterEnum,
    QgsProcessingParameterFileDestination,
    QgsProcessingParameterNumber,
    QgsProcessingParameterRasterLayer,
    QgsProcessingParameterString,
    QgsProcessingParameterVectorLayer,
)

from .dxf_exporter import write_3d_breaklines_dxf
from .mesh_engine import build_adaptive_curvature_mesh
from .obj_exporter import write_adaptive_crs_obj_bundle
from .styles import DEFAULT_TYPE_BAKE_COLORS


class BuildAdaptiveCorridorMeshAlgorithm(QgsProcessingAlgorithm):
    DTM_RASTER = 'DTM_RASTER'
    DSM_RASTER = 'DSM_RASTER'
    CORRIDOR_LINES = 'CORRIDOR_LINES'
    COMMON_POLYGONS = 'COMMON_POLYGONS'
    JUNCTION_LAYER = 'JUNCTION_LAYER'
    AUTO_DETECT_JUNCTIONS = 'AUTO_DETECT_JUNCTIONS'
    JOIN_WELD_TOLERANCE = 'JOIN_WELD_TOLERANCE'
    AERIAL_RASTER = 'AERIAL_RASTER'
    TARGET_CRS = 'TARGET_CRS'
    EXTERIOR_SURFACE = 'EXTERIOR_SURFACE'
    CURVATURE_THRESHOLD = 'CURVATURE_THRESHOLD'
    MAX_CELL_SIZE = 'MAX_CELL_SIZE'
    MIN_CELL_SIZE = 'MIN_CELL_SIZE'
    TYPE_FIELD = 'TYPE_FIELD'
    WIDTH_FIELD = 'WIDTH_FIELD'
    SAMPLE_GAP_FIELD = 'SAMPLE_GAP_FIELD'
    Z_RULE_FIELD = 'Z_RULE_FIELD'
    FIXED_Z_FIELD = 'FIXED_Z_FIELD'
    GRID_DENSITY_FIELD = 'GRID_DENSITY_FIELD'
    GRID_ROTATION_FIELD = 'GRID_ROTATION_FIELD'
    BLEND_WIDTH_FIELD = 'BLEND_WIDTH_FIELD'
    TEXTURE_MAX_SIZE = 'TEXTURE_MAX_SIZE'
    TEXTURE_FORMAT = 'TEXTURE_FORMAT'
    BAKE_CORRIDORS = 'BAKE_CORRIDORS'
    BAKE_STYLE = 'BAKE_STYLE'
    AERIAL_GREYSCALE = 'AERIAL_GREYSCALE'
    AERIAL_BRIGHTNESS = 'AERIAL_BRIGHTNESS'
    AERIAL_TRANSPARENCY = 'AERIAL_TRANSPARENCY'
    TYPE_COLORS_JSON = 'TYPE_COLORS_JSON'
    WRITE_PRJ = 'WRITE_PRJ'
    EXPORT_DXF_BREAKLINES = 'EXPORT_DXF_BREAKLINES'
    INCLUDE_DXF_CENTERLINES = 'INCLUDE_DXF_CENTERLINES'
    BREAKLINE_COLOR = 'BREAKLINE_COLOR'
    BREAKLINE_LINEWIDTH = 'BREAKLINE_LINEWIDTH'
    OUTPUT_OBJ = 'OUTPUT_OBJ'
    OUTPUT_DXF = 'OUTPUT_DXF'

    def flags(self):
        # Required so QGIS native map renderer & XYZ/WMS tile network requests run safely on the main thread
        no_thread = None
        if hasattr(Qgis, 'ProcessingAlgorithmFlag') and hasattr(Qgis.ProcessingAlgorithmFlag, 'NoThreading'):
            no_thread = Qgis.ProcessingAlgorithmFlag.NoThreading
        elif hasattr(QgsProcessingAlgorithm, 'FlagNoThreading'):
            no_thread = QgsProcessingAlgorithm.FlagNoThreading
        return (super().flags() | no_thread) if no_thread is not None else super().flags()

    def tr(self, text):
        return QCoreApplication.translate('BuildAdaptiveCorridorMeshAlgorithm', text)

    def createInstance(self):
        return BuildAdaptiveCorridorMeshAlgorithm()

    def name(self):
        return 'build_adaptive_corridor_obj'

    def displayName(self):
        return self.tr('Build Curvature-Adaptive Corridor Polyface Mesh (OBJ)')

    def group(self):
        return self.tr('3D Terrain & Corridor Meshes')

    def groupId(self):
        return 'terrain_corridor_meshes'

    def initAlgorithm(self, config=None):
        self.addParameter(QgsProcessingParameterRasterLayer(self.DTM_RASTER, self.tr('Bare-Earth DTM GeoTIFF')))
        self.addParameter(QgsProcessingParameterRasterLayer(self.DSM_RASTER, self.tr('Surface DSM GeoTIFF')))
        self.addParameter(
            QgsProcessingParameterVectorLayer(
                self.CORRIDOR_LINES,
                self.tr('Corridor LineStrings Layer'),
                [QgsProcessing.TypeVectorLine],
                optional=True,
            )
        )
        self.addParameter(
            QgsProcessingParameterVectorLayer(
                self.COMMON_POLYGONS,
                self.tr('Common-Area Polygons Layer'),
                [QgsProcessing.TypeVectorPolygon],
                optional=True,
            )
        )
        self.addParameter(
            QgsProcessingParameterVectorLayer(
                self.JUNCTION_LAYER,
                self.tr('Connections / Junctions / Roundabouts / Laybys Layer'),
                [QgsProcessing.TypeVectorPolygon],
                optional=True,
            )
        )
        self.addParameter(
            QgsProcessingParameterBoolean(
                self.AUTO_DETECT_JUNCTIONS,
                self.tr('Auto-Detect Unauthored Same-Type Corridor Junctions'),
                defaultValue=True,
            )
        )
        self.addParameter(
            QgsProcessingParameterNumber(
                self.JOIN_WELD_TOLERANCE,
                self.tr('Join Seam Vertex Weld Tolerance (m — eliminates tiny overlap slivers at corridor joins)'),
                type=QgsProcessingParameterNumber.Double,
                defaultValue=0.35,
                minValue=0.0,
            )
        )
        self.addParameter(QgsProcessingParameterRasterLayer(self.AERIAL_RASTER, self.tr('Georeferenced Aerial Image')))
        self.addParameter(
            QgsProcessingParameterCrs(
                self.TARGET_CRS,
                self.tr('Confirmed GeoTIFF CRS for OBJ Output'),
                optional=True,
            )
        )
        self.addParameter(
            QgsProcessingParameterEnum(
                self.EXTERIOR_SURFACE,
                self.tr('Exterior Surface Outside Corridors'),
                options=['DSM (Surface)', 'DTM (Bare Earth)'],
                defaultValue=1,
            )
        )
        self.addParameter(
            QgsProcessingParameterNumber(
                self.CURVATURE_THRESHOLD,
                self.tr('Curvature Planar Deviation Tolerance (m — refines outcrops, keeps flat slopes coarse)'),
                type=QgsProcessingParameterNumber.Double,
                defaultValue=0.45,
                minValue=0.02,
            )
        )
        self.addParameter(
            QgsProcessingParameterNumber(
                self.MAX_CELL_SIZE,
                self.tr('Coarse Max Cell Size on Planar Slopes (CRS units)'),
                type=QgsProcessingParameterNumber.Double,
                defaultValue=25.0,
                minValue=1.0,
            )
        )
        self.addParameter(
            QgsProcessingParameterNumber(
                self.MIN_CELL_SIZE,
                self.tr('Fine Min Cell Size on Outcrops & Corridors (CRS units)'),
                type=QgsProcessingParameterNumber.Double,
                defaultValue=3.0,
                minValue=0.25,
            )
        )
        self.addParameter(QgsProcessingParameterString(self.TYPE_FIELD, self.tr('Corridor Type Field'), defaultValue='corridor_type'))
        self.addParameter(QgsProcessingParameterString(self.WIDTH_FIELD, self.tr('Corridor Width Field'), defaultValue='width_m'))
        self.addParameter(QgsProcessingParameterString(self.SAMPLE_GAP_FIELD, self.tr('Corridor Tramline Sample Gap Field'), defaultValue='sample_gap_m'))
        self.addParameter(QgsProcessingParameterString(self.Z_RULE_FIELD, self.tr('Z-Sample Rule Field'), defaultValue='z_rule'))
        self.addParameter(QgsProcessingParameterString(self.FIXED_Z_FIELD, self.tr('Fixed Z Elevation Field'), defaultValue='fixed_z'))
        self.addParameter(QgsProcessingParameterString(self.GRID_DENSITY_FIELD, self.tr('Polygon Uniform Grid Density Field'), defaultValue='grid_density_m'))
        self.addParameter(QgsProcessingParameterString(self.GRID_ROTATION_FIELD, self.tr('Polygon Grid Rotation Field (deg)'), defaultValue='grid_rotation_deg'))
        self.addParameter(QgsProcessingParameterString(self.BLEND_WIDTH_FIELD, self.tr('Legacy Edge Blend Width Field'), defaultValue='blend_width_m'))
        self.addParameter(
            QgsProcessingParameterEnum(
                self.TEXTURE_MAX_SIZE,
                self.tr('Aerial Texture Max Resolution'),
                options=['2048 px', '4096 px', '8192 px'],
                defaultValue=1,
            )
        )
        self.addParameter(
            QgsProcessingParameterEnum(
                self.TEXTURE_FORMAT,
                self.tr('Aerial Texture Format'),
                options=['PNG', 'JPEG'],
                defaultValue=0,
            )
        )
        self.addParameter(
            QgsProcessingParameterEnum(
                self.BAKE_STYLE,
                self.tr('Aerial Texture Bake Style'),
                options=[
                    'None (Aerial Texture Only)',
                    'Design Colours (Styled Corridors & Polygons)',
                    'ByCorridorType (Flat Type Colours)',
                ],
                defaultValue=0,
            )
        )
        self.addParameter(
            QgsProcessingParameterBoolean(
                self.BAKE_CORRIDORS,
                self.tr('Bake Styled Corridors & Polygons onto Aerial Texture (legacy override)'),
                defaultValue=False,
                optional=True,
            )
        )
        self.addParameter(
            QgsProcessingParameterBoolean(
                self.AERIAL_GREYSCALE,
                self.tr('Aerial Mapping Greyscale (keeps corridor/feature colours unchanged)'),
                defaultValue=False,
            )
        )
        self.addParameter(
            QgsProcessingParameterNumber(
                self.AERIAL_BRIGHTNESS,
                self.tr('Aerial Mapping Brightness (-100 to +100%, does not alter corridor/feature paint)'),
                type=QgsProcessingParameterNumber.Double,
                defaultValue=0.0,
                minValue=-100.0,
                maxValue=100.0,
            )
        )
        self.addParameter(
            QgsProcessingParameterNumber(
                self.AERIAL_TRANSPARENCY,
                self.tr('Aerial Mapping Transparency (0-100%, does not fade corridor/feature paint)'),
                type=QgsProcessingParameterNumber.Double,
                defaultValue=0.0,
                minValue=0.0,
                maxValue=100.0,
            )
        )
        self.addParameter(
            QgsProcessingParameterString(
                self.TYPE_COLORS_JSON,
                self.tr('Optional Corridor Type Colours JSON (used by ByCorridorType bake & Auto DXF breaklines)'),
                defaultValue='',
                optional=True,
            )
        )
        self.addParameter(
            QgsProcessingParameterBoolean(
                self.WRITE_PRJ,
                self.tr('Write .prj (WKT) & .crs.json Sidecars'),
                defaultValue=True,
            )
        )
        self.addParameter(
            QgsProcessingParameterBoolean(
                self.EXPORT_DXF_BREAKLINES,
                self.tr('Export Companion 3D Breaklines DXF (.dxf)'),
                defaultValue=True,
            )
        )
        self.addParameter(
            QgsProcessingParameterBoolean(
                self.INCLUDE_DXF_CENTERLINES,
                self.tr('Include Route-Alignment Centrelines in 3D DXF'),
                defaultValue=False,
            )
        )
        self.addParameter(
            QgsProcessingParameterString(
                self.BREAKLINE_COLOR,
                self.tr('3D DXF Breakline Colour (#RRGGBB, blank = auto by corridor type)'),
                defaultValue='#FF5500',
                optional=True,
            )
        )
        self.addParameter(
            QgsProcessingParameterNumber(
                self.BREAKLINE_LINEWIDTH,
                self.tr('3D DXF Breakline Linewidth'),
                type=QgsProcessingParameterNumber.Double,
                defaultValue=0.35,
                minValue=0.05,
                maxValue=10.0,
            )
        )
        self.addParameter(
            QgsProcessingParameterFileDestination(
                self.OUTPUT_OBJ,
                self.tr('Output Wavefront OBJ'),
                fileFilter='Wavefront OBJ (*.obj)',
            )
        )
        self.addParameter(
            QgsProcessingParameterFileDestination(
                self.OUTPUT_DXF,
                self.tr('Optional Custom 3D Breaklines DXF Path'),
                fileFilter='AutoCAD DXF (*.dxf)',
                optional=True,
            )
        )

    def processAlgorithm(self, parameters, context, feedback):
        dtm = self.parameterAsRasterLayer(parameters, self.DTM_RASTER, context)
        dsm = self.parameterAsRasterLayer(parameters, self.DSM_RASTER, context)
        lines = self.parameterAsVectorLayer(parameters, self.CORRIDOR_LINES, context)
        polys = self.parameterAsVectorLayer(parameters, self.COMMON_POLYGONS, context)
        juncs = self.parameterAsVectorLayer(parameters, self.JUNCTION_LAYER, context)
        auto_junc = self.parameterAsBool(parameters, self.AUTO_DETECT_JUNCTIONS, context)
        weld_tol = self.parameterAsDouble(parameters, self.JOIN_WELD_TOLERANCE, context)
        aerial = self.parameterAsRasterLayer(parameters, self.AERIAL_RASTER, context)
        target_crs = self.parameterAsCrs(parameters, self.TARGET_CRS, context)

        if dtm is None or dsm is None or aerial is None:
            raise QgsProcessingException('DTM, DSM, and Aerial raster layers are required.')

        if not target_crs or not target_crs.isValid():
            priority = 'dtm_geotiff'
            primary = dtm if priority == 'dtm_geotiff' else (dsm if priority == 'dsm_geotiff' else aerial)
            target_crs = primary.crs()
            if not target_crs.isValid():
                raise QgsProcessingException('Primary GeoTIFF has no valid CRS.')

        ext_surf = 'dtm' if self.parameterAsEnum(parameters, self.EXTERIOR_SURFACE, context) == 1 else 'dsm'
        tex_max = (2048, 4096, 8192)[self.parameterAsEnum(parameters, self.TEXTURE_MAX_SIZE, context)]
        tex_fmt = 'JPEG' if self.parameterAsEnum(parameters, self.TEXTURE_FORMAT, context) == 1 else 'PNG'
        bake_style_idx = self.parameterAsEnum(parameters, self.BAKE_STYLE, context)
        bake_style_map = ('none', 'design', 'by_corridor_type')
        bake_style = bake_style_map[bake_style_idx] if 0 <= bake_style_idx < len(bake_style_map) else 'none'
        bake_corr = self.parameterAsBool(parameters, self.BAKE_CORRIDORS, context)
        if bake_style == 'none' and bake_corr:
            bake_style = 'design'
        bake_corr = bake_style != 'none'
        type_colors = dict(DEFAULT_TYPE_BAKE_COLORS)
        raw_tc = self.parameterAsString(parameters, self.TYPE_COLORS_JSON, context).strip()
        if raw_tc:
            try:
                parsed_tc = json.loads(raw_tc)
                if isinstance(parsed_tc, dict):
                    for k, v in parsed_tc.items():
                        if k and v and str(v).strip():
                            type_colors[str(k).strip().lower()] = str(v).strip()
            except Exception:
                pass
        out_obj = self.parameterAsFileOutput(parameters, self.OUTPUT_OBJ, context)
        if not out_obj.lower().endswith('.obj'):
            out_obj += '.obj'

        field_map = {
            'type': self.parameterAsString(parameters, self.TYPE_FIELD, context),
            'width': self.parameterAsString(parameters, self.WIDTH_FIELD, context),
            'sample_gap': self.parameterAsString(parameters, self.SAMPLE_GAP_FIELD, context),
            'z_rule': self.parameterAsString(parameters, self.Z_RULE_FIELD, context),
            'fixed_z': self.parameterAsString(parameters, self.FIXED_Z_FIELD, context),
            'grid_density': self.parameterAsString(parameters, self.GRID_DENSITY_FIELD, context),
            'grid_rotation': self.parameterAsString(parameters, self.GRID_ROTATION_FIELD, context),
            'blend_width': self.parameterAsString(parameters, self.BLEND_WIDTH_FIELD, context),
        }

        mesh_data = build_adaptive_curvature_mesh(
            dtm_layer=dtm,
            dsm_layer=dsm,
            corridor_layer=lines,
            polygon_layer=polys,
            aerial_layer=aerial,
            target_crs=target_crs,
            field_map=field_map,
            exterior_surface=ext_surf,
            curvature_threshold=self.parameterAsDouble(parameters, self.CURVATURE_THRESHOLD, context),
            max_cell_size=self.parameterAsDouble(parameters, self.MAX_CELL_SIZE, context),
            min_cell_size=self.parameterAsDouble(parameters, self.MIN_CELL_SIZE, context),
            texture_max_size=tex_max,
            texture_format=tex_fmt,
            output_obj_path=out_obj,
            feedback=feedback,
            bake_corridors=bake_corr,
            bake_style=bake_style,
            aerial_greyscale=self.parameterAsBool(parameters, self.AERIAL_GREYSCALE, context),
            aerial_brightness=self.parameterAsDouble(parameters, self.AERIAL_BRIGHTNESS, context),
            aerial_transparency=self.parameterAsDouble(parameters, self.AERIAL_TRANSPARENCY, context),
            type_colors=type_colors,
            junction_layer=juncs,
            auto_detect_junctions=auto_junc,
            join_weld_tolerance_m=weld_tol,
        )

        res = write_adaptive_crs_obj_bundle(
            mesh_data=mesh_data,
            output_obj_path=out_obj,
            write_prj_sidecar=self.parameterAsBool(parameters, self.WRITE_PRJ, context),
            feedback=feedback,
        )
        out_dxf_written = ''
        if self.parameterAsBool(parameters, self.EXPORT_DXF_BREAKLINES, context):
            custom_dxf = self.parameterAsFileOutput(parameters, self.OUTPUT_DXF, context)
            dxf_path = custom_dxf if (custom_dxf and str(custom_dxf).strip()) else f'{os.path.splitext(out_obj)[0]}_breaklines.dxf'
            if not dxf_path.lower().endswith('.dxf'):
                dxf_path += '.dxf'
            dxf_res = write_3d_breaklines_dxf(
                breaklines=mesh_data.get('breaklines') or [],
                output_dxf_path=dxf_path,
                target_crs=target_crs,
                include_centerlines=self.parameterAsBool(parameters, self.INCLUDE_DXF_CENTERLINES, context),
                breakline_color=self.parameterAsString(parameters, self.BREAKLINE_COLOR, context).strip(),
                breakline_width=self.parameterAsDouble(parameters, self.BREAKLINE_LINEWIDTH, context),
                stitch_tol_xy=max(0.35, float(weld_tol)),
                feedback=feedback,
                type_colors=type_colors,
            )
            out_dxf_written = dxf_res['dxf_path']
        return {
            self.OUTPUT_OBJ: res['obj_path'],
            self.OUTPUT_DXF: out_dxf_written,
            'OUTPUT_MTL': res['mtl_path'],
            'OUTPUT_TEXTURE': res['texture_path'],
            'CONFIRMED_CRS': target_crs.authid(),
        }
