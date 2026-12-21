# TerraMesh Corridor Authoring (QGIS Plugin v4.6.0)

Simplified 4-tab QGIS dock & Processing plugin with continuous kerb-boundary junction landings (across Corridors, Bends, Tapers, Laybys & neighbouring Junctions), 5-handle sculpted laybys wrapping seamlessly around Junctions/Bends/Tapers (linear straight tapers, interpolated curved tapers, and square-cap ends), initial corridor dotted width-preview cursor with 25px matching-type endpoint snapping & width adoption, ByCorridorType or Design Bake Styles with customizable type colours (also synced to Auto-by-type 3D DXF Breaklines) and aerial-only greyscale, brightness & transparency controls, Constrained Delaunay TIN, and federated Navisworks-ready Wavefront OBJ (Z-Up cm) + AutoCAD 2000 (DXF2000/AC1015 Z-Up m) 3D Breaklines export.

## Installation in QGIS (3.28 – 4.x)

1. Zip the `terramesh_authoring/` directory (keeping `terramesh_authoring/` as the top-level folder inside the archive), **or** copy/symlink `terramesh_authoring/` directly into your QGIS profile's `python/plugins/` folder.
2. In QGIS, open **Plugins → Manage and Install Plugins…**, install from ZIP (or enable **TerraMesh Corridor Authoring** under Installed).
3. Zero external Python `pip` dependencies are required; uses Qt5/Qt6-compatible `qgis.PyQt` APIs.
