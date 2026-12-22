# TerraMesh Corridor Authoring

**Version:** 4.6.2 | **QGIS:** 3.28–4.99 (Qt5 & Qt6 safe via `qgis.PyQt`)  
**Zero external pip dependencies** — uses QGIS built-in `osgeo.gdal`, `osgeo.ogr`, and `numpy`.

## Simplified 4-Tab Dock Workspace

1. **1. Draw**:
   - Pick any of the 6 color-coded element types (`Road`, `Rail`, `Water`, `Utility`, `Footpath`, `Common Area`) or 3 same-type connection tools (`Junction / Slip`, `Roundabout`, `Layby`).
   - **Pair-Selected Alignment-Driven Junctions**: Click 2 existing same-type elements (Corridor + Corridor, OR Roundabout + Corridor); both highlight on the map (Amber = Host, Cyan = Joining Branch). Width is adopted from the joining branch, Host/Branch roles auto-detect with a one-click **Swap Host / Branch** button, and the landing point slides along the host edge or roundabout rim via draggable handle(s).
   - **Dedicated Dual Roundabout-Slip Mode**: Anchors flush to the branch corridor's outer left/right edges, uses your custom **Dual Slip Width (m)**, exposes **2 independent draggable landing handles** on the roundabout outer rim, cleanly intersects & welds the inner overlap near the branch centreline, and extracts the splitter-island kerb as a polygon hole with retained DTM/DSM island terrain.
   - **Commit-Only Finalization**: Junction edits finalize strictly when you click **Commit / Save** (double-click, right-click, Enter, and handle release never prematurely commit).
   - Change **Left Fillet (m)**, **Right Fillet (m)**, and **Dual Slip Width (m)** live during creation or while editing any committed junction via **Select / Edit**.
2. **2. Build & Export**:
   - Select DTM, DSM, and Aerial imagery (local GeoTIFF or online Google Satellite XYZ / WMS / WMTS), confirm the GeoTIFF CRS, and click **Build Mesh & Export CRS OBJ** (with optional companion 3D Breaklines DXF) or **Export 3D Breaklines DXF Only...**.
    - At mesh build time, route-aligned junctions sample LHS, Centre, and RHS at `0.5 × branch sample gap` with independent C¹ Hermite Z-interpolation, every corridor/junction/roundabout/island edge is enforced as a constrained breakline inside the Constrained Delaunay TIN (preventing stray triangles from crossing carriageways), and the exact same cleaned 3D breaklines export to AutoCAD 2000 (`DXF2000 / AC1015`) 3D `POLYLINE` DXF in Z-Up Meters, federating 1:1 with the Z-Up Centimeters OBJ.
3. **3. Settings**:
   - Granular under-the-bonnet controls for curvature planar deviation, coarse/fine cell bounds, junction/fillet/roundabout kernel defaults, **Join Vertex Weld Tolerance (m)**, exterior surface (`dsm`/`dtm`), `.prj`/`.crs.json` sidecars, DXF centerline inclusion, and live rubberband jig toggles.
4. **4. Overflow**:
   - Manual GeoPackage creation (Corridors + Common Areas + Connections), existing vector layer pickers, map-unit categorized styling, and custom attribute column-name overrides.
