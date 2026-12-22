<!DOCTYPE qgis PUBLIC 'http://mrcc.com/qgis.dtd' 'SYSTEM'>
<qgis version="3.34.0" styleCategories="Symbology">
  <renderer-v2 type="categorizedSymbol" attr="corridor_type" symbollevels="0" enableorderby="0">
    <categories>
      <category render="true" symbol="0" value="road" label="Road"/>
      <category render="true" symbol="1" value="rail" label="Rail"/>
      <category render="true" symbol="2" value="water" label="Water"/>
      <category render="true" symbol="3" value="utility" label="Utility"/>
      <category render="true" symbol="4" value="footpath" label="Footpath"/>
      <category render="true" symbol="5" value="common_area" label="Common Area"/>
    </categories>
    <symbols>
      <symbol type="fill" name="0" alpha="0.42" clip_to_extent="1">
        <layer class="SimpleFill" enabled="1" pass="0" locked="0">
          <Option type="Map">
            <Option name="color" type="QString" value="#475569"/>
            <Option name="outline_color" type="QString" value="#F59E0B"/>
            <Option name="outline_width" type="QString" value="0.65"/>
            <Option name="outline_width_unit" type="QString" value="MM"/>
            <Option name="style" type="QString" value="solid"/>
          </Option>
        </layer>
        <layer class="GeometryGenerator" enabled="1" pass="0" locked="0">
          <Option type="Map">
            <Option name="SymbolType" type="QString" value="Marker"/>
            <Option name="geometryModifier" type="QString" value="with_variable(&apos;step&apos;, max(0.5, coalesce(&quot;grid_density_m&quot;, 10.0)), with_variable(&apos;th&apos;, radians(coalesce(&quot;grid_rotation_deg&quot;, 0.0) % 180.0), with_variable(&apos;ct&apos;, cos(@th), with_variable(&apos;st&apos;, sin(@th), with_variable(&apos;c0&apos;, make_point(x_min($geometry), y_min($geometry)), with_variable(&apos;org&apos;, coalesce(closest_point(buffer($geometry, -@step * 0.35), @c0), closest_point($geometry, @c0), point_on_surface($geometry), centroid($geometry)), collect_geometries(array_slice(array_filter(array_foreach(generate_series(0, 48), with_variable(&apos;iu&apos;, (@element % 7) - 3, with_variable(&apos;iv&apos;, floor(@element / 7) - 3, make_point(x(@org) + (@iu * @step) * @ct - (@iv * @step) * @st, y(@org) + (@iu * @step) * @st + (@iv * @step) * @ct)))), contains($geometry, @element)), 0, 15)))))))"/>
          </Option>
          <symbol type="marker" name="@0@1" alpha="0.95" clip_to_extent="1">
            <layer class="SimpleMarker" enabled="1" pass="0" locked="0">
              <Option type="Map">
                <Option name="color" type="QString" value="#F59E0B"/>
                <Option name="outline_color" type="QString" value="#FFFFFF"/>
                <Option name="outline_width" type="QString" value="0.35"/>
                <Option name="size" type="QString" value="1.8"/>
                <Option name="size_unit" type="QString" value="MM"/>
              </Option>
            </layer>
          </symbol>
        </layer>
      </symbol>
      <symbol type="fill" name="1" alpha="0.42" clip_to_extent="1">
        <layer class="SimpleFill" enabled="1" pass="0" locked="0">
          <Option type="Map">
            <Option name="color" type="QString" value="#9F1239"/>
            <Option name="outline_color" type="QString" value="#FB7185"/>
            <Option name="outline_width" type="QString" value="0.65"/>
            <Option name="outline_width_unit" type="QString" value="MM"/>
            <Option name="style" type="QString" value="solid"/>
          </Option>
        </layer>
        <layer class="GeometryGenerator" enabled="1" pass="0" locked="0">
          <Option type="Map">
            <Option name="SymbolType" type="QString" value="Marker"/>
            <Option name="geometryModifier" type="QString" value="with_variable(&apos;step&apos;, max(0.5, coalesce(&quot;grid_density_m&quot;, 10.0)), with_variable(&apos;th&apos;, radians(coalesce(&quot;grid_rotation_deg&quot;, 0.0) % 180.0), with_variable(&apos;ct&apos;, cos(@th), with_variable(&apos;st&apos;, sin(@th), with_variable(&apos;c0&apos;, make_point(x_min($geometry), y_min($geometry)), with_variable(&apos;org&apos;, coalesce(closest_point(buffer($geometry, -@step * 0.35), @c0), closest_point($geometry, @c0), point_on_surface($geometry), centroid($geometry)), collect_geometries(array_slice(array_filter(array_foreach(generate_series(0, 48), with_variable(&apos;iu&apos;, (@element % 7) - 3, with_variable(&apos;iv&apos;, floor(@element / 7) - 3, make_point(x(@org) + (@iu * @step) * @ct - (@iv * @step) * @st, y(@org) + (@iu * @step) * @st + (@iv * @step) * @ct)))), contains($geometry, @element)), 0, 15)))))))"/>
          </Option>
          <symbol type="marker" name="@1@1" alpha="0.95" clip_to_extent="1">
            <layer class="SimpleMarker" enabled="1" pass="0" locked="0">
              <Option type="Map">
                <Option name="color" type="QString" value="#FB7185"/>
                <Option name="outline_color" type="QString" value="#FFFFFF"/>
                <Option name="outline_width" type="QString" value="0.35"/>
                <Option name="size" type="QString" value="1.8"/>
                <Option name="size_unit" type="QString" value="MM"/>
              </Option>
            </layer>
          </symbol>
        </layer>
      </symbol>
      <symbol type="fill" name="2" alpha="0.42" clip_to_extent="1">
        <layer class="SimpleFill" enabled="1" pass="0" locked="0">
          <Option type="Map">
            <Option name="color" type="QString" value="#0369A1"/>
            <Option name="outline_color" type="QString" value="#38BDF8"/>
            <Option name="outline_width" type="QString" value="0.65"/>
            <Option name="outline_width_unit" type="QString" value="MM"/>
            <Option name="style" type="QString" value="solid"/>
          </Option>
        </layer>
        <layer class="GeometryGenerator" enabled="1" pass="0" locked="0">
          <Option type="Map">
            <Option name="SymbolType" type="QString" value="Marker"/>
            <Option name="geometryModifier" type="QString" value="with_variable(&apos;step&apos;, max(0.5, coalesce(&quot;grid_density_m&quot;, 10.0)), with_variable(&apos;th&apos;, radians(coalesce(&quot;grid_rotation_deg&quot;, 0.0) % 180.0), with_variable(&apos;ct&apos;, cos(@th), with_variable(&apos;st&apos;, sin(@th), with_variable(&apos;c0&apos;, make_point(x_min($geometry), y_min($geometry)), with_variable(&apos;org&apos;, coalesce(closest_point(buffer($geometry, -@step * 0.35), @c0), closest_point($geometry, @c0), point_on_surface($geometry), centroid($geometry)), collect_geometries(array_slice(array_filter(array_foreach(generate_series(0, 48), with_variable(&apos;iu&apos;, (@element % 7) - 3, with_variable(&apos;iv&apos;, floor(@element / 7) - 3, make_point(x(@org) + (@iu * @step) * @ct - (@iv * @step) * @st, y(@org) + (@iu * @step) * @st + (@iv * @step) * @ct)))), contains($geometry, @element)), 0, 15)))))))"/>
          </Option>
          <symbol type="marker" name="@2@1" alpha="0.95" clip_to_extent="1">
            <layer class="SimpleMarker" enabled="1" pass="0" locked="0">
              <Option type="Map">
                <Option name="color" type="QString" value="#38BDF8"/>
                <Option name="outline_color" type="QString" value="#FFFFFF"/>
                <Option name="outline_width" type="QString" value="0.35"/>
                <Option name="size" type="QString" value="1.8"/>
                <Option name="size_unit" type="QString" value="MM"/>
              </Option>
            </layer>
          </symbol>
        </layer>
      </symbol>
      <symbol type="fill" name="3" alpha="0.42" clip_to_extent="1">
        <layer class="SimpleFill" enabled="1" pass="0" locked="0">
          <Option type="Map">
            <Option name="color" type="QString" value="#6D28D9"/>
            <Option name="outline_color" type="QString" value="#A78BFA"/>
            <Option name="outline_width" type="QString" value="0.65"/>
            <Option name="outline_width_unit" type="QString" value="MM"/>
            <Option name="style" type="QString" value="solid"/>
          </Option>
        </layer>
        <layer class="GeometryGenerator" enabled="1" pass="0" locked="0">
          <Option type="Map">
            <Option name="SymbolType" type="QString" value="Marker"/>
            <Option name="geometryModifier" type="QString" value="with_variable(&apos;step&apos;, max(0.5, coalesce(&quot;grid_density_m&quot;, 10.0)), with_variable(&apos;th&apos;, radians(coalesce(&quot;grid_rotation_deg&quot;, 0.0) % 180.0), with_variable(&apos;ct&apos;, cos(@th), with_variable(&apos;st&apos;, sin(@th), with_variable(&apos;c0&apos;, make_point(x_min($geometry), y_min($geometry)), with_variable(&apos;org&apos;, coalesce(closest_point(buffer($geometry, -@step * 0.35), @c0), closest_point($geometry, @c0), point_on_surface($geometry), centroid($geometry)), collect_geometries(array_slice(array_filter(array_foreach(generate_series(0, 48), with_variable(&apos;iu&apos;, (@element % 7) - 3, with_variable(&apos;iv&apos;, floor(@element / 7) - 3, make_point(x(@org) + (@iu * @step) * @ct - (@iv * @step) * @st, y(@org) + (@iu * @step) * @st + (@iv * @step) * @ct)))), contains($geometry, @element)), 0, 15)))))))"/>
          </Option>
          <symbol type="marker" name="@3@1" alpha="0.95" clip_to_extent="1">
            <layer class="SimpleMarker" enabled="1" pass="0" locked="0">
              <Option type="Map">
                <Option name="color" type="QString" value="#A78BFA"/>
                <Option name="outline_color" type="QString" value="#FFFFFF"/>
                <Option name="outline_width" type="QString" value="0.35"/>
                <Option name="size" type="QString" value="1.8"/>
                <Option name="size_unit" type="QString" value="MM"/>
              </Option>
            </layer>
          </symbol>
        </layer>
      </symbol>
      <symbol type="fill" name="4" alpha="0.42" clip_to_extent="1">
        <layer class="SimpleFill" enabled="1" pass="0" locked="0">
          <Option type="Map">
            <Option name="color" type="QString" value="#047857"/>
            <Option name="outline_color" type="QString" value="#34D399"/>
            <Option name="outline_width" type="QString" value="0.65"/>
            <Option name="outline_width_unit" type="QString" value="MM"/>
            <Option name="style" type="QString" value="solid"/>
          </Option>
        </layer>
        <layer class="GeometryGenerator" enabled="1" pass="0" locked="0">
          <Option type="Map">
            <Option name="SymbolType" type="QString" value="Marker"/>
            <Option name="geometryModifier" type="QString" value="with_variable(&apos;step&apos;, max(0.5, coalesce(&quot;grid_density_m&quot;, 10.0)), with_variable(&apos;th&apos;, radians(coalesce(&quot;grid_rotation_deg&quot;, 0.0) % 180.0), with_variable(&apos;ct&apos;, cos(@th), with_variable(&apos;st&apos;, sin(@th), with_variable(&apos;c0&apos;, make_point(x_min($geometry), y_min($geometry)), with_variable(&apos;org&apos;, coalesce(closest_point(buffer($geometry, -@step * 0.35), @c0), closest_point($geometry, @c0), point_on_surface($geometry), centroid($geometry)), collect_geometries(array_slice(array_filter(array_foreach(generate_series(0, 48), with_variable(&apos;iu&apos;, (@element % 7) - 3, with_variable(&apos;iv&apos;, floor(@element / 7) - 3, make_point(x(@org) + (@iu * @step) * @ct - (@iv * @step) * @st, y(@org) + (@iu * @step) * @st + (@iv * @step) * @ct)))), contains($geometry, @element)), 0, 15)))))))"/>
          </Option>
          <symbol type="marker" name="@4@1" alpha="0.95" clip_to_extent="1">
            <layer class="SimpleMarker" enabled="1" pass="0" locked="0">
              <Option type="Map">
                <Option name="color" type="QString" value="#34D399"/>
                <Option name="outline_color" type="QString" value="#FFFFFF"/>
                <Option name="outline_width" type="QString" value="0.35"/>
                <Option name="size" type="QString" value="1.8"/>
                <Option name="size_unit" type="QString" value="MM"/>
              </Option>
            </layer>
          </symbol>
        </layer>
      </symbol>
      <symbol type="fill" name="5" alpha="0.42" clip_to_extent="1">
        <layer class="SimpleFill" enabled="1" pass="0" locked="0">
          <Option type="Map">
            <Option name="color" type="QString" value="#B45309"/>
            <Option name="outline_color" type="QString" value="#F59E0B"/>
            <Option name="outline_width" type="QString" value="0.65"/>
            <Option name="outline_width_unit" type="QString" value="MM"/>
            <Option name="style" type="QString" value="solid"/>
          </Option>
        </layer>
        <layer class="GeometryGenerator" enabled="1" pass="0" locked="0">
          <Option type="Map">
            <Option name="SymbolType" type="QString" value="Marker"/>
            <Option name="geometryModifier" type="QString" value="with_variable(&apos;step&apos;, max(0.5, coalesce(&quot;grid_density_m&quot;, 10.0)), with_variable(&apos;th&apos;, radians(coalesce(&quot;grid_rotation_deg&quot;, 0.0) % 180.0), with_variable(&apos;ct&apos;, cos(@th), with_variable(&apos;st&apos;, sin(@th), with_variable(&apos;c0&apos;, make_point(x_min($geometry), y_min($geometry)), with_variable(&apos;org&apos;, coalesce(closest_point(buffer($geometry, -@step * 0.35), @c0), closest_point($geometry, @c0), point_on_surface($geometry), centroid($geometry)), collect_geometries(array_slice(array_filter(array_foreach(generate_series(0, 48), with_variable(&apos;iu&apos;, (@element % 7) - 3, with_variable(&apos;iv&apos;, floor(@element / 7) - 3, make_point(x(@org) + (@iu * @step) * @ct - (@iv * @step) * @st, y(@org) + (@iu * @step) * @st + (@iv * @step) * @ct)))), contains($geometry, @element)), 0, 15)))))))"/>
          </Option>
          <symbol type="marker" name="@5@1" alpha="0.95" clip_to_extent="1">
            <layer class="SimpleMarker" enabled="1" pass="0" locked="0">
              <Option type="Map">
                <Option name="color" type="QString" value="#F59E0B"/>
                <Option name="outline_color" type="QString" value="#FFFFFF"/>
                <Option name="outline_width" type="QString" value="0.35"/>
                <Option name="size" type="QString" value="1.8"/>
                <Option name="size_unit" type="QString" value="MM"/>
              </Option>
            </layer>
          </symbol>
        </layer>
      </symbol>
    </symbols>
  </renderer-v2>
</qgis>
