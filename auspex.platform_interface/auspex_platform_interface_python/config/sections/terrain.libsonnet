function(settings)
  local terrain_config = {
    // Canonical convention:
    // - lat/lon are the AOI centre in GPS
    // - terrain-local (0,0) is the south-west corner of the generated mesh
    // Set in the demo block at the top of config.jsonnet (demo.lat / demo.lon).
    lat: settings.aoi_lat,
    lon: settings.aoi_lon,
    origin_alt: 0.0,
    yaw_deg: 0.0,
    use_utm: settings.terrain_use_utm,
    use_gps_positions: settings.use_gps_positions,
    pixel_size_m: 1.0,
    aoi_length_m: settings.aoi_length_m,
    aoi_width_m: settings.aoi_width_m,
    river_width_m: 10.0,
    carve_depth_m: 5.0,
    bank_softness_m: 10.0,
    edge_falloff_m: 0.0,
    edge_falloff_power: 1.6,
    terrain_smooth_sigma_px: 1.6,
    ignore_heightmap: settings.terrain_ignore_heightmap,
    dem_type: "COP30",
    ot_api_key: "68cf219537c227f22ffb6b94b9ba34f4",
    temp_output_dir: settings.cache_root,
    prim_path: "/World/Terrain",
    material_path: "/World/Looks/TerrainMaterial",
    ground_uv_tile_size_m: 10.0,
    ground_materials: [
      {
        name: "GroundAggExposed",
        path: "/World/Looks/GroundAggExposed",
        mdl_url: "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Ground_Aggregate_Exposed.mdl",
        sub_id: "Ground_Aggregate_Exposed",
      },
      {
        name: "GroundAggSlightMoss",
        path: "/World/Looks/GroundAggSlightMoss",
        mdl_url: "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Ground_Aggregate_Exposed.mdl",
        sub_id: "Ground_Aggregate_Slightly_Mossy",
      },
      {
        name: "SoilRocky",
        path: "/World/Looks/SoilRocky",
        mdl_url: "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Materials/Base/Natural/Soil_Rocky.mdl",
        sub_id: "Soil_Rocky",
      },
      {
        name: "GroundAggHeavyMoss",
        path: "/World/Looks/GroundAggHeavyMoss",
        mdl_url: "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Ground/Ground_Aggregate_Exposed.mdl",
        sub_id: "Ground_Aggregate_Heavy_Moss",
      },
    ],
    ground_blend: {
      use_terrain_masks: settings.terrain_use_masks,
      mask_uv_primvar: "terrain_mask_uv",
      mask_randomize_uv: settings.terrain_mask_randomize_uv,
      masks_dir: "terrain_blend_masks",
      name_prefix: "terrain",
      layers: [
        "GroundAggExposed",
        "GroundAggSlightMoss",
        "SoilRocky",
        "GroundAggHeavyMoss",
      ],
      uv_primvar: "st",
      mask_res: 1024,
      base_freq: 3,
      octaves: 5,
      softness: 0.12,
      coverages: [0.26, 0.26, 0.12],
      seed: 117,
      mask_macro_scale: 1.0,
      layer_scales: [1.0, 1.2, 1.4, 1.8],
      write_displacement_volume: settings.terrain_write_displacement_volume,
    },
  };

  local origin_lat = terrain_config.lat;
  local origin_lon = terrain_config.lon;
  local origin_alt = terrain_config.origin_alt;

  local pi = std.acos(-1);
  local deg2rad(x) = x * pi / 180.0;
  local m2degLat(m) = m / 111320.0;
  local m2degLon(m, lat_deg) = m / (111320.0 * std.cos(deg2rad(lat_deg)));

  local alt = origin_alt + 25.0;
  // Search areas scaled to fit within the AOI. Origin is the SW corner, so
  // centre the grid on the AOI mid-point and scale spacing/size to the AOI.
  local aoi_half_lat_m = terrain_config.aoi_length_m / 2.0;
  local aoi_half_lon_m = terrain_config.aoi_width_m / 2.0;
  local spacing_x_m = terrain_config.aoi_width_m * 0.2;
  local spacing_y_m = terrain_config.aoi_length_m * 0.2;
  local size_w_m = terrain_config.aoi_width_m * 0.15;
  local size_h_m = terrain_config.aoi_length_m * 0.15;

  local aoi_clat = origin_lat + m2degLat(aoi_half_lat_m);
  local aoi_clon = origin_lon + m2degLon(aoi_half_lon_m, origin_lat);
  local dlat = m2degLat(spacing_y_m);
  local dlon = m2degLon(spacing_x_m, origin_lat);
  local hlat = m2degLat(size_h_m / 2.0);
  local hlon = m2degLon(size_w_m / 2.0, origin_lat);

  local area(clat, clon) = {
    center: { lat: clat, lon: clon, alt: alt },
    corners: [
      { lat: clat - hlat, lon: clon - hlon, alt: alt },
      { lat: clat - hlat, lon: clon + hlon, alt: alt },
      { lat: clat + hlat, lon: clon + hlon, alt: alt },
      { lat: clat + hlat, lon: clon - hlon, alt: alt },
    ],
    visible: settings.search_area_visible,
  };

  // ── Agent placement, generated from the active preset's counts ──────────
  // Positions are laid out in a grid centred on the AOI and scaled to its
  // size, so ANY agent count works and everything tracks lat/lon. A point is
  // expressed as metre offsets from the AOI centre, then converted to GPS.
  local pt(off_lat_m, off_lon_m, agent_alt) = {
    lat: aoi_clat + m2degLat(off_lat_m),
    lon: aoi_clon + m2degLon(off_lon_m, origin_lat),
    alt: agent_alt,
  };
  // Grid spacing scales with the AOI so agents stay well inside it.
  local spacing_m = terrain_config.aoi_width_m * 0.04;
  // k is 0-based. Lays out n points in a centred square grid; cluster_off_m
  // shifts a whole agent-type group so drones/people/carters don't overlap.
  local grid_off(k, n, cluster_off_lat_m, cluster_off_lon_m) =
    local cols = std.max(1, std.ceil(std.sqrt(n)));
    local row = std.floor(k / cols);
    local col = k - row * cols;
    {
      lat_m: cluster_off_lat_m + (col - (cols - 1) / 2.0) * spacing_m,
      lon_m: cluster_off_lon_m + (row - (cols - 1) / 2.0) * spacing_m,
    };
  // A small square patrol loop (4 waypoints) around a spawn point.
  local loop_targets(off_lat_m, off_lon_m, agent_alt, leg_m) = [
    pt(off_lat_m - leg_m, off_lon_m - leg_m, agent_alt),
    pt(off_lat_m - leg_m, off_lon_m + leg_m, agent_alt),
    pt(off_lat_m + leg_m, off_lon_m + leg_m, agent_alt),
    pt(off_lat_m + leg_m, off_lon_m - leg_m, agent_alt),
  ];

  // Each agent type gets its own cluster offset (metres from AOI centre).
  local drone_cluster = [0.0, 0.0];
  local people_cluster = [spacing_m * 3.0, -spacing_m * 3.0];
  local carter_cluster = [-spacing_m * 3.0, spacing_m * 3.0];
  local leg_m = spacing_m * 0.5;

  local drone_offsets = std.makeArray(
    settings.num_drones,
    function(k) grid_off(k, settings.num_drones, drone_cluster[0], drone_cluster[1])
  );
  local people_offsets = std.makeArray(
    settings.num_people,
    function(k) grid_off(k, settings.num_people, people_cluster[0], people_cluster[1])
  );
  local carter_offsets = std.makeArray(
    settings.num_carters,
    function(k) grid_off(k, settings.num_carters, carter_cluster[0], carter_cluster[1])
  );

  {
    terrain_config: terrain_config,
    placement: {
      origin_lat: origin_lat,
      origin_lon: origin_lon,
      origin_alt: origin_alt,
      glades_gps: [
        { lat: origin_lat + 0.00005, lon: origin_lon + 0.00005, radius_m: 4.0 },
        { lat: origin_lat + 0.00010, lon: origin_lon + 0.00010, radius_m: 4.0 },
      ],
      ponds_gps: [
        { lat: origin_lat + 0.00015, lon: origin_lon + 0.00015, radius_m: 3.0 },
        { lat: origin_lat + 0.00020, lon: origin_lon + 0.00020, radius_m: 3.0 },
      ],
      search_areas_gps: [
        area(aoi_clat + dlat, aoi_clon + dlon),
        area(aoi_clat + dlat, aoi_clon - dlon),
        area(aoi_clat - dlat, aoi_clon + dlon),
        area(aoi_clat - dlat, aoi_clon - dlon),
      ],
      search_areas: [],
      drone_gps: [
        pt(o.lat_m, o.lon_m, origin_alt + 1.0)
        for o in drone_offsets
      ],
      people_gps: [
        pt(o.lat_m, o.lon_m, origin_alt + 0.1)
        for o in people_offsets
      ],
      missing_person_gps: { lat: origin_lat + dlat, lon: origin_lon + dlon, alt: origin_alt + 0.05 },
      missing_person_targets_gps: [
        { lat: origin_lat + dlat, lon: origin_lon + dlon, alt: origin_alt + 0.1 },
        { lat: origin_lat + dlat + 0.00010, lon: origin_lon + dlon + 0.00010, alt: origin_alt + 0.1 },
        { lat: origin_lat + dlat, lon: origin_lon + dlon + 0.00020, alt: origin_alt + 0.1 },
        { lat: origin_lat + dlat - 0.00010, lon: origin_lon + dlon + 0.00010, alt: origin_alt + 0.1 },
      ],
      carter_gps: [
        pt(o.lat_m, o.lon_m, origin_alt)
        for o in carter_offsets
      ],
      people_targets_gps: [
        loop_targets(o.lat_m, o.lon_m, origin_alt + 0.1, leg_m)
        for o in people_offsets
      ],
      carter_targets_gps: [
        loop_targets(o.lat_m, o.lon_m, origin_alt, leg_m)
        for o in carter_offsets
      ],
    },
  }
