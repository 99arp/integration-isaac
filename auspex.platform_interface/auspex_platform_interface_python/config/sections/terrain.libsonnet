function(settings)
  local terrain_config = {
    // Canonical convention:
    // - lat/lon are the AOI centre in GPS
    // - terrain-local (0,0) is the south-west corner of the generated mesh
    lat: 47.836262,
    lon: 11.614310,
    origin_alt: 0.0,
    yaw_deg: 0.0,
    use_utm: settings.terrain_use_utm,
    use_gps_positions: settings.use_gps_positions,
    pixel_size_m: 1.0,
    aoi_length_m: 999,
    aoi_width_m: 999,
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
  local spacing_x_m = 250.0;
  local spacing_y_m = 250.0;
  local size_w_m = 50.0;
  local size_h_m = 50.0;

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
        area(origin_lat + dlat, origin_lon + dlon),
        area(origin_lat + dlat, origin_lon - dlon),
        area(origin_lat - dlat, origin_lon + dlon),
        area(origin_lat - dlat, origin_lon - dlon),
      ],
      search_areas: [],
      drone_gps: [
        { lat: origin_lat + 0.00005, lon: origin_lon + 0.00005, alt: origin_alt + 1.0 },
        { lat: origin_lat + 0.00010, lon: origin_lon + 0.00010, alt: origin_alt + 1.0 },
      ],
      people_gps: [
        { lat: origin_lat + 0.00012, lon: origin_lon + 0.00008, alt: origin_alt + 0.1 },
        { lat: origin_lat + 0.00014, lon: origin_lon + 0.00009, alt: origin_alt + 0.1 },
        { lat: origin_lat + 0.00016, lon: origin_lon + 0.00010, alt: origin_alt + 0.1 },
        { lat: origin_lat + 0.00018, lon: origin_lon + 0.00011, alt: origin_alt + 0.1 },
        { lat: origin_lat + 0.00020, lon: origin_lon + 0.00012, alt: origin_alt + 0.1 },
      ],
      missing_person_gps: { lat: origin_lat + dlat, lon: origin_lon + dlon, alt: origin_alt + 0.05 },
      missing_person_targets_gps: [
        { lat: origin_lat + dlat, lon: origin_lon + dlon, alt: origin_alt + 0.1 },
        { lat: origin_lat + dlat + 0.00010, lon: origin_lon + dlon + 0.00010, alt: origin_alt + 0.1 },
        { lat: origin_lat + dlat, lon: origin_lon + dlon + 0.00020, alt: origin_alt + 0.1 },
        { lat: origin_lat + dlat - 0.00010, lon: origin_lon + dlon + 0.00010, alt: origin_alt + 0.1 },
      ],
      carter_gps: [
        { lat: origin_lat + 0.00007, lon: origin_lon + 0.00002, alt: origin_alt },
        { lat: origin_lat + 0.00009, lon: origin_lon + 0.00003, alt: origin_alt },
      ],
      people_targets_gps: [
        [
          { lat: origin_lat + 0.00012, lon: origin_lon + 0.00008, alt: origin_alt + 0.1 },
          { lat: origin_lat + 0.00013, lon: origin_lon + 0.00009, alt: origin_alt + 0.1 },
          { lat: origin_lat + 0.00012, lon: origin_lon + 0.00010, alt: origin_alt + 0.1 },
          { lat: origin_lat + 0.00011, lon: origin_lon + 0.00009, alt: origin_alt + 0.1 },
        ],
        [
          { lat: origin_lat + 0.00014, lon: origin_lon + 0.00009, alt: origin_alt + 0.1 },
          { lat: origin_lat + 0.00015, lon: origin_lon + 0.00010, alt: origin_alt + 0.1 },
          { lat: origin_lat + 0.00014, lon: origin_lon + 0.00011, alt: origin_alt + 0.1 },
          { lat: origin_lat + 0.00013, lon: origin_lon + 0.00010, alt: origin_alt + 0.1 },
        ],
      ],
      carter_targets_gps: [
        [
          { lat: origin_lat + 0.00007, lon: origin_lon + 0.00002, alt: origin_alt },
          { lat: origin_lat + 0.00008, lon: origin_lon + 0.00003, alt: origin_alt },
          { lat: origin_lat + 0.00007, lon: origin_lon + 0.00004, alt: origin_alt },
          { lat: origin_lat + 0.00006, lon: origin_lon + 0.00003, alt: origin_alt },
        ],
      ],
    },
  }
