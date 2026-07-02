function(settings)
  {
    // Canonical convention:
    // - lat/lon are the AOI centre in GPS
    // - terrain-local (0,0) is the south-west corner of the generated mesh
    // Set by the integration block at the top of config.jsonnet.
    lat: settings.aoi_lat,
    lon: settings.aoi_lon,
    origin_alt: 0.0,
    origin_is_center: settings.terrain_origin_is_center,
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
    ot_api_key: "", //add key here
    temp_output_dir: settings.cache_root,
    prim_path: "/World/Terrain",
    material_path: "/World/Looks/TerrainMaterial",
    ground_uv_tile_size_m: 10.0,
    ground_materials: [
      {
        name: "GroundAggExposed",
        path: "/World/Looks/GroundAggExposed",
        mdl_url: "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Materials/Base/Natural/Grass_Countryside.mdl",
        sub_id: "Grass_Countryside",
      },
      {
        name: "GroundAggSlightMoss",
        path: "/World/Looks/GroundAggSlightMoss",
        mdl_url: "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Materials/Base/Natural/Sand.mdl",
        sub_id: "Sand",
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
        mdl_url: "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Materials/Base/Natural/Dirt.mdl",
        sub_id: "Dirt",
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
  }
