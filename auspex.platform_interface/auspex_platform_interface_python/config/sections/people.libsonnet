function(settings, placement)
  local gps_item(list, i) =
    if list != null && std.length(list) >= i then list[i - 1] else null;

  local person_base(stage_prefix, gps, targets) =
    {
      stage_prefix: stage_prefix,
      character_name: "male_adult_police_04",
      lat: gps.lat,
      lon: gps.lon,
      alt: gps.alt,
      spawn_in_glade: settings.people_spawn_in_glade,
      targets_gps: targets,
      loop: settings.people_loop_targets,
      speed: 1.0,
    };

  local person(i) =
    local gps = gps_item(placement.people_gps, i);
    local targets =
      if std.length(placement.people_targets_gps) >= i then placement.people_targets_gps[i - 1] else null;
    person_base("Person_" + std.toString(i), gps, targets);

  {
    people: [person(i) for i in std.range(1, settings.num_people)],
  }
