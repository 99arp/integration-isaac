// config.jsonnet

local integrationConfig = import 'profiles/integration_config.libsonnet';
local settingsSection = import 'sections/settings.libsonnet';
local runtimeSection = import 'sections/runtime.libsonnet';
local terrainSection = import 'sections/terrain.libsonnet';
local placementSection = import 'sections/placement.libsonnet';
local droneSection = import 'sections/drones.libsonnet';
local peopleSection = import 'sections/people.libsonnet';
local carterSection = import 'sections/carters.libsonnet';
local forestSection = import 'sections/forest.libsonnet';
local rosWiringSection = import 'sections/ros_wiring.libsonnet';
local sceneDefaultsSection = import 'sections/scene_defaults.libsonnet';
local staticPropsSection = import 'sections/static_props.libsonnet';

local settings = settingsSection(integrationConfig);
local terrainConfig = terrainSection(settings);
local terrain = { terrain_config: terrainConfig };
local placement = placementSection(settings, terrainConfig);
local droneConfigRaw = droneSection(settings, placement);
local peopleRaw = peopleSection(settings, placement);
local cartersRaw = carterSection(settings, placement);
local forestConfig = forestSection(settings, terrain, placement);
local actors = rosWiringSection(settings, droneConfigRaw, peopleRaw, cartersRaw);
local staticProps = staticPropsSection(settings, integrationConfig);
local runtimeConfig = runtimeSection(settings);
local sceneDefaults = sceneDefaultsSection(settings, droneConfigRaw.camera_defaults);

runtimeConfig + sceneDefaults + {
  objects: {
    drones: actors.drones,
    people: actors.people,
    carters: actors.carters,
    animals: staticProps.animals,
    objects: staticProps.objects,
    forest: forestConfig,
    terrain_config: terrain.terrain_config,
  },
}
