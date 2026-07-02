# IsaacSim extension team configuration

This note only covers the IsaacSim extension side. ROS launch fan-out, AMPLE,
team JSONs, and oracle checkpoints live in the integration workspace.

For the extension there should be one canonical branch and one canonical config
path. Do not keep a separate "two drones" or "two teams" extension branch. Do
not keep a legacy single-team compatibility path. One team and two teams should
use the same `teams` list schema:

- one team: `teams` has one entry;
- two teams: `teams` has two entries.

## What the extension must generate

For each configured team, the extension must spawn one independent UAV/Carter
pair and publish its ROS topics under that team's namespace:

```text
/ranger_0/mini1/...
/ranger_0/irobot2/...
/ranger_1/mini1/...
/ranger_1/irobot2/...
```

The important part is not `num_drones` alone. Each generated drone and Carter
must carry the correct team namespace, because the ROS-side stack and AMPLE
address robots as `/<team>/<agent>/...`.

## Config profile

The active profile should describe teams explicitly. This is the only supported
extension config path:

```jsonnet
teams: [
  {
    name: "ranger_0",
    drone_agent_names: ["mini1"],
    carter_agent_names: ["irobot2"],
    drone_positions: [[10.0, 10.0, 0.0]],
    carter_positions: [[12.0, 10.0, 0.0]],
  },
  {
    name: "ranger_1",
    drone_agent_names: ["mini1"],
    carter_agent_names: ["irobot2"],
    drone_positions: [[150.0, 150.0, 0.0]],
    carter_positions: [[148.0, 150.0, 0.0]],
  },
],
```

For a single-team run, use the same shape with one entry:

```jsonnet
teams: [
  {
    name: "chipgt",
    drone_agent_names: ["mini1"],
    carter_agent_names: ["irobot2"],
    drone_positions: [[3.0, 3.0, 0.0]],
    carter_positions: [[3.0, 5.0, 0.0]],
  },
],
```

Do not keep separate top-level fields such as `team_namespace`,
`drone_agent_names`, `carter_agent_names`, `drone_positions`, or
`carter_positions` as an alternate path. Those values should come only from
`teams`.

## Settings flattening

`sections/settings.libsonnet` should flatten the team list into the existing
generated object lists:

- `num_drones`: total number of UAV agents across all teams.
- `num_carters`: total number of Carter agents across all teams.
- `drone_agent_names`: flattened UAV agent names.
- `carter_agent_names`: flattened Carter agent names.
- `drone_team_names`: team name for each flattened UAV.
- `carter_team_names`: team name for each flattened Carter.
- `drone_positions`: flattened UAV spawn positions.
- `carter_positions`: flattened Carter spawn positions.

This gives the rest of the config pipeline one list-based representation while
still preserving which team owns each agent.

## Drone generation

`sections/drones.libsonnet` must use the per-drone team name for AERO platform
IDs:

```jsonnet
aero_platform_id: team + "_" + agent
```

For the two-team case this gives:

```text
ranger_0_mini1
ranger_1_mini1
```

PX4 vehicle IDs must remain unique. The existing pattern is fine:

```jsonnet
vehicle_id: settings.uav_vehicle_id_base + i - 1
```

With `uav_vehicle_id_base: 1`, two configured teams get UAV vehicle IDs `1` and
`2`.

## ROS wiring

`sections/ros_wiring.libsonnet` must build namespaces from the per-agent team
name, not from a single global `settings.team_namespace`.

Required generated UAV topics include:

```text
/ranger_0/mini1/pose
/ranger_0/mini1/odometry
/ranger_0/mini1/odom
/ranger_0/mini1/is_flying
/ranger_0/mini1/front_camera/image_raw

/ranger_1/mini1/pose
/ranger_1/mini1/odometry
/ranger_1/mini1/odom
/ranger_1/mini1/is_flying
/ranger_1/mini1/front_camera/image_raw
```

Required Carter identifiers include:

```text
ranger_0/irobot2
ranger_1/irobot2
```

Those identifiers must be applied to the spawned ROS2 Carter USD so Isaac
publishes and consumes native Carter topics under the correct namespace.

## Carter behavior

Do not add a heavy adapter in the extension for two teams. The extension should
keep using the native ROS2 Carter USD behavior:

- spawn each Carter in the correct position;
- set the per-team ROS namespace/identifier;
- keep the native Carter odom/cmd_vel/lidar topics intact;
- publish the lidar static TF only if the current single-team config already
  does so.

The ROS-side Carter/Nav2 bridge remains outside the extension.

## Clock

Do not reintroduce a custom Python ROS clock publisher for this. Two-team
support should keep the same IsaacSim clock ownership as the single-team setup.
The extension-side requirement is only that all generated ROS publishers use
simulation time consistently.

## Validation

Render the Jsonnet config without writing `config.json`:

```bash
jsonnet auspex.platform_interface/auspex_platform_interface_python/config/config.jsonnet >/tmp/two_team_config.json
```

Check these values in the rendered output:

- two entries under `objects.drones`;
- two entries under `objects.carters`;
- `ranger_0/mini1` and `ranger_1/mini1` ROS identifiers;
- `ranger_0/irobot2` and `ranger_1/irobot2` Carter identifiers;
- AERO platform IDs `ranger_0_mini1` and `ranger_1_mini1`;
- PX4 vehicle IDs `1` and `2`;
- no generated `config/config.json` changes committed.

The extension implementation should make these changes on the normal extension
branch, not on a separate two-team branch:

- `config/profiles/integration_config.libsonnet`
- `config/sections/settings.libsonnet`
- `config/sections/drones.libsonnet`
- `config/sections/ros_wiring.libsonnet`
