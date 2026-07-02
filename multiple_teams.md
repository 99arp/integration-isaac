# IsaacSim Extension Team Setup


The extension does the following: read the `teams` list, spawn the requested UAVs
and Carters, and put every ROS topic under the right team namespace.

For two ranger teams that means the extension should produce topics like:

```text
/ranger_0/mini1/...
/ranger_0/irobot2/...
/ranger_1/mini1/...
/ranger_1/irobot2/...
```

The ROS side talks to robots as `/<team>/<agent>/...`.

## Profile Shape

The active profile should describe teams directly:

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

Keep agent names, team names, and spawn positions inside the team entries. The
rest of the config should derive from this list.

## Settings

`sections/settings.libsonnet` should flatten the `teams` list into the lists the
rest of the config already consumes:

- `num_drones`
- `num_carters`
- `drone_agent_names`
- `carter_agent_names`
- `drone_team_names`
- `carter_team_names`
- `drone_positions`
- `carter_positions`

That keeps the downstream code list-based while still preserving team ownership
for every generated object.

## Drones and AERO

Each drone needs an AERO platform ID made from its team and agent name:

```jsonnet
aero_platform_id: team + "_" + agent
```

For this setup that gives:

```text
ranger_0_mini1
ranger_1_mini1
```

PX4 vehicle IDs also need to stay unique. The current pattern:

```jsonnet
vehicle_id: settings.uav_vehicle_id_base + i - 1
```

With `uav_vehicle_id_base: 1`, the two UAVs get vehicle IDs `1` and `2`.

AERO follows the drone. If the extension spawns two UAVs, the world manager
should launch two AERO instances, each tied to its own platform ID and PX4
vehicle ID.



The world manager uses the platform ID when launching AUSPEX-AERO, so the AERO
actions should be:

```text
/ranger_0_mini1/fm/takeoff
/ranger_0_mini1/fm/fly_3d

/ranger_1_mini1/fm/takeoff
/ranger_1_mini1/fm/fly_3d
```

The team-facing UAV API is under the team namespace, for example
`/ranger_0/mini1/takeoff` and `/ranger_0/mini1/navigate_to_pose`. The ROS-side
`auspex_aero_bridge` maps those calls to `/ranger_0_mini1/fm/...`.



## ROS Wiring

`sections/ros_wiring.libsonnet` should build namespaces from
`settings.drone_team_names` and `settings.carter_team_names`.

The drone topics should look like:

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

The Carter identifiers should be:

```text
ranger_0/irobot2
ranger_1/irobot2
```


## Carter


- spawn each Carter at its configured position;
- set the team-qualified ROS identifier;
- keep native Carter odom, cmd_vel, and lidar topics intact;

The Carter/Nav2 adapter lives on the ROS side.

## Clock

Make sure generated ROS publishers use
simulation time consistently.


## Sim-Ready 

Once everything has been spawned, the extension publishes `/world_manager/ready` to let the ROS side know it can start sending commands. Gating sim dependent nodes with this is probably a good idea.  UAV takeoff commands or UGV commands before this will be ignored. 