ros2 action send_goal /drone_1/fm/takeoff auspex_aero_msgs/action/Takeoff \
'{height_agl_m: 8.0}' --feedback

ros2 action send_goal /drone_1/fm/land auspex_aero_msgs/action/Land '{}' --feedback

ros2 action send_goal /drone_2/fm/fly_2d auspex_aero_msgs/action/Fly2D \
'{target_lat_deg: 47.836372, target_lon_deg: 11.614320, speed_m_s: 3.0, heading_offset_deg: 0.0, goal_yaw_deg: 0.0}' --feedback

ros2 action send_goal /drone_1/fm/fly_3d auspex_aero_msgs/action/Fly3D \
'{target_lat_deg: 47.836342, target_lon_deg: 11.614360, target_alt_amsl_m: 15.0, speed_m_s: 3.0, heading_offset_deg: 0.0, goal_yaw_deg: 0.0}' --feedback

# bridge

  python3 webots_skillsets/uav_ranger/uav_ranger_manager/scripts/auspex_aero_bridge.py --ros-args -r '~/takeoff:=/drone_1/fm/takeoff' -r '~/land:=/drone_1/fm/land' -r '~/fly_3d:=/drone_1/fm/fly_3d'

NAMED NODE

  python3 webots_skillsets/uav_ranger/uav_ranger_manager/scripts/auspex_aero_bridge.py --ros-args  -r '__node:=aero_bridge_test'  -r '~/takeoff:=/drone_1/fm/takeoff' -r '~/land:=/drone_1/fm/land' -r '~/fly_3d:=/drone_1/fm/fly_3d'


ros2 service call /auspex_aero_bridge/takeoff_bridge std_srvs/srv/Trigger '{}'

ros2 service call /auspex_aero_bridge/land_bridge std_srvs/srv/Trigger '{}'

ros2 action send_goal /auspex_aero_bridge/navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: "map"}, pose: {position: {x: 47.836342, y: 11.614360, z: 15.0}, orientation: {w: 1.0}}}}' --feedback





# Carter: 


ros2 service call /world_manager/add simulation_interfaces/srv/SpawnEntity \
'{uri: carter, name: carter_runtime, entity_namespace: carter_1 resource_string: "{\"lat\":47.836292,\"lon\":11.614310,\"alt\":0.0,\"init_yaw\":0.0,\"control_mode\":\"ros2\",\"spawn_in_glade\":false}"}'

ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
'{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'

ros2 service call /world_manager/remove simulation_interfaces/srv/DeleteEntity \
'{entity: carter_runtime}'