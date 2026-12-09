"""nav2_costmap_2d parameters for the rolling local costmap (ROS-free).

Shared by the physical and the practice launches, so the car and the simulator run the same
layers and window settings; only the footprint differs. The tunables come from a profile's
`local_costmap` group. The design decisions below are constants because changing one changes
what the costmap means, and a wrong parameter-file key or default fails silently:

- `plugins` is explicit: the default list loads a static (map) layer that does not exist.
- The frames are `odom` and `base_link`, and the window rolls with the car.
- Unseen space is unknown (-1), not free.
- The obstacle source is `/scan`, marking and clearing, with `inf` returns as clearing rays.
  The height window reaches below base_link because the scan plane sits above it (about
  0.13 m on the car, 0.215 m in the simulator) and the node default (max_obstacle_height 0)
  would drop every return.
- `initial_transform_timeout` is explicit; see INITIAL_TRANSFORM_TIMEOUT_S.
"""

NODE_NAME = 'local_costmap'
NAMESPACE = '/local_costmap'
GLOBAL_FRAME = 'odom'
ROBOT_BASE_FRAME = 'base_link'
SCAN_TOPIC = '/scan'
PLUGINS = ['obstacle_layer', 'inflation_layer']
MIN_OBSTACLE_HEIGHT_M = -0.1
MAX_OBSTACLE_HEIGHT_M = 2.0
# How long activation waits for odom -> base_link before the node gives up. nav2_costmap_2d
# defaults to 60 s, and on timeout the node stays inactive for the rest of the session (no
# respawn, no diagnostic). The EKF publishes odom only after its first wheel or IMU input, so a
# late ESP32 enumeration or a reopening bridge could exceed 60 s. 300 s covers that and still
# ends a session where odom never arrives.
INITIAL_TRANSFORM_TIMEOUT_S = 300.0

# nav2_costmap_2d 1.3.14 (Jazzy, up to the 2026-12 releases) exits with SIGSEGV on every
# SIGINT or SIGTERM once configured, after it logs "Destroying bond", in the destructor of its
# callback group (~Costmap2DROS, after rclcpp::shutdown). It is upstream, harmless to the car,
# and still logged. With ulimit -c unlimited and core_pattern `core` it would leave a core file
# in the launch cwd at every session end, so this launch prefix starts the node with core dumps
# disabled (the crash and its -11 exit stay visible). Drop it once upstream fixes the shutdown.
NO_CORE_DUMP_PREFIX = "bash -c 'ulimit -c 0; exec \"$0\" \"$@\"'"


def footprint_polygon(front, rear, left, right):
    """Counter-clockwise rectangle string like '[[x,y],...]', from base_link (x forward, y left)."""
    corners = [(-rear, -right), (front, -right), (front, left), (-rear, left)]
    return '[' + ','.join(f'[{x!r},{y!r}]' for x, y in corners) + ']'


def local_costmap_parameters(footprint, costmap, *, use_sim_time):
    """Full nav2_costmap_2d parameter dict.

    footprint: mapping with front, rear, left and right distances (metres) from base_link.
    costmap: a profile's `local_costmap` group.
    """
    return {
        'use_sim_time': use_sim_time,
        'autostart_node': True,
        'global_frame': GLOBAL_FRAME,
        'robot_base_frame': ROBOT_BASE_FRAME,
        'rolling_window': True,
        'track_unknown_space': True,
        'always_send_full_costmap': True,
        'width': costmap['width_m'],
        'height': costmap['height_m'],
        'resolution': costmap['resolution_m'],
        'update_frequency': costmap['update_frequency_hz'],
        'publish_frequency': costmap['publish_frequency_hz'],
        'transform_tolerance': costmap['transform_tolerance_s'],
        'initial_transform_timeout': INITIAL_TRANSFORM_TIMEOUT_S,
        'footprint': footprint_polygon(
            footprint['front'], footprint['rear'], footprint['left'], footprint['right']),
        'footprint_padding': costmap['footprint_padding_m'],
        'plugins': list(PLUGINS),
        'obstacle_layer': {
            'plugin': 'nav2_costmap_2d::ObstacleLayer',
            'enabled': True,
            'observation_sources': 'scan',
            'min_obstacle_height': MIN_OBSTACLE_HEIGHT_M,
            'max_obstacle_height': MAX_OBSTACLE_HEIGHT_M,
            'scan': {
                'topic': SCAN_TOPIC,
                'data_type': 'LaserScan',
                'marking': True,
                'clearing': True,
                'inf_is_valid': True,
                'min_obstacle_height': MIN_OBSTACLE_HEIGHT_M,
                'max_obstacle_height': MAX_OBSTACLE_HEIGHT_M,
                'obstacle_max_range': costmap['obstacle_max_range_m'],
                'obstacle_min_range': costmap['obstacle_min_range_m'],
                'raytrace_max_range': costmap['raytrace_max_range_m'],
                'raytrace_min_range': costmap['raytrace_min_range_m'],
                'expected_update_rate': costmap['expected_update_rate_s'],
                'observation_persistence': 0.0,
            },
        },
        'inflation_layer': {
            'plugin': 'nav2_costmap_2d::InflationLayer',
            'inflation_radius': costmap['inflation_radius_m'],
            'cost_scaling_factor': costmap['cost_scaling_factor'],
        },
    }
