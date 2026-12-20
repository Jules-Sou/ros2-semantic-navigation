#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source "$HOME/memoire/install/setup.bash"

echo "========== MISSION N3 : P1 → P4 =========="

ros2 action send_goal \
  /follow_waypoints \
  nav2_msgs/action/FollowWaypoints \
  '{
    poses: [
      {
        header: {frame_id: map},
        pose: {
          position: {x: 3.1896, y: -0.3246, z: 0.0},
          orientation: {z: 0.0, w: 1.0}
        }
      },
      {
        header: {frame_id: map},
        pose: {
          position: {x: 2.6305, y: -1.6432, z: 0.0},
          orientation: {z: 0.0, w: 1.0}
        }
      },
      {
        header: {frame_id: map},
        pose: {
          position: {x: -2.2865, y: -0.6907, z: 0.0},
          orientation: {z: 0.0, w: 1.0}
        }
      },
      {
        header: {frame_id: map},
        pose: {
          position: {x: -4.8190, y: -2.1925, z: 0.0},
          orientation: {z: 0.0, w: 1.0}
        }
      }
    ]
  }' --feedback
