#!/usr/bin/env bash
# Switch the Gazebo camera for recording.  Usage:  ./cam.sh front|side|high|back|top|free
# Offsets are in the robot's frame (x forward, y left, z up, metres) and follow the robot.
set -e
ROBOT=articubot

follow() {
  ign service -s /gui/follow --reqtype ignition.msgs.StringMsg --reptype ignition.msgs.Boolean \
    --timeout 2000 --req "data: \"$1\"" >/dev/null
}
offset() {
  ign service -s /gui/follow/offset --reqtype ignition.msgs.Vector3d --reptype ignition.msgs.Boolean \
    --timeout 2000 --req "x: $1, y: $2, z: $3" >/dev/null
}
move_to() {   # fixed camera pose: x y z qx qy qz qw
  ign service -s /gui/move_to/pose --reqtype ignition.msgs.GUICamera --reptype ignition.msgs.Boolean \
    --timeout 2000 --req "pose: {position: {x: $1, y: $2, z: $3}, orientation: {x: $4, y: $5, z: $6, w: $7}}" >/dev/null
}

case "$1" in
  front) follow $ROBOT; offset 1.8 1.8 1.6 ;;     # front-left 3/4: arm and the table it wipes
  side)  follow $ROBOT; offset 0.0 2.2 1.2 ;;     # side, low: arm reaching over a table
  high)  follow $ROBOT; offset -2.5 0.0 3.0 ;;    # behind and above: driving, mapping, floor
  back)  follow $ROBOT; offset -1.6 0.0 1.2 ;;    # Gazebo's default chase view
  top)   follow "";     move_to 1.0 0.0 13.0 0 0.7071 0 0.7071 ;;   # whole apartment from above
  free)  follow "" ;;                              # stop following, use the mouse
  *) echo "usage: $0 front|side|high|back|top|free"; exit 1 ;;
esac
echo "camera: $1"
