#!/bin/zsh
# Stop the dashboard publisher and any drive program. Run before starting the team's stack: both publish the robot's position.
cd ${0:A:h}/..; [ -f local.env ] && source ./local.env; H=${ROBOT_HOST:?set ROBOT_HOST in robot/local.env}
ssh $H 'docker exec stm32stack pkill -INT -f "^python3 -u drive_node.py"; docker exec stm32stack pkill -f "^python3 /tmp/splat/viz_node.py"; sleep 2; docker exec stm32stack pgrep -fa "viz_node|drive_node" || echo stopped'
