#!/bin/zsh
# Copy the driving program into /tmp/splat of the robot's stm32stack container and (re)start the dashboard publisher. Does not touch the team's repo.
cd ${0:A:h}/..; [ -f local.env ] && source ./local.env; H=${ROBOT_HOST:?set ROBOT_HOST in robot/local.env (see local.env.example)}; D=$(mktemp -d)
cp onboard/*.py ../src/nav.py calibration/results/{calib,lcal}.npz data/room.npz $D/; cp ../atlas/living_room_grid.npz $D/grid.npz
ssh $H 'mkdir -p /tmp/splat' && scp -q $D/* $H:/tmp/splat/ && ssh $H 'docker exec stm32stack mkdir -p /tmp/splat && docker cp /tmp/splat/. stm32stack:/tmp/splat/ >/dev/null && docker exec stm32stack pkill -f "^python3 .*viz_node.py"; docker exec -d stm32stack bash -lc "source /opt/ros/humble/setup.bash; exec python3 /tmp/splat/viz_node.py > /tmp/viz.log 2>&1"; echo deployed'; rm -rf $D
