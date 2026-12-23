#!/bin/zsh
# drive.sh <name>                 wheels off: localize + plan only
# drive.sh <name> --live [args]   wheels-off check first; drives only if that passes. args go to drive_node.py (--leg .3, --goal x y, --face x y, --home x y yaw, --need-led)
cd ${0:A:h}/..; [ -f local.env ] && source ./local.env; H=${ROBOT_HOST:?set ROBOT_HOST in robot/local.env (see local.env.example)}; PY=../.venv-arm/bin/python; NAME=$1; shift; HOME_POSE=(--home -1.070 -.799 2.099); export PYTORCH_MPS_LOW_WATERMARK_RATIO=0.5
once(){ local D=runs/$1; shift; mkdir -p $D runs/_live; rm -rf runs/_live/frames
  ssh -tt -L 5599:127.0.0.1:5599 -o ServerAliveInterval=1 -o ServerAliveCountMax=3 $H "docker exec -e LED_HOST=${LED_HOST:-} -it stm32stack bash -lc 'source /opt/ros/humble/setup.bash; cd /tmp/splat; exec python3 -u drive_node.py $HOME_POSE $*'" > $D/console.log 2>&1 & local R=$!
  sleep 6; $PY offboard/vps_client.py > $D/camera_fixes.log 2>&1 & local C=$!
  wait $R; kill $C 2>/dev/null; ssh $H 'docker cp stm32stack:/tmp/splat_drive_log.json /tmp/ >/dev/null; docker cp stm32stack:/tmp/splat_drive_map.npz /tmp/ >/dev/null; docker exec stm32stack pgrep -fa drive_node.py || echo "drive program stopped"'
  scp -q $H:/tmp/splat_drive_log.json $D/log.json; scp -q $H:/tmp/splat_drive_map.npz $D/map.npz; rm -rf $D/frames; mv runs/_live/frames $D/frames 2>/dev/null; $PY tools/post.py $D/log.json ${ROWS:-12}; $PY tools/show.py $D; }
T=$(date +%F)_$NAME
once ${T}_check --limit 20 && $PY tools/check.py runs/${T}_check || exit 1
[[ " $* " == *" --live "* ]] && once $T --limit 230 $*
