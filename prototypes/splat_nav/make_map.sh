#!/bin/zsh
# ./make_map.sh <scene> [--splat]   Scene -> scans is set in scenes.json; the first scan defines the map frame. Finished steps are skipped.
set -e; cd ${0:A:h}/src; P=../.venv-arm/bin/python; W=../work; export PYTORCH_ENABLE_MPS_FALLBACK=1 PYTORCH_MPS_LOW_WATERMARK_RATIO=0.5 PYTORCH_MPS_HIGH_WATERMARK_RATIO=0.7
scans=($($P -c "import json,sys;print(*json.load(open('../scenes.json'))[sys.argv[1]])" $1)); mkdir -p $W/feat
for s in $scans; do
  $P extract.py $s
  [[ -f $W/ba_$s.npz ]] || { $P pairs.py $s; $P match.py $W/pairs_$s.txt $W/m_$s; $P ba.py $s m_$s; $P poseqc.py $s }
  [[ -f $W/${s}_lidar.ply ]] || $P dataset.py $s lidar
done
for s in ${scans[2,-1]}; do x=x_${s}__${scans[1]}; [[ -f $W/m_${x}_0.npz ]] || { $P cross_pairs.py $s ${scans[1]}; $P match.py $W/pairs_$x.txt $W/m_$x } ; done
$P build_atlas.py $1
[[ "$2" == --splat ]] && for s in $scans; do $P dataset.py $s full; ./train_final.sh $s full final 7000 --max-splats 1200000 --sh-degree 2 --max-resolution 1600; done
echo "done: atlas/$1.npz"
