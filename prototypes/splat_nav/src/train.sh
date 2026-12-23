#!/bin/zsh
# train.sh <scan> <init> <tag> <steps> [extra brush args]
cd ${0:A:h}/..; s=$1; i=$2; t=$3; n=$4; shift 4; o=$PWD/work/splat_${s}_$t; mkdir -p $o
exec tools/brush/brush-app-aarch64-apple-darwin/brush_app $PWD/work/ds_${s}_$i --total-steps $n --eval-split-every 8 --eval-every $((n/4)) --export-every $n --export-path $o --export-name final.ply "$@" > $o/train.log 2>&1
