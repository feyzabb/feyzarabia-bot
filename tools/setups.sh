#!/bin/bash
# usage: tools/setups.sh 'json-setup-1' 'json-setup-2' ...   (eval on bench + 20 random seeds)
for s in "$@"; do
  d=$(mktemp -d /tmp/setup-XXXX)
  cp bot.cpp json.hpp bot.json "$d/"
  echo "{\"name\":\"t\",\"setup\":$s}" > "$d/car.json"
  echo "$s $(node tools/eval.ts $d --jobs 3 --n ${N:-20} --quiet 2>&1 | grep SUMMARY)"
  rm -rf "$d"
done
