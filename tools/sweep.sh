#!/bin/bash
# usage: tools/sweep.sh VAR v1 v2 ... (extra env passes through)
var=$1; shift
for v in "$@"; do
  echo "$var=$v $(env $var=$v node tools/eval.ts . --jobs 4 --quiet 2>&1 | grep SUMMARY)"
done
