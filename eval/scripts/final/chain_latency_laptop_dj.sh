#!/bin/bash
# Laptop latency, part 2 (1/12): DOALS + JRDB, same setup as chain_latency_laptop.sh (paper-v2 220a266 + _v2 cfgs, lab runners,
# one rep, same gate/manifest). Outputs NAS derived/sins_latency_laptop/<ds>, scores eval/results/latency_laptop/<ds>.
cd $(dirname $0)/../../..
N=/mnt/nas-imperatore/datasets_SINS/derived
run() { local ds=$1 prof=$2; shift 2
  DRY=0 TAG=LT2 REPS=1 PROF=$prof NO=$N/sins_latency_laptop/$ds RES=eval/results/latency_laptop/$ds \
    bash eval/scripts/final/run_final.sh $ds "$@"; }
echo "$(date +%T) start"
run doals doals_v2 hauptgebaeude_1 hauptgebaeude_2 niederdorf_1 niederdorf_2 station_1 station_2 shopville_1 shopville_2; echo "$(date +%T) doals done"
run jrdb jrdb_v2 forbes huangb packard2 tressider2 clark0 clark1; echo "$(date +%T) jrdb done"
echo "$(date +%T) ALL DONE"
