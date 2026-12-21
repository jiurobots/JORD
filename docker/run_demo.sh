#!/bin/bash
# Run jm_lcd for each descriptor on /data/jord_pcd/$SEQ and score it with PRLine.py.
# PASS criterion (fixed before the first run): every descriptor writes one result line per
# frame, and Scan Context (SC, the reference baseline) reaches max F1 >= ${MIN_F1_SC}.
set -u
SEQ=${SEQ:-01}
DESCRIPTORS=${DESCRIPTORS:-"SC ISC M2DP Iris CSSC NDD ESF BoW3D NDTMC"}
MIN_F1_SC=${MIN_F1_SC:-0.5}
RESULTS=${JORD_RESULTS:-/results}
GT=${GT:-/data/jord_gt/lcd_gt_${SEQ}.txt}
BIN=/catkin_ws/devel/lib/JM_LCD/jm_lcd
PCD_DIR=/data/jord_pcd/${SEQ}

if [ ! -d "$PCD_DIR" ] || [ ! -f "$GT" ]; then
    echo "[demo] missing $PCD_DIR or $GT (see docker/fetch_boreas_subset.py)"
    echo "[demo] RESULT: FAIL"
    exit 1
fi
. /opt/ros/noetic/setup.bash
nframes=$(find "$PCD_DIR" -name '*.pcd' | wc -l)
echo "[demo] sequence $SEQ: $nframes point clouds, ground truth $GT"

declare -A OUTFILE=( [SC]=SC_JORD [ISC]=ISC_JORD [M2DP]=M2DP_JORD [Iris]=Iris_JORD
                     [CSSC]=CSSC_JORD [NDD]=NDD_JORD [ESF]=ESF_JORD [BoW3D]=BoW3D_JORD
                     [NDTMC]=NDTMC_JORD_Force )
ok=1
specs=()
for d in $DESCRIPTORS; do
    out="$RESULTS/${OUTFILE[$d]}_${SEQ}.txt"
    start=$(date +%s)
    "$BIN" -d JORD -s "$SEQ" -n "$d" > "$RESULTS/${d}_stdout.log" 2>&1
    rc=$?
    secs=$(( $(date +%s) - start ))
    lines=0
    [ -f "$out" ] && lines=$(grep -c . "$out")
    echo "[demo] $d: exit $rc, $lines/$nframes result lines, ${secs} s"
    if [ "$rc" -ne 0 ] || [ "$lines" -ne "$nframes" ]; then
        ok=0
        tail -3 "$RESULTS/${d}_stdout.log"
        continue
    fi
    if [ "$d" = BoW3D ]; then specs+=("BoW3D-=$out"); else specs+=("$d=$out"); fi
done

eval_out=$(python3 /opt/jord/docker/evaluate_pr.py "$GT" "${specs[@]}")
echo "$eval_out"
sc_f1=$(echo "$eval_out" | sed -n 's/^\[eval\] SC .*maxF1=\([0-9.]*\).*/\1/p')
if [ -z "$sc_f1" ] || ! python3 -c "import sys; sys.exit(0 if float('$sc_f1') >= $MIN_F1_SC else 1)"; then
    ok=0
fi
echo "[demo] SC max F1 = ${sc_f1:-none} (threshold $MIN_F1_SC)"
if [ "$ok" -eq 1 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
