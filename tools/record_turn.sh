#!/usr/bin/env bash
# Run one long turn of the 7-robot online sim with RViz full screen, record the screen, and log
# CPU/GPU usage + temperatures for the whole run.
#
# Usage: tools/record_turn.sh OUT_DIR [extra launch args...]
# Writes OUT_DIR/{rviz_turn.mp4, sysmon.csv, sim.log, marks.csv, sysmon.png}.
set -u
OUT=${1:?usage: record_turn.sh OUT_DIR [launch args]}
shift
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
HERE=$(cd "$(dirname "$0")" && pwd)
WS=${FRANKA_COORD_WS:-$HOME/franka_coord_ws}
DISP=${DISPLAY:-:1}
RES=$(xdpyinfo -display "$DISP" | awk '/dimensions/{print $2}')

python3 "$HERE/sysmon.py" "$OUT/sysmon.csv" --interval 1.0 &
MON=$!
sleep 5   # idle baseline before the sim starts
T0=$(date +%s.%N)

env -i HOME="$HOME" USER="$USER" TERM=xterm PATH=/usr/bin:/bin DISPLAY="$DISP" \
  XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" bash --noprofile --norc -c \
  "source '$WS/install/setup.bash' && exec ros2 launch franka_coord sim.launch.py mode:=online robot_num:=7 \
   loop:=true route:=tour cycles:=1 hold_time:=2 rviz_fullscreen:=true $*" > "$OUT/sim.log" 2>&1 &
LAUNCH=$!

# Start recording once RViz has come up (its window needs a few seconds to render the robots).
until grep -q "Round 1 (cycle" "$OUT/sim.log" 2>/dev/null || ! kill -0 $LAUNCH 2>/dev/null; do sleep 0.5; done
sleep 1
ffmpeg -hide_banner -loglevel error -y -f x11grab -draw_mouse 0 -framerate 30 -video_size "$RES" -i "$DISP" \
  -c:v h264_nvenc -preset p5 -cq 23 -pix_fmt yuv420p "$OUT/rviz_turn.mp4" < /dev/null &
FF=$!
REC0=$(date +%s.%N)

# Wait for the turn to finish (or fail), then a few seconds at home.
until grep -qE "Finished 1 cycle|did not reach|Failed to call|Deadlock|Blocking" "$OUT/sim.log" \
      || ! kill -0 $LAUNCH 2>/dev/null; do sleep 0.5; done
sleep 3
kill -INT $FF; wait $FF 2>/dev/null
kill -TERM $LAUNCH; wait $LAUNCH 2>/dev/null
sleep 5   # cool-down tail
kill -INT $MON; wait $MON 2>/dev/null

# Round markers (seconds since monitoring started; the monitor started 5 s before T0).
python3 - "$OUT/sim.log" "$OUT/marks.csv" <<'EOF'
import re, sys
first = None
with open(sys.argv[1]) as f, open(sys.argv[2], 'w') as out:
    for line in f:
        m = re.search(r'\[(\d+\.\d+)\] \[goal_sequencer\]: === Round (\d+) .*moving to (\S+ ?\S*)', line)
        if m:
            print(f'{m.group(1)},R{m.group(2)} {m.group(3).split(" [")[0]}', file=out)
EOF
echo "T0=$T0 REC0=$REC0" > "$OUT/times.txt"
grep -E "Finished|ERROR|did not reach" "$OUT/sim.log" | tail -3
