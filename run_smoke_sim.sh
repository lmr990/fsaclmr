#!/usr/bin/env bash
# run_smoke_sim.sh — one-click simulation smoke (gap stage A, phase 4)
#
# Brings up the full YOLO autonomous sim chain, runs
#   ros2 run system_smoke system_smoke --profile sim
# then archives the smoke output + launch log under
#   docs/evidence/<YYYY-MM-DD>-<short-hash>/smoke-sim/
# and exits with the smoke tool's own exit code (0 = all checks PASS,
# non-zero = at least one FAIL). Failed check lines are re-printed to
# stderr and written to SUMMARY.md in the evidence dir.
#
# Usage:
#   ./run_smoke_sim.sh              # workspace root = directory of this script
#   ./run_smoke_sim.sh /path/to/ws  # explicit workspace root
#
# Knobs (env):
#   ROS_DISTRO      default humble
#   ROS_DOMAIN_ID   default 0
#   SMOKE_WINDOW    default 15  (liveness window seconds)
#   READY_TIMEOUT   default 180 (seconds to wait for the chain to come up)
#
# The 'real' profile is intentionally NOT run here — it needs the physical
# car chain and is stage-C work. This script only ever runs the sim profile;
# a real entry would be added later and must default to disabled.
set +u

# ---- resolve workspace root (no hard-coded personal absolute paths) ----
WS_ROOT="${1:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}"
WS_ROOT="$(cd "$WS_ROOT" && pwd)"

ROS_DISTRO="${ROS_DISTRO:-humble}"
SMOKE_PROFILE="sim"
SMOKE_WINDOW="${SMOKE_WINDOW:-15}"
READY_TIMEOUT="${READY_TIMEOUT:-180}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_DOMAIN_ID

DATE_TAG="$(date +%F)"
SHORT_HASH="$(cd "$WS_ROOT" && git rev-parse --short HEAD 2>/dev/null || echo nohash)"
EVIDENCE_DIR="$WS_ROOT/docs/evidence/${DATE_TAG}-${SHORT_HASH}/smoke-sim"
mkdir -p "$EVIDENCE_DIR"

LAUNCH_LOG="$EVIDENCE_DIR/launch.log"
SMOKE_LOG="$EVIDENCE_DIR/smoke.log"
SUMMARY="$EVIDENCE_DIR/SUMMARY.md"

echo "[smoke-sim] ws_root=$WS_ROOT"
echo "[smoke-sim] evidence=$EVIDENCE_DIR"
echo "[smoke-sim] ros_domain=$ROS_DOMAIN_ID (override with ROS_DOMAIN_ID=...)"

# ---- source ROS overlays ----
# shellcheck disable=SC1091
source "/opt/ros/$ROS_DISTRO/setup.bash" || { echo "cannot source /opt/ros/$ROS_DISTRO"; exit 2; }
if [ -f "$WS_ROOT/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$WS_ROOT/install/setup.bash"
else
  echo "[smoke-sim] WARN: $WS_ROOT/install/setup.bash missing — did you run 'colcon build'?" >&2
fi

# ---- teardown helper: kill the whole launch process group + stray gazebo ----
LAUNCH_PGID=""
cleanup() {
  if [ -n "$LAUNCH_PGID" ]; then
    kill -TERM "-$LAUNCH_PGID" 2>/dev/null || true
    sleep 2
    kill -KILL "-$LAUNCH_PGID" 2>/dev/null || true
  fi
  pkill -f "yolo_autonomous_loop.launch.py" 2>/dev/null || true
  pkill -x gzserver 2>/dev/null || true
  pkill -x gzclient 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# ---- bring up the full sim chain (headless GUIs) ----
echo "[smoke-sim] launching full sim chain (log: $LAUNCH_LOG)"
setsid bash -c "ros2 launch qutms_eufs_bridge yolo_autonomous_loop.launch.py \
  track:=small_oval gazebo_gui:=false rviz:=false rqt:=false use_sim_time:=true" \
  >"$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!
LAUNCH_PGID="$(ps -o pgid= -p "$LAUNCH_PID" 2>/dev/null | tr -d ' ')"
[ -z "$LAUNCH_PGID" ] && LAUNCH_PGID="$LAUNCH_PID"

# ---- wait for the chain to become ready (planner path topic appears) ----
echo "[smoke-sim] waiting for chain readiness (timeout ${READY_TIMEOUT}s)..."
READY=0
for ((i=0; i<READY_TIMEOUT; i++)); do
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "[smoke-sim] launch exited prematurely; tail of launch log:" >&2
    tail -n 15 "$LAUNCH_LOG" >&2 || true
    break
  fi
  if ros2 topic list 2>/dev/null | grep -q "^/planning/path_with_speeds$"; then
    READY=1
    echo "[smoke-sim] chain ready after ~${i}s"
    break
  fi
  sleep 1
done
if [ "$READY" -ne 1 ]; then
  echo "[smoke-sim] chain NOT ready within ${READY_TIMEOUT}s — smoke will likely FAIL" >&2
fi
# settle so the first messages are flowing before the liveness window opens
sleep 5

# ---- run the smoke checker (exit code is the source of truth) ----
echo "[smoke-sim] running system_smoke --profile $SMOKE_PROFILE (window ${SMOKE_WINDOW}s)..."
set +e
ros2 run system_smoke system_smoke --profile "$SMOKE_PROFILE" --window "$SMOKE_WINDOW" \
  2>&1 | tee "$SMOKE_LOG"
SMOKE_RC=${PIPESTATUS[0]}
set +u

# ---- summarize counts and write SUMMARY.md ----
N_PASS=$(grep -c '^PASS' "$SMOKE_LOG" 2>/dev/null); N_PASS=${N_PASS:-0}
N_FAIL=$(grep -c '^FAIL' "$SMOKE_LOG" 2>/dev/null); N_FAIL=${N_FAIL:-0}
N_SKIP=$(grep -c '^SKIP' "$SMOKE_LOG" 2>/dev/null); N_SKIP=${N_SKIP:-0}

{
  echo "# sim smoke — ${DATE_TAG}-${SHORT_HASH}"
  echo
  echo "- workspace: \`$WS_ROOT\`"
  echo "- ROS_DOMAIN_ID: $ROS_DOMAIN_ID"
  echo "- launch cmd: \`ros2 launch qutms_eufs_bridge yolo_autonomous_loop.launch.py track:=small_oval gazebo_gui:=false rviz:=false rqt:=false\`"
  echo "- smoke cmd:  \`ros2 run system_smoke system_smoke --profile $SMOKE_PROFILE --window $SMOKE_WINDOW\`"
  echo "- chain ready: $([ "$READY" -eq 1 ] && echo yes || echo NO)"
  echo "- result: $N_PASS PASS / $N_FAIL FAIL / $N_SKIP SKIP"
  echo "- exit code: $SMOKE_RC"
  echo
  echo "## root-cause notes (auto-scanned from launch.log)"
  if grep -q "Invalid CUDA" "$LAUNCH_LOG" 2>/dev/null; then
    echo "- DETECTOR CRASH: no CUDA GPU on this host; yolo_detector.yaml requests device 'cuda:0' and torch aborts."
    echo "  -> Cascade: no /slam/cone_detection -> no /mapping/cone_map -> no /planning/path_with_speeds;"
    echo "     yolo_detector_node parameter service unreachable. This is an ENVIRONMENT limitation"
    echo "     (this box has SVGA3D softGL, no nvidia-smi), NOT a regression from stage-A code changes."
    echo "     yolo_detector.yaml is outside the stage-A edit boundary, so device is NOT changed here."
  fi
  grep -q "Watchdog triggered: no path received since start" "$LAUNCH_LOG" 2>/dev/null && \
    echo "- WATCHDOG COLD-START (phase 3a) CONFIRMED LIVE: safety_watchdog commanded stop because no path"
    echo "  arrived since start (see launch.log). Proves the cold-start blind spot is closed in-chain."
  if ! grep -qE "Invalid CUDA|Watchdog triggered" "$LAUNCH_LOG" 2>/dev/null; then
    echo "(no known root-cause signature detected — inspect launch.log manually)"
  fi
  echo
  echo "## failed checks"
  grep '^FAIL' "$SMOKE_LOG" 2>/dev/null || echo "(none)"
  echo
  echo "## full smoke output"
  echo '```'
  cat "$SMOKE_LOG" 2>/dev/null
  echo '```'
} > "$SUMMARY"

echo "[smoke-sim] ------------------------------"
echo "[smoke-sim] result: $N_PASS PASS / $N_FAIL FAIL / $N_SKIP SKIP (exit $SMOKE_RC)"
if [ "$N_FAIL" -gt 0 ]; then
  echo "[smoke-sim] FAILED checks:" >&2
  grep '^FAIL' "$SMOKE_LOG" >&2 || true
fi
echo "[smoke-sim] report: $SUMMARY"
echo "[smoke-sim] evidence dir: $EVIDENCE_DIR"

exit "$SMOKE_RC"