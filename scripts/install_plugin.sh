#!/usr/bin/env bash
# Register the backstepping controller in the live UVMS simulator (SimLab).
# Copies controllers/backstepping.py into SimLab, adds it to the controller list
# (an import plus one list entry in simlab/controllers/__init__.py), then rebuilds simlab.
# Safe to run more than once.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
WS="${BLUEBOAT_WS:-$(dirname "$REPO")}"
CTRL="$WS/src/uvms-simlab/simlab/controllers"
[ -d "$CTRL" ] || { echo "SimLab not found at $CTRL (set BLUEBOAT_WS)"; exit 1; }

cp "$REPO/controllers/backstepping.py" "$CTRL/backstepping.py"
INIT="$CTRL/__init__.py"
grep -q "LowLevelBacksteppingController" "$INIT" || {
  sed -i 's/^from simlab.controllers.pid import LowLevelPidController$/&\nfrom simlab.controllers.backstepping import LowLevelBacksteppingController/' "$INIT"
  sed -i 's/^    LowLevelPidController,$/&\n    LowLevelBacksteppingController,/' "$INIT"
}
grep -c "LowLevelBacksteppingController" "$INIT" | grep -q 2 || { echo "could not patch $INIT"; exit 1; }

cd "$WS"
colcon build --packages-select simlab
echo "Done. 'Backstepping' now appears next to 'PID' in the SimLab controller menu."
