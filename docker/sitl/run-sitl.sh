#!/bin/sh
# Start ArduPlane SITL with the built-in plane model at the default SITL airfield (CMAC, Australia).
set -e
exec /ardupilot/build/sitl/bin/arduplane \
    --model plane \
    --speedup "${SPEEDUP:-1}" \
    --home "${HOME_LOCATION:--35.363262,149.165237,584,353}" \
    --defaults /ardupilot/Tools/autotest/models/plane.parm \
    "$@"
