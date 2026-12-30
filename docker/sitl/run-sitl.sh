#!/bin/sh
# Start ArduPlane SITL with the built-in plane model.
# HOME_LOCATION = lat,lon,ground altitude AMSL in m,heading in degrees. Default: the model airfield at
# Budkovice (LKBUDK, 265 m AMSL, runway 12/30), facing runway 12.
set -e
exec /ardupilot/build/sitl/bin/arduplane \
    --model plane \
    --speedup "${SPEEDUP:-1}" \
    --home "${HOME_LOCATION:-49.0804986,16.3547408,265,120}" \
    --defaults /ardupilot/Tools/autotest/models/plane.parm \
    "$@"
