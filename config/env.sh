#!/bin/bash
# Environment of MissionTestKit: paths and ports used by the scripts (start_demo.sh, sync scripts).
# Every value can be overridden by setting the variable before calling a script, e.g.
#   FTK_DASHBOARD_PORT=8900 bash viz/start_demo.sh

# The MissionTestKit repository: the library (once cloned, or synced to WSL). F Prime goes next to it
# ($HOME/fprime with the defaults)
: "${FTK_LIBRARY:=$HOME/MissionTestKit}"
# F Prime project that contains the MtkDeployment deployment: inside the repository (its settings.ini
# points to the library, .., and to F Prime, ../../fprime)
: "${FTK_PROJECT:=$FTK_LIBRARY/MissionTestKitProject}"
# Name of the deployment inside FTK_PROJECT
: "${FTK_DEPLOYMENT:=MtkDeployment}"
# Python virtual environment with the F Prime tools (fprime-util, fprime-gds, pytest)
: "${FTK_VENV:=$HOME/fprime/.venv}"
# Address and port of the F Prime GDS web server
: "${FTK_GDS_HOST:=127.0.0.1}"
: "${FTK_GDS_PORT:=5000}"
# Port of the FlightTestKit dashboard
: "${FTK_DASHBOARD_PORT:=8800}"
# Directory of the logs (GDS)
: "${FTK_LOG_DIR:=/tmp}"

export FTK_PROJECT FTK_LIBRARY FTK_DEPLOYMENT FTK_VENV FTK_GDS_HOST FTK_GDS_PORT FTK_DASHBOARD_PORT FTK_LOG_DIR
