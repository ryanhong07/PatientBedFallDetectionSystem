#!/bin/sh
# Upgrades the packages in .venv to their latest versions, then starts the plotter
cd "$(dirname "$0")" || exit 1
if ! python3 src/run_oob_plotter.py --update; then
    # Keep the terminal window open so errors stay readable
    echo
    printf "The plotter exited with an error. Press Enter to close..."
    read _
fi
