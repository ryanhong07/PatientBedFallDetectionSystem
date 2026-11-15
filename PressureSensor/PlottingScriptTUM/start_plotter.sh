#!/bin/sh
# Starts the plotter; the first start creates the virtual environment in .venv
cd "$(dirname "$0")" || exit 1
if ! python3 src/run_oob_plotter.py; then
    # Keep the terminal window open so errors stay readable
    echo
    printf "The plotter exited with an error. Press Enter to close..."
    read _
fi
