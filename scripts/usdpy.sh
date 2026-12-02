#!/bin/bash
# Runs python with the pxr (USD) library from Isaac Sim, without starting the simulator itself.
# Example:  scripts/usdpy.sh scripts/inspect_scene.py
source "$(dirname "$(readlink -f "$0")")/config.sh"
U=$(ls -d "$ISAAC_SIM"/lib/python3.12/site-packages/isaacsim/extscache/omni.usd.libs-* | head -1)
PYTHONPATH=$U LD_LIBRARY_PATH=$U/bin:$U/lib exec "$ISAAC_SIM/bin/python" "$@"
