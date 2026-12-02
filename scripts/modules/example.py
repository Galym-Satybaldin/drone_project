"""EXAMPLE MODULE - copy this file to start a new feature (for example scripts/modules/replay.py),
then add its name to MODULES in scripts/autostart.py. You do not need to change drone.py.

It runs once inside Isaac Sim, after the scene is open and drone.py has started. Names you can use here:
    drone          the running drone (DroneSim object from drone.py), or None if drone.py failed
    paths          project paths (paths.LOGS, paths.SCENE, ...), see scripts/paths.py
    PROJECT_ROOT   the project folder
Rules:
    - Do not change drone.py from here (no monkey-patching). If you need something new from drone.py, ask its owner.
    - Keep subscriptions (events, timers) in builtins, and drop the old ones first, so a restart does not double them.
"""
import builtins

builtins._example_module = None        # drop the old copy (if autostart.py ran before in this Isaac Sim)
print("[EXAMPLE] example module loaded. Drone running:", drone is not None)
