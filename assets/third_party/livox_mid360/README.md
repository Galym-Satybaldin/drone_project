# Livox Mid-360 for Isaac Sim 6.2 (third party)

Copied unchanged from https://github.com/123tthh/Livox_MID360_IsaacSim (commit c9fed9061e77527d12c50e721992cd43b1c4a467):

- `petal_scan/standalone/Livox_MID360_Petal_Scan.usd`: OmniLidar, 200,000 points/s, 10 Hz, the official Livox
  4-second non-repeating ("petal") pattern as 40 native 6.2 emitter states, elevation -7 to +52 deg, range 0.1-70 m.
- `common/Livox_MID360_CAD.usd`: the 3D shape (referenced by the file above, keep the folder layout).

Licences: `LICENSE` (MIT, Yx.L) for the repository; the scan pattern comes from Livox-SDK/livox_laser_simulation,
see `LICENSE.livox_laser_simulation`. Used by `scripts/modules/sensor_horn.py`.
