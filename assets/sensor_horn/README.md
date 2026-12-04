# Sensor horn assets

- `insta360_x5.usd`, `mid360.usd`: Insta360 X5 and Livox Mid-360 shapes, built by `scripts/build_horn_assets.py` from the STL files of
  https://github.com/Andrey-Arsen/go2-mid360-insta360-mapping (commit 0dca7f1a4c91760d57035aa910e13aa9a2429146,
  MIT licence: `LICENSE.go2-mid360-insta360-mapping`). Origins: Insta360 = centre between the two lenses (X = front lens); Mid-360 = point cloud origin, 47 mm above its bottom. Z = up.
- The mast is made of simple shapes by `scripts/modules/sensor_horn.py` (the Go2 bracket with the Jetson is not used).
