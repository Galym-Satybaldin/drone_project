import omni.usd
SCENE = "/home/aybergen/drone_city.usd"
ok = omni.usd.get_context().open_stage(SCENE)
print("Scene opened:", ok)
exec(open("/home/aybergen/drone_project/scripts/drone.py").read())
# Operator View (360 camera + lidar). If it fails, the drone still flies.
try:
    exec(open("/home/aybergen/drone_project/scripts/operator_view.py").read())
except Exception as e:
    import carb
    carb.log_error(f"[OPVIEW] not started: {e!r}")
