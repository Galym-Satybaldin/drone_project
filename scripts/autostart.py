import omni.usd
SCENE = "/home/aybergen/drone_city.usd"
ok = omni.usd.get_context().open_stage(SCENE)
print("Scene opened:", ok)
exec(open("/home/aybergen/drone_project/scripts/drone.py").read())
# Operator View is switched off. Backup: ~/drone_project/backup/autostart_with_operator_view.py
