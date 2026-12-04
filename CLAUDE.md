# Проект: симуляция VTOL-дрона в Isaac Sim 6.2.0 (диссертация)

## Окружение
- Ubuntu, NVIDIA RTX 5080, Isaac Sim Full 6.2.0.
  Путь установки неизвестен - найди: find ~ -maxdepth 4 -name "isaac-sim.sh" -o -maxdepth 4 -name "python.sh" | grep -i isaac
- Scene: assets/drone_city.usd (all paths: project.cfg, read by scripts/paths.py and scripts/config.sh)
  - город 1x1 км из кубов: /World/City/Ground (z=-0.5, scale 1000x1000x1) и /World/City/Building_N, у всех CollisionAPI
  - /World/PhysicsScene
- Дрон: /World/stl_drone - референс на
  ./stl_drone_description/urdf/stl_drone/stl_drone.usda, relative to the scene, i.e. assets/stl_drone_description/ (URDF import from Fusion 360 via fusion2urdf).
  - Квадроплан (VTOL): 4 подъёмных винта (prop_front_left/right, prop_rear_left/right), толкающий винт prop_pusher,
    элероны, руль высоты, руль направления (суставы есть в /stl_drone/Physics/...).
  - Корпус: /World/stl_drone/Geometry/base_link, суммарная масса ~12 кг.
  - У референса есть variant set "Physics": mujoco / none / physx.

## Что уже выяснили (важно)
- physx.get_rigidbody_transformation() даёт ret_val False для звеньев артикуляции.
- omni.physics.tensors.create_simulation_view("numpy") падает: "Failed to create simulation view with backend 'physx'"
  (и в physics step callback, и в app update, omni.physx.tensors включён).
- ArticulationRootAPI убран через RemoveAPI в drone_city.usd. После этого корпус читается, НО позиция застыла (z=2.00):
  дрон не падает от гравитации и не реагирует на apply_force_at_pos. Причина НЕ найдена.
  Подозрения: physics:simulationOwner на несуществующую сцену из файла дрона; крепление к статичному телу;
  выбранный variant Physics; что-то в референсе/payload.
- Script Editor: вкладки делят одно пространство имён; старые подписки надо явно отписывать (храним в builtins).
- Клавиатура через carb.input срабатывала ненадёжно; пульт omni.ui с кнопками работает.

## Цели
1. Чтобы дрон реально двигался по физике: зависание на 4 винтах, потом полёт вперёд толкающим винтом.
2. Камера, которая следует за дроном.
3. Позже: реалистичная тяга винтов, аэродинамика крыльев, возможно PX4 / Pegasus Simulator / Isaac Lab.

## Как работать
- Keep all scripts in scripts/. New features go into scripts/modules/ and into MODULES in scripts/autostart.py (see TEAM.md).
- Для GUI пользователь запускает в Script Editor одной строкой:
  exec(open("<project folder>/scripts/NAME.py").read())
- Предпочитай standalone-скрипты (SimulationApp, headless) через python.sh из Isaac Sim, чтобы самому запускать и читать логи.
- API Isaac Sim 6.2 проверяй по установленным исходникам (grep по папкам exts/ и extscache/), а не по памяти.
- Make a backup copy before you change assets/drone_city.usd.
- Never write /home/... paths in code: use scripts/paths.py (Python) or scripts/config.sh (bash).
- The user is a beginner: explain in simple English, short, step by step. Never write in Russian.

## Status (Stage 4.8, 2026-12-02)
- Read docs/NEXT_SESSION.md first (the to-do list), then HANDOFF.md: stages, panel buttons, missions, test commands.
- Modes: HOVER / TRANSITION (was AUTO) / PLANE / MISSION. Protections (Stage 4.7) are in CFG["protections"].
- Missions: missions/*.json, MissionController in drone.py, CFG["mission"]. Test: scripts/test_missions.py.
- Run at most 2 Isaac Sim test processes at the same time (GPU out of memory otherwise). plane_audit.py runs 4: run it alone.
- Never kill processes with pkill -f / pgrep -f on a pattern that is also in your own command line: use the PID.
