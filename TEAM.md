# Working as a team

VTOL drone simulation in Isaac Sim 6.2. Two people: **A** and **B**.

## 1. Set up (once per computer)

1. Install Isaac Sim 6.2 (we use the folder `~/isaacsim62`).
2. Get the project:
   ```bash
   git clone <repo URL> ~/drone_project
   cd ~/drone_project
   ```
3. Is Isaac Sim in a different folder on your computer? Then:
   ```bash
   cp project.cfg project.local.cfg     # your own settings, git ignores this file
   nano project.local.cfg               # change ISAAC_SIM = ...
   ```
4. Start it: `./start.sh`. The terminal or log must show `[DRONE] Ready.`

The scene (`assets/drone_city.usd`) and the drone model (`assets/stl_drone_description/`) are in the repo.
They use relative paths, so the project works from any folder.
**Never write `/home/...` paths in code.** Use `scripts/paths.py` (Python) or `scripts/config.sh` (bash).

## 2. Who owns which files

| Files | Owner | Rule |
|---|---|---|
| `scripts/drone.py` (flight, physics, controls) | **A** | Only A changes it. B: ask A, or open an issue |
| `scripts/modules/*.py` (new features: replay, sensors, ...) | **B** | One feature = one file |
| `MODULES` list in `scripts/autostart.py` | both | Add or remove only your own line |
| `assets/drone_city.usd` (the scene) | **A** | Binary file, git cannot merge it. Say in the chat before you change it |
| `project.cfg`, `scripts/paths.py`, `scripts/config.sh`, `TEAM.md` | both | Change only in a pull request that the other person checks |
| `logs/` | everyone | Results only. Do not edit by hand |
| `missions/*.json` (autonomous missions) | both | Add new files freely; change someone else's mission only after asking |

## 3. How to add a new feature (without touching drone.py)

1. Copy `scripts/modules/example.py` to `scripts/modules/replay.py` (for example).
2. Add one line to `MODULES` in `scripts/autostart.py`: `"modules/replay.py",`
3. Run `./start.sh`. The log shows `[AUTOSTART] module modules/replay.py: loaded`.
   If your module crashes, it is skipped and the drone still works.

Inside a module you can use `drone` (the running drone), `paths` and `PROJECT_ROOT`.

## 4. Branches

- `master`: always works. Nobody pushes to it directly.
- Your work: `a/<topic>` or `b/<topic>`, for example `a/gradual-stall`, `b/replay`.

```bash
git checkout master && git pull           # start from the newest version
git checkout -b b/replay                  # new branch for your work
# ... work, test in Isaac Sim ...
git add scripts/modules/replay.py scripts/autostart.py
git commit -m "Replay: play back a flight log"
git push -u origin b/replay
```

## 5. How to merge

1. On GitHub, open a **Pull Request** from your branch into `master`.
2. The other person downloads your branch (`git fetch && git checkout b/replay`) and runs `./start.sh`.
   It must show `[DRONE] Ready.`, and the drone must fly the same as before.
3. They press **Merge**. Then both of you run `git checkout master && git pull`.
4. Need the newest `master` in your branch? Run `git merge master` while you are on your branch.

A merge conflict shows up in a text file? Open the file, keep the right lines, delete the `<<<<<<<`, `=======` and `>>>>>>>` lines,
then `git add` and `git commit`. Conflict in `drone_city.usd`? Do not merge it. Keep one version (`git checkout --theirs` or
`--ours`), and make the other person's scene change again by hand.

## 6. What the drone can do now (Stage 4.8) and how to test it

Full details: `HANDOFF.md`. Short version:

- Panel buttons: **HOVER / TRANSITION / PLANE** (TRANSITION was called AUTO before), **PROTECTIONS ON/OFF**,
  **Mission** drop-down + **START MISSION** + **ABORT (RETURN HOME)**.
- A mission = a JSON file in `missions/` (see `missions/README.md`). It flies: VTOL take-off -> climb -> transition ->
  waypoints -> home -> back-transition -> VTOL landing.
- Tests (Isaac Sim python, no window; run at most 2 at the same time, the GPU memory is not enough for more):
  ```bash
  ~/isaacsim62/bin/python3 scripts/test_stage4.py                 # logging + TRANSITION
  ~/isaacsim62/bin/python3 scripts/test_hover_compare.py check scripts/drone.py
  ~/isaacsim62/bin/python3 scripts/test_protections.py            # protections OFF vs ON
  ~/isaacsim62/bin/python3 scripts/test_missions.py               # all missions, start to finish
  python3 scripts/plane_audit.py                                  # 37 plane checks, run it alone
  ```
  Before you merge a change that touches flight, all of them must still pass.
