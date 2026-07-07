# AGENTS.md

## Scope

This file applies to the Atlas upper-computer source tree.

This project runs on Atlas 200I DK A2 and controls the STM32 lower computer through the agreed text serial protocol.

## Read First

```text
docs/README.md
docs/status/upper_status.md
docs/design/runtime_architecture.md
docs/plan/README.md
docs/background/lower_level_protocol.md
```

## Runtime Rule

On Atlas, do not use system `python3` directly for this project. Use:

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py ...
```

The system Python currently lacks project runtime packages such as `cv2`, `numpy`, and `acl`.

## Protocol Rule

Do not reintroduce the old `CMD,v=...` protocol.

Current STM32 primary commands:

```text
MODE/ARM/DISARM/HB
F/B/SL/SR/T/V/S
PING/SPD/ST/HELP/W
```

Normal Atlas runtime should enter `MODE RC`, then `ARM`, then keep alive with movement commands or `HB`. Use `MODE TEST` only for manual serial and motion tests. Use `S` for stop, `T speed angle` for turning while moving, `V vx vy wz` for vector motion when needed, and `ST` for status. Treat `TURN/STOP/STATUS` only as old aliases in historical notes.

## Development Rule

- Work on branch `main`.
- Temporary local-only rule since 2026-07-05: the Atlas board and the remote repo hosted on it are not reliable enough for normal sync. Do not run `git pull`, `git push`, or other remote-sync commands unless the user explicitly says remote sync has resumed.
- Before editing, check local state with `git status --short --branch`.
- Commit completed upper-computer changes locally in this repository.
- Keep generated model artifacts, logs, videos, caches, and archives out of Git.
- Prefer small changes in `src/` with matching documentation updates under `docs/`.
- Use `docs/plan/` for implementation plans produced by project-level research/design. Start from these plan documents before editing `src/`.
- Run at least:

```bash
python3 -m compileall -q src
```

and, on Atlas with the runtime environment loaded:

```bash
/usr/local/miniconda3/bin/python src/main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
```
