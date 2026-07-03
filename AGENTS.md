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
F/B/SL/SR/T/S
PING/SPD/ST/HELP/W
```

Use `S` for stop, `T speed angle` for turning while moving, and `ST` for status. Treat `TURN/STOP/STATUS` only as old aliases in historical notes.

## Development Rule

- Work on branch `main`.
- Pull before editing: `git pull --ff-only`.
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
