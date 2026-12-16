# Instructions for Claude

## Engineering notes (private repo)

The lessons and the way of working for this project are in the
`engineering-notes` repo, cloned next to this one (`../engineering-notes`).

At the start of a session, read:

- `../engineering-notes/README.md`: the index and how a lesson is written.
- `../engineering-notes/claude/README.md`: instructions for Claude. Follow them.
- `../engineering-notes/collaboration/README.md`: the try, log, replay, test loop.

Read other topics when the task needs them. If the folder is not there, say so
and continue.

Keep the notes up to date:

- When the way we work together changes (a new rule, a correction, a step of the
  loop), update the matching file there in the same session and say what changed.
- Add a hard-won lesson in the format of the README, with its evidence.
- Commit and push there only when asked.

This repo is public and the notes are not: never copy their content into this
repo, its commits or its pull requests.

## Skills and agents in `.claude/` (links into the notes)

The three entries in `.claude/skills/` and `.claude/agents/` are relative
symlinks into `../engineering-notes`. If that clone is missing, a link does not
resolve and the skill or agent is not available. Say so at the start of the
task, tell the user it is missing, and use the fallback below. Do not rebuild
the skill from memory into this repo.

| Link | For | Fallback when it does not resolve |
|---|---|---|
| `skills/control-architecture` | documenting a control loop: diagram, plant model, margins, Bode plots | follow the existing loop pages `docs/loops/roll_pitch.md` and `docs/loops/yaw.md`, and extend them with `scripts/loop_roll_pitch.py`, `scripts/loop_yaw.py` and `scripts/loopkit.py`; run each script with `--check` after any change to a gain or a limit |
| `skills/system-identification` | planning and evaluating experiments on the plant model | start from `docs/identification/roll_pitch_audit.md` and `scripts/audit_roll_pitch.py`; write a plan before any experiment, and do not arm, fly, flash or change firmware without the user's request in that message |
| `agents/system-identification` | the same, one stage per call | do the stage in the main session instead (audit, plan, prepare, intake, analyse, document), and stop for the user before anything that runs on the hardware |

When a loop script and a page disagree with the source, the source wins: rerun
the script, do not edit the generated blocks by hand.
