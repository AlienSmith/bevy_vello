# Project notes for Claude sessions

## The turn-ending hang (read this if a session stops mid-task)

During the Dec-2026 ground/anchor work (see `plans/snow-ground-handover.md` §0), a session
ended its turns **five times in a row** the same way: the assistant wrote a sentence
announcing the next action — "writing the generator", "committing now" — and then *ended the
turn without making the tool call*. Nothing was running; nothing was stuck. The user saw a
frozen task and had to nudge it, each nudge costing a full re-orientation.

**The rule:** a message that announces an action must contain the action. Never *end* a turn
with prose like "now I will X", "let me write X", "committing now" — either make the tool
call in that same message, or end the turn with a real status update instead (results, a
question, a blockage). If a plan spans several tool calls, interleave commentary *with* the
calls, not before them. A turn's last content is either a tool call or a message that stands
on its own as the answer.

If a session appears hung: it isn't working — it stopped. Any nudge ("continue", "you got
stuck") resumes it; the right resume is to check `git status`/`git log` for what actually
landed, then make the pending call.

## Working conventions (established in the snow-ground programme)

- Commit after each verified step; commit messages end with the Claude Code attribution line.
- Every QA run headless: `WIN_HIDDEN=1` — never leave a stray game window.
- Acceptance claims name their instrument and its limits (e.g. a 0/6 lottery on six identical
  tickets is not evidence — `tools/physics-qa/README.md`).
