# Workspace development entry point

AI development, testing and maintenance guidance is maintained in [mmwave-workspace](https://github.com/zomco/mmwave-workspace/blob/main/docs/development/repositories/mmwave-component.md).

Inside the workspace, read its root AGENTS.md, `docs/development/repositories/mmwave-component.md` and `docs/development/README.md` before edits. Skills live in the workspace's `.agents/skills/`; run `python scripts/dev.py list` from the workspace. This file is a routing stub: do not add local rules or duplicate Skills here. A standalone checkout retains its public README and CI; obtain the workspace for internal maintenance guidance instead of guessing its contents.
