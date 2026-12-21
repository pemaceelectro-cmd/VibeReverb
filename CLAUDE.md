# CLAUDE.md

The project guide for all coding agents is [AGENTS.md](AGENTS.md); it is imported here and is the single place to keep up to date.

@AGENTS.md

## Notes for Claude

- Pierre, the owner, writes in French; answer him in French, but write code, comments, UI text, docs, commits and release notes in English.
- Work on a branch and open a pull request for features and fixes; Pierre reviews and asks for the merge and the release. Never make a release unless he asks for one.
- Before adding a DSP or modelling method, search for active patents on it and record the result in `docs/PATENTS.md` (see AGENTS.md, "Standing rules").
- The UI cannot be checked on screen without a computer-use grant; say so when a change is visual and has not been looked at.
- If a build fails with LNK1104 or LNK1114 just after a previous link, retry it before looking for a code problem.
