# Git workflow for agents

## Branches

- **`main`, `master`, `develop`:** the humans' branches. Changes land there **only through humans** (review + merge).
- **`ai/develop`:** the agent's integration branch. All finished agent work collects here. The
  human takes it over in one go with **one** PR `ai/develop` → `main`.
- **Topic branches:** `ai/<issue>-<slug>` (e.g. `ai/42-login-rate-limit`), always branched
  from `ai/develop`, one issue per branch. The number lets a later run find and resume it.
- Human feature branches: whatever the team uses.

## Hard limits for the agent

The agent must **not**:

- commit or merge **on** a protected branch, or prepare a merge into one;
- **push**. The human always does that; the agent leaves branches that go up with a plain `git push -u origin <branch>`
- rebase, reset --hard or force on `ai/develop`; it only grows by merges;
- skip git hooks (`--no-verify`).

Claude Code enforces this technically: `.claude/settings.json` denies `git push` (unless
`allow_push` is set) and `.claude/hooks/guard_git.py` blocks the rest. Other agents get no
technical guard; there the rule is discipline plus branch protection on the remote.

## Agent flow

1. `git status`: nothing unexpected in the way.
2. Keep `ai/develop` current: if it is missing, `git switch -c ai/develop main`; if the
   human has merged into `main` since, `git switch ai/develop && git merge main` (no rebase).
3. Topic branch: `git switch -c ai/<n>-<slug> ai/develop`.
4. Work and commit in logical units. The commit that finishes an issue says `Closes #<n>`.
5. When the check is green: `git switch ai/develop && git merge --no-ff ai/<n>-<slug>`;
   the merge message names the issue: `Merge branch 'ai/<n>-<slug>' into ai/develop (#<n>)`.
6. Hand-over: tell the human the push command and list the finished issues. Unfinished work stays
   on its topic branch and is **not** merged.

## Human: taking over

1. `git push -u origin ai/develop`
2. Open and merge the PR `ai/develop` → `main`. The workflow `close-merged-issues.yml` closes
   the open `ai-merged` issues (except `rework`) whose merge commit is on `main`
   (`Closes #n` alone only fires on the repository's default branch).
3. The agent pulls `main` back into `ai/develop` on its next start.

Recommended on GitHub: branch protection / a ruleset on `main`, `master`, `develop` requiring your CI checks.
