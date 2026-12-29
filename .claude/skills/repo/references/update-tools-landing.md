# `/repo:update-tools` Reference — Landing (step 5)

Use the absolute paths from step 4 for this tool. `$UPDATE_RUN` is its private
directory, `$LAND` is the selected checkout and `$LAND_HELPER` is this repo's
`scripts/repo-update-landing.sh`. The helper recorded the destination branch
and tip at selection. It checks both on each call and uses the checkout's
own Git environment. Stop on any error and keep the run for inspection.

1. **Record and stage the installer's footprint.** After confirmation and
   before applying a direct update, snapshot the working files. A staged
   draft stops the snapshot. Loom's detached update uses its own path list.

   ```bash
   "$LAND_HELPER" snapshot "$UPDATE_RUN" "$APPLY" || exit 1
   ```

   After the update, stage its changes. For a direct installer, put each file
   the installer wrote or removed into a Bash array `UPDATE_PATHS`. Take the
   names from the installer's output, preview or manifest, never from the
   checkout's status. The helper stages only those files and reports other
   changes as left unstaged. It refuses a named file that did not change since
   the snapshot, and staged content that differs from the working file. If the
   installer touched a path with pre-existing edits, reconcile it by hand. If
   the installer's file list cannot be established, stop.

   For the detached Loom form, stop if the apply failed or printed
   `Commit recipe withheld`. Otherwise transcribe the individual paths after
   `--` in Loom's printed `git add` into a Bash array `LOOM_UPDATE_PATHS`.
   Keep each argument literal. Declare an empty array only when Loom reports
   `(no resync output to commit)`. Preserve the worktree if the result is
   missing or its index already holds staged work.

   ```bash
   if [ "$APPLY" = "$LAND" ]; then
     declare -p UPDATE_PATHS >/dev/null 2>&1 \
       || { echo "ERROR: confirm the installer's path list first." >&2; exit 1; }
     "$LAND_HELPER" stage "$UPDATE_RUN" "$APPLY" -- "${UPDATE_PATHS[@]}" || exit 1
   else
     declare -p LOOM_UPDATE_PATHS >/dev/null 2>&1 \
       || { echo "ERROR: confirm Loom's staging path list first." >&2; exit 1; }
     "$LAND_HELPER" stage "$UPDATE_RUN" "$APPLY" -- "${LOOM_UPDATE_PATHS[@]}" || exit 1
   fi
   ```

2. **Review the staged tree.** Inspect the per-file diffstat and net line
   changes. The helper shows the tree recorded at staging, and refuses an
   index that changed since then.

   ```bash
   "$LAND_HELPER" review "$UPDATE_RUN" "$APPLY" || exit 1
   ```

   Compare Loom's staged diff with its confirmed path list. Stop on any
   unexpected path. Name every file from step 4's `LOCAL MODIFICATIONS`
   set with a negative net delta in the landing summary. If the operator
   chose *apply and re-patch*, edit the files, add them with
   `"$LAND_HELPER" repair "$UPDATE_RUN" "$APPLY" -- <file>...` (not `git add`)
   and repeat the review. Stop if the patch cannot be restored. Mention other net-negative files as
   upstream trims. If step 4 flagged nothing, report that explicitly.

3. **Commit the reviewed tree and fast-forward the selected branch.**

   ```bash
   MSG="chore(tooling): update <tool> <old>→<new>"
   # Commit-drift update (version identical on both sides): <old>→<new> would
   # read "0.9.0→0.9.0" and say nothing. Use the installed commits instead:
   #   chore(tooling): update <tool> 0.9.0 (abc1234→def5678)
   #
   # Loom is the exception — use its own recognized subject (see below):
   #   MSG="chore(loom): resync installed Loom to v<new>"
   ```

   **Loom's commit subject is not negotiable.** Loom's
   `resync-installed.sh` local-divergence guard trusts an installed file only
   when its last commit subject matches `RESYNC_COMMIT_SUBJECT_RE`, and the
   generic `chore(tooling): update …` subject does not match. Commit a Loom
   update with a subject that does, and every other tool keeps the generic one:

   | Tool | `$MSG` |
   |------|--------|
   | Loom | `chore(loom): resync installed Loom to v<new>` |
   | Repo Skills, Anvil, kicad-tools | `chore(tooling): update <tool> <old>→<new>` |

   `<new>` must be a plain `X.Y.Z` — the regex is end-anchored, so nothing but
   an optional ` (#N)` may follow it. This also covers the commit-drift case:
   if Loom's version is identical on both sides, still emit the `v<new>` form,
   because the regex has no sha form. (Companion issue proposing a
   content-based guard: rjwalters/loom#12618.)

   All three shapes use the same verification. A direct install gets a
   detached candidate checkout under the private directory. For a staged
   Loom install, the existing detached worktree holds the candidate.
   Checkout and commit hooks run normally. The candidate must have the
   reviewed tree and its sole parent must be the tip selected in step 4.

   ```bash
   "$LAND_HELPER" land "$UPDATE_RUN" "$APPLY" "$MSG" || exit 1
   ```

   For a direct install, the destination already has the reviewed index
   and the operator's working files. The helper rechecks the index, then
   advances the named branch from its recorded tip with `git update-ref`.
   For detached Loom output, the destination needs the files too. Its
   fast-forward uses `--no-autostash --no-overwrite-ignore` to preserve
   conflicting local changes, including ignored files.

   On a mismatch, inspect the reported checkout and commit before retrying.
   If the detached Loom commit passed verification but the merge refused a
   local edit, keep both worktrees. Resolve the overlap, recheck the selected
   branch and tip, and retry the fast-forward with the verified SHA and both
   flags above. After a successful landing or an empty
   staged update the helper removes a clean candidate with ordinary
   `git worktree remove`. A candidate with edits, untracked files or
   ignored files stays available for inspection. Once finished, discard the
   run's scratch records after checking for any retained worktrees.

   **Pushing the `tooling/…` branch and opening the PR happens only on
   explicit operator confirmation — never automatically:**

   ```bash
   # $BRANCH here is the name re-derived from $WT in step 4 — the actual local
   # branch — so this pushes the right refspec on both worktree paths. Using
   # the requested `tooling/update-…` name on the worktree.sh path would fail
   # with `src refspec … does not match any`, since the branch there is
   # `feature/tooling/update-…`.
   unset $(git rev-parse --local-env-vars)
   git -C "$WT" push -u origin "$BRANCH"
   gh pr create --head "$BRANCH" --base "$DEFAULT" --title "$MSG" \
     --body "Automated tool bump via /repo:update-tools (Safety Rule 5 carve-out)."
   ```

   This is a **narrow carve-out of Safety Rule 5** ("never push"), scoped to
   the `tooling/…` branch alone, confirmed by the operator each time — not a
   repeal of the rule. Rule 5's prohibition on pushing `$DEFAULT` itself is
   unchanged: nothing in this path ever pushes `$DEFAULT`, protected or not.

4. **Report** the resulting commit (`git -C "$LAND" log --oneline -1`), the
   flagged-set outcome from item 2, which `$LAND_SHAPE` was taken and why
   (`default` / `feature` / `tooling` — on `tooling`, quote
   `$PROTECTION_SOURCE` as the detector set it, e.g. "ruleset rule(s):
   pull_request", and name `$BRANCH`, the branch actually landed on, which
   the `worktree.sh` path `feature/`-prefixes; for Loom, that it was staged
   through `--output` and the primary checkout was not written), and — for
   the two shapes that
   stop at a local commit (`default`, `feature`) — a reminder that it has
   **not** been pushed (run `git push` explicitly to share it). The `tooling`
   shape's PR, once opened, is already shared; report its URL instead of a
   push reminder.
