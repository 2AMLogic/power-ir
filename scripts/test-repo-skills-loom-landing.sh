#!/usr/bin/env bash
# Variables such as MSG and LOOM_UPDATE_PATHS are read by the sourced guide blocks.
# shellcheck disable=SC2034
set -euo pipefail

root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
guides="$root/.claude/skills/repo/references"
for guide in update-tools-update.md update-tools-landing.md; do
    cmp "$guides/$guide" "$root/.agents/skills/repo/references/$guide"
done

scratch=$(mktemp -d "${TMPDIR:-/tmp}/repo-skills-loom-landing.XXXXXXXX")
trap 'rm -rf -- "$scratch"' EXIT
export TMPDIR="$scratch/private runs"
mkdir "$TMPDIR" "$scratch/bin"
export PATH="$scratch/bin:$PATH"

# Exercise the published blocks. Substitute only the guide's example inputs.
# Keep the target expansion inside the extracted block's quotes.
# shellcheck disable=SC2016
extract() {
    awk -v want="$2" '
        /^(   )?```bash$/ { block++; next }
        /^ *```$/ && block == want { exit }
        block == want { print }
    ' "$guides/$1" | sed 's|<this-repo>|${target}|g; s|<tool-root>|.loom|g; s|<tool>|loom|g; s|<new>|1.0.0|g' > "$scratch/$3.sh"
    test -s "$scratch/$3.sh"
}
extract update-tools-update.md 1 branch
extract update-tools-update.md 2 select
extract update-tools-update.md 3 resync
extract update-tools-update.md 6 preview
extract update-tools-landing.md 1 snapshot
extract update-tools-landing.md 2 stage
extract update-tools-landing.md 3 review
extract update-tools-landing.md 5 land

# Keep protection probes offline and record which repository the probe saw.
cat > "$scratch/bin/gh" <<'MOCK'
#!/usr/bin/env bash
set -eu
git rev-parse --show-toplevel >> "$PROBE_LOG"
case "$2" in
    */rules/branches/main) echo "${RULE_TYPE:-}" ;;
    */branches/main/protection) echo 0 ;;
    *) exit 1 ;;
esac
MOCK
chmod +x "$scratch/bin/gh"
export PROBE_LOG="$scratch/probes.log"
export LOOM_FORGE_TYPE=github
FORCE_BRANCH=0
NO_COMMIT=0
MSG='chore(tooling): update fixture'

new_repo() {
    local repo=$1
    git init -q -b main "$repo"
    git -C "$repo" config user.name 'Landing Test'
    git -C "$repo" config user.email 'landing@example.invalid'
    git -C "$repo" config commit.gpgSign false
    git -C "$repo" config core.hooksPath "$repo/.git/hooks"
    git -C "$repo" config status.showUntrackedFiles no
    mkdir "$repo/scripts"
    cp "$root/scripts/repo-update-landing.sh" "$repo/scripts/"
    echo 'Original notes' > "$repo/notes.md"
    echo 'Old payload' > "$repo/retired.txt"
    git -C "$repo" add .
    git -C "$repo" commit -qm 'Initial checkout'
    git clone -q --bare "$repo" "$repo.git"
    git -C "$repo" remote add origin "$repo.git"
    git -C "$repo" fetch -q origin
    git -C "$repo" remote set-head origin main
}

# Variables assigned in the step 4 blocks are inputs to later blocks.
# shellcheck disable=SC1091
choose() {
    local target=$1
    source "$scratch/branch.sh"
    source "$scratch/select.sh"
    test "$LAND_SHAPE" = "$2"
}

# shellcheck disable=SC1090
step() ( source "$scratch/$1.sh" )
reject() {
    if step "$1" > "$scratch/refusal" 2>&1; then
        echo "Expected '$1' to refuse: $2" >&2
        exit 1
    fi
    grep -F -- "$2" "$scratch/refusal" > /dev/null || { cat "$scratch/refusal" >&2; exit 1; }
}
write_update() {
    step snapshot
    echo 'Updated payload' > "$APPLY/payload"
    UPDATE_PATHS=(payload)
    step stage
    step review > /dev/null
}

# Step 4 through landing, with repository-local Git environment inherited from
# an unrelated checkout. Even the protection probe must see the target repo.
caller="$scratch/caller"
new_repo "$caller"
git -C "$caller" switch -qc feature/caller
caller_tip=$(git -C "$caller" rev-parse HEAD)
for shape in default tooling; do (
    target="$scratch/target $shape"
    new_repo "$target"
    tip=$(git -C "$target" rev-parse main)
    export RULE_TYPE=
    if [[ $shape == tooling ]]; then RULE_TYPE=pull_request; fi
    : > "$PROBE_LOG"
    export GIT_DIR="$caller/.git" GIT_WORK_TREE="$caller"
    choose "$target" "$shape"
    test "$CUR" = main
    test "$(sort -u "$PROBE_LOG")" = "$target"
    # A normal commit on an attached destination would fail this hook.
    cat > "$target/.git/hooks/pre-commit" <<'HOOK'
#!/bin/sh
if git symbolic-ref -q HEAD; then exit 1; fi
HOOK
    chmod +x "$target/.git/hooks/pre-commit"
    write_update
    step land
    test "$(git -C "$LAND" show HEAD:payload)" = 'Updated payload'
    if [[ $shape == tooling ]]; then
        test "$(git -C "$target" rev-parse main)" = "$tip"
        test "$(git -C "$LAND" branch --show-current)" = "$BRANCH"
    else
        test "$(git -C "$LAND" rev-parse main^)" = "$tip"
    fi
); done
test "$(git -C "$caller" rev-parse feature/caller)" = "$caller_tip"
test -z "$(git -C "$caller" status --porcelain --untracked-files=all)"

# Interleave two complete runs on linked worktrees. B takes its snapshot after
# A saw an operator draft, and records its review last. Finish both landings.
a="$scratch/worktree A" b="$scratch/worktree B"
new_repo "$a"
git -C "$a" switch -qc feature/a
git -C "$a" worktree add -q -b feature/b "$b" HEAD
echo 'Operator draft' >> "$a/notes.md"
choose "$a" feature
a_run=$UPDATE_RUN
step snapshot
choose "$b" feature
b_run=$UPDATE_RUN
test "$a_run" != "$b_run"
step snapshot
for checkout in "$a" "$b"; do
    LAND=$checkout APPLY=$checkout
    if [[ $checkout == "$a" ]]; then UPDATE_RUN=$a_run; else UPDATE_RUN=$b_run; fi
    echo "$checkout" > "$APPLY/payload with [brackets]"
    UPDATE_PATHS=('payload with [brackets]')
    step stage
    step review > /dev/null
    # Both previews use the same filename inside their respective run directories.
    preview_update() { echo "would sync file-${checkout##* }.txt"; return 2; }
    RESYNC=(preview_update)
    step preview
done
test "$(cat "$a_run/would-update.txt")" = file-A.txt
test "$(cat "$b_run/would-update.txt")" = file-B.txt
for checkout in "$a" "$b"; do
    LAND=$checkout APPLY=$checkout
    if [[ $checkout == "$a" ]]; then UPDATE_RUN=$a_run; else UPDATE_RUN=$b_run; fi
    step land
    test "$(git -C "$checkout" diff-tree --no-commit-id --name-only -r HEAD)" = 'payload with [brackets]'
    test "$(git -C "$checkout" show 'HEAD:payload with [brackets]')" = "$checkout"
done
test "$(git -C "$a" status --porcelain --untracked-files=all)" = ' M notes.md'
test "$(tail -1 "$a/notes.md")" = 'Operator draft'

# A commit hook can change the candidate. None of the selected branches may
# advance until the candidate has passed verification, including direct tooling.
for shape in feature tooling default; do (
    target="$scratch/hook-$shape"
    new_repo "$target"
    case $shape in
        feature) git -C "$target" switch -qc feature/test ;;
        tooling) FORCE_BRANCH=1 ;;
    esac
    choose "$target" "$shape"
    ref=$(git -C "$LAND" symbolic-ref HEAD)
    tip=$(git -C "$LAND" rev-parse "$ref")
    write_update
    cat > "$target/.git/hooks/pre-commit" <<'HOOK'
#!/bin/sh
echo 'Added by hook' > commit-note.txt
git add commit-note.txt
HOOK
    chmod +x "$target/.git/hooks/pre-commit"
    reject land 'candidate differs from the review'
    test "$(git -C "$LAND" rev-parse "$ref")" = "$tip"
    test "$(git -C "$LAND" symbolic-ref HEAD)" = "$ref"
    test "$(git -C "$LAND" diff --cached --name-only)" = payload
    test ! -e "$LAND/commit-note.txt"
); done

# A post-checkout hook can stage something before the candidate is prepared.
target="$scratch/checkout-hook"
new_repo "$target"
choose "$target" default
write_update
tip=$(git -C "$target" rev-parse main)
cat > "$target/.git/hooks/post-checkout" <<'HOOK'
#!/bin/sh
echo 'Generated by checkout' > checkout-note.txt
git add checkout-note.txt
HOOK
chmod +x "$target/.git/hooks/post-checkout"
reject land 'already has staged changes'
test "$(git -C "$target" rev-parse main)" = "$tip"
test "$(git -C "$target" diff --cached --name-only)" = payload

# Switching the destination (even at the same tip) or advancing the selected
# ref must stop the landing. It must never commit to the newly selected branch.
target="$scratch/changed destination"
new_repo "$target"
git -C "$target" switch -qc feature/original
choose "$target" feature
write_update
tip=$(git -C "$target" rev-parse HEAD)
git -C "$target" switch -qc feature/other
reject land 'selected checkout'
test "$(git -C "$target" rev-parse feature/original)" = "$tip"
test "$(git -C "$target" rev-parse feature/other)" = "$tip"
git -C "$target" switch -q feature/original
git -C "$target" commit -q --allow-empty --only -m 'Concurrent advance'
advanced=$(git -C "$target" rev-parse HEAD)
reject land 'selected checkout'
test "$(git -C "$target" rev-parse feature/original)" = "$advanced"

# A direct run preserves staged drafts, including one staged after the
# snapshot and then edited back to its original working-tree contents.
target="$scratch/direct"
new_repo "$target"
choose "$target" default
step snapshot
echo 'Staged draft' >> "$target/notes.md"
git -C "$target" add notes.md
draft=$(git -C "$target" rev-parse :notes.md)
git -C "$target" show HEAD:notes.md > "$target/notes.md"
reject snapshot 'already has staged changes'
echo payload > "$target/payload"
UPDATE_PATHS=(payload)
reject stage 'notes.md'
test "$(git -C "$target" rev-parse :notes.md)" = "$draft"
test "$(git -C "$target" diff --cached --name-only)" = notes.md

# The updater edits a file which was dirty before the update.
target="$scratch/overlap"
new_repo "$target"
choose "$target" default
echo 'User note' >> "$target/notes.md"
step snapshot
echo 'Updater block' >> "$target/notes.md"
echo 'New file' > "$target/payload"
UPDATE_PATHS=(notes.md payload)
reject stage 'notes.md'
git -C "$target" diff --cached --quiet HEAD --

# A draft staged on a path the installer also updates, with the working copy
# restored before the update, must survive staging.
target="$scratch/draft-on-updated-path"
new_repo "$target"
choose "$target" default
step snapshot
echo 'Staged draft' >> "$target/notes.md"
git -C "$target" add notes.md
draft=$(git -C "$target" rev-parse :notes.md)
git -C "$target" show HEAD:notes.md > "$target/notes.md"
echo 'Updater block' >> "$target/notes.md"
UPDATE_PATHS=(notes.md)
reject stage 'Staged content differs'
test "$(git -C "$target" rev-parse :notes.md)" = "$draft"

# Changes outside the installer's list stay out of the commit: an edit made
# after the installer exits, and a file exposed by a removed ignore rule.
target="$scratch/unrelated"
new_repo "$target"
echo '*.txt' > "$target/.gitignore"
git -C "$target" add .gitignore
git -C "$target" commit -qm 'Ignore reports'
echo 'Local report' > "$target/local-report.txt"
choose "$target" default
step snapshot
: > "$target/.gitignore"
echo 'Updated payload' > "$target/payload"
echo 'Operator edit' >> "$target/notes.md"
unset UPDATE_PATHS
reject stage "confirm the installer's path list"
UPDATE_PATHS=(.)
reject stage 'Not a file changed by this update'
UPDATE_PATHS=(.gitignore payload)
step stage 2> "$scratch/unlisted"
grep -Fx notes.md "$scratch/unlisted" > /dev/null
grep -Fx local-report.txt "$scratch/unlisted" > /dev/null
step review > /dev/null
step land
test "$(git -C "$target" diff-tree --no-commit-id --name-only -r HEAD)" = $'.gitignore\npayload'
test "$(git -C "$target" status --porcelain --untracked-files=all)" = $' M notes.md\n?? local-report.txt'

# Something staged after staging is not adopted by review. An approved repair
# goes through the helper and only covers files of this update.
target="$scratch/late-draft"
new_repo "$target"
choose "$target" default
write_update
echo 'Staged draft' >> "$target/notes.md"
git -C "$target" add notes.md
draft=$(git -C "$target" rev-parse :notes.md)
git -C "$target" show HEAD:notes.md > "$target/notes.md"
tip=$(git -C "$target" rev-parse HEAD)
reject review 'changed since staging'
reject land 'changed since staging'
test "$(git -C "$target" rev-parse :notes.md)" = "$draft"
test "$(git -C "$target" rev-parse HEAD)" = "$tip"
git -C "$target" reset -q HEAD -- notes.md
echo 'Repaired payload' > "$target/payload"
reject_repair() {
    if "$LAND_HELPER" repair "$UPDATE_RUN" "$APPLY" -- "$1" > "$scratch/refusal" 2>&1; then exit 1; fi
    grep -F 'Not a file changed by this update' "$scratch/refusal" > /dev/null
}
reject_repair notes.md
"$LAND_HELPER" repair "$UPDATE_RUN" "$APPLY" -- payload
step review > /dev/null
step land
test "$(git -C "$target" show HEAD:payload)" = 'Repaired payload'
test "$(git -C "$target" diff-tree --no-commit-id --name-only -r HEAD)" = payload

# Detached Loom input. A staged draft, a missing path list, ignored and
# untracked files, literal paths/deletions and the caller's alternate index.
for mode in draft idle empty landed; do (
    target="$scratch/staged-$mode"
    new_repo "$target"
    FORCE_BRANCH=1
    choose "$target" tooling
    # shellcheck disable=SC1091
    source "$scratch/resync.sh"
    step snapshot
    git -C "$LAND" worktree add -q --detach "$APPLY" HEAD
    tip=$(git -C "$LAND" rev-parse HEAD)
    unset LOOM_UPDATE_PATHS
    reject stage 'confirm Loom'
    LOOM_UPDATE_PATHS=()
    case $mode in
        draft)
            echo 'Staged draft' >> "$APPLY/notes.md"
            git -C "$APPLY" add notes.md
            draft=$(git -C "$APPLY" rev-parse :notes.md)
            git -C "$APPLY" show HEAD:notes.md > "$APPLY/notes.md"
            reject stage 'already has staged changes'
            test "$(git -C "$APPLY" rev-parse :notes.md)" = "$draft"
            test "$(git -C "$LAND" rev-parse HEAD)" = "$tip"
            exit 0 ;;
        empty|landed)
            echo '*.local' >> "$target/.git/info/exclude"
            echo 'Keep this ignored file' > "$APPLY/setup.local" ;;
    esac
    if [[ $mode == landed ]]; then
        echo 'Keep this untracked file' > "$APPLY/payload1.txt"
        echo 'Update' > "$APPLY/payload[1].txt"
        echo 'More output' > "$APPLY/payload with space.txt"
        rm -- "$APPLY/retired.txt"
        LOOM_UPDATE_PATHS=('payload[1].txt' 'payload with space.txt' retired.txt)
    fi
    index="$scratch/$mode.index"
    GIT_INDEX_FILE=$index git -C "$caller" read-tree HEAD
    cp "$index" "$index.before"
    GIT_INDEX_FILE=$index step stage
    GIT_INDEX_FILE=$index step review > /dev/null
    GIT_INDEX_FILE=$index step land
    cmp "$index" "$index.before"
    if [[ $mode == idle ]]; then test ! -e "$APPLY"; else test -f "$APPLY/setup.local"; fi
    if [[ $mode == landed ]]; then
        test "$(git -C "$LAND" diff --no-renames --name-only "$tip" HEAD)" = $'payload with space.txt\npayload[1].txt\nretired.txt'
        test -f "$APPLY/payload1.txt"
    else
        test "$(git -C "$LAND" rev-parse HEAD)" = "$tip"
    fi
); done

echo 'Passed update-tools selection, isolation, staging, candidate verification and landing tests.'
