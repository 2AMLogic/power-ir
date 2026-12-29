#!/usr/bin/env bash
# Landing steps shared by this repository's two pinned update-tools guides.
set -euo pipefail

die() { echo "ERROR: $*" >&2; exit 1; }

# Git supplies newline-separated variable names, including GIT_DIR and GIT_INDEX_FILE.
while IFS= read -r name; do unset "$name"; done < <(git rev-parse --local-env-vars)
action=$1
run=$2
shift 2
cd -- "${run:?missing private run directory}"
run=$PWD

check_destination() {
    [[ $(git -C "$land" symbolic-ref --quiet HEAD) == "$ref" &&
       $(git -C "$land" rev-parse --verify HEAD) == "$base" ]] ||
        die "The selected checkout $land must still be on $ref at $base. Inspect it before continuing."
}

if [[ $action == select ]]; then
    land=$(cd -- "$1" && pwd -P)
    ref="refs/heads/$2"
    base=$(git -C "$land" rev-parse --verify "$ref^{commit}")
    check_destination
    [[ "$run/" != "$land/"* ]] || die "Choose a temporary directory outside the landing checkout."
    # A repeated selection must not rebind snapshots or a review from an earlier run.
    mkdir landing || die "This directory already holds a landing. Start a fresh run."
    cd landing
    printf '%s\n' "$land" > destination
    printf '%s\n' "$ref" > ref
    printf '%s\n' "$base" > base
    exit 0
fi

cd landing
land=$(cat destination)
ref=$(cat ref)
base=$(cat base)
apply=$1
shift
[[ $apply == "$land" || $apply == "$run/worktree" ]] ||
    die "Checkout $apply does not belong to this run."
check_destination

# Use an alternate index to snapshot unstaged and untracked content, including
# additions hidden by status.showUntrackedFiles=no. The real index stays intact.
working_tree() (
    export GIT_INDEX_FILE="$PWD/snapshot.index"
    git -C "$land" read-tree "$base" || exit 1
    git -C "$land" add -A -- :/ || exit 1
    git -C "$land" write-tree
)

require_clean_index() {
    git -C "$1" diff --quiet --cached --no-ext-diff --ignore-submodules=none HEAD -- ||
        die "$1 already has staged changes or its index is unreadable. Inspect its index."
}

require_detached_base() {
    [[ $(git -C "$1" rev-parse --verify HEAD) == "$base" ]] || die "Expected $base in $1."
    if git -C "$1" symbolic-ref --quiet HEAD >/dev/null; then
        die "Expected a detached worktree in $1."
    else
        [[ $? == 1 ]] || die "Could not verify detached HEAD in $1."
    fi
}

# The direct installer may stage some of its own files. Validate the whole
# index both before and after adding the rest of the confirmed paths.
check_staged_paths() {
    git -C "$land" diff --cached --no-renames --name-only --ignore-submodules=none "$base" -- > staged
    if grep -Fxv -f footprint staged >&2; then
        die "The index contains paths outside this update. Inspect the staged changes."
    else
        [[ $? == 1 ]] || die "Could not verify the staged paths."
    fi
}

# A staged path must hold the same content as the working file. Anything else is
# a staged draft which adding the path would overwrite.
check_staged_content() {
    git -C "$land" diff --cached --no-renames --name-only --ignore-submodules=none "$1" -- > differs
    if grep -Fx -f differs staged >&2; then
        die "Staged content differs from the working files. Inspect these staged changes."
    else
        [[ $? == 1 ]] || die "Could not compare the index with the working files."
    fi
}

# The index as staging left it. Review accepts no other.
record_staged_tree() {
    rm -f reviewed
    git -C "$apply" write-tree > staged-tree
}

require_staged_tree() {
    [[ -s staged-tree ]] || die "Stage the update first."
    [[ $(git -C "$apply" write-tree) == "$(cat staged-tree)" ]] ||
        die "The index in $apply changed since staging. Inspect its staged changes."
}

# Confirm that a named path is one file which differs between two snapshots.
# Prints it with Git's usual quoting, matching the other path lists.
changed_file() {
    local match=
    IFS= read -r -d '' match < <(git --literal-pathspecs -C "$land" diff-tree -r --no-renames \
        --ignore-submodules=none --name-only -z "$1" "$2" -- "$3") || true
    [[ $match == "$3" ]] || die "Not a file changed by this update: $3"
    git --literal-pathspecs -C "$land" diff-tree -r --no-renames --ignore-submodules=none \
        --name-only "$1" "$2" -- "$3"
}

# An ordinary remove protects tracked and untracked changes, but deletes ignored
# files. Preserve the checkout as well when hooks or the installer left any.
remove_if_clean() {
    local status
    status=$(git -C "$1" status --porcelain --untracked-files=all --ignored --ignore-submodules=none)
    if [[ -n $status ]]; then
        printf 'Kept %s with local files. Inspect with git status --ignored.\n' "$1" >&2
    else
        git -C "$land" -c status.showUntrackedFiles=normal worktree remove "$1" ||
            die "Kept $1 for inspection. Check git status there before removing it."
    fi
}

case "$action" in
snapshot)
    if [[ $apply == "$land" ]]; then
        require_clean_index "$land"
        working_tree > before
    fi
    ;;
stage)
    [[ ${1:-} == -- ]] || die "Confirm the installer's path list before staging."
    shift
    if [[ $apply != "$land" ]]; then
        require_detached_base "$apply"
        require_clean_index "$apply"
        if (( $# )); then git --literal-pathspecs -C "$apply" add -- "$@"; fi
    else
        before=$(cat before)
        after=$(working_tree)
        # Use the same Git path quoting for both lists, including embedded newlines.
        git -C "$land" diff-tree -r --no-renames --ignore-submodules=none --name-only "$base" "$before" > dirty
        git -C "$land" diff-tree -r --no-renames --ignore-submodules=none --name-only "$before" "$after" > changed
        if grep -Fx -f dirty changed >&2; then
            die "The updater changed paths with existing edits. Reconcile them before staging."
        else
            [[ $? == 1 ]] || die "Could not compare the update with the pre-update snapshot."
        fi
        # Only the named files belong to the update. Other differences between
        # the snapshots may be the operator's work, so they stay unstaged.
        : > footprint
        for path; do changed_file "$before" "$after" "$path" >> footprint; done
        if grep -Fxv -f footprint changed > unlisted; then
            printf 'Left unstaged, not in the installer path list:\n' >&2
            cat unlisted >&2
        else
            [[ $? == 1 ]] || die "Could not compare the path list with the snapshots."
        fi
        check_staged_paths
        check_staged_content "$after"
        for path; do
            # A path the installer already staged needs no add.
            if ! git --literal-pathspecs -C "$land" diff --quiet --cached --no-ext-diff "$after" -- "$path"; then
                git --literal-pathspecs -C "$land" add -A -- "$path"
            fi
        done
        check_staged_paths
        check_staged_content "$after"
    fi
    record_staged_tree
    ;;
repair)
    # Add an approved repair of named update files to the staged tree.
    if [[ ${1:-} != -- ]] || (( $# < 2 )); then die "Name the repaired files after --."; fi
    shift
    require_staged_tree
    for path; do
        changed_file "$base" "$(cat staged-tree)" "$path" > /dev/null
    done
    git --literal-pathspecs -C "$apply" add -A -- "$@"
    record_staged_tree
    ;;
review)
    # Display the immutable tree we will compare with the candidate commit.
    require_staged_tree
    reviewed=$(cat staged-tree)
    git -C "$apply" diff --stat --ignore-submodules=none "$base" "$reviewed"
    git -C "$apply" diff --numstat --ignore-submodules=none "$base" "$reviewed" |
        awk -F '\t' '{printf "%+d\t%s\n", $1 - $2, $3}' | sort -n
    printf '%s\n' "$reviewed" > reviewed
    ;;
land)
    require_staged_tree
    reviewed=$(cat reviewed)
    [[ $(git -C "$apply" write-tree) == "$reviewed" ]] || die "The staged tree changed. Repeat the review."
    if [[ $apply != "$land" ]]; then require_detached_base "$apply"; fi
    if [[ $reviewed == "$(git -C "$land" rev-parse "$base^{tree}")" ]]; then
        echo "Already current. The reviewed tree matches $base."
        if [[ $apply != "$land" ]]; then remove_if_clean "$apply"; fi
        exit 0
    fi

    candidate=$apply
    if [[ $apply == "$land" ]]; then
        # Run checkout and commit hooks away from the selected branch and its drafts.
        candidate=$(mktemp -d "$run/candidate.XXXXXXXX")
        printf 'Preparing candidate in %s\n' "$candidate"
        git -C "$land" worktree add --detach "$candidate" "$base"
        require_detached_base "$candidate"
        require_clean_index "$candidate"
        git -C "$candidate" read-tree -u -m "$base" "$reviewed"
    fi
    [[ $(git -C "$candidate" write-tree) == "$reviewed" ]] || die "Inspect the candidate index at $candidate."
    git -C "$candidate" commit -m "$1" || die "Commit refused. Inspect the staged update at $candidate."
    commit=$(git -C "$candidate" rev-parse --verify HEAD)
    [[ $(git -C "$candidate" rev-parse "$commit^{tree}") == "$reviewed" &&
       $(git -C "$candidate" rev-list --parents -1 "$commit") == "$commit $base" ]] ||
        die "The candidate differs from the review or its expected parent. Inspect $commit in $candidate."

    check_destination
    if [[ $apply == "$land" ]]; then
        # The destination already has the reviewed index and working files.
        # Advance only its named ref, and only from the selected tip.
        [[ $(git -C "$land" write-tree) == "$reviewed" ]] || die "The destination index changed during commit."
        git -C "$land" update-ref -m "fast-forward reviewed tool update" "$ref" "$commit" "$base"
    else
        # The detached Loom resync also needs to update the destination files.
        git -C "$land" merge --ff-only --no-autostash --no-overwrite-ignore "$commit" ||
            die "Fast-forward refused. Inspect local edits in $land and the verified commit in $candidate."
    fi
    [[ $(git -C "$land" rev-parse --verify "$ref") == "$commit" ]] ||
        die "$ref does not point to the verified commit $commit. Kept $candidate."
    echo "Landed $commit on ${ref#refs/heads/} in $land."
    remove_if_clean "$candidate"
    ;;
*) die "Unknown landing step: $action" ;;
esac
