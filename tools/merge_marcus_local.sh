#!/usr/bin/env bash
set -euo pipefail
package_dir=$(cd "$(dirname "$0")/.." && pwd)
project_dir=${1:-"$HOME/Downloads/INF2004-RoboCar-local"}
marcus_commit=9f6aeebb3fd4ba4e0e0aa6810e646899025ebb14
cd "$project_dir"
project_root=$(git rev-parse --show-toplevel)
if [[ "$project_root" != "$PWD" || "$package_dir" == "$PWD" ]]; then
    printf '%s\n' 'Run against the existing Git project root, using the separate downloaded package.' >&2
    exit 1
fi
if git rev-parse -q --verify MERGE_HEAD >/dev/null ||
   [[ -d .git/rebase-merge || -d .git/rebase-apply ]]; then
    printf '%s\n' 'An existing merge/rebase is in progress; finish it first.' >&2
    exit 1
fi
# Fetch before modifying branches. Use the uploaded snapshot, not a moving tip.
git fetch origin "$marcus_commit"
stamp=$(date +%Y%m%d-%H%M%S)
backup_branch="gavin-imu-before-marcus-$stamp"
merge_branch="gavin-imu-marcus-merge-$stamp"
git switch -c "$backup_branch"
# Preserve tracked edits (including readable diagnostics) in a local backup.
git add -u
# The compatibility header may still be untracked on Gavin's Mac.
if [[ -f app_program/buddy4_kernel.h ]]; then git add app_program/buddy4_kernel.h; fi
if ! git diff --cached --quiet; then
    git commit -m "Back up local IMU fixes before Marcus integration"
fi
git switch -c "$merge_branch"
if ! git merge --no-commit --no-ff "$marcus_commit"; then
    if ! git rev-parse -q --verify MERGE_HEAD >/dev/null; then
        printf '%s\n' 'Git could not start the merge. Existing files remain; inspect git status.' >&2
        exit 1
    fi
fi
# Apply reviewed source conflict resolutions. No ignored local settings/builds.
python3 - "$package_dir" "$PWD" <<'PY'
from pathlib import Path
import json, shutil, sys
source, target = map(Path, sys.argv[1:])
manifest = json.loads((source/'tools/marcus_merge_files.json').read_text())
for rel in manifest['copy']:
    dest=target/rel
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source/rel, dest)
for rel in manifest['delete']:
    dest=target/rel
    if dest.is_file(): dest.unlink()
PY
while IFS= read -r path; do
    git add -A -- "$path"
done < <(python3 - "$package_dir/tools/marcus_merge_files.json" <<'PY'
import json, sys
m=json.load(open(sys.argv[1]))
for path in m['copy']: print(path)
# git merge has already staged deletions where appropriate.
for path in m['delete']:
    import os, subprocess
    if os.path.exists(path) or subprocess.run(['git','ls-files','--error-unmatch',path],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode==0:
        print(path)
PY
)
if [[ -n "$(git diff --name-only --diff-filter=U)" ]]; then
    printf '%s\n' 'Additional conflicts remain. Do not commit yet:' >&2
    git diff --name-only --diff-filter=U
    exit 1
fi
git diff --cached --check
printf '\nBackup branch: %s\nIntegration branch: %s\n' "$backup_branch" "$merge_branch"
printf '%s\n' 'Source merge is staged. Nothing has been pushed.' \
    'Next: bash tools/test_buddy4.sh' \
    '      bash tools/check_merged_tasks.sh' \
    '      bash tools/build_buddy4.sh' \
    'Review git diff --cached; then commit the merge when the checks pass.'
