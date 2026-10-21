#!/usr/bin/env bash
# Apply only this Buddy 4 change set to an EXISTING checkout. Preserve its .git,
# history, other source files and ignored local credentials. Never force-push.
set -euo pipefail
source_dir=$(cd "$(dirname "$0")/.." && pwd)
if [[ $# -lt 1 || $# -gt 2 ]]; then
    echo "Usage: bash $0 /path/to/existing/repository [--push]" >&2; exit 2
fi
if [[ ${2:-} != '' && ${2:-} != --push ]]; then echo 'Only --push is accepted.' >&2; exit 2; fi
target_dir=$(cd "$1" && pwd)
if [[ "$source_dir" == "$target_dir" ]]; then
    echo 'Use your existing Git checkout as the target, not the extracted ZIP folder.' >&2; exit 1
fi
if [[ $(git -C "$target_dir" rev-parse --show-toplevel) != "$target_dir" ]]; then
    echo 'Target must be the repository root.' >&2; exit 1
fi
branch_name=gavin-imu-tribunal-integration
if git -C "$target_dir" show-ref --verify --quiet "refs/heads/$branch_name"; then
    echo "Branch $branch_name already exists; nothing was copied." >&2; exit 1
fi
if git -C "$target_dir" ls-remote --exit-code --heads origin "$branch_name" >/dev/null 2>&1; then
    echo "Remote branch $branch_name already exists; nothing was copied." >&2; exit 1
fi
# Verify overlapping files before creating a branch or copying anything. Abort
# rather than replacing newer teammate code. New files must not already differ.
python3 - "$source_dir" "$target_dir" <<'CHECK'
import hashlib,json,sys
from pathlib import Path
source,target=map(Path,sys.argv[1:])
rows=json.loads((source/'tools/buddy4_change_manifest.json').read_text())
conflicts=[]
for row in rows:
    rel=row['path']; dst=target/rel; src=source/rel
    if hashlib.sha256(src.read_bytes()).hexdigest()!=row['after_sha256']:
        raise SystemExit('Downloaded change set was modified: '+rel)
    if dst.exists():
        actual=hashlib.sha256(dst.read_bytes()).hexdigest()
        if actual not in ([row['before_sha256'],row['after_sha256']] + row.get('accepted_before_sha256', [])): conflicts.append(rel)
    elif row['before_sha256'] is not None and rel!='build_make/mtkernel_3/app_program/subdir.mk':
        conflicts.append(rel+' (missing baseline file)')
if conflicts:
    raise SystemExit('Target differs from the uploaded baseline. Nothing copied. Review these first:\n'+'\n'.join(conflicts))
CHECK
# Only the two reviewed local edits may be checkpointed automatically. Any
# additional untracked/modified files require review; never stage secrets.
python3 - "$target_dir" <<'DIRTY'
import subprocess,sys
r=subprocess.run(['git','-C',sys.argv[1],'status','--porcelain','-z'],capture_output=True,check=True)
allowed={'.gitignore','app_program/app_main.c'}
for entry in r.stdout.decode().split('\0'):
    if not entry: continue
    if entry[:2] not in {' M','M ','MM'} or entry[3:] not in allowed:
        raise SystemExit('Unreviewed local change; nothing copied: '+entry)
DIRTY
if [[ -n $(git -C "$target_dir" status --porcelain) ]]; then
    backup_branch="gavin-imu-local-backup-$(date +%Y%m%d-%H%M%S)"
    git -C "$target_dir" switch -c "$backup_branch"
    git -C "$target_dir" add -- .gitignore app_program/app_main.c
    git -C "$target_dir" commit -m "Save existing local IMU integration before Tribunal update"
    echo "Original local edits saved on: $backup_branch"
fi
git -C "$target_dir" switch -c "$branch_name"
python3 - "$source_dir" "$target_dir" <<'COPY'
import json,shutil,sys
from pathlib import Path
source,target=map(Path,sys.argv[1:])
for row in json.loads((source/'tools/buddy4_change_manifest.json').read_text()):
    dest=target/row['path'];dest.parent.mkdir(parents=True,exist_ok=True)
    shutil.copy2(source/row['path'],dest)
# Keep the manifest as review evidence too; it cannot checksum itself.
shutil.copy2(source/'tools/buddy4_change_manifest.json',target/'tools/buddy4_change_manifest.json')
COPY
bash "$target_dir/tools/test_buddy4.sh"
git -C "$target_dir" diff --check
python3 - "$target_dir" <<'STAGE'
import json,subprocess,sys
from pathlib import Path
target=Path(sys.argv[1]);rows=json.loads((target/'tools/buddy4_change_manifest.json').read_text())
paths=[r['path'] for r in rows]+['tools/buddy4_change_manifest.json']
subprocess.run(['git','-C',str(target),'add','--',*paths],check=True)
STAGE
git -C "$target_dir" diff --cached --check
git -C "$target_dir" commit -m "Integrate Buddy 4 IMU task, protected reports, faults and binary telemetry"
if [[ ${2:-} == --push ]]; then
    git -C "$target_dir" push -u origin "$branch_name"
else
    echo "Committed on $branch_name. Push with:"
    printf 'git -C "%s" push -u origin "%s"\n' "$target_dir" "$branch_name"
fi
echo 'Host checks passed. Build and validate the UF2 separately before claiming hardware readiness.'
