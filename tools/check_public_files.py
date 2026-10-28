"""Check the staged Git tree without printing secrets; optionally make a clean copy."""
import argparse
import ast
from pathlib import Path, PurePosixPath
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]
PRIVATE_CONFIG = ("wifi_credentials.h", "mqtt_broker.h", "network_config.h",
                  "udp_test_config.h", "tcp_test_config.h")
PUBLIC_GUI_JSON = {"config.example.json", "integration-results.json", "manual-integration-results.json"}
TOKEN = re.compile(rb"(?:ghp_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{30,}|sk-proj-[A-Za-z0-9_-]{30,}|AKIA[0-9A-Z]{16}|-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--snapshot", type=Path, help="New output directory for staged files only")
    args = parser.parse_args()
    known = set()
    for filename in PRIVATE_CONFIG:
        path = ROOT/"config"/filename
        if not path.is_file(): continue
        for match in re.finditer(r'^\s*#define\s+\w*(?:PASSWORD|PASSWD|PSK|TOKEN|SECRET)\w*\s+("(?:[^"\\]|\\.)*")',
                                 path.read_text(errors="replace"), re.M):
            value = ast.literal_eval(match.group(1))
            if len(value) >= 8 and not re.search(r"YOUR_|CHANGE.?ME|EXAMPLE|PLACEHOLDER",value,re.I):
                known.update((value.encode(),value.encode().hex().encode(),value.encode().hex().upper().encode()))
    entries=[]
    for item in subprocess.check_output(["git","ls-files","--stage","-z"],cwd=ROOT).split(b"\0"):
        if not item: continue
        metadata,name=item.split(b"\t",1)
        mode,sha,stage=metadata.split()
        if stage!=b"0" or mode==b"160000": raise ValueError("Resolve staged conflicts/submodules first")
        entries.append((sha,name.decode()))
    packed=subprocess.check_output(["git","cat-file","--batch"],cwd=ROOT,
                                   input=b"\n".join(sha for sha,_ in entries)+b"\n")
    at=0
    failures=[]
    output={}
    for _,name in entries:
        end=packed.index(b"\n",at)
        size=int(packed[at:end].rsplit(b" ",1)[1])
        content=packed[end+1:end+1+size]
        at=end+size+2
        path=PurePosixPath(name)
        private=(any(part in (".venv","__pycache__",".runtime") for part in path.parts) or
                 path.suffix in (".secrets",".exe",".log") or (path.name.startswith(".env") and path.name!=".env.example") or
                 (path.parts[0]=="config" and path.name in PRIVATE_CONFIG) or
                 (path.parts[0]=="telemetry_gui" and path.suffix==".json" and path.name not in PUBLIC_GUI_JSON))
        if private or TOKEN.search(content) or any(secret in content for secret in known):
            failures.append(name)
        output[name]=content
    if failures:
        raise SystemExit("Review private/secret-like staged files (values suppressed): "+", ".join(failures))
    if args.snapshot:
        args.snapshot.mkdir(parents=True,exist_ok=False)
        for name,content in output.items():
            target=args.snapshot/name
            target.parent.mkdir(parents=True,exist_ok=True)
            target.write_bytes(content)
    print(f"Public-tree check passed: {len(output)} staged/tracked files; no local profiles, environments or known secrets.")
    if args.snapshot: print("Standalone staged snapshot:",args.snapshot)


if __name__=="__main__": main()
