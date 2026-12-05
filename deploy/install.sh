#!/usr/bin/env bash
# Install x4tags on a Raspberry Pi 5 (64-bit Raspberry Pi OS, Debian 13 tested; 12 works), from this checkout:
#   - a virtual environment in .venv with x4tags, NAPA and pyntcore
#   - /etc/x4tags.toml (from config.example.toml, never overwritten)
#   - the x4tags systemd service, (re)started now and at every boot
#
# Usage: deploy/install.sh               everything; run it again after `git pull` to update
#        deploy/install.sh --no-service  just the virtual environment (no sudo needed if python3-venv is there)
#        deploy/install.sh --installed VENV  register an already installed service, including an offline wheel install
#        deploy/install.sh --uninstall   stop and remove the service (keeps /etc/x4tags.toml and the environment)
set -euo pipefail
if [ "$(id -u)" -eq 0 ]; then
    echo "run this as the user the service should run as (it uses sudo itself where needed), not as root" >&2
    exit 1
fi
CALLER="$(pwd -P)"
cd "$(dirname "$0")/.."
ASSETS="$(pwd -P)"
RUN_AS="$(id -un)"
MODE="${1:-}"

case "$MODE:$#" in
    :0|--no-service:1|--uninstall:1|--installed:2) ;;
    *) echo "usage: $0 [--no-service | --installed VENV | --uninstall]" >&2; exit 2 ;;
esac

if [[ "$MODE" == "--uninstall" ]]; then
    sudo systemctl disable --now x4tags 2>/dev/null || true
    sudo rm -f /etc/systemd/system/x4tags.service
    sudo systemctl daemon-reload
    echo "removed the x4tags service (kept /etc/x4tags.toml and the virtual environment)"
    exit 0
fi

case "$(uname -m)" in
    aarch64|x86_64) ;;
    *) echo "needs a 64-bit OS (this is $(uname -m)): pyntcore and NAPA have no wheels for it" >&2; exit 1 ;;
esac

if [[ "$MODE" == "--installed" ]]; then
    # Resolve relative to the caller, even when this script is inside a wheel's share directory.
    VENV="$(cd "$CALLER" && cd -- "$2" && pwd -P)"
    WORK_DIR="$(dirname "$VENV")"
else
    VENV="$ASSETS/.venv"
    WORK_DIR="$ASSETS"
    if ! python3 -c "import venv, ensurepip" 2>/dev/null; then
        echo "installing python3-venv"
        sudo apt-get update
        sudo apt-get install -y python3-venv
    fi

    # Recreate environments left over from an older OS or Python.
    want="$(python3 -c 'import platform, sys; print(sys.version_info[:2], platform.machine())')"
    have="$(.venv/bin/python -c 'import platform, sys; print(sys.version_info[:2], platform.machine())' 2>/dev/null || true)"
    if [ -d .venv ] && [ "$have" != "$want" ]; then
        echo "rebuilding .venv (it was ${have:-broken}, this system is $want)"
        rm -rf .venv
    fi
    [ -d .venv ] || python3 -m venv .venv
    .venv/bin/python -m pip install --upgrade -e ".[nt]"
fi

"$VENV/bin/x4tags" --version
"$VENV/bin/python" -c "import ntcore" || { echo "install napa-x4-pi[nt] to enable NetworkTables" >&2; exit 1; }
echo "installed: $VENV/bin/x4tags"

if [[ "$MODE" == "--no-service" ]]; then
    exit 0
fi
CONFIG=/etc/x4tags.toml
cd "$WORK_DIR"
if [ -e "$CONFIG" ]; then
    "$VENV/bin/x4tags" --config "$CONFIG" --check-config
else
    "$VENV/bin/x4tags" --config "$ASSETS/config.example.toml" --check-config
fi
UNIT="$(mktemp)"
trap 'rm -f "$UNIT"' EXIT
"$VENV/bin/python" - "$ASSETS/deploy/x4tags.service" "$RUN_AS" "$WORK_DIR" "$VENV/bin/x4tags" > "$UNIT" <<'PY'
import json
import re
import sys
from pathlib import Path

template, user, work, executable = sys.argv[1:]
if any(not path.isprintable() or path != path.rstrip() for path in (work, executable)):
    sys.exit("service paths must be printable and cannot end in whitespace")
values = {
    "USER": user,
    "WORK_DIR": work.replace("%", "%%"),
    "EXECUTABLE": json.dumps(executable.replace("%", "%%"), ensure_ascii=False),
}
print(re.sub(r"@(USER|WORK_DIR|EXECUTABLE)@", lambda match: values[match[1]], Path(template).read_text()), end="")
PY
if [ ! -e "$CONFIG" ]; then
    sudo install -m 644 "$ASSETS/config.example.toml" "$CONFIG"
    echo "wrote /etc/x4tags.toml: set [mount], [tags], [field] and [output] for your robot"
fi
sudo install -m 644 "$UNIT" /etc/systemd/system/x4tags.service
sudo systemctl daemon-reload
sudo systemctl enable x4tags >/dev/null
# Restart so an update takes effect now, not at the next boot.
if ! sudo systemctl restart x4tags; then
    echo "the service didn't start: journalctl -u x4tags says why (often a setting in /etc/x4tags.toml)" >&2
    exit 1
fi
echo "service started: journalctl -u x4tags -f"
