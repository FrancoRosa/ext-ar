#!/usr/bin/env bash
# Install a bundle made by tools/bundle.sh on this machine, offline: a venv in .venv with the
# bundled wheels. The backend then runs from this folder:
#
#   ./deploy/install.sh               then  .venv/bin/python -m backend.main
#   ./deploy/install.sh --service     also writes deploy/ext-ar.service to start it on boot
#   PYTHON=python3.12 ./deploy/install.sh    when the bundle's Python isn't `python3`
set -euo pipefail
cd "$(dirname "$0")/.."

[ -f BUNDLE ] || { echo "not a bundle: make one with tools/bundle.sh" >&2; exit 1; }
. ./BUNDLE # python=, platform=, commit=
PY=${PYTHON:-python3}
have=$($PY -c 'import sys; print("%d.%d" % sys.version_info[:2])')
if [ "$have" != "$python" ]; then
  echo "the bundled wheels are for Python $python, $PY is $have: PYTHON=python$python $0" >&2
  exit 1
fi

$PY -m venv .venv
.venv/bin/python -m pip install -q --no-index --find-links wheels -r requirements.txt -c constraints.txt
echo "installed ext-ar ${commit:0:7} in $PWD"

if [ "${1:-}" = "--service" ]; then
  cat > deploy/ext-ar.service <<EOF
[Unit]
Description=ext-ar GNSS + AR backend
Wants=network-online.target
After=network-online.target

[Service]
User=$(id -un)
WorkingDirectory=$PWD
ExecStart=$PWD/.venv/bin/python -m backend.main
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF
  echo
  echo "start on boot:"
  echo "  sudo cp deploy/ext-ar.service /etc/systemd/system/ && sudo systemctl enable --now ext-ar"
fi

cat <<EOF

once per machine (needs sudo):
  OAK-D camera over USB:
    echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="03e7", MODE="0666"' | sudo tee /etc/udev/rules.d/80-movidius.rules
    sudo udevadm control --reload-rules && sudo udevadm trigger
  GNSS receiver's serial port (log out and in afterwards):
    sudo usermod -aG dialout $(id -un)     # uucp instead of dialout on Arch

run:   .venv/bin/python -m backend.main   (settings: settings.json, see the readme)
check: .venv/bin/python -m backend.main --camera fake --receiver off --source sim
EOF
