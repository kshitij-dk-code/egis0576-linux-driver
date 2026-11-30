#!/usr/bin/env bash
# Install the EH576 driver: udev rule for non-root access + Python deps.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
rule="/etc/udev/rules.d/60-egis0576.rules"

if [[ "${1:-}" == "--uninstall" ]]; then
    rm -f "$rule"
    udevadm control --reload-rules
    udevadm trigger
    echo "Removed $rule"
    exit 0
fi

if [[ $EUID -ne 0 ]]; then
    echo "Run as root: sudo $0" >&2
    exit 1
fi

# 1. udev rule (non-root access)
install -m 0644 "$here/udev/60-egis0576.rules" "$rule"
udevadm control --reload-rules
udevadm trigger --subsystem-match=usb --attr-match=idVendor=1c7a
echo "Installed $rule"

# 2. Python dependency (pyusb). Prefer the project venv; Debian/Ubuntu block
#    `pip install --user` (PEP 668), so never rely on that path.
if [[ -x "$here/venv/bin/python" ]]; then
    "$here/venv/bin/python" -c "import usb" 2>/dev/null \
        || "$here/venv/bin/pip" install pyusb
    echo "Using $here/venv/bin/python"
elif python3 -c "import usb" 2>/dev/null; then
    echo "pyusb already available for $(command -v python3)"
else
    echo "pyusb missing. Create a venv first:" >&2
    echo "  python3 -m venv venv && venv/bin/pip install pyusb" >&2
fi

# 3. Sanity check
if lsusb -d 1c7a:0576 >/dev/null 2>&1; then
    echo "Sensor detected:"
    lsusb -d 1c7a:0576
    echo
    echo "Next (as your normal user, no sudo needed):"
    echo "  python3 -m egis0576 probe"
else
    echo "No 1c7a:0576 device on the bus right now." >&2
fi
