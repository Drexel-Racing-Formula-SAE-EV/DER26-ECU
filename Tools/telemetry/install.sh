#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
# On the Pi: sudo bash Tools/telemetry/install.sh
# Copies what it needs to /opt/der26 and starts them at every boot.
set -euo pipefail

if [[ $EUID -ne 0 || -z "${SUDO_USER:-}" || "$SUDO_USER" == root ]]; then
  echo "Run it with sudo, as your normal user."
  exit 1
fi
tools="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
home="$(getent passwd "$SUDO_USER" | cut -d: -f6)"

install -d /opt/der26/Tools/telemetry /opt/der26/Tools/logs /opt/der26/can
install -m 644 "$tools"/telemetry/{telemetry.py,dbc.py,page.html} /opt/der26/Tools/telemetry/
install -m 644 "$tools"/logs/{decode_can_log.py,plot_signals.py} /opt/der26/Tools/logs/
install -m 644 "$tools"/../can/*.dbc /opt/der26/can/
sed -e "s|@USER@|$SUDO_USER|" -e "s|@HOME@|$home|" "$tools/telemetry/der-telemetry.service" \
  > /etc/systemd/system/der-telemetry.service
systemctl daemon-reload
systemctl enable der-telemetry.service
systemctl restart der-telemetry.service
echo "Running. Page: http://$(hostname).local:8080   Logs: $home/can-logs"
echo "If something is wrong: journalctl -u der-telemetry -e"
