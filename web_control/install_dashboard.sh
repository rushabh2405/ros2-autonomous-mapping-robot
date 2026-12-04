#!/bin/bash
set -euo pipefail
cd "$HOME/robot_ws/web_control"
[ "$(id -u)" -ne 0 ] || { echo 'Run as ubuntu, not sudo.'; exit 1; }
[ -f /opt/ros/jazzy/setup.bash ] && [ -f ../install/setup.bash ] || { echo 'ROS workspace missing'; exit 1; }
command -v openssl >/dev/null || { echo 'openssl is required'; exit 1; }
umask 077
if [ ! -f password.sha256 ]; then
  python3 - <<'PY'
import getpass,hashlib,os
from pathlib import Path
while True:
    p=getpass.getpass('Choose permanent robot password (16+ ASCII characters): ')
    if len(p)>=16 and p.isascii() and p.isprintable() and p==p.strip() and p==getpass.getpass('Confirm password: '): break
    print('Passwords must match, 16+ printable ASCII characters, no leading/trailing spaces.')
fd=os.open('password.sha256',os.O_CREAT|os.O_EXCL|os.O_WRONLY,0o600)
with os.fdopen(fd,'w') as f: f.write(hashlib.sha256(p.encode()).hexdigest()+'\n')
PY
fi
if [ ! -s robot.crt ] || [ ! -s robot.key ]; then
  HOST=$(hostname)
  SAN="DNS:$HOST,DNS:$HOST.local,DNS:localhost,IP:127.0.0.1"
  for IP in $(hostname -I); do
    case "$IP" in *:*) ;; *) SAN="$SAN,IP:$IP" ;; esac
  done
  openssl req -x509 -newkey rsa:2048 -nodes -days 825 -keyout robot.key -out robot.crt -subj "/CN=$HOST.local" -addext "subjectAltName=$SAN"
fi
chmod 600 password.sha256 robot.key
chmod 644 robot.crt
chmod +x run_dashboard.sh
USER_NAME=$(id -un)
# Known Ubuntu workspace path; refuse unexpected characters in systemd values.
[[ "$HOME" =~ ^/[A-Za-z0-9_./-]+$ && "$USER_NAME" =~ ^[A-Za-z0-9_-]+$ ]] || exit 1
sudo tee /etc/systemd/system/robot-web.service >/dev/null <<EOF
[Unit]
Description=Robot web dashboard (idle on boot)
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=$USER_NAME
WorkingDirectory=$HOME/robot_ws
Environment=HOME=$HOME
Environment=PYTHONUNBUFFERED=1
ExecStart=/bin/bash $HOME/robot_ws/web_control/run_dashboard.sh
Restart=on-failure
RestartSec=4
KillMode=mixed
TimeoutStopSec=45
UMask=0077

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable --now robot-web.service
sudo systemctl --no-pager status robot-web.service || true
printf '\nUse HTTPS on your trusted private network. Verify the certificate fingerprint on first connection:\n'
openssl x509 -in robot.crt -noout -fingerprint -sha256
printf 'Pi addresses: '; hostname -I
printf 'Local hostname (if mDNS works): https://%s.local:8080/\n' "$(hostname)"
