ROBOT CONTROL - HEADLESS RELEASE
================================
Install ONLY with motor power switched off, old dashboard and ROS stacks stopped.
No changes to existing ROS config, launch, firmware or mapping/navigation algorithms.
Requires the existing ROS 2 Jazzy workspace and packages, Python, PyYAML, OpenSSL,
Ubuntu systemd and a trusted private Wi-Fi network. No additional pip installation.

1. Transfer robot_web_final.zip to /tmp on the Pi, then run as ubuntu:
   mkdir -p ~/robot_ws/web_control
   unzip -o /tmp/robot_web_final.zip -d ~/robot_ws/web_control
   cd ~/robot_ws/web_control
   bash install_dashboard.sh
   Choose a strong unique 16+ character ASCII password when prompted (once).
   Store the password in your password manager. A digest and private TLS key are
   stored with mode 0600. Never commit password.sha256 or robot.key to Git.
   Installation enables robot-web.service at boot; boot is always IDLE.
   The system uses ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST to keep ROS on the Pi.
   This also means remote ROS/RViz discovery is intentionally not enabled.

2. ACCESS: use the Pi's actual IP address printed during installation:
   https://<Pi-IP>:8080/ (HTTPS, not HTTP). No SSH tunnel needed on private LAN.
   A self-signed TLS certificate is created during installation. Verify its SHA256
   fingerprint using a trusted channel before trusting it in the browser. Do not
   bypass a certificate warning if you cannot verify the certificate. If needed,
   import the exact robot.crt certificate on your own device using its supported
   trust settings. Never copy robot.key off the Pi. A changed IP may require a
   certificate reissue or access by the matching hostname.
   https://<hostname>.local:8080/ works only if mDNS and network support exist.
   Set a DHCP reservation in your private router for a stable IP. Installer does
   not configure Wi-Fi credentials, the router, mDNS or a VPN. Do not expose the
   port on a public/untrusted network or via router port forwarding; use an
   encrypted private VPN for outside-LAN access (not configured by this release).

3. Connect using the permanent password. Pages are available in idle; start the
   selected stack explicitly. Manual: Start manual mode, wait for odometry, then
   arm. Begin with wheels lifted, speed 50 RPM, test release and connection loss.
   Wheel command maximum 200 RPM; actual measured RPM depends on motor/hardware.
   Motion heartbeat is 300 ms; the stationary arming lease is 1.5 seconds. No
   automatic rearm on lost motion heartbeat. Browser blur/hidden tab still disarms.
   Manual bypasses obstacle detection; always maintain physical cutoff access.

4. Mapping: Start mapping mode, wait for readiness, start exploration. Stop before
   saving. The manager uses the existing tested mapping helper's commands but its
   process orchestration differs and must be validated on the Pi. Navigation:
   select saved map, Start navigation / Load map, wait for AMCL/map server, set
   pose (tap position and drag toward heading), Apply initial pose. Nav2 starts
   only after fresh localization and TF; readiness also requires lifecycle nodes,
   LiDAR and odometry. Retry Nav2 startup can restart its owned stack if inactive.
   Verify physical pose and heading before confirming and sending a goal. Stats
   show elapsed time, path distance remaining (action feedback), and odometry speed.
   Map rotation changes only the display, not the occupancy map/world coordinates.
   Zoom, pan and heading drag support desktop/touch. Deletion requires confirmation
   and is disabled while navigation mode is running; it removes YAML and associated
   image/posegraph/data, preserving an image shared by another YAML.

5. Stop active navigation/exploration before switching to another mode. Stop mode /
   Idle cancels owned activity and shuts down owned processes. This is not a hardware
   emergency stop; use the physical motor power cutoff for faults. Autonomous goals
   may continue if the browser disconnects; supervise locally. Never run the old
   startup scripts concurrently. The new manager refuses known external robot nodes.
   It does not start RViz or the temporary sound script. If the old sound process is
   running, stop it separately: pkill -TERM -f '[s]peed_sound.py' || true

6. Service commands:
   sudo systemctl status robot-web --no-pager
   sudo journalctl -u robot-web -n 60 --no-pager
   sudo systemctl stop robot-web
   sudo systemctl start robot-web
   sudo systemctl disable --now robot-web  # revert to previous manual startup
   Per-process logs: ~/robot_ws/web_control/logs/*.log (overwritten each start).
   For local ROS troubleshooting first source ROS and workspace and run:
   export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
   Monitor free disk space; logs can grow during a long run.
   To change password with motor power off: stop service, remove password.sha256,
   and rerun install_dashboard.sh. Never expose the password in command history.

VALIDATION: Python, JavaScript and bash syntax; mock HTTPS/auth and URL query;
manual command cap, idle lease, motion expiry and replay rejection; real saved
map image conversion and deletion with shared-image preservation; owned process
group stop; Chromium simulated browser UI: manual keyboard/zero release, rotated
and zoomed map, drag heading, pose request and deletion. Direct browser navigation
was blocked by the environment; mocked page was tested via set_content. ROS/Jazzy
and physical Pi unavailable here, so systemd startup, TLS trust on mobile, real
ROS lifecycle, map alignment, joystick and actual driving remain unverified.
The first inactive planner observed earlier may have been caused by startup timing;
its exact failure was not confirmed. New sequencing and readiness checks address
that hypothesis without changing the existing navigation algorithms.
