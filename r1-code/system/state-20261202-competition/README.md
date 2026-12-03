# Rover 1 runtime state at the COMPETITION save (2026-12-02 20:51, run #70)

These are byte-for-byte copies of Rover 1 home-dir state files (the leading dot removed): `~/.fpms_*.json`.
`fpms_fast_home` is the empty switch file `~/.fpms_fast_home`: it must EXIST for the faster HOME.

Restore on Rover 1, with no mission running:

    cd ~/ros2_ws/src/fpms_rover1/system/state-20261202-competition
    for f in fpms_*; do cp -p "$f" ~/."$f"; done
    sudo install -m 755 ../fpms-boot-ready /usr/local/bin/fpms-boot-ready
    sudo install -m 755 ../fpms-wifi-gwwatch /usr/local/sbin/fpms-wifi-gwwatch
    sudo install -m 644 ../fpms-m3-warm.service ../fpms-m3-warm-home.service /etc/systemd/system/
    sudo systemctl daemon-reload && sudo systemctl enable --now fpms-m3-warm fpms-m3-warm-home

Fast HOME OFF (back to the slower R1-SENSOR-MISSION-20261202 behaviour):
`rm ~/.fpms_fast_home; sudo systemctl disable --now fpms-m3-warm-home`.
