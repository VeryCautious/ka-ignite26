#!/bin/bash
# Raspberry Pi als Sender (Lidar + Mikrofon) einrichten. Einmal mit sudo ausfuehren:
#
#     sudo bash pi_setup.sh
#
# Braucht Internet (z.B. ueber die Windows-Internetfreigabe am Ethernet-Kabel).
# Macht:  WLAN-Land DE + WLAN entsperren, Pakete (git, pyserial, numpy, scipy, PortAudio),
#         Benutzer in die Gruppen dialout (Lidar) und audio (Mikrofon),
#         Repo nach ~/ka-ignite26 klonen bzw. aktualisieren, venv mit sounddevice.
# Aendert NICHT: Passwoerter, SSH-Einstellungen, WLAN-Verbindungen.
set -euo pipefail

REPO_URL="https://github.com/VeryCautious/ka-ignite26"
USER_NAME="${SUDO_USER:-}"
if [ "$(id -u)" -ne 0 ] || [ -z "$USER_NAME" ]; then
    echo "Bitte mit sudo starten: sudo bash $0" >&2
    exit 1
fi
USER_HOME="$(getent passwd "$USER_NAME" | cut -d: -f6)"
REPO_DIR="$USER_HOME/ka-ignite26"

step() { echo; echo "== $*"; }

step "Internet pruefen"
if ! curl -fsS --max-time 10 -o /dev/null https://deb.debian.org/; then
    echo "Kein Internet. Am Laptop die Internetfreigabe (WLAN -> Ethernet) einschalten und erneut starten." >&2
    ip -brief addr show eth0 || true
    exit 1
fi
echo "ok"

step "WLAN: Land DE, entsperren (fuer spaeteren Hotspot-Betrieb)"
raspi-config nonint do_wifi_country DE || echo "(raspi-config nicht verfuegbar - uebersprungen)"
rfkill unblock wifi || true

step "Pakete installieren"
export DEBIAN_FRONTEND=noninteractive
apt-get update -q
apt-get install -y -q git python3-serial python3-numpy python3-scipy python3-venv python3-pip \
    libportaudio2 alsa-utils

step "Gruppen: dialout (Lidar), audio (Mikrofon) fuer $USER_NAME"
usermod -aG dialout,audio "$USER_NAME"

step "Repo $REPO_DIR"
if [ -d "$REPO_DIR/.git" ]; then
    sudo -u "$USER_NAME" git -C "$REPO_DIR" pull --ff-only
else
    sudo -u "$USER_NAME" git clone "$REPO_URL" "$REPO_DIR"
fi

step "Python-Umgebung mit sounddevice (nutzt numpy/pyserial aus dem System)"
sudo -u "$USER_NAME" python3 -m venv --system-site-packages "$REPO_DIR/.venv"
sudo -u "$USER_NAME" "$REPO_DIR/.venv/bin/pip" install -q sounddevice

step "Pruefen"
sudo -u "$USER_NAME" "$REPO_DIR/.venv/bin/python" -c "import serial, numpy, sounddevice; print('pyserial', serial.VERSION, '| numpy', numpy.__version__, '| sounddevice', sounddevice.__version__)"
echo
echo "Fertig. Neu anmelden (Gruppen dialout/audio gelten erst dann)."
echo "Lidar-Ports:  $REPO_DIR/.venv/bin/python $REPO_DIR/fleet_client.py live --list-ports"
echo "Mikrofone:    $REPO_DIR/.venv/bin/python $REPO_DIR/fleet_client.py live --mic-list"
