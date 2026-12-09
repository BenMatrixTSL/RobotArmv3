#!/bin/bash
#
# Set or change the Robot Arm control password.
#
# The control password lets a teacher lock arm control and write servo EEPROM
# from the Calibration tab. It is stored only on this Pi, in
# /etc/robot-arm-st3215/control-password (readable by root and the service user
# only) - never in the git repo, so students who can read the source cannot see
# it. The server reads the file on every check, so no restart is needed.
#
# Usage (on the Raspberry Pi):
#   sudo bash set-control-password.sh            # service runs as the sudo user
#   sudo bash set-control-password.sh mxadmin    # or name the service user
#
# If ./set-control-password.sh says "command not found", use "sudo bash ..." (Windows CRLF fix).

set -e

PASSWORD_DIR="/etc/robot-arm-st3215"
PASSWORD_FILE="$PASSWORD_DIR/control-password"

if [ "$EUID" -ne 0 ]; then
    echo "Error: run this script with sudo"
    echo "  sudo bash set-control-password.sh"
    exit 1
fi

# User that runs the server service (must be able to read the file)
if [ -n "$1" ]; then
    SERVICE_USER="$1"
elif [ -n "$SUDO_USER" ]; then
    SERVICE_USER="$SUDO_USER"
else
    SERVICE_USER="pi"
fi

if ! id "$SERVICE_USER" &>/dev/null; then
    echo "Error: user '$SERVICE_USER' does not exist."
    exit 1
fi

if [ ! -t 0 ]; then
    echo "Error: this script asks for the password, so it must be run in a terminal."
    exit 1
fi

if [ -f "$PASSWORD_FILE" ]; then
    echo "A control password is already set - this will replace it."
fi

while true; do
    read -r -s -p "New control password (at least 8 characters): " PASSWORD_1
    echo ""
    read -r -s -p "Type it again: " PASSWORD_2
    echo ""
    if [ "$PASSWORD_1" != "$PASSWORD_2" ]; then
        echo "The passwords do not match - try again."
    elif [ "${#PASSWORD_1}" -lt 8 ]; then
        echo "Too short - use at least 8 characters."
    else
        break
    fi
done

mkdir -p "$PASSWORD_DIR"
chown "root:$SERVICE_USER" "$PASSWORD_DIR"
chmod 750 "$PASSWORD_DIR"

# Write with restrictive permissions from the start, so the password is never
# briefly readable by other users
( umask 077; printf '%s' "$PASSWORD_1" > "$PASSWORD_FILE" )
chown "root:$SERVICE_USER" "$PASSWORD_FILE"
chmod 640 "$PASSWORD_FILE"
unset PASSWORD_1 PASSWORD_2

echo "Control password saved to $PASSWORD_FILE (readable by root and $SERVICE_USER only)."
echo "It takes effect immediately - no restart needed."
