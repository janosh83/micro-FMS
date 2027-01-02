#!/bin/sh
# Build the FMS for the Pi (arm64 Linux) and copy it to the Pi over SSH.
#
#   ./deploy.sh                    # to host "fms" (alias in ~/.ssh/config)
#   ./deploy.sh user@192.168.1.50  # another address
#   ./deploy.sh --config           # also overwrite the Pi's fms.toml with the repo's
#   ./deploy.sh --service          # also install the systemd service and start it (once)
#
# The binary goes to ~/fms/fms on the Pi. fms.toml and fms.env (the connection, for the
# service) are copied only if the Pi has none, so what was edited at the field is kept;
# --config replaces fms.toml. If the service is running, the FMS is stopped and the service
# starts the new binary; otherwise restart the FMS by hand: a running FMS keeps the old binary.
set -eu

host=fms
config=no
service=no
for arg in "$@"; do
    case "$arg" in
        --config) config=yes ;;
        --service) service=yes ;;
        -*) echo "Unknown option: $arg" >&2; exit 2 ;;
        *) host=$arg ;;
    esac
done

# sudo on the Pi may ask for a password, which needs a terminal here.
if [ "$service" = yes ] && ! [ -t 0 ]; then
    echo "--service needs a terminal (sudo on the Pi may ask for its password): run it in one" >&2
    exit 1
fi

cd "$(dirname "$0")"

echo "== Building for arm64 Linux"
docker compose run --rm build sh -c \
    'cargo build --release && cp /home/pi/target/release/fms /home/pi/micro-FMS/target/fms-pi'

if ! file target/fms-pi | grep -q 'ARM aarch64'; then
    echo "target/fms-pi is not an arm64 Linux binary:" >&2
    file target/fms-pi >&2
    exit 1
fi

echo "== Copying to $host"
ssh "$host" 'mkdir -p fms'
# Copy under another name, then rename: overwriting a running binary fails ("Text file busy"),
# a rename does not, and the running FMS carries on with the old file until restarted.
scp target/fms-pi "$host:fms/fms.new"
ssh "$host" 'chmod +x fms/fms.new && mv fms/fms.new fms/fms'

if [ "$config" = yes ]; then
    scp fms.toml "$host:fms/fms.toml"
    echo "fms.toml replaced"
elif ssh "$host" 'test -e fms/fms.toml'; then
    echo "fms.toml kept (the Pi's own; use --config to replace it)"
else
    scp fms.toml "$host:fms/fms.toml"
    echo "fms.toml copied (the Pi had none)"
fi

if ssh "$host" 'test -e fms/fms.env'; then
    echo "fms.env kept"
else
    scp deploy/fms.env "$host:fms/fms.env"
    echo "fms.env copied: check FMS_ADDRESS (the flight controller's port and baud rate)"
fi

if [ "$service" = yes ]; then
    echo "== Installing the service"
    # The unit names the Pi's user and home: filled in from the Pi's own. `ssh -t`, as sudo
    # may ask for a password.
    user=$(ssh "$host" 'id -un')
    home=$(ssh "$host" 'echo "$HOME"')
    sed -e "s|@USER@|$user|g" -e "s|@HOME@|$home|g" deploy/fms.service |
        ssh "$host" 'cat > fms/fms.service'
    ssh -t "$host" 'sudo install -m 644 fms/fms.service /etc/systemd/system/fms.service &&
        sudo systemctl daemon-reload && sudo systemctl enable --now fms'
    echo "== Done: service installed and started; it starts at boot."
    echo "Its console: ssh $host journalctl -u fms -f"
    exit 0
elif ssh "$host" 'systemctl is-active --quiet fms'; then
    # Stopping it is enough: the service (Restart=always) starts it again 2 s later, with the
    # new binary. It runs as the Pi's user, so this needs no sudo, and no password.
    ssh "$host" 'pkill -x fms'
    echo "== Done: the service starts the new binary in 2 s"
    exit 0
fi

echo "== Done. On the Pi: cd fms && ./fms <ADDRESS> fms.toml (or install the service: --service)"
