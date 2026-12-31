#!/bin/sh
# Build the FMS for the Pi (arm64 Linux) and copy it to the Pi over SSH.
#
#   ./deploy.sh                    # to host "fms" (alias in ~/.ssh/config)
#   ./deploy.sh user@192.168.1.50  # another address
#   ./deploy.sh --config           # also overwrite the Pi's fms.toml with the repo's
#
# The binary goes to ~/fms/fms on the Pi. fms.toml is copied only if the Pi has none, so
# tuning edited at the field is kept unless --config is given.
# Restart the FMS on the Pi afterwards: a running FMS keeps the old binary.
set -eu

host=fms
config=no
for arg in "$@"; do
    case "$arg" in
        --config) config=yes ;;
        -*) echo "Unknown option: $arg" >&2; exit 2 ;;
        *) host=$arg ;;
    esac
done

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

echo "== Done. On the Pi: cd fms && ./fms <ADDRESS> fms.toml"
