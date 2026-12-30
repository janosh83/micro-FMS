# Stand-in for a Raspberry Pi Zero 2 W running Raspberry Pi OS Lite 64-bit.
# Pi OS is Debian plus Pi-specific kernel and firmware, so plain arm64 Debian of the same
# release gives the same CPU architecture, glibc and packages. On an Apple Silicon Mac it runs natively.
FROM --platform=linux/arm64 debian:trixie-slim

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential ca-certificates curl iproute2 libudev-dev pkg-config procps sudo \
    && rm -rf /var/lib/apt/lists/*

# Same default user as on the Pi; dialout gives access to the serial port.
RUN useradd --create-home --shell /bin/bash --groups sudo,dialout pi \
    && echo 'pi ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/pi
USER pi
WORKDIR /home/pi

RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs \
        | sh -s -- -y --profile minimal --default-toolchain stable \
    && mkdir -p /home/pi/target /home/pi/.cargo/registry

# Keep Linux build output apart from the Mac's ./target (different OS, same folder otherwise).
ENV PATH=/home/pi/.cargo/bin:$PATH \
    CARGO_TARGET_DIR=/home/pi/target

WORKDIR /home/pi/micro-FMS
