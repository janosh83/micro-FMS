# ArduPlane software-in-the-loop simulator. The first build takes a while.
FROM ubuntu:24.04

ARG ARDUPILOT_REF=ArduPlane-stable

RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates g++ git make python3 python3-dev python3-venv \
    && rm -rf /var/lib/apt/lists/*

# Python tools for the ArduPilot build (empy must stay at 3.x) and MAVProxy as a command-line ground station.
RUN python3 -m venv /opt/venv
ENV PATH=/opt/venv/bin:$PATH
RUN pip install --no-cache-dir empy==3.3.4 pexpect future setuptools pymavlink dronecan MAVProxy

RUN git clone --depth 1 --branch ${ARDUPILOT_REF} --recurse-submodules --shallow-submodules \
        https://github.com/ArduPilot/ardupilot.git /ardupilot
WORKDIR /ardupilot
RUN ./waf configure --board sitl && ./waf plane

COPY run-sitl.sh /usr/local/bin/run-sitl
RUN chmod +x /usr/local/bin/run-sitl

# 5760 = SERIAL0 (the FMS), 5762 = SERIAL1 (a ground station). SITL waits for a client on 5760 before it starts.
EXPOSE 5760 5762
WORKDIR /sitl
CMD ["run-sitl"]
