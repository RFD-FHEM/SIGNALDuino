FROM debian:bookworm
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates git gcc g++ make cmake libc6-dev libsimavr-dev libelf-dev pkg-config python3 python3-venv \
 && python3 -m venv /opt/pio && /opt/pio/bin/pip install --no-cache-dir platformio \
 && rm -rf /var/lib/apt/lists/*
ENV PATH=/opt/pio/bin:$PATH PLATFORMIO_CORE_DIR=/cache/pio
