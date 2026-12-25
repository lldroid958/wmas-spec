FROM debian:bookworm-slim
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3 python-is-python3 python3-yaml python3-numpy iverilog make \
    && rm -rf /var/lib/apt/lists/*
USER 65534:65534
ENTRYPOINT ["/bin/bash", "-ec", "cp -R /snapshot/. /work/ && cp -R /draft/. /work/ && exec /usr/bin/timeout --kill-after=3 -- 180 \"$@\"", "sandbox"]
