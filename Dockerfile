# SLABIM (ICRA 2025): SLAM-BIM coupled dataset. CPU-only toolbox image that checks one dataset session
# against the BIM and the paper, using Open3D.
#
# Build:   docker build -t osrr/hkust-aerial-robotics__slabim:demo .
#
# Data (public Hugging Face mirror, no account needed; the README SharePoint links are dead):
#          docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data osrr/hkust-aerial-robotics__slabim:demo \
#              bash /slabim/docker/fetch_sample.sh /data 4F_Region3      # ~6 GB zip, ~3.5 GB kept
#
# Demo (headless; ends with "[demo] RESULT: PASS|FAIL"):
#          docker run --rm -v <data>:/data:ro osrr/hkust-aerial-robotics__slabim:demo
#          docker run --rm -v <data>:/data:ro -e SLABIM_SESSION=4F_Region3 -e SLABIM_OUT=/out \
#              -v <out>:/out osrr/hkust-aerial-robotics__slabim:demo
#
# <data> must hold BIM/<X>F/mesh/*.ply and sensor_data/<X>F_Region<Y>/ as in the upstream README.

FROM python:3.10-slim-bookworm

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    PYTHONDONTWRITEBYTECODE=1 \
    OMP_NUM_THREADS=3 \
    SLABIM_ROOT=/data \
    SLABIM_SESSION=4F_Region3

RUN apt-get update && apt-get install -y --no-install-recommends \
        libgomp1 libgl1 libegl1 libx11-6 libusb-1.0-0 curl unzip ca-certificates \
    && rm -rf /var/lib/apt/lists/*

RUN pip install "numpy<2" "open3d==0.18.0" "scipy<1.14" easydict pyyaml

COPY . /slabim
WORKDIR /slabim

RUN useradd -m -u 1000 slabim
USER slabim
CMD ["python3", "/slabim/docker/slabim_demo.py"]
