FROM python:3.9-slim-bookworm AS builder
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git pkg-config \
        libusb-1.0-0-dev libssl-dev \
        python3-dev \
    && rm -rf /var/lib/apt/lists/*

ARG LIBRS_TAG=v2.54.2
RUN git clone --depth 1 --branch ${LIBRS_TAG} \
        https://github.com/IntelRealSense/librealsense.git /src/librealsense

WORKDIR /src/librealsense/build

RUN cmake .. \
        -DCMAKE_BUILD_TYPE=Release \
        -DFORCE_LIBUVC=true \
        -DBUILD_PYTHON_BINDINGS=true \
        -DPYTHON_EXECUTABLE=$(which python3) \
        -DBUILD_EXAMPLES=false \
        -DBUILD_GRAPHICAL_EXAMPLES=false \
        -DBUILD_TOOLS=false \
        -DBUILD_UNIT_TESTS=false \
        -DBUILD_WITH_TM2=false \
        -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=OFF \
        -DCHECK_FOR_UPDATES=false \
        -DCMAKE_INSTALL_PREFIX=/opt/librealsense

# --parallel 1 + LTO off keeps peak RAM under the Pi 4's 4 GB ceiling.
RUN cmake --build . --parallel 1 --target install


FROM python:3.9-slim-bookworm
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        libusb-1.0-0 libssl3 \
    && rm -rf /var/lib/apt/lists/*

COPY --from=builder /opt/librealsense/lib/     /usr/local/lib/
COPY --from=builder /opt/librealsense/include/ /usr/local/include/
# librealsense issue #11931: PYTHON_INSTALL_DIR defaults to literal "OFF".
COPY --from=builder /opt/librealsense/OFF/     /tmp/lrs-py/
RUN ldconfig

RUN PY_SITE=$(python3 -c "import sysconfig; print(sysconfig.get_paths()['platlib'])") && \
    PKG="$PY_SITE/pyrealsense2" && \
    mkdir -p "$PKG" && \
    cp /tmp/lrs-py/pyrealsense2.cpython-*-linux-gnu.so "$PKG/" && \
    if ls /tmp/lrs-py/pyrsutils.cpython-*-linux-gnu.so >/dev/null 2>&1; then \
        cp /tmp/lrs-py/pyrsutils.cpython-*-linux-gnu.so "$PKG/"; \
    fi && \
    echo 'from .pyrealsense2 import *' > "$PKG/__init__.py" && \
    rm -rf /tmp/lrs-py && \
    python3 -c "import pyrealsense2 as rs"

RUN pip install --no-cache-dir \
        pyzmq==26.2.0 \
        numpy==1.26.4 \
        zstandard==0.23.0 \
        pillow==10.4.0

WORKDIR /app
COPY publisher.py /app/publisher.py

CMD ["python3", "-u", "publisher.py"]
