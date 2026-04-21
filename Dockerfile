FROM python:3.11-slim-bookworm

ENV DEBIAN_FRONTEND=noninteractive

# librealsense build deps. L515 is discontinued; v2.54.2 is the last
# release with reliable L515 support.
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git pkg-config \
        libssl-dev libusb-1.0-0-dev libudev-dev \
        python3-dev \
    && rm -rf /var/lib/apt/lists/*

ARG LIBRS_VERSION=v2.54.2
RUN git clone --depth=1 --branch ${LIBRS_VERSION} \
        https://github.com/IntelRealSense/librealsense.git /tmp/librealsense \
 && cmake -S /tmp/librealsense -B /tmp/librealsense/build \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_EXAMPLES=OFF \
        -DBUILD_GRAPHICAL_EXAMPLES=OFF \
        -DBUILD_PYTHON_BINDINGS=ON \
        -DPYTHON_EXECUTABLE=$(which python3) \
        -DCMAKE_INSTALL_PREFIX=/usr/local \
 && cmake --build /tmp/librealsense/build --parallel 2 \
 && cmake --install /tmp/librealsense/build \
 && ldconfig \
 && rm -rf /tmp/librealsense

# librealsense installs its Python bindings under /usr/local/lib/python*
ENV PYTHONPATH=/usr/local/lib

RUN pip install --no-cache-dir \
        pyzmq==26.2.0 \
        numpy==1.26.4 \
        zstandard==0.23.0 \
        pillow==10.4.0

WORKDIR /app
COPY publisher.py /app/publisher.py

CMD ["python3", "-u", "publisher.py"]
