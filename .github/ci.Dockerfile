FROM ros:humble

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        python3-numpy \
        python3-pytest \
        ros-humble-ament-copyright \
        ros-humble-ament-flake8 \
        ros-humble-ament-pep257 \
    && rm -rf /var/lib/apt/lists/*
