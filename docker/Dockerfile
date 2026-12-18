# thin layer over the lab image: adds slam and test tools
ARG BASE_IMAGE=fpv-lab2:humble-harmonic-mac
FROM ${BASE_IMAGE}

USER root
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ros-humble-slam-toolbox \
        python3-pytest python3-pytest-cov python3-yaml \
    && rm -rf /var/lib/apt/lists/*
USER ros
