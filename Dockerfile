# Dev container for RobotPy 2027 (Python 3.15). Debian 13 (trixie) has glibc 2.41,
# which the RobotPy 2027 native wheels need. The python images include tkinter.
#   docker build . --tag raptacon2027_build
ARG PYTHON_VERSION=3.15
FROM python:${PYTHON_VERSION}-trixie
RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends make vim git \
    && rm -rf /var/lib/apt/lists/*
