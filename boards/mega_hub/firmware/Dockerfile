# Build and upload environment for the Arduino Mega's sketch (mega_hub): arduino-cli and the AVR core, at fixed
# versions, so nothing is installed on the host. firmware.sh builds and uses it.
FROM ubuntu:24.04

ARG ARDUINO_CLI_VERSION=1.1.1
ARG AVR_CORE_VERSION=1.8.6

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        ca-certificates curl && \
    rm -rf /var/lib/apt/lists/*

RUN curl -fsSL "https://github.com/arduino/arduino-cli/releases/download/v${ARDUINO_CLI_VERSION}/arduino-cli_${ARDUINO_CLI_VERSION}_Linux_64bit.tar.gz" \
        | tar -xz -C /usr/local/bin arduino-cli

# The core in a fixed place every user can read (firmware.sh runs the build as the host's user).
ENV ARDUINO_DIRECTORIES_DATA=/opt/arduino ARDUINO_DIRECTORIES_DOWNLOADS=/opt/arduino/staging \
    ARDUINO_DIRECTORIES_USER=/tmp/arduino-user
RUN arduino-cli core update-index && arduino-cli core install "arduino:avr@${AVR_CORE_VERSION}" && \
    chmod -R a+rX /opt/arduino

WORKDIR /fw
