# Big-endian test image: the s390x cross toolchain plus qemu-user, so the
# nightly job builds the core for a big-endian target and runs its unit and
# vector tests under emulation. This image is separate from the everyday dev
# image on purpose: big-endian runs nightly only, never in a pull request
# check or the pre-PR ritual. Reproduce locally with: task bigendian.
# Every pin arrives as a build argument from ci/versions.env, which is the
# only source: the pin gate fails a default beside versions.env, and
# scripts/run-bigendian.sh forwards each one explicitly.
ARG UBUNTU_IMAGE
FROM ${UBUNTU_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
# The cross toolchain and the emulator, pinned and checked after install:
# apt cannot pin these, so drift fails the build loudly instead of changing
# the nightly silently, as the dev image does for avr-gcc. QEMU_VERSION is
# the upstream version qemu-s390x --version prints, and GCC_S390X_VERSION is
# what s390x-linux-gnu-gcc -dumpfullversion prints. Both came from
# https://packages.ubuntu.com/noble-updates (qemu-user and
# gcc-13-s390x-linux-gnu and g++-13-s390x-linux-gnu) on 2026-11-04.
ARG QEMU_VERSION
ARG GCC_S390X_VERSION
ARG PYTEST_VERSION
ARG HYPOTHESIS_VERSION
ARG PYYAML_VERSION
ARG JSONSCHEMA_VERSION
COPY scripts/apt-install.sh /usr/local/bin/apt-install.sh
RUN apt-install.sh update && apt-install.sh install -y --no-install-recommends \
        gcc-s390x-linux-gnu g++-s390x-linux-gnu qemu-user \
        build-essential clang-format cmake ninja-build \
        python3 python3-venv python3-pip git make \
    && rm -rf /var/lib/apt/lists/* \
    && test "$(qemu-s390x --version | sed -n '1s/.*version \([0-9.]*\).*/\1/p')" = "${QEMU_VERSION}" \
    || { echo "qemu is $(qemu-s390x --version | head -1), Dockerfile pins ${QEMU_VERSION}" >&2; exit 1; } \
    && test "$(s390x-linux-gnu-gcc -dumpfullversion)" = "${GCC_S390X_VERSION}" \
    || { echo "s390x gcc is $(s390x-linux-gnu-gcc -dumpfullversion), Dockerfile pins ${GCC_S390X_VERSION}" >&2; exit 1; } \
    && test "$(s390x-linux-gnu-g++ -dumpfullversion)" = "${GCC_S390X_VERSION}" \
    || { echo "s390x g++ is $(s390x-linux-gnu-g++ -dumpfullversion), Dockerfile pins ${GCC_S390X_VERSION}" >&2; exit 1; }
# clang-format is unpinned, as in the dev image: the emit tests format only
# when it is installed, and skip otherwise.
# The lock pins every file pip downloads, hashes included, so a mirror cannot
# swap bytes without failing the build.
COPY ci/requirements-bigendian.lock /tmp/requirements.lock
RUN python3 -m venv /opt/bigendian \
    && /opt/bigendian/bin/pip install --no-cache-dir --require-hashes -r /tmp/requirements.lock \
    && /opt/bigendian/bin/pytest --version
ENV PATH="/opt/bigendian/bin:${PATH}"
WORKDIR /src
