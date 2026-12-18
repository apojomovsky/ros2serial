# Mutation testing image: Mull for C and C++, mutmut for Python. This image
# is separate from the everyday dev image on purpose: mutation testing runs
# nightly only, never in a pull request check or the pre-PR ritual, so its
# tools must not slow down or reshape what every contributor builds with.
# Reproduce locally with the pins from ci/versions.env, for example:
#   grep -v '^#' ci/versions.env | sed 's/^/--build-arg /' | xargs docker build \
#     -f docker/mutation/Dockerfile -t r2s-mutation .
# Every pin arrives as a build argument from ci/versions.env, which is the
# only source: the pin gate fails a default beside versions.env, and the
# nightly workflow forwards each one explicitly.
ARG UBUNTU_IMAGE
FROM ${UBUNTU_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
ARG CLANG_VERSION
ARG MULL_VERSION
ARG LLVM_VERSION
ARG MULL_SHA256
ARG MULL_LLVM_SHA256
ARG MUTMUT_VERSION
ARG PYTEST_VERSION
ARG HYPOTHESIS_VERSION
ARG PYYAML_VERSION
ARG JSONSCHEMA_VERSION
COPY scripts/apt-install.sh /usr/local/bin/apt-install.sh
RUN apt-install.sh update && apt-install.sh install -y --no-install-recommends \
        clang-${CLANG_VERSION} cmake ninja-build python3 python3-venv python3-pip \
        gcc g++ curl ca-certificates make git \
        libgtest-dev libyaml-cpp-dev \
    && rm -rf /var/lib/apt/lists/*
# libgtest-dev ships only sources: the bridge harness links the static
# libraries, so build them once here instead of on every nightly run.
RUN cmake -S /usr/src/googletest/googletest -B /tmp/gtest-build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/gtest-build -j"$(nproc)" \
    && cp /tmp/gtest-build/lib/libgtest*.a /usr/lib/x86_64-linux-gnu/ \
    && rm -rf /tmp/gtest-build
# Both debs: the LLVM build depends on the base package and the LLVM
# libraries, so apt resolves them instead of a bare dpkg install. Each deb is
# checked against its pinned hash before anything is installed from it.
RUN curl -fsSL -o /tmp/mull.deb \
        https://github.com/mull-project/mull/releases/download/${MULL_VERSION}/Mull-${MULL_VERSION}-ubuntu-amd64-24.04.deb \
    && echo "${MULL_SHA256}  /tmp/mull.deb" | sha256sum -c - \
    && curl -fsSL -o /tmp/mull-llvm.deb \
        https://github.com/mull-project/mull/releases/download/${MULL_VERSION}/Mull-18-${MULL_VERSION}-LLVM-${LLVM_VERSION}-ubuntu-amd64-24.04.deb \
    && echo "${MULL_LLVM_SHA256}  /tmp/mull-llvm.deb" | sha256sum -c - \
    && apt-install.sh update && apt-install.sh install -y /tmp/mull.deb /tmp/mull-llvm.deb \
    && rm /tmp/mull.deb /tmp/mull-llvm.deb \
    && mull-runner --version
# The lock pins every file pip downloads, hashes included, so a mirror cannot
# swap bytes without failing the build.
COPY ci/requirements-mutation.lock /tmp/requirements.lock
RUN python3 -m venv /opt/mutmut \
    && /opt/mutmut/bin/pip install --no-cache-dir --require-hashes -r /tmp/requirements.lock \
    && /opt/mutmut/bin/mutmut --version
ENV PATH="/opt/mutmut/bin:${PATH}"
WORKDIR /src
