# RBD-Benchmarks (Neuman et al., IROS 2019): RBDL 2.6.0, Pinocchio 2.0.0,
# RigidBodyDynamics.jl 1.4.0 and RobCoGen 0.5.1, built with upstream's Makefiles
# and Clang 6 (/opt/rbd), and the three C++ libraries again with GCC 7 (/opt/rbd-gcc).
#
#   docker build -f docker/Dockerfile -t rbd-benchmarks:demo .
#   docker run --rm rbd-benchmarks:demo                 # demo with PASS/FAIL checks
#   docker run --rm rbd-benchmarks:demo bash docker/run_full.sh    # Fig. 2, 100 000 inputs
#
# RobCoGen's generated CMake files use -march=native: build on the machine that runs it.

FROM julia:1.1.0 AS julia

# ---- Julia packages at the versions of the three Manifest.toml files, by git only
FROM ubuntu:18.04 AS packages
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates git \
 && rm -rf /var/lib/apt/lists/*
COPY --from=julia /usr/local/julia /usr/local/julia
COPY docker/fetch_julia_packages.jl /tmp/
COPY description/generation/Manifest.toml /tmp/m1/
COPY libs/rbdjl/static-rbdjl/Manifest.toml /tmp/m2/
COPY input_data_gen/Manifest.toml /tmp/m3/
RUN git clone --quiet --depth 1 https://github.com/JuliaRegistries/General /tmp/General \
 && /usr/local/julia/bin/julia /tmp/fetch_julia_packages.jl /tmp/General /opt/depot \
      /tmp/m1/Manifest.toml /tmp/m2/Manifest.toml /tmp/m3/Manifest.toml

# ---- Library sources, packed under the archive names upstream's Makefiles expect
FROM ubuntu:18.04 AS sources
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates git wget zip \
 && rm -rf /var/lib/apt/lists/*
WORKDIR /src
COPY libs/robcogen/robcogen.md5 .
RUN set -e; git config --global url.https://github.com/.insteadOf git://github.com/; \
    git clone -q --depth 1 -b 3.3.7 https://gitlab.com/libeigen/eigen.git eigen-eigen-3.3.7; \
    git clone -q --depth 1 -b v2.6.0 https://github.com/rbdl/rbdl rbdl-rbdl-2.6.0; \
    git clone -q --depth 1 -b v2.0.0 --recurse-submodules --shallow-submodules \
        https://github.com/stack-of-tasks/pinocchio pinocchio-2.0.0; \
    git clone -q https://github.com/mfrigerio17/urdf2kindsl urdf2kindsl; \
    git -C urdf2kindsl checkout -q f67ea108407cd5c37888e13a932f41187803265a; \
    for d in eigen-eigen-3.3.7 rbdl-rbdl-2.6.0 pinocchio-2.0.0; do \
        echo "$d $(git -C $d rev-parse HEAD)"; done; \
    echo 2.0.0 > pinocchio-2.0.0/.version; \
    find . -name .git -prune -exec rm -rf {} +; \
    tar -czf eigen.tar.gz eigen-eigen-3.3.7; \
    tar -czf pinocchio-2.0.0.tar.gz pinocchio-2.0.0; \
    zip -q -r v2.6.0.zip rbdl-rbdl-2.6.0; \
    wget -q https://bitbucket.org/robcogenteam/robcogen-downloads/downloads/robcogen-0.5.1.zip; \
    echo "$(cut -d' ' -f1 robcogen.md5)  robcogen-0.5.1.zip" | md5sum -c -

# ---- Maxima 5.41.0 (Ubuntu 18.04's version) compiled with SBCL. Ubuntu's package uses GCL, which
# stops with "personality failure" under Docker's default seccomp profile. Upstream's CI used SBCL too.
FROM ubuntu:18.04 AS maxima
RUN sed -i 's/^# deb-src/deb-src/' /etc/apt/sources.list && apt-get update \
 && apt-get install -y --no-install-recommends dpkg-dev make sbcl python texinfo perl \
 && rm -rf /tmp/src && mkdir /tmp/src && cd /tmp/src && apt-get source maxima
RUN cd /tmp/src/maxima-5.41.0 && ./configure --enable-sbcl --prefix=/opt/maxima > /tmp/configure.log \
 && make -C src > /tmp/make.log 2>&1 && make -C src install > /dev/null && make -C share install > /dev/null \
 && echo 'load(trgsmp)$ trigsimp(sin(x)^2+cos(x)^2+41);' | /opt/maxima/bin/maxima --very-quiet | grep 42

# ---- Build and run image
FROM ubuntu:18.04
RUN apt-get update && apt-get install -y --no-install-recommends \
      clang-6.0 g++-7 cmake make pkg-config patch unzip wget \
      libboost-dev libboost-system-dev libboost-filesystem-dev libboost-test-dev \
      libboost-serialization-dev liburdfdom-dev liburdfdom-headers-dev \
      openjdk-11-jre-headless sbcl python python-numpy python3-numpy \
      libxml2 libopenspecfun1 libexpat1 zlib1g gcc-7 valgrind util-linux \
 && ln -s /usr/bin/gcc-7 /usr/local/bin/gcc && ln -s /usr/bin/g++-7 /usr/local/bin/g++ \
 && rm -rf /var/lib/apt/lists/*
ARG UID=1000
RUN useradd -m -u ${UID} bench && install -d -o bench -g bench /opt/rbd /opt/rbd-gcc /opt/depot
COPY --from=julia /usr/local/julia /usr/local/julia
COPY --from=maxima /opt/maxima /opt/maxima
RUN ln -s /opt/maxima/bin/maxima /usr/bin/maxima
COPY --from=packages --chown=bench:bench /opt/depot /opt/depot
ENV JULIA=/usr/local/julia/bin/julia JULIA_DEPOT_PATH=/opt/depot \
    LANG=C.UTF-8 CC=clang-6.0 CXX=clang++-6.0 RBD=/opt/rbd RBD_GCC=/opt/rbd-gcc
USER bench
WORKDIR /opt/rbd
COPY --chown=bench:bench LICENSE README.md ./
COPY --chown=bench:bench description description
COPY --chown=bench:bench libs libs
COPY --chown=bench:bench testbenches testbenches
COPY --chown=bench:bench experiments experiments
COPY --chown=bench:bench input_data_gen input_data_gen
COPY --chown=bench:bench results results
COPY --from=sources --chown=bench:bench /src/urdf2kindsl description/urdf2kindsl
COPY --from=sources --chown=bench:bench /src/eigen.tar.gz /src/v2.6.0.zip libs/rbdl/
COPY --from=sources --chown=bench:bench /src/eigen.tar.gz /src/pinocchio-2.0.0.tar.gz libs/pinocchio/
COPY --from=sources --chown=bench:bench /src/eigen.tar.gz /src/robcogen-0.5.1.zip libs/robcogen/
# From here on no network: nothing can be fetched behind our back.
# Four Julia packages normally download binaries or look for a compiler when they are
# built; write the files their build scripts would write, pointing at Ubuntu's libraries.
RUN --network=none set -e; P=/opt/depot/packages; X=/usr/lib/x86_64-linux-gnu; \
    stub() { printf "const $2 = \"%s\"\ncheck_deps() = nothing\n" "$3" >> "$(ls -d $P/$1/*/deps)/deps.jl"; }; \
    stub LightXML libxml2 $X/libxml2.so.2; \
    stub LibCURL libcurl $X/libcurl.so.4; \
    stub SpecialFunctions openspecfun "$(ls $X/libopenspecfun.so.1* | head -1)"; \
    printf 'const gcc = `gcc-7`\n' > "$(ls -d $P/PackageCompiler/*/deps)/deps.jl"; \
    ln -s /opt/depot libs/rbdjl/packages; \
    sed -i '/^repo-/d' description/generation/Manifest.toml   # same tree hash, already in the depot
RUN --network=none for p in description/generation libs/rbdjl/static-rbdjl input_data_gen; do \
      $JULIA --project=$p --startup-file=no -e 'import Pkg; Pkg.instantiate()' || exit 1; done
RUN --network=none cp -r description/urdf/simplified /tmp/simplified.orig && make -C description \
 && diff -r /tmp/simplified.orig description/urdf/simplified && echo "simplified URDFs identical to the tracked ones"
RUN --network=none make -C libs/rbdl MAKEFLAGS=-j2
RUN --network=none make -C libs/pinocchio MAKEFLAGS=-j2
RUN --network=none make -C libs/robcogen VERBOSE=1
RUN --network=none make -C libs/rbdjl
RUN --network=none cd input_data_gen && $JULIA --project=. --startup-file=no \
      -e 'using BenchmarkInputDataGen; write_csv_files(num_samples=10_000)' && du -sh ../csv
# Second tree for GCC 7: same sources, models and generated code
RUN --network=none set -e; export CC=gcc-7 CXX=g++-7; cd /opt/rbd-gcc; \
    mkdir libs; cp -a /opt/rbd/testbenches /opt/rbd/experiments /opt/rbd/results .; \
    ln -s /opt/rbd/description description; ln -s /opt/rbd/csv csv; cp -a /opt/rbd/libs/Eigen.mk libs/; \
    for l in rbdl pinocchio robcogen; do cp -a /opt/rbd/libs/$l libs/; \
      rm -rf libs/$l/build libs/$l/install libs/$l/eigen-src; done; \
    make -C libs/rbdl MAKEFLAGS=-j2; make -C libs/pinocchio MAKEFLAGS=-j2; make -C libs/robcogen; \
    rm -rf /opt/rbd*/libs/*/build /opt/rbd*/libs/*/eigen-src
COPY --chown=bench:bench docker/build_benches.sh docker/dump.cc docker/freqshim.c docker/
RUN --network=none bash docker/build_benches.sh > /tmp/benches.log 2>&1 || { grep -v warning /tmp/benches.log | tail -40; exit 1; }
COPY --chown=bench:bench docker docker
CMD ["bash", "/opt/rbd/docker/run_demo.sh"]
