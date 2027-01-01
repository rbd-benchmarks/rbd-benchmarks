#!/bin/bash
# Build upstream's timing test benches with upstream's Makefiles into <tree>/bin_time,
# and copies with fewer inputs into <tree>/bin_small (demo, valgrind, accumulation test).
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
RBD=${RBD:-/opt/rbd}
RBD_GCC=${RBD_GCC:-/opt/rbd-gcc}
SMALL_N=${SMALL_N:-10000}

build() {  # tree testbench-dir output-dir libraries
  local tree=$1 tb=$2 out=$3 lib rob alg
  export PKG_CONFIG_PATH=$tree/libs/pinocchio/install/lib/pkgconfig:$tree/libs/pinocchio/install/share/pkgconfig
  # pinocchio.pc gives no run path, so the test bench would not find libpinocchio.so
  export LDFLAGS=-Wl,-rpath,$tree/libs/pinocchio/install/lib
  mkdir -p "$out"
  for lib in $4; do
    cd "$tb/$lib/time_$lib"
    if [ "$lib" = robcogen ]; then
      for alg in rnea crba aba; do for rob in iiwa hyq atlas; do
        make -s clean; make -s RBD_BENCHMARKS="$tree" RESULTS="$tree/results" ALG=$alg ROB=$rob
        cp time_robcogen "$out/robcogen_${rob}_$alg"
      done; done
    else
      make -s clean; make -s RBD_BENCHMARKS="$tree" RESULTS="$tree/results"
      cp "time_$lib" "$out/$lib"
    fi
    make -s clean
  done
}

small() {  # copy of the test benches with another number of inputs
  rm -rf "$2"; cp -r "$1/testbenches" "$2"
  sed -i -E "s/(const int NBT = |#define NBT )\(?1000\*100\)?/\1($3)/" "$2"/*/time_*/time_*.cc
  [ "$(grep -lE "NBT = \($3\)|NBT \($3\)" "$2"/*/time_*/time_*.cc | wc -l)" = 4 ]
}

gcc-7 -O2 -Wall -fPIC -shared -o "$RBD/docker/freqshim.so" "$HERE/freqshim.c" -ldl

for spec in "$RBD:clang-6.0:clang++-6.0:rbdl pinocchio rbdjl robcogen" "$RBD_GCC:gcc-7:g++-7:rbdl pinocchio robcogen"; do
  IFS=: read -r tree CC CXX libs <<< "$spec"; export CC CXX
  build "$tree" "$tree/testbenches" "$tree/bin_time" "$libs"
  small "$tree" "$tree/tb_small" "$SMALL_N"
  build "$tree" "$tree/tb_small" "$tree/bin_small" "$libs"
done
export CC=clang-6.0 CXX=clang++-6.0

# callgrind variant: collect only between tic and toc, dump after every toc; 200 inputs
small "$RBD" "$RBD/tb_cg" 200
for h in "$RBD"/tb_cg/*/time_*/tictoc_timer.h; do
  sed -i -e '1i #include <valgrind/callgrind.h>' \
    -e 's/clock_gettime(CLOCK_MONOTONIC,&(stack.top()));/&\n      CALLGRIND_TOGGLE_COLLECT;/' \
    -e 's/clock_gettime(CLOCK_MONOTONIC,&t0);/CALLGRIND_TOGGLE_COLLECT; CALLGRIND_DUMP_STATS;\n      &/' "$h"
done
build "$RBD" "$RBD/tb_cg" "$RBD/bin_cg" "rbdl pinocchio rbdjl robcogen"
# valgrind cannot decode AVX-512, which -march=native selects on newer CPUs: count the instructions of RobCoGen's
# code compiled for Skylake, the instruction set of the paper's i7-7700 (found through LD_LIBRARY_PATH)
mkdir -p "$RBD/bin_cg/lib"
for rob in iiwa hyq atlas; do
  $CXX -std=c++11 -O3 -march=skylake -mtune=skylake -DEIGEN_NO_DEBUG -DEIGEN_DONT_ALIGN_STATICALLY -w -fPIC -shared \
    -I"$RBD/libs/robcogen/install/include/eigen3" -I"$RBD/libs/robcogen/robcogen/etc/cpp-iitrbd" \
    "$RBD/libs/robcogen/gen/$rob/cpp/"*.cpp -Wl,-soname,libiitgen$rob.so -o "$RBD/bin_cg/lib/libiitgen$rob.so"
done

# accumulation variant of the header-only library: every result is used
for n in 100000 "$SMALL_N"; do
  small "$RBD" "$RBD/tb_acc" "$n"
  sed -i -e 's/^ *rnea(model,data,.*;/& acc1 += data.tau.sum();/' -e 's/^ *aba(model,data,.*;/& acc2 += data.ddq.sum();/' \
    -e 's/^ *double time_rnea;/double acc1=0, acc2=0; &/' \
    -e 's/^ *return 0;/std::cout.precision(15); std::cout << "ACC " << acc1 << " " << acc2 << std::endl; &/' \
    "$RBD/tb_acc/pinocchio/time_pinocchio/time_pinocchio.cc"
  [ "$(grep -c 'acc[12]' "$RBD/tb_acc/pinocchio/time_pinocchio/time_pinocchio.cc")" = 4 ]
  build "$RBD" "$RBD/tb_acc" "$RBD/bin_acc$n" pinocchio
done
rm -rf "$RBD/tb_cg" "$RBD/tb_acc" "$RBD/tb_small" "$RBD_GCC/tb_small"

# upstream's check programs (first input against RBD.jl's result), as run_all_check.sh builds them.
# check_rbdjl.cc needs three repairs, made in a copy: it reads the expected values of csv/rbdl (another joint
# order) instead of csv/rbdjl, compares nq instead of nv values, and its CRBA loop starts at a stale column
# index and never runs. Lines 67,69 ("..."ROBOT_MODEL without a space) are an error for clang unless silenced.
mkdir -p "$RBD/bin_check"
rm -rf "$RBD/tb_check"; cp -r "$RBD/testbenches" "$RBD/tb_check"
f=$RBD/tb_check/rbdjl/check_rbdjl/check_rbdjl.cc
n=$(grep -n 'Import CSV output' "$f" | tail -1 | cut -d: -f1)
sed -i -e "$n,\$s#/csv/rbdl/#/csv/rbdjl/#" -e "$n,\$s/j<tot_q;/j<tot_qdot;/" -e "$n,\$s/rowN = col;/rowN = colN;/" "$f"
[ "$(diff "$f" "$RBD/testbenches/rbdjl/check_rbdjl/check_rbdjl.cc" | grep -c '^<')" = 4 ]
export CXXFLAGS=-Wno-reserved-user-defined-literal LDFLAGS=-Wl,-rpath,$RBD/libs/pinocchio/install/lib
for lib in rbdl rbdjl robcogen pinocchio; do for rob in hyq iiwa atlas; do for alg in rnea crba aba; do
  cd "$RBD/tb_check/$lib/check_$lib"
  make -s clean; make -s RBD_BENCHMARKS="$RBD" ALG=$alg ROB=$rob; mv "check_$lib" "$RBD/bin_check/$lib.$rob.$alg"; make -s clean
done; done; done
rm -rf "$RBD/tb_check"
unset CXXFLAGS LDFLAGS

# our dump programs: inverse dynamics, bias, mass matrix and forward dynamics for the first N inputs
mkdir -p "$RBD/bin_dump"
L=$RBD/libs
export PKG_CONFIG_PATH=$L/pinocchio/install/lib/pkgconfig:$L/pinocchio/install/share/pkgconfig
$CXX -std=c++11 -O2 -DUSE_RBDL -I"$L/rbdl/install/include" -I"$L/rbdl/install/include/eigen3" "$HERE/dump.cc" \
  -o "$RBD/bin_dump/rbdl" -L"$L/rbdl/install/lib" -Wl,-rpath,"$L/rbdl/install/lib" -lrbdl -lrbdl_urdfreader
# shellcheck disable=SC2046
$CXX -std=c++11 -O2 -DUSE_PINOCCHIO $(pkg-config --cflags pinocchio) "$HERE/dump.cc" -o "$RBD/bin_dump/pinocchio" $(pkg-config --libs pinocchio) \
  -Wl,-rpath,"$L/pinocchio/install/lib"
for rob in iiwa hyq atlas; do
  I=$L/robcogen/install; fl=1; [ $rob = iiwa ] && fl=0
  $CXX -std=c++11 -O2 -DUSE_ROBCOGEN -DEIGEN_DONT_ALIGN_STATICALLY -DROBOT_NAMESPACE=$rob -DFLOATING=$fl \
    -I"$I/include/eigen3" -I"$I/include/iit/robots/$rob" -I"$I/include" "$HERE/dump.cc" \
    -o "$RBD/bin_dump/robcogen_$rob" "$I/lib/libiitgen$rob.so" -Wl,-rpath,"$I/lib"
done
ls "$RBD"/bin_*
