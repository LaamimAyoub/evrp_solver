#!/bin/bash
#SBATCH --partition=longq
#SBATCH --job-name="evrp_large"
#SBATCH --nodes=1
#SBATCH --cpus-per-task=10
#SBATCH -o %x-%j.out
#SBATCH -e %x-%j.err
#SBATCH --mail-user="ayoublaamim1996@gmail.com"
#SBATCH --mem=100G

set -euo pipefail

# Unload default gcc/10.2.0 and load matched EasyBuild GCC 13.2.0 toolchain
module unload gcc/10.2.0 2>/dev/null || true
module load GCC/13.2.0
module load CMake/3.27.6-GCCcore-13.2.0
module load Ninja/1.11.1-GCCcore-13.2.0
module load git/2.42.0-GCCcore-13.2.0

export CC="$(command -v gcc)"
export CXX="$(command -v g++)"

WORK_DIR="/home/a.laamim/evrp_solver"
THREADS="${SLURM_CPUS_PER_TASK:-36}"
INSTANCES_FILE="$WORK_DIR/instances_large.txt"
OUTPUT_DIR="$WORK_DIR/outputs_large"
BUILD_DIR="$WORK_DIR/build_large"

cd "$WORK_DIR"

echo "Host: $(hostname)"
echo "Work dir: $WORK_DIR"
echo "Instances: $INSTANCES_FILE"
echo "Output dir: $OUTPUT_DIR"
echo "Threads: $THREADS"
echo "Compiler: $CXX ($("$CXX" --version | head -n 1))"
echo "CMake: $(cmake --version | head -n 1)"

# Reuse pre-built binary if available; otherwise build in a job-specific dir
# (safe to run concurrently with run_small.sl)
if [ -x "$WORK_DIR/build/evrp_solver" ]; then
    BINARY="$WORK_DIR/build/evrp_solver"
    echo "Using existing binary: $BINARY"
else
    echo "--- Building Project in $BUILD_DIR ---"
    CMAKE_ARGS=(-G Ninja -S "$WORK_DIR" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release)
    if [ -d "$WORK_DIR/build/_deps/pugixml-src" ] && \
       [ -d "$WORK_DIR/build/_deps/spdlog-src" ] && \
       [ -d "$WORK_DIR/build/_deps/highs-src" ]; then
        echo "Reusing pre-fetched sources from build/_deps offline"
        CMAKE_ARGS+=(
            -DFETCHCONTENT_SOURCE_DIR_PUGIXML="$WORK_DIR/build/_deps/pugixml-src"
            -DFETCHCONTENT_SOURCE_DIR_SPDLOG="$WORK_DIR/build/_deps/spdlog-src"
            -DFETCHCONTENT_SOURCE_DIR_HIGHS="$WORK_DIR/build/_deps/highs-src"
        )
    fi
    cmake "${CMAKE_ARGS[@]}"
    cmake --build "$BUILD_DIR" --target evrp_solver -j "$THREADS"
    BINARY="$BUILD_DIR/evrp_solver"
fi

echo "--- Running Large Batch (c=160..320, 40 instances x 4 = 160 runs) ---"
"$BINARY" \
    --instances "$INSTANCES_FILE" \
    --threads "$THREADS" \
    --iterations 100 \
    --seed 42 \
    --hc-time-limit 60 \
    --output "$OUTPUT_DIR"

echo "Done"
