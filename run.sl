#!/bin/bash
#SBATCH --partition=mediumq
#SBATCH --job-name="evrp_solvers"
#SBATCH --nodes=1
#SBATCH --cpus-per-task=60
#SBATCH -o %x-%j.out
#SBATCH -e %x-%j.err
#SBATCH --mail-user="ayoublaamim1996@gmail.com"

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
THREADS="${SLURM_CPUS_PER_TASK:-60}"

cd "$WORK_DIR"

echo "Host: $(hostname)"
echo "Work dir: $WORK_DIR"
echo "Threads: $THREADS"
echo "Compiler: $CXX ($("$CXX" --version | head -n 1))"
echo "CMake: $(cmake --version | head -n 1)"

# Build the project (Release mode, evrp_solver target only)
# If dependencies were pre-fetched into build/_deps on the login node, stay offline.
echo "--- Building Project ---"
CMAKE_ARGS=(-G Ninja -S "$WORK_DIR" -B "$WORK_DIR/build" -DCMAKE_BUILD_TYPE=Release)
if [ -d "$WORK_DIR/build/_deps/pugixml-src" ] && \
   [ -d "$WORK_DIR/build/_deps/spdlog-src" ] && \
   [ -d "$WORK_DIR/build/_deps/highs-src" ]; then
    echo "Pre-fetched dependencies found in build/_deps; configuring with FETCHCONTENT_UPDATES_DISCONNECTED=ON"
    CMAKE_ARGS+=(-DFETCHCONTENT_UPDATES_DISCONNECTED=ON)
fi
cmake "${CMAKE_ARGS[@]}"
cmake --build "$WORK_DIR/build" --target evrp_solver -j "$THREADS"

# Run the 480-run parallel batch (120 Montoya instances x 4 cases)
echo "--- Running Program ---"
if [ -f "$WORK_DIR/build/evrp_solver" ]; then
    "$WORK_DIR/build/evrp_solver" \
        --instances "$WORK_DIR/instances.txt" \
        --threads "$THREADS" \
        --iterations 100 \
        --seed 42 \
        --hc-time-limit 60 \
        --output "$WORK_DIR/outputs"
else
    echo "Error: Binary not found at $WORK_DIR/build/evrp_solver"
    exit 1
fi

echo "Done"
