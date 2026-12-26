cmake_minimum_required(VERSION 3.14)
project(evrp_solver LANGUAGES CXX)

# Set C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Export the compilation database to help Clang-Tidy / IDE tools find headers
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Default to RelWithDebInfo if no build type is specified
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

# Fetch dependencies
include(FetchContent)
FetchContent_Declare(
    pugixml
    GIT_REPOSITORY https://github.com/zeux/pugixml.git
    GIT_TAG v1.15
)
FetchContent_Declare(
    spdlog
    GIT_REPOSITORY https://github.com/gabime/spdlog.git
    GIT_TAG v1.x
)
FetchContent_Declare(
    highs
    GIT_REPOSITORY https://github.com/ERGO-Code/HiGHS.git
    GIT_TAG v1.14.0
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(pugixml spdlog highs)

# Core library: data reader, problem models, and helpers
add_library(evrp_core STATIC
    src/data_reader/data_reader.cpp
    src/data_reader/data_reader.h
    src/models/models.cpp
    src/models/models.h
    src/helpers/helpers.cpp
    src/helpers/helpers.h
)

target_include_directories(evrp_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(evrp_core PUBLIC
    pugixml::pugixml
    spdlog::spdlog
)

target_compile_definitions(evrp_core PUBLIC
    DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data"
)

# Output writer library (decoupled from solvers)
add_library(evrp_output_writer STATIC
    src/output_writer/output_writer.cpp
    src/output_writer/output_writer.h
)
target_link_libraries(evrp_output_writer PUBLIC evrp_core)

# ILS solver library (forward labeling + HiGHS MILP FRVCP)
add_library(evrp_ils STATIC
    src/solvers/ils/pwlf.cpp
    src/solvers/ils/pwlf.h
    src/solvers/ils/frvcp_forward_label.cpp
    src/solvers/ils/frvcp_forward_label.h
    src/solvers/ils/frvcp_highs.cpp
    src/solvers/ils/frvcp_highs.h
    src/solvers/ils/heuristic_concentration.cpp
    src/solvers/ils/heuristic_concentration.h
    src/solvers/ils/ils.cpp
    src/solvers/ils/ils.h
    src/solvers/ils/ils_solver.cpp
    src/solvers/ils/ils_solver.h
)
target_link_libraries(evrp_ils
    PUBLIC evrp_core
    PRIVATE highs::highs
)

# Executable target
add_executable(evrp_solver src/main.cpp)
target_link_libraries(evrp_solver PRIVATE evrp_core evrp_ils evrp_output_writer)

# --- Clang-Format Setup ---
find_program(CLANG_FORMAT_EXE clang-format)
if(CLANG_FORMAT_EXE)
    file(GLOB_RECURSE FORMAT_SOURCES
        "src/*.cpp"
        "src/*.h"
    )
    add_custom_target(format
        COMMAND ${CLANG_FORMAT_EXE} -i ${FORMAT_SOURCES}
        COMMENT "Running clang-format on project source files..."
    )
endif()
