#pragma once
#include "models/models.h"

#include <filesystem>
#include <string>
#include <vector>

#include "pugixml.hpp"

void check_path_exists();
models::Problem read_problem(const std::string& filename);
models::Problem read_problem(const std::filesystem::path& path);
