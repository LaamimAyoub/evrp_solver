#include <spdlog/spdlog.h>

#include <chrono>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>

#include "data_reader/data_reader.h"
#include "models/models.h"
#include "output_writer/output_writer.h"
#include "solvers/ils/ils_solver.h"

namespace fs = std::filesystem;

namespace {

void print_usage(const char* prog_name) {
  std::cout << "Usage: " << prog_name
            << " [instance] [--method forward|highs|both] [--iterations N]"
               " [--seed S] [--output dir] [--no-hc] [--hc-time-limit seconds]\n";
}

void run_and_report(const models::Problem& problem,
                    const solvers::ils::IlsConfig& config,
                    const std::string& label, const std::string& suffix,
                    const fs::path& output_dir) {
  auto start = std::chrono::high_resolution_clock::now();
  models::Solution sol = solvers::ils::solve(problem, config);
  auto end = std::chrono::high_resolution_clock::now();
  std::chrono::duration<double> elapsed = end - start;

  output_writer::SolutionStats stats =
      output_writer::OutputWriter::get_solution_stats(sol, problem);

  std::cout << "[" << label << "] " << std::fixed << std::setprecision(2)
            << "Travel Time: " << sol.travel_time
            << " | Total Time: " << stats.total_time
            << " | Total Distance: " << stats.total_distance
            << " | Vehicles: " << stats.num_vehicles
            << " | Exec: " << elapsed.count() << "s\n";

  if (!output_dir.empty()) {
    output_writer::OutputWriter::write_results(sol, problem, output_dir,
                                               suffix);
  }
}

}  // namespace

int main(int argc, char* argv[]) {
  spdlog::set_level(spdlog::level::info);

  std::string instance = "tc0c10s2cf1.xml";
  std::string method = "both";
  int iterations = 100;
  int seed = 42;
  bool enable_hc = true;
  double hc_time_limit = 60.0;
  fs::path output_dir;

  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      print_usage(argv[0]);
      return 0;
    } else if (arg == "--method" && i + 1 < argc) {
      method = argv[++i];
    } else if (arg == "--iterations" && i + 1 < argc) {
      iterations = std::stoi(argv[++i]);
    } else if (arg == "--seed" && i + 1 < argc) {
      seed = std::stoi(argv[++i]);
    } else if (arg == "--output" && i + 1 < argc) {
      output_dir = argv[++i];
    } else if (arg == "--no-hc") {
      enable_hc = false;
    } else if (arg == "--hc-time-limit" && i + 1 < argc) {
      hc_time_limit = std::stod(argv[++i]);
    } else if (!arg.empty() && arg[0] == '-') {
      spdlog::error("Unknown or incomplete option: {}", arg);
      print_usage(argv[0]);
      return 1;
    } else {
      instance = arg;
    }
  }

  if (method != "forward" && method != "highs" && method != "both") {
    spdlog::error("Invalid --method '{}'. Expected forward, highs, or both.",
                  method);
    return 1;
  }

  if (iterations < 0) {
    spdlog::error("Invalid --iterations {}. Must be non-negative.", iterations);
    return 1;
  }

  if (hc_time_limit <= 0.0) {
    spdlog::error("Invalid --hc-time-limit {}. Must be positive.",
                  hc_time_limit);
    return 1;
  }

  try {
    models::Problem problem =
        fs::exists(instance) ? read_problem(fs::path(instance))
                             : read_problem(instance);
    problem.rebuild_all_nodes();

    std::cout << "Loaded instance: " << problem.name
              << " (customers: " << problem.nb_customers
              << ", charging stations: " << problem.nb_charging_stations
              << ")\n";

    if (method == "forward" || method == "both") {
      solvers::ils::IlsConfig config;
      config.nb_iterations = iterations;
      config.seed = seed;
      config.method = solvers::ils::FrvcpMethod::FORWARD_LABELING;
      config.enable_hc = enable_hc;
      config.hc_time_limit = hc_time_limit;
      run_and_report(problem, config, "FORWARD_LABELING", "_forward",
                     output_dir);
    }

    if (method == "highs" || method == "both") {
      solvers::ils::IlsConfig config;
      config.nb_iterations = iterations;
      config.seed = seed;
      config.method = solvers::ils::FrvcpMethod::HIGHS_SOLVER;
      config.enable_hc = enable_hc;
      config.hc_time_limit = hc_time_limit;
      run_and_report(problem, config, "HIGHS_SOLVER", "_highs", output_dir);
    }
  } catch (const std::exception& e) {
    spdlog::error("Failed to solve instance '{}': {}", instance, e.what());
    return 1;
  }

  return 0;
}
