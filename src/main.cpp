#include <spdlog/spdlog.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "data_reader/data_reader.h"
#include "models/models.h"
#include "output_writer/output_writer.h"
#include "solvers/ils/ils_solver.h"

namespace fs = std::filesystem;

namespace {

struct CaseSpec {
  const char* name;
  const char* method_str;
  const char* suffix;
  solvers::ils::FrvcpMethod method;
  bool enable_hc;
};

constexpr std::array<CaseSpec, 4> kCases = {{
    {"forward_no_hc", "forward", "_forward_no_hc",
     solvers::ils::FrvcpMethod::FORWARD_LABELING, false},
    {"forward_hc", "forward", "_forward_hc",
     solvers::ils::FrvcpMethod::FORWARD_LABELING, true},
    {"highs_no_hc", "highs", "_highs_no_hc",
     solvers::ils::FrvcpMethod::HIGHS_SOLVER, false},
    {"highs_hc", "highs", "_highs_hc", solvers::ils::FrvcpMethod::HIGHS_SOLVER,
     true},
}};

struct Task {
  size_t instance_idx;
  size_t case_idx;
};

struct RunResult {
  std::string instance_name;
  std::string case_name;
  std::string method_str;
  bool enable_hc = false;
  std::string status = "PENDING";
  double travel_time = 0.0;
  double total_time = 0.0;
  double service_time = 0.0;
  double charging_time = 0.0;
  double distance = 0.0;
  int vehicles = 0;
  double exec_seconds = 0.0;
};

std::string trim(const std::string& s) {
  const auto first = s.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = s.find_last_not_of(" \t\r\n");
  return s.substr(first, last - first + 1);
}

std::vector<std::string> read_instance_list(const fs::path& list_path) {
  std::ifstream file(list_path);
  if (!file.is_open()) {
    throw std::runtime_error("Could not open instances file: " +
                             list_path.string());
  }

  std::vector<std::string> instances;
  std::string line;
  while (std::getline(file, line)) {
    std::string entry = trim(line);
    if (entry.empty() || entry[0] == '#') {
      continue;
    }
    instances.push_back(std::move(entry));
  }

  std::cout << "Loaded " << instances.size() << " instance(s) from "
            << list_path.string() << "\n";
  return instances;
}

size_t detect_default_threads() {
  if (const char* slurm_cpus = std::getenv("SLURM_CPUS_PER_TASK")) {
    try {
      int n = std::stoi(slurm_cpus);
      if (n > 0) {
        return static_cast<size_t>(n);
      }
    } catch (...) {
    }
  }
  unsigned int hw = std::thread::hardware_concurrency();
  return hw > 0 ? static_cast<size_t>(hw) : 1;
}

spdlog::level::level_enum parse_log_level(const std::string& level_str) {
  if (level_str == "debug") return spdlog::level::debug;
  if (level_str == "info") return spdlog::level::info;
  if (level_str == "warn" || level_str == "warning") return spdlog::level::warn;
  if (level_str == "error") return spdlog::level::err;
  throw std::invalid_argument("Invalid --log-level '" + level_str +
                              "'. Expected warn, info, debug, or error.");
}

void print_usage(const char* prog_name) {
  std::cout << "Usage: " << prog_name
            << " [--instances file.txt | --instance name.xml]"
               " [--threads N] [--iterations N] [--seed S]"
               " [--hc-time-limit seconds] [--output dir]"
               " [--log-level warn|info|debug] [--list-only]\n";
}

void write_comparison_csv(
    const fs::path& csv_path,
    const std::vector<std::unique_ptr<models::Problem>>& problems,
    const std::vector<RunResult>& results) {
  std::ofstream csv(csv_path);
  if (!csv.is_open()) {
    spdlog::error("Could not open {} for writing.", csv_path.string());
    return;
  }

  csv << "Instance";
  for (const char* prefix :
       {"ForwardNoHC", "ForwardHC", "HighsNoHC", "HighsHC"}) {
    csv << "," << prefix << "_TravelTime"
        << "," << prefix << "_TotalTime"
        << "," << prefix << "_Dist"
        << "," << prefix << "_Veh"
        << "," << prefix << "_Exec";
  }
  csv << "\n";

  csv << std::fixed << std::setprecision(2);
  for (size_t inst_idx = 0; inst_idx < problems.size(); ++inst_idx) {
    csv << problems[inst_idx]->name;
    for (size_t case_idx = 0; case_idx < kCases.size(); ++case_idx) {
      const RunResult& r = results[inst_idx * kCases.size() + case_idx];
      csv << "," << r.travel_time << "," << r.total_time << "," << r.distance
          << "," << r.vehicles << "," << r.exec_seconds;
    }
    csv << "\n";
  }
  csv.close();
}

void print_summary_table(
    const std::vector<std::unique_ptr<models::Problem>>& problems,
    const std::vector<RunResult>& results) {
  std::cout << "\n"
            << std::setfill('=') << std::setw(116) << "" << std::setfill(' ')
            << "\n";
  std::cout << std::left << std::setw(20) << "Instance"
            << " | " << std::setw(22) << "Forward (no HC)"
            << " | " << std::setw(22) << "Forward (HC)"
            << " | " << std::setw(22) << "HiGHS (no HC)"
            << " | " << std::setw(22) << "HiGHS (HC)"
            << "\n";
  std::cout << std::setfill('-') << std::setw(116) << "" << std::setfill(' ')
            << "\n";

  std::cout << std::fixed << std::setprecision(2);
  for (size_t inst_idx = 0; inst_idx < problems.size(); ++inst_idx) {
    std::cout << std::left << std::setw(20) << problems[inst_idx]->name;
    for (size_t case_idx = 0; case_idx < kCases.size(); ++case_idx) {
      const RunResult& r = results[inst_idx * kCases.size() + case_idx];
      std::ostringstream cell;
      if (r.status == "OK") {
        cell << std::fixed << std::setprecision(2) << r.travel_time << " / "
             << r.vehicles << "v (" << r.exec_seconds << "s)";
      } else {
        cell << r.status;
      }
      std::cout << " | " << std::left << std::setw(22) << cell.str();
    }
    std::cout << "\n";
  }
  std::cout << std::setfill('=') << std::setw(116) << "" << std::setfill(' ')
            << "\n";
}

}  // namespace

int main(int argc, char* argv[]) {
  fs::path instances_file = "instances.txt";
  std::string single_instance;
  size_t num_threads = detect_default_threads();
  int iterations = 100;
  int seed = 42;
  double hc_time_limit = 60.0;
  fs::path output_dir = "outputs";
  std::string log_level_str = "warn";
  bool list_only = false;

  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      print_usage(argv[0]);
      return 0;
    } else if (arg == "--instances" && i + 1 < argc) {
      instances_file = argv[++i];
    } else if (arg == "--instance" && i + 1 < argc) {
      single_instance = argv[++i];
    } else if (arg == "--threads" && i + 1 < argc) {
      int n = std::stoi(argv[++i]);
      if (n <= 0) {
        std::cerr << "Invalid --threads " << n << ". Must be positive.\n";
        return 1;
      }
      num_threads = static_cast<size_t>(n);
    } else if (arg == "--iterations" && i + 1 < argc) {
      iterations = std::stoi(argv[++i]);
    } else if (arg == "--seed" && i + 1 < argc) {
      seed = std::stoi(argv[++i]);
    } else if (arg == "--hc-time-limit" && i + 1 < argc) {
      hc_time_limit = std::stod(argv[++i]);
    } else if (arg == "--output" && i + 1 < argc) {
      output_dir = argv[++i];
    } else if (arg == "--log-level" && i + 1 < argc) {
      log_level_str = argv[++i];
    } else if (arg == "--list-only") {
      list_only = true;
    } else {
      std::cerr << "Unknown or incomplete option: " << arg << "\n";
      print_usage(argv[0]);
      return 1;
    }
  }

  if (iterations < 0) {
    std::cerr << "Invalid --iterations " << iterations
              << ". Must be non-negative.\n";
    return 1;
  }
  if (hc_time_limit <= 0.0) {
    std::cerr << "Invalid --hc-time-limit " << hc_time_limit
              << ". Must be positive.\n";
    return 1;
  }

  try {
    spdlog::set_level(parse_log_level(log_level_str));
  } catch (const std::exception& e) {
    std::cerr << e.what() << "\n";
    return 1;
  }

  std::vector<std::string> instance_names;
  try {
    if (!single_instance.empty()) {
      instance_names.push_back(single_instance);
    } else {
      instance_names = read_instance_list(instances_file);
    }
  } catch (const std::exception& e) {
    std::cerr << "Error: " << e.what() << "\n";
    return 1;
  }

  if (list_only) {
    for (const auto& name : instance_names) {
      std::cout << name << "\n";
    }
    return 0;
  }

  if (instance_names.empty()) {
    std::cerr << "No instances to run.\n";
    return 0;
  }

  // Pre-load all instances on the main thread and create per-instance output
  // folders before launching workers (avoids concurrent mkdir races and keeps
  // raw pointers inside models::Problem::all_nodes stable across threads).
  std::vector<std::unique_ptr<models::Problem>> problems;
  std::vector<fs::path> instance_output_dirs;
  problems.reserve(instance_names.size());
  instance_output_dirs.reserve(instance_names.size());

  fs::create_directories(output_dir);

  for (const auto& name : instance_names) {
    try {
      models::Problem loaded =
          fs::exists(name) ? read_problem(fs::path(name)) : read_problem(name);
      auto problem_ptr = std::make_unique<models::Problem>(std::move(loaded));
      problem_ptr->rebuild_all_nodes();

      fs::path inst_out = output_dir / problem_ptr->name;
      fs::create_directories(inst_out);

      problems.push_back(std::move(problem_ptr));
      instance_output_dirs.push_back(std::move(inst_out));
    } catch (const std::exception& e) {
      spdlog::error("Failed to load instance '{}': {}", name, e.what());
    }
  }

  if (problems.empty()) {
    std::cerr << "Failed to load any instances.\n";
    return 1;
  }

  // Build flat 2x2 task queue (4 cases per instance)
  std::vector<Task> tasks;
  tasks.reserve(problems.size() * kCases.size());
  for (size_t inst_idx = 0; inst_idx < problems.size(); ++inst_idx) {
    for (size_t case_idx = 0; case_idx < kCases.size(); ++case_idx) {
      tasks.push_back({inst_idx, case_idx});
    }
  }

  std::vector<RunResult> results(tasks.size());

  // Open incremental long-format results.csv
  const fs::path results_csv_path = output_dir / "results.csv";
  std::ofstream results_csv(results_csv_path);
  if (!results_csv.is_open()) {
    std::cerr << "Could not open " << results_csv_path.string()
              << " for writing.\n";
    return 1;
  }
  results_csv
      << "Instance,Case,Method,HC,Status,TravelTime,TotalTime,ServiceTime,"
         "ChargingTime,Distance,Vehicles,ExecSeconds\n";
  results_csv.flush();

  const size_t total_tasks = tasks.size();
  const size_t worker_count = std::min(num_threads, total_tasks);

  std::cout << "Starting " << total_tasks << " run(s) (" << problems.size()
            << " instance(s) x " << kCases.size() << " cases) across "
            << worker_count << " worker thread(s) -> " << output_dir.string()
            << "\n";

  auto wall_start = std::chrono::high_resolution_clock::now();

  std::atomic<size_t> next_task{0};
  std::atomic<size_t> completed_tasks{0};
  std::mutex io_mutex;

  auto worker = [&]() {
    while (true) {
      const size_t task_idx = next_task.fetch_add(1);
      if (task_idx >= total_tasks) {
        break;
      }

      const Task task = tasks[task_idx];
      const models::Problem& problem = *problems[task.instance_idx];
      const fs::path& inst_out_dir = instance_output_dirs[task.instance_idx];
      const CaseSpec& spec = kCases[task.case_idx];

      RunResult res;
      res.instance_name = problem.name;
      res.case_name = spec.name;
      res.method_str = spec.method_str;
      res.enable_hc = spec.enable_hc;

      solvers::ils::IlsConfig config;
      config.nb_iterations = iterations;
      config.seed = seed;
      config.method = spec.method;
      config.enable_hc = spec.enable_hc;
      config.hc_time_limit = hc_time_limit;

      auto t0 = std::chrono::high_resolution_clock::now();
      try {
        models::Solution sol = solvers::ils::solve(problem, config);
        auto t1 = std::chrono::high_resolution_clock::now();
        res.exec_seconds = std::chrono::duration<double>(t1 - t0).count();

        output_writer::SolutionStats stats =
            output_writer::OutputWriter::get_solution_stats(sol, problem);
        output_writer::OutputWriter::write_results(sol, problem, inst_out_dir,
                                                   spec.suffix);

        res.status = "OK";
        res.travel_time = stats.travel_time;
        res.total_time = stats.total_time;
        res.service_time = stats.total_service_time;
        res.charging_time = stats.total_charging_time;
        res.distance = stats.total_distance;
        res.vehicles = stats.num_vehicles;
      } catch (const std::exception& e) {
        auto t1 = std::chrono::high_resolution_clock::now();
        res.exec_seconds = std::chrono::duration<double>(t1 - t0).count();
        res.status = "ERROR";
        spdlog::error("{} [{}] failed: {}", problem.name, spec.name, e.what());
      } catch (...) {
        auto t1 = std::chrono::high_resolution_clock::now();
        res.exec_seconds = std::chrono::duration<double>(t1 - t0).count();
        res.status = "ERROR";
        spdlog::error("{} [{}] failed with unknown error.", problem.name,
                      spec.name);
      }

      results[task_idx] = res;
      const size_t done = completed_tasks.fetch_add(1) + 1;

      {
        std::lock_guard<std::mutex> lock(io_mutex);
        results_csv << res.instance_name << "," << res.case_name << ","
                    << res.method_str << "," << (res.enable_hc ? "1" : "0")
                    << "," << res.status << "," << std::fixed
                    << std::setprecision(2) << res.travel_time << ","
                    << res.total_time << "," << res.service_time << ","
                    << res.charging_time << "," << res.distance << ","
                    << res.vehicles << "," << res.exec_seconds << "\n";
        results_csv.flush();

        std::cout << "[" << done << "/" << total_tasks << "] "
                  << res.instance_name << " | " << std::left << std::setw(14)
                  << res.case_name << " | " << res.status << std::fixed
                  << std::setprecision(2) << " | Travel=" << res.travel_time
                  << " | Total=" << res.total_time
                  << " | Dist=" << res.distance << " | Veh=" << res.vehicles
                  << " | Exec=" << res.exec_seconds << "s\n";
        std::cout.flush();
      }
    }
  };

  std::vector<std::thread> workers;
  workers.reserve(worker_count);
  for (size_t i = 0; i < worker_count; ++i) {
    workers.emplace_back(worker);
  }
  for (auto& w : workers) {
    w.join();
  }

  results_csv.close();

  auto wall_end = std::chrono::high_resolution_clock::now();
  const double wall_seconds =
      std::chrono::duration<double>(wall_end - wall_start).count();

  const fs::path comparison_csv_path = output_dir / "comparison_results.csv";
  write_comparison_csv(comparison_csv_path, problems, results);
  print_summary_table(problems, results);

  std::cout << std::fixed << std::setprecision(2) << "Completed " << total_tasks
            << " run(s) in " << wall_seconds << "s wall time.\n"
            << "Results written to " << results_csv_path.string() << " and "
            << comparison_csv_path.string() << "\n";

  return 0;
}
