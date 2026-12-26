#pragma once

#include <filesystem>
#include <string>

#include "models/models.h"

namespace output_writer {

struct SolutionStats {
  double travel_time;
  double total_time;
  double total_service_time;
  double total_charging_time;
  double total_distance;
  int num_vehicles;
};

class OutputWriter {
 public:
  static void write_results(const models::Solution& best_sol,
                            const models::Problem& problem,
                            const std::filesystem::path& output_dir = "outputs",
                            const std::string& suffix = "");
  static SolutionStats get_solution_stats(const models::Solution& best_sol,
                                          const models::Problem& problem);
};

}  // namespace output_writer
