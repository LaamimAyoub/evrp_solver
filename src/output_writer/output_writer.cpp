#include "output_writer/output_writer.h"

#include <spdlog/spdlog.h>

#include <filesystem>
#include <fstream>
#include <iomanip>

namespace output_writer {

void OutputWriter::write_results(const models::Solution& best_sol,
                                 const models::Problem& problem,
                                 const std::filesystem::path& output_dir,
                                 const std::string& suffix) {
  if (!std::filesystem::exists(output_dir)) {
    std::filesystem::create_directories(output_dir);
  }

  SolutionStats stats = get_solution_stats(best_sol, problem);

  std::string base_name = problem.name + suffix;

  // Summary file
  std::ofstream summary_file(output_dir / (base_name + "_summary.txt"));
  if (summary_file.is_open()) {
    summary_file << "Problem: " << problem.name << "\n";
    summary_file << "Travel Time: " << std::fixed << std::setprecision(2)
                 << stats.travel_time << "\n";
    summary_file << "Total Time: " << std::fixed << std::setprecision(2)
                 << stats.total_time << "\n";
    summary_file << "Total Service Time: " << std::fixed << std::setprecision(2)
                 << stats.total_service_time << "\n";
    summary_file << "Total Charging Time: " << std::fixed
                 << std::setprecision(2) << stats.total_charging_time << "\n";
    summary_file << "Total Distance: " << std::fixed << std::setprecision(2)
                 << stats.total_distance << "\n";
    summary_file << "Number of Vehicles: " << stats.num_vehicles << "\n";
    summary_file.close();
  } else {
    spdlog::error("Could not open summary file for writing: {}",
                  (output_dir / (base_name + "_summary.txt")).string());
  }

  // Routes file
  std::ofstream routes_file(output_dir / (base_name + "_routes.txt"));
  if (routes_file.is_open()) {
    routes_file << "Routes for problem: " << problem.name << "\n\n";
    for (size_t i = 0; i < best_sol.routes.size(); ++i) {
      routes_file << "Route " << i + 1 << ":\n";
      routes_file << std::left << std::setw(10) << "NodeID" << std::setw(15)
                  << "SoC" << std::setw(20) << "DepartureTime" << std::setw(20)
                  << "ChargingTime"
                  << "\n";
      for (const auto& node : best_sol.routes[i]) {
        routes_file << std::left << std::setw(10) << node.node_id
                    << std::setw(15) << node.soc << std::setw(20)
                    << node.departure_time << std::setw(20)
                    << node.charging_time << "\n";
      }
      routes_file << "--------------------------------------------------\n";
    }
    routes_file.close();
  } else {
    spdlog::error("Could not open routes file for writing: {}",
                  (output_dir / (base_name + "_routes.txt")).string());
  }

  spdlog::info("Results written to {}/ folder for problem: {} with suffix {}",
               output_dir.string(), problem.name, suffix);
}

SolutionStats OutputWriter::get_solution_stats(const models::Solution& best_sol,
                                               const models::Problem& problem) {
  double total_time = 0.0;
  double total_service_time = 0.0;
  double total_charging_time = 0.0;
  double total_distance = 0.0;
  for (const auto& route : best_sol.routes) {
    if (!route.empty()) {
      total_time += route.back().departure_time;

      for (const auto& node : route) {
        const models::Node* node_ptr = problem.all_nodes.at(node.node_id);
        if (node_ptr->type == 1) {
          total_service_time += node_ptr->service_time;
        }
        total_charging_time += node.charging_time;
      }

      for (size_t i = 0; i < route.size() - 1; ++i) {
        total_distance +=
            problem.distance(route[i].node_id, route[i + 1].node_id);
      }
    }
  }
  double travel_time = total_time - total_service_time;
  return {travel_time,
          total_time,
          total_service_time,
          total_charging_time,
          total_distance,
          static_cast<int>(best_sol.routes.size())};
}

}  // namespace output_writer
