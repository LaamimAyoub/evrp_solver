#include <spdlog/spdlog.h>

#include <filesystem>
#include <iostream>
#include <string>

#include "data_reader/data_reader.h"
#include "models/models.h"

namespace fs = std::filesystem;

int main(int argc, char* argv[]) {
  const std::string instance = (argc >= 2) ? argv[1] : "tc0c10s2cf1.xml";

  try {
    models::Problem problem =
        (argc >= 2 && fs::exists(instance))
            ? read_problem(fs::path(instance))
            : read_problem(instance);

    std::cout << "Loaded instance: " << problem.name << "\n"
              << "Dataset: " << problem.dataset << "\n"
              << "Nodes: " << problem.nb_nodes
              << " (customers: " << problem.nb_customers
              << ", charging stations: " << problem.nb_charging_stations
              << ")\n"
              << "Depot: id=" << problem.depot.id << " (" << problem.depot.x
              << ", " << problem.depot.y << ")\n"
              << "Fleet:\n"
              << "  battery_capacity: " << problem.fleet.battery_capacity
              << "\n"
              << "  capacity: " << problem.fleet.capacity << "\n"
              << "  energy_consumption_rate: "
              << problem.fleet.energy_consumption_rate << "\n"
              << "  max_travel_time: " << problem.fleet.max_travel_time << "\n"
              << "  departure_node_id: " << problem.fleet.departure_node_id
              << "\n"
              << "  arrival_node_id: " << problem.fleet.arrival_node_id << "\n"
              << "  charging_functions: "
              << problem.fleet.charging_functions.size() << "\n";

    if (!problem.customers.empty()) {
      const auto& first_customer = problem.customers.front();
      std::cout << "Sample distance (depot " << problem.depot.id
                << " -> customer " << first_customer.id
                << "): " << problem.distance(problem.depot.id, first_customer.id)
                << "\n";
    }
  } catch (const std::exception& e) {
    spdlog::error("Failed to load instance '{}': {}", instance, e.what());
    return 1;
  }

  return 0;
}
