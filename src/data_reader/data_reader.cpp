#include "data_reader.h"

#include "models/models.h"
#include <spdlog/spdlog.h>

#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "pugixml.hpp"

// We still use the "Stringify" macro because it's the safest way
// to ensure the compiler treats the input as a literal string.
#define STR_HELPER(x) #x
#define STR(x) STR_HELPER(x)

namespace fs = std::filesystem;

void check_path_exists() {
  // 1. Get the path from the compiler macro
  std::string rawPath = STR(DATA_DIR);

  // 1b. Clean path: Remove extra quotes if the macro double-quoted the string
  if (rawPath.size() >= 2 && rawPath.front() == '"' && rawPath.back() == '"') {
    rawPath = rawPath.substr(1, rawPath.size() - 2);
  }

  // 2. Convert to a proper filesystem path
  fs::path dataPath(rawPath);

  // 3. Debugging: Let's see exactly what the computer sees
  spdlog::debug("--- Path Debugging ---");
  spdlog::debug("Raw Macro Output: {}", rawPath);
  spdlog::debug("Absolute Path:    {}", fs::absolute(dataPath).string());

  // 4. Check if it exists
  if (fs::exists(dataPath)) {
    spdlog::info("Result: ✅ Success! Folder found.");
  } else {
    spdlog::error("Result: ❌ Error! Path does not exist.");
    spdlog::error("Current Working Dir: {}", fs::current_path().string());
  }
}

pugi::xml_document load_instance(const fs::path &xmlPath) {
  spdlog::info("Attempting to load: {}", xmlPath.string());

  pugi::xml_document doc;
  pugi::xml_parse_result result = doc.load_file(xmlPath.c_str());

  if (!result) {
    std::string err_msg = "❌ Error: Could not load XML file!";
    spdlog::error(err_msg);
    throw std::runtime_error(err_msg);
  }

  return doc;
}

pugi::xml_document load_instance(const std::string &filename) {
  std::string rawPath = STR(DATA_DIR);
  if (rawPath.size() >= 2 && rawPath.front() == '"' && rawPath.back() == '"') {
    rawPath = rawPath.substr(1, rawPath.size() - 2);
  }
  fs::path xmlPath = fs::path(rawPath) / filename;
  return load_instance(xmlPath);
}

models::ChargingType StrToChargingType(const std::string &str) {
  if (str == "fast") {
    return models::ChargingType::fast;
  }
  if (str == "slow") {
    return models::ChargingType::slow;
  }
  if (str == "normal") {
    return models::ChargingType::normal;
  }

  std::string err_msg = "Charging Type " + str + " is not handled";
  spdlog::error(err_msg);
  throw std::runtime_error(err_msg);
}

void read_info(const pugi::xml_document &doc, models::Problem &problem) {
  pugi::xml_node info = doc.child("instance").child("info");
  problem.dataset = info.child("dataset").text().as_string();
  problem.name = info.child("name").text().as_string();
}

void read_nodes(const pugi::xml_document &doc, models::Problem &problem) {
  std::vector<models::Customer> customers;
  std::vector<models::ChargingStation> charging_stations;
  models::Depot depot;

  // Step into the root 'instance' tag first, then find network/nodes
  pugi::xml_node network = doc.child("instance").child("network");
  pugi::xml_node nodes_container = network.child("nodes");

  int nb_nodes = std::distance(nodes_container.begin(), nodes_container.end());

  for (pugi::xml_node node : nodes_container.children("node")) {
    int id = node.attribute("id").as_int();
    double x = node.child("cx").text().as_double();
    double y = node.child("cy").text().as_double();
    int type = node.attribute("type").as_int();

    switch (type) {
      case 0:
        depot.id = id;
        depot.x = x;
        depot.y = y;
        depot.type = type;
        break;
      case 1: {
        models::Customer customer;
        customer.id = id;
        customer.x = x;
        customer.y = y;
        customer.type = type;
        customers.push_back(std::move(customer));
        break;
      }
      case 2: {
        models::ChargingStation charging_station;
        charging_station.id = id;
        charging_station.x = x;
        charging_station.y = y;
        charging_station.type = type;

        std::string cs_type =
            node.child("custom").child("cs_type").text().as_string();
        charging_station.charging_type = StrToChargingType(cs_type);

        charging_stations.push_back(std::move(charging_station));
        break;
      }
      default:
        throw std::runtime_error("Unknown node type");
    }
  }

  problem.customers = std::move(customers);
  problem.depot = std::move(depot);

  problem.charging_stations = std::move(charging_stations);

  // Here we are building a map of pointers to all nodes.
  problem.all_nodes.insert_or_assign(problem.depot.id, &problem.depot);
  problem.all_nodes.insert_or_assign(nb_nodes, &problem.depot);
  for (auto &c : problem.customers) {
    problem.all_nodes.insert_or_assign(c.id, &c);
  }
  for (auto &c : problem.charging_stations) {
    problem.all_nodes.insert_or_assign(c.id, &c);
  }
}

void read_vehicle_data(const pugi::xml_document &doc,
                       models::Problem &problem) {
  pugi::xml_node vehicle_profile =
      doc.child("instance").child("fleet").child("vehicle_profile");

  int arrival_node = vehicle_profile.child("arrival_node").text().as_uint();
  int departure_node = vehicle_profile.child("departure_node").text().as_uint();
  double max_travel_time =
      vehicle_profile.child("max_travel_time").text().as_double();
  double speed_factor =
      vehicle_profile.child("speed_factor").text().as_double();

  double capacity = vehicle_profile.child("capacity").text().as_double();

  pugi::xml_node custom = vehicle_profile.child("custom");
  double cunsmption_rate = custom.child("consumption_rate").text().as_double();
  double battery_capacity = custom.child("battery_capacity").text().as_double();

  models::Fleet fleet = {};
  fleet.departure_node_id = departure_node;
  fleet.arrival_node_id = arrival_node;

  fleet.max_travel_time = max_travel_time;
  fleet.energy_consumption_rate = cunsmption_rate;
  fleet.battery_capacity = battery_capacity;
  fleet.capacity = capacity;
  fleet.speed_factor = speed_factor;

  for (pugi::xml_node charging_func : custom.child("charging_functions")) {
    std::string charging_type = charging_func.attribute("cs_type").as_string();
    models::ChargingFunction charging_function = {};

    charging_function.charging_type = StrToChargingType(charging_type);

    std::vector<models::breakpoint> break_points;
    for (pugi::xml_node break_point : charging_func) {
      double charging_time =
          break_point.child("charging_time").text().as_double();
      double battery_level =
          break_point.child("battery_level").text().as_double();

      models::breakpoint bp = {battery_level, charging_time};

      break_points.push_back(std::move(bp));
    };

    charging_function.breakpoints = std::move(break_points);
    fleet.charging_functions[charging_function.charging_type] =
        std::move(charging_function);
  }

  problem.fleet = std::move(fleet);
}

void read_requests(const pugi::xml_document &doc, models::Problem &problem) {
  // 1. Initialize all nodes with default TW: [0.0, max_travel_time]
  for (auto const &[id, node_ptr] : problem.all_nodes) {
    node_ptr->lower_tw = 0.0;
    node_ptr->upper_tw = problem.fleet.max_travel_time;
  }

  pugi::xml_node requests = doc.child("instance").child("requests");
  for (pugi::xml_node req : requests) {
    int node_id = req.attribute("node").as_uint();

    // This checks that the node id exist in the all_nodes map
    if (problem.all_nodes.find(node_id) == problem.all_nodes.end()) {
      continue;
    }

    models::Node *n = problem.all_nodes[node_id];

    n->service_time = req.child("service_time").text().as_double();
    n->demand = req.child("demand").text().as_double();

    pugi::xml_node tw = req.child("tw");
    if (tw) {
      pugi::xml_node lower = tw.child("lower");
      if (lower) {
        n->lower_tw = lower.text().as_double();
      }

      pugi::xml_node upper = tw.child("upper");
      if (upper) {
        n->upper_tw = upper.text().as_double();
      }
    }
  }
}

models::Problem read_problem(const std::string &filename) {
  pugi::xml_document doc = load_instance(filename);
  models::Problem problem;

  read_info(doc, problem);
  read_nodes(doc, problem);
  problem.rebuild_all_nodes();
  read_vehicle_data(doc, problem);
  read_requests(doc, problem);

  problem.compute_distance_matrix();

  if (problem.fleet.arrival_node_id ==
      problem.fleet
          .departure_node_id)  // In case the vehicle return to the depot we
                               // consider the depot as a node with id of N
                               // (with N the number of nodes.)
  {
    problem.fleet.arrival_node_id =
        problem.nb_nodes - 1;  // the id of the last node
  }

  problem.rebuild_all_nodes();
  return problem;
}

models::Problem read_problem(const std::filesystem::path &path) {
  pugi::xml_document doc = load_instance(path);
  models::Problem problem;

  read_info(doc, problem);
  read_nodes(doc, problem);
  problem.rebuild_all_nodes();
  read_vehicle_data(doc, problem);
  read_requests(doc, problem);

  problem.compute_distance_matrix();

  if (problem.fleet.arrival_node_id ==
      problem.fleet
          .departure_node_id)  // In case the vehicle return to the depot we
                               // consider the depot as a node with id of N
                               // (with N the number of nodes.)
  {
    problem.fleet.arrival_node_id =
        problem.nb_nodes - 1;  // the id of the last node
  }

  problem.rebuild_all_nodes();
  return problem;
}

void list_children(const pugi::xml_node &node) {
  for (const pugi::xml_node &child : node.children()) {
    spdlog::debug(child.name());
  }
}