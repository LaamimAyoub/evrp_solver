#ifndef MODELS_H
#define MODELS_H

#include <cstddef>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace models {
enum ChargingType { fast, slow, normal };

struct Node {
  int id;
  int type;
  double x;
  double y;
  double demand = 0;
  double service_time = 0;
  double lower_tw = 0;
  double upper_tw = 0;
};

struct Customer : Node {};

struct ChargingStation : Node {
  ChargingType charging_type;
};

struct Depot : Node {};

struct breakpoint {
  double battery_level;
  double charging_time;
};

struct ChargingFunction {
  ChargingType charging_type;
  std::vector<breakpoint> breakpoints;

  double evaluate(const double &y) const;
  double inverse_evaluate(const double &t) const;
  double get_right_hand_derivative(double y) const;
};  // namespace ChargingFunctions

struct Fleet {
  double max_travel_time;
  double energy_consumption_rate;
  double battery_capacity;
  double capacity;
  int departure_node_id;
  int arrival_node_id;
  double speed_factor;
  std::unordered_map<ChargingType, ChargingFunction> charging_functions;
};

struct Problem {
  std::string dataset;
  std::string name;
  Depot depot;
  std::vector<Customer> customers;
  std::vector<ChargingStation> charging_stations;
  Fleet fleet;

  std::unordered_map<int, Node *> all_nodes;

  std::vector<double> distance_matrix;
  int nb_nodes;
  int nb_customers;
  int nb_charging_stations;

  double _distance_between_two_nodes(const Node &n1, const Node &n2);

  double distance(const int n1, const int n2) const;

  void compute_distance_matrix();

  void rebuild_all_nodes();
};

struct RouteNode {
  int node_id;
  double soc;
  double departure_time;
  double charging_time = 0.0;
};

using Route = std::vector<RouteNode>;

struct Solution {
  std::vector<Route> routes;
  double travel_time = 0.0;          // Primary objective (without service time)
  double total_time = 0.0;           // Total route time (including service time)
  double total_service_time = 0.0;   // Sum of customer service times
  double total_charging_time = 0.0;  // Sum of charging times
  double total_distance = 0.0;       // Total distance

  void compute_metrics(const Problem &problem);
};

struct VectorIntHash {
  size_t operator()(const std::vector<int> &v) const noexcept {
    size_t seed = 0;
    for (int x : v) {
      size_t h = std::hash<int>{}(x);
      seed ^= h + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    }
    return seed;
  }
};

struct OmegaEntry {
  Route route;
  std::vector<int> customers;  // sorted unique customer IDs (type == 1)
  double travel_time = 0.0;    // route.back().departure_time - sum(service_time)
};

struct Omega {
  std::vector<OmegaEntry> entries_;
  std::unordered_map<std::vector<int>, size_t, VectorIntHash> subset_to_index_;

  static std::vector<int> extract_sorted_customers(const Route &route,
                                                   const Problem &problem);

  // Returns true if the route was newly inserted or replaced a dominated route.
  bool add_route(const Route &route, const Problem &problem);
  void add_solution(const Solution &solution, const Problem &problem);

  std::optional<size_t> find_index(
      const std::vector<int> &sorted_customers) const;
  size_t size() const { return entries_.size(); }
  bool empty() const { return entries_.empty(); }
  const std::vector<OmegaEntry> &entries() const { return entries_; }
};  // The set omega that groups routes generated in the ils phase.

}  // namespace models

#endif  // MODELS_H