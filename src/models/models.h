#ifndef MODELS_H
#define MODELS_H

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

struct Omega {
};  // The set omega that groups routes generated in the ils phase.

}  // namespace models

#endif  // MODELS_H