#include "models.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "helpers/helpers.h"

namespace models {

double Problem::_distance_between_two_nodes(const Node& n1, const Node& n2) {
  double dx = n1.x - n2.x;
  double dy = n1.y - n2.y;
  return std::sqrt(dx * dx + dy * dy);
}

void Problem::compute_distance_matrix() {
  distance_matrix.clear();

  nb_nodes = static_cast<int>(all_nodes.size());
  nb_customers = static_cast<int>(customers.size());
  nb_charging_stations = static_cast<int>(charging_stations.size());

  distance_matrix.reserve(nb_nodes * nb_nodes);

  for (int i = 0; i < nb_nodes; ++i) {
    for (int j = 0; j < nb_nodes; ++j) {
      distance_matrix.push_back(
          _distance_between_two_nodes(*all_nodes.at(i), *all_nodes.at(j)));
    }
  }
}

void Problem::rebuild_all_nodes() {
  all_nodes.clear();
  all_nodes.insert_or_assign(depot.id, &depot);
  // Also add depot at nb_nodes for the arrival depot case
  int total_node_count = 1 + customers.size() + charging_stations.size();
  all_nodes.insert_or_assign(total_node_count, &depot);

  for (auto& c : customers) {
    all_nodes.insert_or_assign(c.id, &c);
  }
  for (auto& cs : charging_stations) {
    all_nodes.insert_or_assign(cs.id, &cs);
  }
}

double Problem::distance(const int i, const int j) const {
  return distance_matrix[i * nb_nodes + j];
}

double ChargingFunction::evaluate(const double& y) const {
  if (breakpoints.empty()) {
    return 0.0;
  }

  if (is_less_equal(y, breakpoints.front().battery_level)) {
    return breakpoints.front().charging_time;
  }
  if (is_greater_equal(y, breakpoints.back().battery_level)) {
    return breakpoints.back().charging_time;
  }

  auto it = std::lower_bound(breakpoints.begin(), breakpoints.end(), y,
                             [](const breakpoint& p, double val) {
                               return is_less(p.battery_level, val);
                             });

  if (it == breakpoints.begin()) {
    return it->battery_level;
  }

  const auto& p1 = *(it - 1);
  const auto& p2 = *it;

  if (is_equal(p2.battery_level, p1.battery_level)) {
    return p1.charging_time;
  }

  double ratio = (y - p1.battery_level) / (p2.battery_level - p1.battery_level);
  return p1.charging_time + ratio * (p2.charging_time - p1.charging_time);
}

double ChargingFunction::inverse_evaluate(const double& t) const {
  if (breakpoints.empty()) {
    return 0.0;
  }

  if (is_less_equal(t, breakpoints.front().charging_time)) {
    return breakpoints.front().battery_level;
  }
  if (is_greater_equal(t, breakpoints.back().charging_time)) {
    return breakpoints.back().battery_level;
  }

  auto it = std::lower_bound(breakpoints.begin(), breakpoints.end(), t,
                             [](const breakpoint& p, double val) {
                               return is_less(p.charging_time, val);
                             });

  if (it == breakpoints.begin()) {
    return it->battery_level;
  }

  const auto& p1 = *(it - 1);
  const auto& p2 = *it;

  if (is_equal(p2.charging_time, p1.charging_time)) {
    return p1.battery_level;
  }

  double ratio = (t - p1.charging_time) / (p2.charging_time - p1.charging_time);
  return p1.battery_level + ratio * (p2.battery_level - p1.battery_level);
}

double ChargingFunction::get_right_hand_derivative(double y) const {
  if (is_less(y, breakpoints.front().battery_level)) {
    return 0.0;
  }

  if (is_greater_equal(y, breakpoints.back().battery_level)) {
    return std::numeric_limits<double>::infinity();
  }

  auto it = std::upper_bound(breakpoints.begin(), breakpoints.end(), y,
                             [](double val, const breakpoint& p) {
                               return is_less(val, p.battery_level);
                             });

  if (it == breakpoints.end() || it == breakpoints.begin()) {
    return 0.0;
  }

  const auto& p1 = *(it - 1);
  const auto& p2 = *it;

  if (is_equal(p2.battery_level, p1.battery_level)) {
    return 0.0;
  }

  return (p2.charging_time - p1.charging_time) /
         (p2.battery_level - p1.battery_level);
}

void Solution::compute_metrics(const Problem& problem) {
  total_time = 0.0;
  total_service_time = 0.0;
  total_charging_time = 0.0;
  total_distance = 0.0;

  for (const auto& route : routes) {
    if (route.empty()) continue;

    total_time += route.back().departure_time;

    for (const auto& node : route) {
      const Node* node_ptr = problem.all_nodes.at(node.node_id);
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

  travel_time = total_time - total_service_time;
}

std::vector<int> Omega::extract_sorted_customers(const Route& route,
                                                 const Problem& problem) {
  std::vector<int> customers;
  for (const auto& rn : route) {
    if (problem.all_nodes.at(rn.node_id)->type == 1) {
      customers.push_back(rn.node_id);
    }
  }
  std::sort(customers.begin(), customers.end());
  customers.erase(std::unique(customers.begin(), customers.end()),
                  customers.end());
  return customers;
}

bool Omega::add_route(const Route& route, const Problem& problem) {
  if (route.empty()) {
    return false;
  }

  std::vector<int> customers = extract_sorted_customers(route, problem);
  if (customers.empty()) {
    return false;
  }

  double service_time = 0.0;
  for (const auto& rn : route) {
    const Node* node_ptr = problem.all_nodes.at(rn.node_id);
    if (node_ptr->type == 1) {
      service_time += node_ptr->service_time;
    }
  }
  double travel_time = route.back().departure_time - service_time;

  auto it = subset_to_index_.find(customers);
  if (it == subset_to_index_.end()) {
    size_t idx = entries_.size();
    subset_to_index_.emplace(customers, idx);
    entries_.push_back({route, std::move(customers), travel_time});
    return true;
  }

  OmegaEntry& existing = entries_[it->second];
  if (is_less(travel_time, existing.travel_time)) {
    existing.route = route;
    existing.travel_time = travel_time;
    return true;
  }
  return false;
}

void Omega::add_solution(const Solution& solution, const Problem& problem) {
  for (const auto& route : solution.routes) {
    add_route(route, problem);
  }
}

std::optional<size_t> Omega::find_index(
    const std::vector<int>& sorted_customers) const {
  auto it = subset_to_index_.find(sorted_customers);
  if (it == subset_to_index_.end()) {
    return std::nullopt;
  }
  return it->second;
}

}  // namespace models