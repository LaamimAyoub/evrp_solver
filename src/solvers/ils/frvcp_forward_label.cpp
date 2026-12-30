#include "solvers/ils/frvcp_forward_label.h"

#include <spdlog/fmt/fmt.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <limits>

#include "helpers/helpers.h"

namespace solvers::ils {

namespace {

bool insert_if_nondominated(ForwardLabels& labels, ForwardLabel&& candidate) {
  // Reject candidate if any existing label dominates it (also handles equal
  // PWLFs safely).
  for (const auto& existing : labels) {
    if (existing.fk.dominates(candidate.fk)) {
      return false;
    }
  }
  // Remove any existing labels dominated by candidate.
  labels.erase(std::remove_if(labels.begin(), labels.end(),
                              [&](const ForwardLabel& existing) {
                                return candidate.fk.dominates(existing.fk);
                              }),
               labels.end());
  labels.push_back(std::move(candidate));
  return true;
}

Frvcp define_frvcp(const models::Problem& problem, const models::Route& route) {
  Frvcp frvcp = {route};
  frvcp.problem_ptr = &problem;
  frvcp.source = problem.fleet.departure_node_id;
  frvcp.sink = problem.fleet.arrival_node_id;

  std::unordered_map<int, int> map_cs;
  int multiplier = 10;

  int dep = 1;

  bool add_charging_stations = true;

  std::vector<int> css;

  // insert charging station nodes between each 2 customers/depot
  for (size_t i = 0; i < route.size(); ++i) {
    int current_node_id = route[i].node_id;
    if (current_node_id >= 0) {
      frvcp.all_nodes[current_node_id] = problem.all_nodes.at(current_node_id);
    }

    AdjacentNodes forward_ajd_nodes;
    AdjacentNodes backward_adj_nodes;

    if (i < route.size() - 1) {
      forward_ajd_nodes.push_back(route[i + 1].node_id);
    } else {
      add_charging_stations = false;
    }

    if (i > 0) {
      backward_adj_nodes.push_back(route[i - 1].node_id);
    }

    if (add_charging_stations) {
      // Check if current or next node is a charging station (real or virtual)
      bool is_current_cs = (current_node_id < 0);
      if (!is_current_cs && current_node_id >= 0) {
        is_current_cs = (problem.all_nodes.at(current_node_id)->type == 2);
      }

      int next_node_id = route[i + 1].node_id;
      bool is_next_cs = (next_node_id < 0);
      if (!is_next_cs && next_node_id >= 0) {
        is_next_cs = (problem.all_nodes.at(next_node_id)->type == 2);
      }

      if (!is_current_cs && !is_next_cs) {
        for (const models::Node& cs : problem.charging_stations) {
          int cs_id = -multiplier * dep;
          ++dep;
          map_cs[cs_id] = cs.id;
          css.push_back(cs_id);
          frvcp.all_nodes[cs_id] = problem.all_nodes.at(cs.id);

          frvcp.forward_adj[cs_id] = {next_node_id};
          frvcp.backward_adj[cs_id] = {current_node_id};
          forward_ajd_nodes.push_back(cs_id);
        }
      }
    }

    frvcp.forward_adj[current_node_id] = std::move(forward_ajd_nodes);
    frvcp.backward_adj[current_node_id] = std::move(backward_adj_nodes);
  }

  for (int cs_id : css)  // insert the charging stations as a backward adjacent
                         // node to the next node.
  {
    int next_node = frvcp.forward_adj[cs_id][0];
    frvcp.backward_adj[next_node].push_back(cs_id);
  }

  frvcp.map_cs = std::move(map_cs);
  return frvcp;
}

}  // namespace

ForwardLabel Frvcp::init_depot_label() {
  ForwardLabel depot_label;

  depot_label.current_node_id = this->source;
  depot_label.last_node_id = -1;
  depot_label.parent_label_id = -1;
  depot_label.cumulative_demand = 0.0;
  depot_label.cumulative_distance = 0.0;
  depot_label.fk.fill(
      {{0.0, 0.0}, {this->problem_ptr->fleet.battery_capacity, 0.0}});
  // TODO: add computation of u

  return depot_label;
}

ForwardLabel Frvcp::extend_label(const ForwardLabel& label,
                                 const int& current_node, const int& next_node,
                                 const int& label_id) {
  ForwardLabel new_label;
  new_label.label_id = label_id;
  new_label.current_node_id = next_node;
  new_label.last_node_id = current_node;
  new_label.parent_label_id = label.label_id;

  const models::Node* next_node_ptr = this->all_nodes.at(next_node);

  new_label.cumulative_demand = label.cumulative_demand + next_node_ptr->demand;
  new_label.cumulative_distance =
      label.cumulative_distance + this->distance(current_node, next_node);
  new_label.fk = compute_fk(label.fk, current_node, next_node);

  return new_label;
}

bool Frvcp::check_label_feasible(const ForwardLabel& label) const {
  if (label.cumulative_demand > problem_ptr->fleet.capacity) {
    return false;
  }

  if (label.fk.points.empty()) {
    return false;
  }

  return true;
}

std::unordered_map<int, ForwardLabels> Frvcp::build_forward_labels() {
  int label_id = 0;

  std::unordered_map<int, ForwardLabels> forward_labels;
  if (original_route.empty()) {
    return forward_labels;
  }

  ForwardLabel depot_label = init_depot_label();
  depot_label.label_id = label_id++;
  forward_labels[this->source].push_back(std::move(depot_label));

  const double B = this->problem_ptr->fleet.battery_capacity;
  const double max_t = this->problem_ptr->fleet.max_travel_time;

  for (size_t i = 0; i + 1 < original_route.size(); ++i) {
    const int u = original_route[i].node_id;
    const int v = original_route[i + 1].node_id;

    auto it_u = forward_labels.find(u);
    if (it_u == forward_labels.end() || it_u->second.empty()) {
      break;
    }

    auto it_adj = this->forward_adj.find(u);
    if (it_adj == this->forward_adj.end()) {
      break;
    }

    const ForwardLabels& curr_labels = it_u->second;

    double max_soc_u = 0.0;
    double min_time_u = std::numeric_limits<double>::infinity();
    for (const auto& label : curr_labels) {
      max_soc_u = std::max(max_soc_u, label.fk.points.back().y);
      min_time_u = std::min(min_time_u, label.fk.points.front().t);
    }

    const models::Node* v_node = this->all_nodes.at(v);
    const double v_time_limit = std::min(v_node->upper_tw, max_t);

    ForwardLabels next_layer_labels;

    for (int adj_node : it_adj->second) {
      if (adj_node == v) {
        // Case 1: Direct edge u -> v
        auto [e_uv, t_uv] = get_energy_and_time(u, v);
        for (const auto& label : curr_labels) {
          if (is_greater(e_uv, label.fk.points.back().y) ||
              is_greater(label.fk.points.front().t + t_uv, v_time_limit)) {
            continue;
          }
          ForwardLabel new_label = extend_label(label, u, v, label_id++);
          if (check_label_feasible(new_label)) {
            insert_if_nondominated(next_layer_labels, std::move(new_label));
          }
        }
      } else {
        // Case 2: Virtual CS edge u -> adj_node -> v
        auto [e_to_cs, t_to_cs] = get_energy_and_time(u, adj_node);
        auto [e_from_cs, t_from_cs] = get_energy_and_time(adj_node, v);
        const models::Node* cs_node = this->all_nodes.at(adj_node);
        const double cs_time_limit = std::min(cs_node->upper_tw, max_t);

        if (is_greater(e_to_cs, max_soc_u) || is_greater(e_from_cs, B)) {
          continue;
        }
        if (is_greater(min_time_u + t_to_cs, cs_time_limit)) {
          continue;
        }
        if (is_greater(min_time_u + t_to_cs + t_from_cs, v_time_limit)) {
          continue;
        }

        ForwardLabels cs_labels;
        for (const auto& label : curr_labels) {
          if (is_greater(e_to_cs, label.fk.points.back().y)) {
            continue;
          }
          if (is_greater(label.fk.points.front().t + t_to_cs, cs_time_limit)) {
            continue;
          }
          if (is_greater(label.fk.points.front().t + t_to_cs + t_from_cs,
                         v_time_limit)) {
            continue;
          }
          ForwardLabel cs_label = extend_label(label, u, adj_node, label_id++);
          if (check_label_feasible(cs_label)) {
            insert_if_nondominated(cs_labels, std::move(cs_label));
          }
        }

        if (cs_labels.empty()) {
          continue;
        }

        // Keep surviving CS labels for backtracking via parent_label_id.
        auto& stored_cs_labels = forward_labels[adj_node];
        stored_cs_labels = std::move(cs_labels);

        for (const auto& cs_label : stored_cs_labels) {
          if (is_greater(e_from_cs, cs_label.fk.points.back().y)) {
            continue;
          }
          if (is_greater(cs_label.fk.points.front().t + t_from_cs,
                         v_time_limit)) {
            continue;
          }
          ForwardLabel v_label =
              extend_label(cs_label, adj_node, v, label_id++);
          if (check_label_feasible(v_label)) {
            insert_if_nondominated(next_layer_labels, std::move(v_label));
          }
        }
      }
    }

    if (next_layer_labels.empty()) {
      break;
    }

    forward_labels[v] = std::move(next_layer_labels);
  }

  return forward_labels;
}

std::optional<models::Route> Frvcp::construct_solution_from_labels(
    const std::unordered_map<int, ForwardLabels>& forward_labels) {
  // 1. Build a lookup map for labels by label_id for fast backtracking
  std::unordered_map<int, const ForwardLabel*> id_to_label;
  for (const auto& [node_id, labels] : forward_labels) {
    for (const auto& label : labels) {
      id_to_label[label.label_id] = &label;
    }
  }

  // 2. Find the best label at the sink or the last available node in the route
  const ForwardLabel* best_label = nullptr;
  int found_node_id = -1;

  for (int i = static_cast<int>(original_route.size()) - 1; i >= 0; --i) {
    int node_id = original_route[i].node_id;
    auto it = forward_labels.find(node_id);
    if (it != forward_labels.end() && !it->second.empty()) {
      double min_time = std::numeric_limits<double>::infinity();
      for (const auto& label : it->second) {
        if (label.fk.points.empty()) continue;
        double arrival_time = label.fk.evaluate(0.0);
        if (arrival_time < min_time) {
          min_time = arrival_time;
          best_label = &label;
        }
      }
      if (best_label) {
        found_node_id = node_id;
        break;
      }
    }
  }

  if (!best_label) {
    spdlog::warn("No feasible label found for any node in the route");
    return std::nullopt;
  }

  bool is_sink_reached = (found_node_id == this->sink);

  if (!is_sink_reached) {
    spdlog::warn("No label found at sink {}. Reconstructing from node {}",
                 this->sink, found_node_id);
  }

  // 3. Backtrack from the best label to the source
  std::vector<const ForwardLabel*> path_labels;
  {
    const ForwardLabel* temp = best_label;
    while (temp) {
      path_labels.push_back(temp);
      if (temp->parent_label_id == -1) break;
      auto it = id_to_label.find(temp->parent_label_id);
      if (it == id_to_label.end()) break;
      temp = it->second;
    }
  }
  std::reverse(path_labels.begin(), path_labels.end());

  std::vector<double> v_socs(path_labels.size());
  v_socs[0] = this->problem_ptr->fleet.battery_capacity;
  for (size_t i = 1; i < path_labels.size(); ++i) {
    auto [e, travel_t] = this->get_energy_and_time(
        path_labels[i - 1]->current_node_id, path_labels[i]->current_node_id);
    v_socs[i] = v_socs[i - 1] - e;
  }

  models::Route new_route;
  double current_soc = 0.0;  // We evaluated fk at 0.0 SoC for the best label
  int next_frvcp_node_id = -1;
  int path_idx = static_cast<int>(path_labels.size()) - 1;

  while (path_idx >= 0) {
    const ForwardLabel* current_label = path_labels[path_idx];
    // SoC shouldn't exceed battery capacity
    current_soc =
        std::min(current_soc, this->problem_ptr->fleet.battery_capacity);

    int current_frvcp_node_id = current_label->current_node_id;
    const models::Node* current_node_ptr =
        this->all_nodes.at(current_frvcp_node_id);
    bool is_current_cs = (current_node_ptr->type == 2);

    int real_node_id = current_frvcp_node_id;
    auto it_cs = this->map_cs.find(current_frvcp_node_id);
    if (it_cs != this->map_cs.end()) {
      real_node_id = it_cs->second;
    }

    double departure_time;
    if (new_route.empty() || is_current_cs) {
      // Sink node or Charging Station: use earliest feasible departure
      departure_time = round_to(current_label->fk.evaluate(current_soc), 7);
    } else {
      // Customer or Depot: calculate "just-in-time" departure based on next
      // node
      const auto& next_rn = new_route.back();
      const models::Node* next_node_ptr =
          this->problem_ptr->all_nodes.at(next_rn.node_id);
      auto [e, travel_t] =
          this->get_energy_and_time(current_frvcp_node_id, next_frvcp_node_id);

      double service_next = 0.0;
      if (next_node_ptr->type == 2) {  // Next node is a Charging Station
        const models::ChargingStation* cs_ptr =
            static_cast<const models::ChargingStation*>(next_node_ptr);
        const models::ChargingFunction& h =
            this->problem_ptr->fleet.charging_functions.at(
                cs_ptr->charging_type);
        double arrival_soc_next = round_to(current_soc - e, 7);
        service_next = std::max(
            0.0, h.evaluate(next_rn.soc) - h.evaluate(arrival_soc_next));
      } else {  // Next node is a Customer or Depot
        service_next = next_node_ptr->service_time;
      }
      departure_time =
          round_to(next_rn.departure_time - travel_t - service_next, 7);
    }

    new_route.push_back(
        {real_node_id, round_to(current_soc, 7), round_to(departure_time, 7)});
    next_frvcp_node_id = current_frvcp_node_id;

    if (path_idx > 0) {
      const ForwardLabel* parent_label = path_labels[path_idx - 1];
      // Calculate energy consumed to reach current node from parent
      auto [e, travel_t] = this->get_energy_and_time(
          parent_label->current_node_id, current_label->current_node_id);

      if (is_current_cs) {
        // Calculate the charged value as the difference between the backtracked
        // SoC and the virtual SoC (no charging)
        double charge = current_soc - v_socs[path_idx];
        current_soc = round_to(current_soc - charge, 7);
      }
      current_soc = round_to(current_soc + e, 7);
    }
    path_idx--;
  }

  std::reverse(new_route.begin(), new_route.end());

  if (!is_sink_reached) {
    return std::nullopt;
  }

  new_route = recalculate_soc(new_route);

  std::string route_str = "";
  for (const auto& rn : new_route) {
    route_str +=
        fmt::format("{} (SoC: {:.7f}, Time: {:.7f}, Charge: {:.7f}) | ",
                    rn.node_id, rn.soc, rn.departure_time, rn.charging_time);
  }
  spdlog::info("Reconstructed route: {}", route_str);

  return new_route;
}

models::Route Frvcp::recalculate_soc(models::Route& route) {
  if (route.empty()) return route;

  int current_node_id = route.front().node_id;

  for (size_t i = 1; i < route.size(); ++i) {
    auto& next_rn = route[i];
    auto [e, travel_t] = get_energy_and_time(current_node_id, next_rn.node_id);

    const models::Node* next_node_ptr =
        this->problem_ptr->all_nodes.at(next_rn.node_id);

    if (next_node_ptr->type == 2) {  // Charging Station
      double arrival_time = route[i - 1].departure_time + travel_t;
      double start_charging_time =
          std::max(arrival_time, next_node_ptr->lower_tw);
      double charging_duration = next_rn.departure_time - start_charging_time;

      if (is_greater(charging_duration, 0.0)) {
        next_rn.charging_time = round_to(charging_duration, 7);
      } else {
        next_rn.charging_time = 0.0;
      }
    } else {  // Customer or Depot
      next_rn.charging_time = 0.0;
    }

    next_rn.soc = round_to(next_rn.soc, 7);
    next_rn.departure_time = round_to(next_rn.departure_time, 7);

    current_node_id = next_rn.node_id;
  }

  return route;
}

std::optional<models::Route> Frvcp::solve_frvcp() {
  spdlog::debug("Solving the Fixed route vehicle charging problem");
  std::unordered_map<int, ForwardLabels> forward_labels =
      build_forward_labels();
  spdlog::debug("Built forward labels");
  return construct_solution_from_labels(forward_labels);
}

std::optional<models::Route> solve_frvcp_forward_label(
    const models::Problem& problem, const models::Route& route) {
  if (route.size() < 2) {
    return std::nullopt;
  }
  spdlog::debug("Applying the forward labeling algorithm");
  Frvcp frvcp = define_frvcp(problem, route);
  return frvcp.solve_frvcp();
}

}  // namespace solvers::ils
