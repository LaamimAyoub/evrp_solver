#pragma once

#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "models/models.h"
#include "solvers/ils/pwlf.h"

namespace solvers::ils {

using AdjacentNodes = std::vector<int>;

struct ForwardLabel {
  int label_id;
  int parent_label_id;
  int current_node_id;
  int last_node_id;
  double cumulative_demand;
  double cumulative_distance;
  Pwlf fk;
  std::unordered_set<int> Uf;
};

using ForwardLabels = std::vector<ForwardLabel>;

struct Frvcp {
  const models::Route& original_route;
  const models::Problem* problem_ptr;
  std::unordered_map<int, AdjacentNodes> forward_adj;
  std::unordered_map<int, AdjacentNodes> backward_adj;

  std::unordered_map<int, const models::Node*> all_nodes;
  std::unordered_map<int, int> map_cs;
  int source;
  int sink;

  std::optional<models::Route> construct_solution_from_labels(
      const std::unordered_map<int, ForwardLabels>& forward_labels);
  bool check_label_feasible(const ForwardLabel& label) const;
  double distance(const int& n1, const int& n2) const {
    int n1_proxy = n1;
    int n2_proxy = n2;
    auto it1 = map_cs.find(n1);
    if (it1 != map_cs.end()) {
      n1_proxy = it1->second;
    }

    auto it2 = map_cs.find(n2);
    if (it2 != map_cs.end()) {
      n2_proxy = it2->second;
    }

    return problem_ptr->distance(n1_proxy, n2_proxy);
  }

  std::optional<models::Route> solve_frvcp();
  std::unordered_map<int, ForwardLabels> build_forward_labels();
  ForwardLabel init_depot_label();
  ForwardLabel extend_label(const ForwardLabel& label, const int& current_node,
                            const int& next_node, const int& label_id);
  Pwlf compute_fk(const Pwlf& fk_1, const int& current_node,
                  const int& next_node);
  Pwlf compute_fk_customer(const Pwlf& fk_1, const int& current_node,
                           const int& next_node,
                           const models::Node* next_node_ptr);
  std::pair<double, double> get_energy_and_time(const int& current_node,
                                                const int& next_node) const;
  Pwlf compute_fk_charging_station(const Pwlf& fk_1, const int& current_node,
                                   const int& next_node,
                                   const models::Node* next_node_ptr);
  models::Route recalculate_soc(models::Route& route);
};

std::optional<models::Route> solve_frvcp_forward_label(
    const models::Problem& problem, const models::Route& route);

}  // namespace solvers::ils
