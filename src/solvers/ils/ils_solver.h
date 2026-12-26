#pragma once

#include <optional>
#include <vector>

#include "models/models.h"

namespace solvers::ils {

enum class FrvcpMethod { FORWARD_LABELING, HIGHS_SOLVER };

struct IlsConfig {
  int nb_iterations = 1000;
  int seed = 42;
  FrvcpMethod method = FrvcpMethod::FORWARD_LABELING;
  double highs_time_limit = 120.0;
  bool enable_hc = true;
  double hc_time_limit = 60.0;
};

using NodeSequence = std::vector<int>;

class IlsSolver {
 public:
  explicit IlsSolver(const models::Problem& problem,
                     const IlsConfig& config = {});

  models::Solution solve();
  std::optional<models::Route> simple_solve(const models::Route& route) const;
  std::optional<models::Route> optimize_charging(
      const models::Route& route) const;
  std::vector<models::Route> splitting_procedure(
      const NodeSequence& tsp_sol) const;

 private:
  const models::Problem& problem;
  IlsConfig config;

  std::vector<int> init_remaining_nodes() const;
  int find_nearest_node(int current_node,
                        const std::vector<int>& remaining_nodes) const;
  std::vector<int> greedy_tsp() const;
  bool check_total_travel_time(const models::Route& route,
                               int next_customer_id) const;
  models::Solution initialization() const;
};

models::Solution solve(const models::Problem& problem,
                       const IlsConfig& config = {});

}  // namespace solvers::ils
