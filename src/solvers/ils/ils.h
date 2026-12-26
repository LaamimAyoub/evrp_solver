#pragma once

#include <optional>
#include <random>

#include "models/models.h"
#include "solvers/ils/ils_solver.h"

namespace solvers::ils {

class Ils {
 public:
  explicit Ils(const IlsConfig& config, const models::Problem& problem,
               const IlsSolver& solver);

  models::Solution run(models::Solution init_solution,
                       models::Omega* omega = nullptr);
  std::optional<models::Solution> relocate(const models::Solution& solution);
  std::optional<models::Solution> two_opt(const models::Solution& solution);
  models::Solution perturb(const models::Solution& solution);
  void global_charging_improvement(models::Solution& solution);

 private:
  const models::Problem& problem;
  const IlsConfig& config;
  const IlsSolver& solver;
  std::mt19937 g;

  std::optional<models::Route> update_charging(const models::Route& route);
  double get_route_time(const models::Route& route) const;
  double get_total_time(const models::Solution& sol) const;
  bool has_customers(const models::Route& route) const;
};

}  // namespace solvers::ils
