#include "solvers/ils/ils.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <limits>
#include <random>

#include "helpers/helpers.h"

namespace solvers::ils {

Ils::Ils(const IlsConfig& config, const models::Problem& problem,
         const IlsSolver& solver)
    : problem(problem), config(config), solver(solver), g(config.seed) {}

double Ils::get_route_time(const models::Route& route) const {
  if (route.empty()) return 0.0;
  return route.back().departure_time;
}

double Ils::get_total_time(const models::Solution& sol) const {
  double total = 0.0;
  double service_time = 0.0;
  for (const auto& r : sol.routes) {
    total += get_route_time(r);
    for (const auto& node : r) {
      const models::Node* node_ptr = problem.all_nodes.at(node.node_id);
      if (node_ptr->type == 1) {
        service_time += node_ptr->service_time;
      }
    }
  }
  return total - service_time;
}

bool Ils::has_customers(const models::Route& route) const {
  for (const auto& node : route) {
    if (problem.all_nodes.at(node.node_id)->type == 1) {
      return true;
    }
  }
  return false;
}

models::Solution Ils::run(models::Solution init_solution,
                          models::Omega* omega) {
  spdlog::info("Running ILS with initial solution travel time: {:.2f}",
               get_total_time(init_solution));

  if (omega != nullptr) {
    omega->add_solution(init_solution, problem);
  }

  auto current_sol = init_solution;
  auto best_sol = current_sol;

  for (int i = 0; i < config.nb_iterations; ++i) {
    if ((i + 1) % 10 == 0 || i == 0) {
      spdlog::info("ILS Iteration {}/{}. Current best travel time: {:.2f}",
                   i + 1, config.nb_iterations, get_total_time(best_sol));
    }

    auto perturbed_sol = perturb(current_sol);
    auto improved_sol = relocate(perturbed_sol);
    if (improved_sol) {
      perturbed_sol = *improved_sol;
    }

    auto improved_2opt = two_opt(perturbed_sol);
    if (improved_2opt) {
      perturbed_sol = *improved_2opt;
    }

    global_charging_improvement(perturbed_sol);

    if (omega != nullptr) {
      omega->add_solution(perturbed_sol, problem);
    }

    if (get_total_time(perturbed_sol) < get_total_time(current_sol)) {
      current_sol = perturbed_sol;
    }

    if (get_total_time(current_sol) < get_total_time(best_sol)) {
      spdlog::info(
          "New best solution found at iteration {}: {:.2f} (was {:.2f})", i + 1,
          get_total_time(current_sol), get_total_time(best_sol));
      best_sol = current_sol;
    }
  }

  if (omega != nullptr) {
    omega->add_solution(best_sol, problem);
  }

  spdlog::info("After {} iterations, final solution travel time: {:.2f}",
               config.nb_iterations, get_total_time(best_sol));

  return best_sol;
}

void Ils::global_charging_improvement(models::Solution& solution) {
  spdlog::debug("Applying global charging improvement on {} routes",
                solution.routes.size());
  int optimized_count = 0;
  for (auto& route : solution.routes) {
    models::Route stripped;
    for (const auto& node : route) {
      if (problem.all_nodes.at(node.node_id)->type != 2) {
        stripped.push_back(node);
      }
    }
    auto optimized = solver.simple_solve(stripped);
    if (!optimized) {
      optimized = solver.optimize_charging(stripped);
    }
    if (optimized) {
      route = *optimized;
      optimized_count++;
    }
  }
  spdlog::debug("Global charging improvement: {}/{} routes optimized",
                optimized_count, solution.routes.size());
}

std::optional<models::Route> Ils::update_charging(const models::Route& route) {
  if (route.empty()) return std::nullopt;

  models::Route updated_route;
  double current_soc = problem.fleet.battery_capacity;
  double current_time = 0.0;
  double current_load = 0.0;

  updated_route.push_back({route[0].node_id, current_soc, current_time});

  for (size_t i = 0; i < route.size() - 1; ++i) {
    int curr_id = route[i].node_id;
    int next_id = route[i + 1].node_id;
    const models::Node* next_node = problem.all_nodes.at(next_id);

    double dist = problem.distance(curr_id, next_id);
    double energy_consumed = dist * problem.fleet.energy_consumption_rate;
    double travel_time = dist / problem.fleet.speed_factor;

    current_soc -= energy_consumed;
    current_soc = round_to(current_soc, 7);
    current_time += travel_time;
    current_time = round_to(current_time, 7);

    if (is_less(current_soc, 0.0)) return std::nullopt;

    if (next_node->type == 1) {
      current_load += next_node->demand;
      if (is_greater(current_load, problem.fleet.capacity)) return std::nullopt;
    }

    if (is_greater(current_time, next_node->upper_tw)) return std::nullopt;
    current_time = std::max(current_time, next_node->lower_tw);
    current_time = round_to(current_time, 7);
    current_time += next_node->service_time;
    current_time = round_to(current_time, 7);

    if (next_node->type == 2) {
      double energy_to_next_cs = 0.0;
      int last_node_id = next_id;
      for (size_t j = i + 2; j < route.size(); ++j) {
        int target_id = route[j].node_id;
        energy_to_next_cs += problem.distance(last_node_id, target_id) *
                             problem.fleet.energy_consumption_rate;
        last_node_id = target_id;
        if (problem.all_nodes.at(target_id)->type == 2 ||
            problem.all_nodes.at(target_id)->type == 0) {
          break;
        }
      }

      if (is_greater(energy_to_next_cs, problem.fleet.battery_capacity))
        return std::nullopt;

      if (is_less(current_soc, energy_to_next_cs)) {
        const models::ChargingStation* cs_ptr =
            static_cast<const models::ChargingStation*>(next_node);
        const models::ChargingFunction& cf =
            problem.fleet.charging_functions.at(cs_ptr->charging_type);

        double time_start = cf.evaluate(current_soc);
        double time_end = cf.evaluate(energy_to_next_cs);
        current_time += (time_end - time_start);
        current_time = round_to(current_time, 7);
        current_soc = energy_to_next_cs;
        current_soc = round_to(current_soc, 7);
      }
    }

    updated_route.push_back(
        {next_id, round_to(current_soc, 7), round_to(current_time, 7)});
  }

  if (is_greater(current_time, problem.fleet.max_travel_time))
    return std::nullopt;

  return updated_route;
}

std::optional<models::Solution> Ils::relocate(
    const models::Solution& solution) {
  double best_improvement = 0.0;
  models::Solution best_solution = solution;
  bool improvement_found = false;

  int nb_routes = static_cast<int>(solution.routes.size());

  for (int r1_idx = 0; r1_idx < nb_routes; ++r1_idx) {
    const models::Route& r1 = solution.routes[r1_idx];
    for (int i_idx = 1; i_idx < static_cast<int>(r1.size()) - 1; ++i_idx) {
      if (problem.all_nodes.at(r1[i_idx].node_id)->type != 1) continue;

      for (int r2_idx = 0; r2_idx < nb_routes; ++r2_idx) {
        int r2_size = static_cast<int>(solution.routes[r2_idx].size());
        int max_p = (r1_idx == r2_idx) ? r2_size - 1 : r2_size;

        for (int p_idx = 1; p_idx < max_p; ++p_idx) {
          if (r1_idx == r2_idx && (p_idx == i_idx || p_idx == i_idx + 1))
            continue;

          models::Solution test_sol = solution;
          models::Route& test_r1 = test_sol.routes[r1_idx];
          models::Route& test_r2 = test_sol.routes[r2_idx];

          models::RouteNode customer_node = r1[i_idx];

          if (r1_idx == r2_idx) {
            test_r1.erase(test_r1.begin() + i_idx);
            if (p_idx > i_idx) {
              test_r1.insert(test_r1.begin() + p_idx - 1, customer_node);
            } else {
              test_r1.insert(test_r1.begin() + p_idx, customer_node);
            }

            auto updated_r1 = update_charging(test_r1);
            if (updated_r1) {
              test_r1 = *updated_r1;
              double diff = get_total_time(solution) - get_total_time(test_sol);
              if (is_greater(diff, best_improvement)) {
                best_improvement = diff;
                best_solution = test_sol;
                improvement_found = true;
              }
            }
          } else {
            test_r1.erase(test_r1.begin() + i_idx);
            test_r2.insert(test_r2.begin() + p_idx, customer_node);

            auto updated_r1 = update_charging(test_r1);
            auto updated_r2 = update_charging(test_r2);

            if (updated_r1 && updated_r2) {
              test_r1 = *updated_r1;
              test_r2 = *updated_r2;

              double diff = get_total_time(solution) - get_total_time(test_sol);
              if (is_greater(diff, best_improvement)) {
                best_improvement = diff;
                best_solution = test_sol;
                improvement_found = true;
              }
            }
          }
        }
      }
    }
  }

  if (improvement_found) {
    models::Solution new_sol;
    for (models::Route route : best_solution.routes) {
      if (has_customers(route)) {
        new_sol.routes.push_back(std::move(route));
      }
    }
    best_solution.routes = {};
    return new_sol;
  }

  return std::nullopt;
}

std::optional<models::Solution> Ils::two_opt(const models::Solution& solution) {
  double best_improvement = 0.0;
  models::Solution best_solution = solution;
  bool improvement_found = false;
  int nb_routes = static_cast<int>(solution.routes.size());

  // Intra-route 2-opt
  for (int r_idx = 0; r_idx < nb_routes; ++r_idx) {
    const auto& route = solution.routes[r_idx];
    if (route.size() < 4) continue;

    for (int i = 1; i < static_cast<int>(route.size()) - 2; ++i) {
      if (problem.all_nodes.at(route[i].node_id)->type != 1) continue;
      for (int j = i + 1; j < static_cast<int>(route.size()) - 1; ++j) {
        if (problem.all_nodes.at(route[j].node_id)->type != 1) continue;

        bool only_customers = true;
        for (int k = i; k <= j; ++k) {
          if (problem.all_nodes.at(route[k].node_id)->type != 1) {
            only_customers = false;
            break;
          }
        }
        if (!only_customers) continue;

        models::Solution test_sol = solution;
        auto& tr = test_sol.routes[r_idx];
        std::reverse(tr.begin() + i, tr.begin() + j + 1);

        auto updated = update_charging(tr);
        if (updated) {
          tr = *updated;
          double diff = get_total_time(solution) - get_total_time(test_sol);
          if (is_greater(diff, best_improvement)) {
            best_improvement = diff;
            best_solution = test_sol;
            improvement_found = true;
          }
        }
      }
    }
  }

  // Inter-route 2-opt*
  for (int r1_idx = 0; r1_idx < nb_routes; ++r1_idx) {
    for (int r2_idx = r1_idx + 1; r2_idx < nb_routes; ++r2_idx) {
      const auto& r1 = solution.routes[r1_idx];
      const auto& r2 = solution.routes[r2_idx];

      for (int i = 0; i < static_cast<int>(r1.size()) - 1; ++i) {
        for (int j = 0; j < static_cast<int>(r2.size()) - 1; ++j) {
          bool r1_suffix_ok = true;
          for (int k = i + 1; k < static_cast<int>(r1.size()) - 1; ++k) {
            if (problem.all_nodes.at(r1[k].node_id)->type != 1) {
              r1_suffix_ok = false;
              break;
            }
          }
          if (!r1_suffix_ok) continue;

          bool r2_suffix_ok = true;
          for (int k = j + 1; k < static_cast<int>(r2.size()) - 1; ++k) {
            if (problem.all_nodes.at(r2[k].node_id)->type != 1) {
              r2_suffix_ok = false;
              break;
            }
          }
          if (!r2_suffix_ok) continue;

          models::Solution test_sol = solution;
          models::Route new_r1, new_r2;
          for (int k = 0; k <= i; ++k) new_r1.push_back(r1[k]);
          for (int k = j + 1; k < static_cast<int>(r2.size()); ++k)
            new_r1.push_back(r2[k]);

          for (int k = 0; k <= j; ++k) new_r2.push_back(r2[k]);
          for (int k = i + 1; k < static_cast<int>(r1.size()); ++k)
            new_r2.push_back(r1[k]);

          auto u1 = update_charging(new_r1);
          auto u2 = update_charging(new_r2);

          if (u1 && u2) {
            test_sol.routes[r1_idx] = *u1;
            test_sol.routes[r2_idx] = *u2;
            double diff = get_total_time(solution) - get_total_time(test_sol);
            if (is_greater(diff, best_improvement)) {
              best_improvement = diff;
              best_solution = test_sol;
              improvement_found = true;
            }
          }
        }
      }
    }
  }

  if (improvement_found) {
    models::Solution new_sol;
    for (models::Route route : best_solution.routes) {
      if (has_customers(route)) {
        new_sol.routes.push_back(std::move(route));
      }
    }
    return new_sol;
  }

  return std::nullopt;
}

models::Solution Ils::perturb(const models::Solution& solution) {
  // Step 1: Concatenation
  std::vector<int> tsp_tour;
  for (const auto& route : solution.routes) {
    for (const auto& node : route) {
      if (problem.all_nodes.at(node.node_id)->type == 1) {
        tsp_tour.push_back(node.node_id);
      }
    }
  }

  if (tsp_tour.size() < 4) return solution;

  // Step 2: Randomized Double Bridge
  std::uniform_int_distribution<size_t> dist(1, tsp_tour.size() - 1);

  std::vector<size_t> pos(4);
  for (int i = 0; i < 4; ++i) pos[i] = dist(g);
  std::sort(pos.begin(), pos.end());
  // Ensure positions are distinct
  for (int i = 1; i < 4; ++i) {
    if (pos[i] <= pos[i - 1]) pos[i] = pos[i - 1] + 1;
  }
  if (pos[3] >= tsp_tour.size()) return solution;

  std::vector<int> perturbed_tsp;
  perturbed_tsp.reserve(tsp_tour.size());

  // Segments: [0, pos[0]), [pos[0], pos[1]), [pos[1], pos[2]), [pos[2], end)
  // Reconnect as 1 - 4 - 3 - 2
  for (size_t i = 0; i < pos[0]; ++i) perturbed_tsp.push_back(tsp_tour[i]);
  for (size_t i = pos[2]; i < tsp_tour.size(); ++i)
    perturbed_tsp.push_back(tsp_tour[i]);
  for (size_t i = pos[1]; i < pos[2]; ++i) perturbed_tsp.push_back(tsp_tour[i]);
  for (size_t i = pos[0]; i < pos[1]; ++i) perturbed_tsp.push_back(tsp_tour[i]);

  // Step 3: Split Procedure
  std::vector<int> tsp_with_depots;
  tsp_with_depots.push_back(problem.fleet.departure_node_id);
  for (int id : perturbed_tsp) tsp_with_depots.push_back(id);
  tsp_with_depots.push_back(problem.fleet.arrival_node_id);

  std::vector<models::Route> routes =
      solver.splitting_procedure(tsp_with_depots);
  return {routes};
}

}  // namespace solvers::ils
