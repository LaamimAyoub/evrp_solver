#include "solvers/ils/ils_solver.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <limits>

#include "helpers/helpers.h"
#include "solvers/ils/frvcp_forward_label.h"
#include "solvers/ils/frvcp_highs.h"
#include "solvers/ils/heuristic_concentration.h"
#include "solvers/ils/ils.h"

namespace solvers::ils {

IlsSolver::IlsSolver(const models::Problem& problem, const IlsConfig& config)
    : problem(problem), config(config) {
  spdlog::debug("IlsSolver constructor called with method: {} and seed: {}",
                (config.method == FrvcpMethod::FORWARD_LABELING
                     ? "FORWARD_LABELING"
                     : "HIGHS_SOLVER"),
                config.seed);
}

std::optional<models::Route> IlsSolver::simple_solve(
    const models::Route& route) const {
  if (route.empty()) return std::nullopt;

  models::Route stripped;
  for (const auto& node : route) {
    if (problem.all_nodes.at(node.node_id)->type != 2) {
      stripped.push_back(node);
    }
  }

  models::Route updated_route;
  double current_soc = problem.fleet.battery_capacity;
  double current_time = 0.0;

  updated_route.push_back({stripped[0].node_id, current_soc, current_time});

  for (size_t i = 0; i < stripped.size() - 1; ++i) {
    int curr_id = stripped[i].node_id;
    int next_id = stripped[i + 1].node_id;
    const models::Node* next_node = problem.all_nodes.at(next_id);

    double dist = problem.distance(curr_id, next_id);
    double energy_consumed = dist * problem.fleet.energy_consumption_rate;
    double travel_time = dist / problem.fleet.speed_factor;

    current_soc -= energy_consumed;
    current_soc = round_to(current_soc, 7);
    current_time += travel_time;
    current_time = round_to(current_time, 7);

    if (is_less(current_soc, 0.0)) return std::nullopt;
    if (is_greater(current_time, next_node->upper_tw)) return std::nullopt;

    current_time = std::max(current_time, next_node->lower_tw);
    current_time = round_to(current_time, 7);
    current_time += next_node->service_time;
    current_time = round_to(current_time, 7);

    updated_route.push_back(
        {next_id, round_to(current_soc, 7), round_to(current_time, 7)});
  }

  if (is_greater(updated_route.back().departure_time,
                 problem.fleet.max_travel_time))
    return std::nullopt;

  return updated_route;
}

std::optional<models::Route> IlsSolver::optimize_charging(
    const models::Route& route) const {
  if (config.method == FrvcpMethod::FORWARD_LABELING) {
    return solve_frvcp_forward_label(problem, route);
  }
  return solve_frvcp_highs(problem, route, config.highs_time_limit);
}

std::vector<int> IlsSolver::init_remaining_nodes() const {
  spdlog::debug("init_remaining_nodes called");
  std::vector<int> remaining_nodes;
  for (const models::Customer& c : problem.customers) {
    remaining_nodes.push_back(c.id);
  }
  return remaining_nodes;
}

int IlsSolver::find_nearest_node(
    int current_node, const std::vector<int>& remaining_nodes) const {
  spdlog::debug("find_nearest_node called for node {}", current_node);
  int next_node = -1;
  double min_distance = std::numeric_limits<double>::infinity();
  double current_distance;
  for (int n : remaining_nodes) {
    current_distance = problem.distance(current_node, n);
    if (is_less(current_distance, min_distance)) {
      min_distance = current_distance;
      next_node = n;
    }
  }

  return next_node;
}

std::vector<int> IlsSolver::greedy_tsp() const {
  spdlog::debug("greedy_tsp called");
  std::vector<int> tsp_solution;
  tsp_solution.reserve(problem.nb_nodes);

  int current_node = problem.fleet.departure_node_id;
  tsp_solution.push_back(current_node);

  std::vector<int> remaining_nodes = init_remaining_nodes();

  int next_node;

  while (true) {
    next_node = find_nearest_node(current_node, remaining_nodes);
    tsp_solution.push_back(next_node);
    fast_remove(remaining_nodes, next_node);

    if (remaining_nodes.empty()) {
      break;
    }
    current_node = next_node;
  }

  tsp_solution.push_back(problem.fleet.arrival_node_id);

  return tsp_solution;
}

bool IlsSolver::check_total_travel_time(const models::Route& route,
                                        int next_customer_id) const {
  if (route.empty()) return true;

  int last_node_id = route.back().node_id;
  double last_departure_time = route.back().departure_time;

  const models::Node* next_customer = problem.all_nodes.at(next_customer_id);

  double travel_to_customer = problem.distance(last_node_id, next_customer_id) /
                              problem.fleet.speed_factor;
  double arrival_at_customer = last_departure_time + travel_to_customer;

  double start_service_at_customer =
      std::max(arrival_at_customer, next_customer->lower_tw);
  double departure_from_customer =
      start_service_at_customer + next_customer->service_time;

  double travel_to_depot =
      problem.distance(next_customer_id, problem.fleet.arrival_node_id) /
      problem.fleet.speed_factor;
  double arrival_at_depot = departure_from_customer + travel_to_depot;

  return is_less_equal(arrival_at_depot, problem.fleet.max_travel_time);
}

std::vector<models::Route> IlsSolver::splitting_procedure(
    const NodeSequence& tsp_sol) const {
  spdlog::debug("splitting_procedure with integrated labeling called");
  std::vector<models::Route> split_routes;

  int dep = problem.fleet.departure_node_id;
  int arr = problem.fleet.arrival_node_id;

  models::Route current_route = {{dep, problem.fleet.battery_capacity, 0.0}};
  double current_load = 0.0;

  NodeSequence sliced = route_without_depot(tsp_sol);

  int customer_count = 0;
  int total_customers = static_cast<int>(sliced.size());

  for (int n : sliced) {
    customer_count++;
    const models::Customer* next_customer_ptr =
        static_cast<const models::Customer*>(problem.all_nodes.at(n));

    spdlog::debug("Processing customer {}/{} (ID: {})", customer_count,
                  total_customers, n);

    // 1. Check Capacity and max travel time.
    if (is_greater(current_load + next_customer_ptr->demand,
                   problem.fleet.capacity) ||
        !check_total_travel_time(current_route, n)) {
      spdlog::debug("Capacity or max travel time violated. Splitting route.");
      // Split
      current_route.push_back(
          {arr, 0.0, 0.0});  // Dummy values, labeling will fix it
      auto solved = simple_solve(current_route);
      if (!solved) {
        models::Route stripped;
        for (const auto& node : current_route) {
          if (problem.all_nodes.at(node.node_id)->type != 2) {
            stripped.push_back(node);
          }
        }
        solved = optimize_charging(stripped);
      }

      if (solved) {
        spdlog::info("Subroute {} finalized with {} nodes",
                     split_routes.size() + 1, solved->size());
        split_routes.push_back(*solved);
      } else {
        spdlog::error("Could not solve energy feasibility for a split route!");
      }

      current_route = {{dep, problem.fleet.battery_capacity, 0.0},
                       {n, 0.0, 0.0}};  // Dummy values
      current_load = next_customer_ptr->demand;
      continue;
    }

    // 2. Try adding customer to current route
    models::Route test_route = current_route;
    test_route.push_back({n, 0.0, 0.0});
    test_route.push_back({arr, 0.0, 0.0});

    // 3. Check if feasible with labeling
    auto solved = simple_solve(test_route);
    if (!solved) {
      models::Route stripped;
      for (const auto& node : test_route) {
        if (problem.all_nodes.at(node.node_id)->type != 2) {
          stripped.push_back(node);
        }
      }
      solved = optimize_charging(stripped);
    }

    if (solved) {
      // Feasible with potential charging
      current_route = *solved;
      current_route.pop_back();  // remove sink for next iteration
      current_load += next_customer_ptr->demand;
    } else {
      spdlog::debug("Time/Energy infeasible for customer {}. Splitting route.",
                    n);
      // Infeasible (either too far, time windows, or labeling failed)
      // Split before n
      current_route.push_back({arr, 0.0, 0.0});
      auto final_prev = simple_solve(current_route);
      if (!final_prev) {
        models::Route stripped;
        for (const auto& node : current_route) {
          if (problem.all_nodes.at(node.node_id)->type != 2) {
            stripped.push_back(node);
          }
        }
        final_prev = optimize_charging(stripped);
      }

      if (final_prev) {
        spdlog::info("Subroute {} finalized with {} nodes",
                     split_routes.size() + 1, final_prev->size());
        split_routes.push_back(*final_prev);
      } else {
        spdlog::error("Could not solve energy feasibility for previous route!");
      }

      current_route = {{dep, problem.fleet.battery_capacity, 0.0},
                       {n, 0.0, 0.0}};
      current_load = next_customer_ptr->demand;

      // Check if even a single customer is feasible
      models::Route single_customer_route = current_route;
      single_customer_route.push_back({arr, 0.0, 0.0});
      auto solved_single = simple_solve(single_customer_route);
      if (!solved_single) {
        models::Route stripped;
        for (const auto& node : single_customer_route) {
          if (problem.all_nodes.at(node.node_id)->type != 2) {
            stripped.push_back(node);
          }
        }
        solved_single = optimize_charging(stripped);
      }
      if (!solved_single) {
        spdlog::warn("Customer {} is infeasible even in its own route!", n);
      }
    }
  }

  // Add last route
  current_route.push_back({arr, 0.0, 0.0});
  auto last_solved = simple_solve(current_route);
  if (!last_solved) {
    models::Route stripped;
    for (const auto& node : current_route) {
      if (problem.all_nodes.at(node.node_id)->type != 2) {
        stripped.push_back(node);
      }
    }
    last_solved = optimize_charging(stripped);
  }

  if (last_solved) {
    spdlog::info("Subroute {} finalized with {} nodes", split_routes.size() + 1,
                 last_solved->size());
    split_routes.push_back(*last_solved);
  }

  spdlog::info("Splitting procedure completed. Total subroutes: {}",
               split_routes.size());
  return split_routes;
}

models::Solution IlsSolver::initialization() const {
  spdlog::info("Starting initialization with integrated labeling...");
  std::vector<int> greedy_tsp_sol = greedy_tsp();
  std::vector<models::Route> split_routes = splitting_procedure(greedy_tsp_sol);

  models::Solution sol{split_routes};
  sol.compute_metrics(problem);
  return sol;
}

models::Solution IlsSolver::solve() {
  spdlog::info("Running ILS solver...");
  models::Solution init_sol = initialization();

  models::Omega omega;
  Ils ils(config, problem, *this);
  models::Solution best_sol =
      ils.run(init_sol, config.enable_hc ? &omega : nullptr);
  best_sol.compute_metrics(problem);

  if (config.enable_hc) {
    best_sol = solve_heuristic_concentration(problem, omega, best_sol,
                                             config.hc_time_limit, config.seed);
  }
  return best_sol;
}

models::Solution solve(const models::Problem& problem,
                       const IlsConfig& config) {
  IlsSolver solver(problem, config);
  return solver.solve();
}

}  // namespace solvers::ils
