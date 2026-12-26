#include "solvers/ils/frvcp_highs.h"

#include <Highs.h>
#include <spdlog/spdlog.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "helpers/helpers.h"

namespace solvers::ils {

std::optional<models::Route> solve_frvcp_highs(const models::Problem& problem,
                                               const models::Route& route,
                                               double time_limit) {
  if (route.size() < 2) return std::nullopt;

  // 1. Prepare data
  std::vector<int> sequence;
  for (const auto& rn : route) {
    sequence.push_back(rn.node_id);
  }

  int nr = static_cast<int>(sequence.size()) - 1;
  const auto& F = problem.charging_stations;
  double Q = problem.fleet.battery_capacity;
  double consumption_rate = problem.fleet.energy_consumption_rate;
  double speed = problem.fleet.speed_factor;
  double Tmax = problem.fleet.max_travel_time;

  if (std::isnan(Q) || std::isinf(Q) || Q < 0) return std::nullopt;

  Highs highs;
  highs.setOptionValue("output_flag", false);
  highs.setOptionValue("threads", 1);
  highs.setOptionValue("parallel", "off");
  highs.setOptionValue("time_limit", time_limit);
  highs.setOptionValue("mip_feasibility_tolerance", 1e-7);
  highs.setOptionValue("primal_feasibility_tolerance", 1e-7);
  highs.setOptionValue("dual_feasibility_tolerance", 1e-7);
  HighsModel model;
  HighsLp& lp = model.lp_;
  lp.model_name_ = "FRVCP";

  // 2. Define Variables
  // phi[i]: SOC arrival at sequence[i], i=1..nr
  // epsilon[i][j]: binary, charge at F[j] before sequence[i], i=1..nr
  // theta[i][j][k]: binary, charge on segment k of F[j] before sequence[i]
  // delta[i][j][k]: energy charged on segment k of F[j] before sequence[i]
  // mu[i][j][k]: SOC after segment k of F[j] before sequence[i]

  std::vector<int> phi_vars(nr + 1, -1);
  std::vector<std::vector<int>> epsilon_vars(nr + 1,
                                             std::vector<int>(F.size(), -1));
  std::vector<std::vector<std::vector<int>>> theta_vars(nr + 1);
  std::vector<std::vector<std::vector<int>>> delta_vars(nr + 1);
  std::vector<std::vector<std::vector<int>>> mu_vars(nr + 1);

  int var_count = 0;

  auto add_var = [&](double lb, double ub, double obj, HighsVarType type,
                     std::string name) {
    if (std::isnan(lb) || std::isinf(lb)) lb = -kHighsInf;
    if (std::isnan(ub) || std::isinf(ub)) ub = kHighsInf;
    if (std::isnan(obj) || std::isinf(obj)) obj = 0;
    if (lb > ub) {
      if (lb - ub < 1e-7) {
        lb = ub;
      } else {
        spdlog::warn(
            "Inconsistent bounds for variable {}: lb={} > ub={}. Adjusting.",
            name, lb, ub);
        lb = ub;
      }
    }
    lp.col_lower_.push_back(lb);
    lp.col_upper_.push_back(ub);
    lp.col_cost_.push_back(obj);
    lp.integrality_.push_back(type);
    var_count++;
    return var_count - 1;
  };

  for (int i = 1; i <= nr; ++i) {
    phi_vars[i] =
        add_var(0, Q, 0, HighsVarType::kContinuous, "phi_" + std::to_string(i));
    theta_vars[i].resize(F.size());
    delta_vars[i].resize(F.size());
    mu_vars[i].resize(F.size());

    for (size_t j = 0; j < F.size(); ++j) {
      double t_detour = (problem.distance(sequence[i - 1], F[j].id) +
                         problem.distance(F[j].id, sequence[i]) -
                         problem.distance(sequence[i - 1], sequence[i])) /
                        speed;
      epsilon_vars[i][j] =
          add_var(0, 1, t_detour, HighsVarType::kInteger,
                  "eps_" + std::to_string(i) + "_" + std::to_string(j));

      const auto& func =
          problem.fleet.charging_functions.at(F[j].charging_type);
      int K = static_cast<int>(func.breakpoints.size()) - 1;
      for (int k = 1; k <= K; ++k) {
        double denom = (func.breakpoints[k].battery_level -
                        func.breakpoints[k - 1].battery_level);
        double r_inv = 0;
        if (std::abs(denom) > 1e-9) {
          r_inv = (func.breakpoints[k].charging_time -
                   func.breakpoints[k - 1].charging_time) /
                  denom;
        }
        theta_vars[i][j].push_back(add_var(0, 1, 0, HighsVarType::kInteger,
                                           "theta_" + std::to_string(i)));
        delta_vars[i][j].push_back(add_var(0, Q, r_inv,
                                           HighsVarType::kContinuous,
                                           "delta_" + std::to_string(i)));
        mu_vars[i][j].push_back(add_var(0, Q, 0, HighsVarType::kContinuous,
                                        "mu_" + std::to_string(i)));
      }
    }
  }

  lp.num_col_ = var_count;
  highs.passModel(model);

  auto safe_add_row = [&](double lb, double ub, int n, const int* inds,
                          const double* vals) {
    for (int i = 0; i < n; ++i) {
      if (std::isnan(vals[i]) || std::isinf(vals[i])) return;
    }
    if (std::isnan(lb)) lb = -kHighsInf;
    if (std::isnan(ub)) ub = kHighsInf;
    if (lb > ub) {
      if (lb - ub < 1e-7) {
        lb = ub;
      } else {
        return;
      }
    }
    highs.addRow(lb, ub, n, inds, vals);
  };

  // 3. Define Constraints

  // Constraint 37: First leg
  {
    std::vector<int> inds;
    std::vector<double> vals;
    inds.push_back(phi_vars[1]);
    vals.push_back(1.0);
    double e01 = problem.distance(sequence[0], sequence[1]) * consumption_rate;
    for (size_t j = 0; j < F.size(); ++j) {
      double e0j = problem.distance(sequence[0], F[j].id) * consumption_rate;
      inds.push_back(epsilon_vars[1][j]);
      vals.push_back(e0j - e01);
    }
    safe_add_row(Q - e01, Q - e01, static_cast<int>(inds.size()), inds.data(),
                 vals.data());
  }

  // Constraint 38: Intermediate legs
  if (nr >= 3) {
    for (int i = 2; i < nr; ++i) {
      std::vector<int> inds;
      std::vector<double> vals;
      inds.push_back(phi_vars[i]);
      vals.push_back(1.0);
      inds.push_back(phi_vars[i - 1]);
      vals.push_back(-1.0);

      for (size_t j = 0; j < F.size(); ++j) {
        for (int k_idx : delta_vars[i - 1][j]) {
          inds.push_back(k_idx);
          vals.push_back(-1.0);
        }
        double ej_i_1 =
            problem.distance(F[j].id, sequence[i - 1]) * consumption_rate;
        inds.push_back(epsilon_vars[i - 1][j]);
        vals.push_back(ej_i_1);

        double e_i_1_j =
            problem.distance(sequence[i - 1], F[j].id) * consumption_rate;
        double e_i_1_i =
            problem.distance(sequence[i - 1], sequence[i]) * consumption_rate;
        inds.push_back(epsilon_vars[i][j]);
        vals.push_back(e_i_1_j - e_i_1_i);
      }
      double e_i_1_i =
          problem.distance(sequence[i - 1], sequence[i]) * consumption_rate;
      safe_add_row(-e_i_1_i, -e_i_1_i, static_cast<int>(inds.size()),
                   inds.data(), vals.data());
    }
  }

  // Constraint 39: Return to depot
  if (nr >= 2) {
    std::vector<int> inds;
    std::vector<double> vals;
    inds.push_back(phi_vars[nr]);
    vals.push_back(1.0);
    inds.push_back(phi_vars[nr - 1]);
    vals.push_back(-1.0);

    for (size_t j = 0; j < F.size(); ++j) {
      for (int k_idx : delta_vars[nr - 1][j]) {
        inds.push_back(k_idx);
        vals.push_back(-1.0);
      }
      for (int k_idx : delta_vars[nr][j]) {
        inds.push_back(k_idx);
        vals.push_back(-1.0);
      }
      double ej_nr_1 =
          problem.distance(F[j].id, sequence[nr - 1]) * consumption_rate;
      inds.push_back(epsilon_vars[nr - 1][j]);
      vals.push_back(ej_nr_1);

      double e_nr_1_j =
          problem.distance(sequence[nr - 1], F[j].id) * consumption_rate;
      double ej_nr = problem.distance(F[j].id, sequence[nr]) * consumption_rate;
      double e_nr_1_nr =
          problem.distance(sequence[nr - 1], sequence[nr]) * consumption_rate;
      inds.push_back(epsilon_vars[nr][j]);
      vals.push_back(e_nr_1_j + ej_nr - e_nr_1_nr);
    }
    double e_nr_1_nr =
        problem.distance(sequence[nr - 1], sequence[nr]) * consumption_rate;
    safe_add_row(-e_nr_1_nr, -e_nr_1_nr, static_cast<int>(inds.size()),
                 inds.data(), vals.data());
  }

  // Constraint 40: Safety buffer
  if (nr >= 2) {
    std::vector<int> inds;
    std::vector<double> vals;
    inds.push_back(phi_vars[nr - 1]);
    vals.push_back(1.0);
    for (size_t j = 0; j < F.size(); ++j) {
      for (int k_idx : delta_vars[nr - 1][j]) {
        inds.push_back(k_idx);
        vals.push_back(1.0);
      }
      double ej_nr_1 =
          problem.distance(F[j].id, sequence[nr - 1]) * consumption_rate;
      inds.push_back(epsilon_vars[nr - 1][j]);
      vals.push_back(-ej_nr_1);

      double e_nr_1_j =
          problem.distance(sequence[nr - 1], F[j].id) * consumption_rate;
      inds.push_back(epsilon_vars[nr][j]);
      vals.push_back(-e_nr_1_j);
    }
    safe_add_row(0, kHighsInf, static_cast<int>(inds.size()), inds.data(),
                 vals.data());
  }

  // Constraint 41: SOC at segment completion (First segment)
  for (int i = 1; i < nr; ++i) {
    for (size_t j = 0; j < F.size(); ++j) {
      if (!mu_vars[i][j].empty()) {
        std::vector<int> inds = {mu_vars[i][j][0], phi_vars[i],
                                 delta_vars[i][j][0]};
        std::vector<double> vals = {1.0, -1.0, -1.0};
        safe_add_row(0, 0, static_cast<int>(inds.size()), inds.data(),
                     vals.data());
      }
    }
  }

  // Constraint 42: SOC at segment completion (Final depot return special case)
  for (size_t j = 0; j < F.size(); ++j) {
    if (!mu_vars[nr][j].empty()) {
      std::vector<int> inds;
      std::vector<double> vals;
      inds.push_back(mu_vars[nr][j][0]);
      vals.push_back(1.0);

      double rhs_offset = 0.0;
      if (nr >= 2) {
        inds.push_back(phi_vars[nr - 1]);
        vals.push_back(-1.0);
        for (size_t jj = 0; jj < F.size(); ++jj) {
          for (int k_idx : delta_vars[nr - 1][jj]) {
            inds.push_back(k_idx);
            vals.push_back(-1.0);
          }
          double ej_nr_1 =
              problem.distance(F[jj].id, sequence[nr - 1]) * consumption_rate;
          inds.push_back(epsilon_vars[nr - 1][jj]);
          vals.push_back(ej_nr_1);
        }
      } else {
        // Previous is starting depot, phi_0 = Q
        rhs_offset = Q;
      }

      double e_nr_1_j =
          problem.distance(sequence[nr - 1], F[j].id) * consumption_rate;
      inds.push_back(epsilon_vars[nr][j]);
      vals.push_back(e_nr_1_j);

      inds.push_back(delta_vars[nr][j][0]);
      vals.push_back(-1.0);

      safe_add_row(rhs_offset, rhs_offset, static_cast<int>(inds.size()),
                   inds.data(), vals.data());
    }
  }

  // Constraint 43: Subsequent segments
  for (int i = 1; i <= nr; ++i) {
    for (size_t j = 0; j < F.size(); ++j) {
      size_t K = mu_vars[i][j].size();
      for (size_t k = 1; k < K; ++k) {
        std::vector<int> inds = {mu_vars[i][j][k], mu_vars[i][j][k - 1],
                                 delta_vars[i][j][k]};
        std::vector<double> vals = {1.0, -1.0, -1.0};
        safe_add_row(0, 0, static_cast<int>(inds.size()), inds.data(),
                     vals.data());
      }
    }
  }

  // Constraint 44 & 45: Breakpoint boundaries
  for (int i = 1; i <= nr; ++i) {
    for (size_t j = 0; j < F.size(); ++j) {
      const auto& func =
          problem.fleet.charging_functions.at(F[j].charging_type);
      size_t K = theta_vars[i][j].size();
      for (size_t k = 0; k < K; ++k) {
        // mu[k] >= a[k] * theta[k]
        std::vector<int> inds1 = {mu_vars[i][j][k], theta_vars[i][j][k]};
        std::vector<double> vals1 = {1.0, -func.breakpoints[k].battery_level};
        safe_add_row(0, kHighsInf, static_cast<int>(inds1.size()), inds1.data(),
                     vals1.data());

        // mu[k] <= a[k+1] * theta[k] + (1 - theta[k]) * Q
        // mu[k] <= (a[k+1] - Q) * theta[k] + Q
        // mu[k] + (Q - a[k+1]) * theta[k] <= Q
        std::vector<int> inds2 = {mu_vars[i][j][k], theta_vars[i][j][k]};
        std::vector<double> vals2 = {1.0,
                                     Q - func.breakpoints[k + 1].battery_level};
        safe_add_row(-kHighsInf, Q, static_cast<int>(inds2.size()),
                     inds2.data(), vals2.data());
      }
    }
  }

  // Constraint 46: Single CS Visit
  for (int i = 1; i <= nr; ++i) {
    std::vector<int> inds;
    std::vector<double> vals;
    for (size_t j = 0; j < F.size(); ++j) {
      inds.push_back(epsilon_vars[i][j]);
      vals.push_back(1.0);
    }
    safe_add_row(0, 1, static_cast<int>(inds.size()), inds.data(), vals.data());
  }

  // Constraint 47: Segment activation
  for (int i = 1; i <= nr; ++i) {
    for (size_t j = 0; j < F.size(); ++j) {
      size_t K = theta_vars[i][j].size();
      for (size_t k = 0; k < K; ++k) {
        std::vector<int> inds = {theta_vars[i][j][k], epsilon_vars[i][j]};
        std::vector<double> vals = {1.0, -1.0};
        safe_add_row(-kHighsInf, 0, static_cast<int>(inds.size()), inds.data(),
                     vals.data());
      }
    }
  }

  // Constraint 48: Charging limit
  for (int i = 1; i <= nr; ++i) {
    for (size_t j = 0; j < F.size(); ++j) {
      size_t K = delta_vars[i][j].size();
      for (size_t k = 0; k < K; ++k) {
        std::vector<int> inds = {delta_vars[i][j][k], theta_vars[i][j][k]};
        std::vector<double> vals = {1.0, -Q};
        safe_add_row(-kHighsInf, 0, static_cast<int>(inds.size()), inds.data(),
                     vals.data());
      }
    }
  }

  // Constraint 49: Max Route Duration
  {
    std::vector<int> inds;
    std::vector<double> vals;
    double t_base = 0;
    for (int i = 1; i <= nr; ++i) {
      t_base += problem.distance(sequence[i - 1], sequence[i]) / speed;
      if (i < nr) t_base += problem.all_nodes.at(sequence[i])->service_time;

      for (size_t j = 0; j < F.size(); ++j) {
        const auto& func =
            problem.fleet.charging_functions.at(F[j].charging_type);
        size_t K = func.breakpoints.size() - 1;
        for (size_t k = 0; k < K; ++k) {
          double denom = (func.breakpoints[k + 1].battery_level -
                          func.breakpoints[k].battery_level);
          double r_inv = 0;
          if (std::abs(denom) > 1e-9) {
            r_inv = (func.breakpoints[k + 1].charging_time -
                     func.breakpoints[k].charging_time) /
                    denom;
          }
          inds.push_back(delta_vars[i][j][k]);
          vals.push_back(r_inv);
        }
        double t_detour = (problem.distance(sequence[i - 1], F[j].id) +
                           problem.distance(F[j].id, sequence[i]) -
                           problem.distance(sequence[i - 1], sequence[i])) /
                          speed;
        inds.push_back(epsilon_vars[i][j]);
        vals.push_back(t_detour);
      }
    }
    safe_add_row(-kHighsInf, Tmax - t_base, static_cast<int>(inds.size()),
                 inds.data(), vals.data());
  }

  // 4. Solve
  highs.run();

  if (highs.getModelStatus() != HighsModelStatus::kOptimal) {
    return std::nullopt;
  }

  const HighsSolution& highs_sol = highs.getSolution();

  // 5. Reconstruct route
  models::Route new_route;
  double curr_time = 0;
  double curr_soc = Q;
  new_route.push_back(
      {sequence[0], round_to(curr_soc, 7), round_to(curr_time, 7)});

  for (int i = 1; i <= nr; ++i) {
    int visited_cs_idx = -1;
    for (size_t j = 0; j < F.size(); ++j) {
      if (highs_sol.col_value[epsilon_vars[i][j]] > 0.5) {
        visited_cs_idx = static_cast<int>(j);
        break;
      }
    }

    if (visited_cs_idx != -1) {
      const auto& cs = F[visited_cs_idx];
      double t_to_cs =
          problem.distance(new_route.back().node_id, cs.id) / speed;
      curr_time += t_to_cs;
      curr_time = round_to(curr_time, 7);
      curr_soc -=
          problem.distance(new_route.back().node_id, cs.id) * consumption_rate;
      curr_soc = round_to(curr_soc, 7);

      double charge_amt = 0;
      double charge_time = 0;
      const auto& func = problem.fleet.charging_functions.at(cs.charging_type);
      for (size_t k = 0; k < delta_vars[i][visited_cs_idx].size(); ++k) {
        double d_val = highs_sol.col_value[delta_vars[i][visited_cs_idx][k]];
        charge_amt += d_val;
        double denom = (func.breakpoints[k + 1].battery_level -
                        func.breakpoints[k].battery_level);
        double r_inv = 0;
        if (std::abs(denom) > 1e-9) {
          r_inv = (func.breakpoints[k + 1].charging_time -
                   func.breakpoints[k].charging_time) /
                  denom;
        }
        charge_time += d_val * r_inv;
      }
      curr_soc += charge_amt;
      curr_soc = round_to(curr_soc, 7);
      curr_time += charge_time;
      curr_time = round_to(curr_time, 7);
      new_route.push_back({cs.id, round_to(curr_soc, 7), round_to(curr_time, 7),
                           round_to(charge_time, 7)});

      double t_from_cs = problem.distance(cs.id, sequence[i]) / speed;
      curr_time += t_from_cs;
      curr_time = round_to(curr_time, 7);
      curr_soc -= problem.distance(cs.id, sequence[i]) * consumption_rate;
      curr_soc = round_to(curr_soc, 7);
    } else {
      curr_time +=
          problem.distance(new_route.back().node_id, sequence[i]) / speed;
      curr_time = round_to(curr_time, 7);
      curr_soc -= problem.distance(new_route.back().node_id, sequence[i]) *
                  consumption_rate;
      curr_soc = round_to(curr_soc, 7);
    }

    if (i < nr) {
      curr_time += problem.all_nodes.at(sequence[i])->service_time;
      curr_time = round_to(curr_time, 7);
    }
    new_route.push_back(
        {sequence[i], round_to(curr_soc, 7), round_to(curr_time, 7)});
  }

  return new_route;
}

}  // namespace solvers::ils
