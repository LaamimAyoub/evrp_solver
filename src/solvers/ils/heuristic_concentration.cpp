#include "solvers/ils/heuristic_concentration.h"

#include <Highs.h>
#include <spdlog/spdlog.h>

#include <chrono>
#include <unordered_map>
#include <vector>

#include "helpers/helpers.h"

namespace solvers::ils {

models::Solution solve_heuristic_concentration(
    const models::Problem& problem, const models::Omega& omega,
    const models::Solution& incumbent, double time_limit, int seed) {
  const size_t num_cols = omega.size();
  const size_t num_rows = problem.customers.size();

  if (omega.empty() || problem.customers.empty()) {
    spdlog::warn(
        "HC skipped: empty {} (|Omega|={}, |C|={}). Returning ILS incumbent.",
        omega.empty() ? "Omega pool" : "customer set", num_cols, num_rows);
    return incumbent;
  }

  // 1. Build customer-to-row mapping and check coverage
  std::unordered_map<int, int> customer_to_row;
  customer_to_row.reserve(num_rows);
  for (size_t i = 0; i < num_rows; ++i) {
    customer_to_row.emplace(problem.customers[i].id, static_cast<int>(i));
  }

  std::vector<int> row_cover_count(num_rows, 0);
  const auto& entries = omega.entries();
  for (size_t col = 0; col < num_cols; ++col) {
    for (int cid : entries[col].customers) {
      auto it = customer_to_row.find(cid);
      if (it != customer_to_row.end()) {
        row_cover_count[it->second]++;
      }
    }
  }

  int uncovered_count = 0;
  int first_uncovered_id = -1;
  for (size_t i = 0; i < num_rows; ++i) {
    if (row_cover_count[i] == 0) {
      if (first_uncovered_id == -1) {
        first_uncovered_id = problem.customers[i].id;
      }
      uncovered_count++;
    }
  }

  if (uncovered_count > 0) {
    spdlog::warn(
        "HC skipped: {} customer(s) uncovered in Omega (first id={}, "
        "|Omega|={}). Returning ILS incumbent.",
        uncovered_count, first_uncovered_id, num_cols);
    return incumbent;
  }

  // 2. Configure HiGHS and build Set Partitioning MILP in CSC format
  Highs highs;
  highs.setOptionValue("output_flag", false);
  highs.setOptionValue("threads", 1);
  highs.setOptionValue("parallel", "off");
  highs.setOptionValue("time_limit", time_limit);
  highs.setOptionValue("mip_feasibility_tolerance", 1e-7);
  highs.setOptionValue("primal_feasibility_tolerance", 1e-7);
  highs.setOptionValue("dual_feasibility_tolerance", 1e-7);
  highs.setOptionValue("random_seed", seed);

  HighsModel model;
  HighsLp& lp = model.lp_;
  lp.model_name_ = "HC_SetPartitioning";
  lp.sense_ = ObjSense::kMinimize;
  lp.num_col_ = static_cast<HighsInt>(num_cols);
  lp.num_row_ = static_cast<HighsInt>(num_rows);

  lp.col_cost_.reserve(num_cols);
  lp.col_lower_.assign(num_cols, 0.0);
  lp.col_upper_.assign(num_cols, 1.0);
  lp.integrality_.assign(num_cols, HighsVarType::kInteger);

  lp.row_lower_.assign(num_rows, 1.0);
  lp.row_upper_.assign(num_rows, 1.0);

  lp.a_matrix_.format_ = MatrixFormat::kColwise;
  lp.a_matrix_.start_.clear();
  lp.a_matrix_.index_.clear();
  lp.a_matrix_.value_.clear();
  lp.a_matrix_.start_.reserve(num_cols + 1);
  HighsInt nnz = 0;

  for (size_t col = 0; col < num_cols; ++col) {
    const auto& entry = entries[col];
    lp.col_cost_.push_back(entry.travel_time);
    lp.a_matrix_.start_.push_back(nnz);
    for (int cid : entry.customers) {
      auto it = customer_to_row.find(cid);
      if (it != customer_to_row.end()) {
        lp.a_matrix_.index_.push_back(it->second);
        lp.a_matrix_.value_.push_back(1.0);
        nnz++;
      }
    }
  }
  lp.a_matrix_.start_.push_back(nnz);

  if (highs.passModel(model) == HighsStatus::kError) {
    spdlog::error(
        "HC failed: HiGHS passModel returned error (|Omega|={}). Returning ILS "
        "incumbent.",
        num_cols);
    return incumbent;
  }

  // 3. Warm-start from incumbent if it forms a valid partition in Omega
  HighsSolution warm_start;
  warm_start.col_value.assign(num_cols, 0.0);
  std::vector<int> warm_covered(num_rows, 0);
  bool can_warm_start = true;

  for (const auto& route : incumbent.routes) {
    std::vector<int> customers =
        models::Omega::extract_sorted_customers(route, problem);
    if (customers.empty()) continue;

    auto idx = omega.find_index(customers);
    if (!idx.has_value()) {
      can_warm_start = false;
      break;
    }

    warm_start.col_value[*idx] = 1.0;
    for (int cid : customers) {
      auto it = customer_to_row.find(cid);
      if (it == customer_to_row.end()) {
        can_warm_start = false;
        break;
      }
      warm_covered[it->second]++;
    }
    if (!can_warm_start) break;
  }

  if (can_warm_start) {
    for (int count : warm_covered) {
      if (count != 1) {
        can_warm_start = false;
        break;
      }
    }
  }

  if (can_warm_start) {
    if (highs.setSolution(warm_start) == HighsStatus::kError) {
      spdlog::warn("HC warm-start rejected by HiGHS; solving without it.");
    }
  } else {
    spdlog::debug(
        "HC warm-start unavailable (incumbent does not map to a valid exact "
        "partition in Omega).");
  }

  // 4. Solve
  auto start = std::chrono::high_resolution_clock::now();
  highs.run();
  auto end = std::chrono::high_resolution_clock::now();
  const double elapsed_s = std::chrono::duration<double>(end - start).count();

  const HighsModelStatus status = highs.getModelStatus();
  const std::string status_str = highs.modelStatusToString(status);
  const HighsInfo& info = highs.getInfo();

  const bool has_solution =
      (status == HighsModelStatus::kOptimal) ||
      (status == HighsModelStatus::kTimeLimit &&
       info.primal_solution_status == kSolutionStatusFeasible);

  if (!has_solution) {
    spdlog::warn(
        "HC produced no feasible solution (|Omega|={}, status={}, "
        "sp_time={:.3f}s). Returning ILS incumbent ({:.2f}).",
        num_cols, status_str, elapsed_s, incumbent.travel_time);
    return incumbent;
  }

  // 5. Reconstruct and validate exact coverage
  const HighsSolution& highs_sol = highs.getSolution();
  models::Solution sp_sol;
  std::vector<int> sp_covered(num_rows, 0);
  bool valid_partition = true;

  for (size_t col = 0; col < num_cols; ++col) {
    if (highs_sol.col_value[col] > 0.5) {
      const auto& entry = entries[col];
      sp_sol.routes.push_back(entry.route);
      for (int cid : entry.customers) {
        auto it = customer_to_row.find(cid);
        if (it == customer_to_row.end()) {
          valid_partition = false;
          break;
        }
        sp_covered[it->second]++;
      }
      if (!valid_partition) break;
    }
  }

  if (valid_partition) {
    for (int count : sp_covered) {
      if (count != 1) {
        valid_partition = false;
        break;
      }
    }
  }

  if (!valid_partition) {
    spdlog::warn(
        "HC solution failed exact coverage validation (|Omega|={}, status={}, "
        "sp_time={:.3f}s). Returning ILS incumbent ({:.2f}).",
        num_cols, status_str, elapsed_s, incumbent.travel_time);
    return incumbent;
  }

  sp_sol.compute_metrics(problem);
  const double delta = incumbent.travel_time - sp_sol.travel_time;

  spdlog::info(
      "HC finished: |Omega|={}, status={}, sp_time={:.3f}s, "
      "ILS travel_time={:.2f}, SP travel_time={:.2f}, improvement={:.2f}",
      num_cols, status_str, elapsed_s, incumbent.travel_time,
      sp_sol.travel_time, delta);

  if (is_less(sp_sol.travel_time, incumbent.travel_time)) {
    return sp_sol;
  }
  return incumbent;
}

}  // namespace solvers::ils
