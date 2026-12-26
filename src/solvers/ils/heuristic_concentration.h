#pragma once

#include "models/models.h"

namespace solvers::ils {

models::Solution solve_heuristic_concentration(
    const models::Problem& problem, const models::Omega& omega,
    const models::Solution& incumbent, double time_limit = 60.0, int seed = 42);

}  // namespace solvers::ils
