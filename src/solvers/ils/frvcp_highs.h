#pragma once

#include <optional>

#include "models/models.h"

namespace solvers::ils {

std::optional<models::Route> solve_frvcp_highs(const models::Problem& problem,
                                               const models::Route& route,
                                               double time_limit = 120.0);

}  // namespace solvers::ils
