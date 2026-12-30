// File to group all computations of the piecewise linear functions.

#include "solvers/ils/pwlf.h"

#include <algorithm>
#include <limits>
#include <set>

#include "helpers/helpers.h"
#include "solvers/ils/frvcp_forward_label.h"

namespace solvers::ils {

namespace {

void clip_to_max_time(Pwlf& fk, double max_time) {
  if (fk.points.empty()) return;
  if (is_greater(fk.points.front().t, max_time)) {
    fk.points.clear();
    return;
  }
  for (size_t i = 1; i < fk.points.size(); ++i) {
    if (is_greater(fk.points[i].t, max_time)) {
      const auto& p_prev = fk.points[i - 1];
      const auto& p_curr = fk.points[i];
      double denom = p_curr.t - p_prev.t;
      double y_clip = p_prev.y;
      if (is_greater(denom, 0.0)) {
        double ratio = (max_time - p_prev.t) / denom;
        y_clip = p_prev.y + ratio * (p_curr.y - p_prev.y);
      }
      fk.points.resize(i);
      double y_rounded = round_to(y_clip, 7);
      double t_rounded = round_to(max_time, 7);
      if (!is_equal(fk.points.back().y, y_rounded)) {
        fk.points.push_back({y_rounded, t_rounded});
      }
      return;
    }
  }
}

}  // namespace

double Pwlf::evaluate(double y) const {
  if (points.empty()) {
    return 0.0;
  }

  if (is_less_equal(y, points.front().y)) {
    return points.front().t;
  }
  if (is_greater_equal(y, points.back().y)) {
    return points.back().t;
  }

  auto it = std::lower_bound(
      points.begin(), points.end(), y,
      [](const PwlfPoint& p, double val) { return is_less(p.y, val); });

  if (it == points.begin()) {
    return it->t;
  }

  const auto& p1 = *(it - 1);
  const auto& p2 = *it;

  if (is_equal(p2.y, p1.y)) {
    return p1.t;
  }

  double ratio = (y - p1.y) / (p2.y - p1.y);
  return p1.t + ratio * (p2.t - p1.t);
}

double Pwlf::get_right_hand_derivative(double y) const {
  if (is_less(y, points.front().y)) {
    return 0.0;
  }

  if (is_greater_equal(y, points.back().y)) {
    return std::numeric_limits<double>::infinity();
  }

  auto it = std::upper_bound(
      points.begin(), points.end(), y,
      [](double val, const PwlfPoint& p) { return is_less(val, p.y); });

  if (it == points.end() || it == points.begin()) {
    return 0.0;
  }

  const auto& p1 = *(it - 1);
  const auto& p2 = *it;

  if (is_equal(p2.y, p1.y)) {
    return 0.0;
  }

  return (p2.t - p1.t) / (p2.y - p1.y);
}

bool Pwlf::dominates(const Pwlf& other) const {
  if (points.empty()) return false;
  if (other.points.empty()) return true;

  double a_min = points.front().y;
  double a_max = points.back().y;
  double b_min = other.points.front().y;
  double b_max = other.points.back().y;

  // Explicit domain check because evaluate() clamps outside [front().y, back().y]
  if (is_greater(a_min, b_min) || is_less(a_max, b_max)) {
    return false;
  }

  for (const auto& p : other.points) {
    if (is_greater(evaluate(p.y), p.t)) {
      return false;
    }
  }

  for (const auto& p : points) {
    if (is_greater(p.y, b_min) && is_less(p.y, b_max)) {
      if (is_greater(p.t, other.evaluate(p.y))) {
        return false;
      }
    }
  }

  return true;
}

double time_window_adjustment(const double& t, const models::Node* n) {
  if (is_less_equal(t, n->lower_tw)) {
    return n->lower_tw;
  }

  if (is_greater(t, n->lower_tw) && is_less_equal(t, n->upper_tw)) {
    return t;
  }

  return std::numeric_limits<double>::infinity();
}

enum CS_State { no_charge, charge };

std::pair<double, double> Frvcp::get_energy_and_time(
    const int& current_node, const int& next_node) const {
  double d = this->distance(current_node, next_node);    // distance
  double t = d / this->problem_ptr->fleet.speed_factor;  // travel time
  double e =
      d *
      this->problem_ptr->fleet.energy_consumption_rate;  // energy consumption

  return {e, t};
}

// Implementation of Line 10, Algorithm 1 [4]
double find_y1_no_charge(double y0, double B, const Pwlf& f_TW,
                         const models::ChargingFunction& h_inv) {
  // 1. Collect all potential points of policy change (Breakpoints > y0) [3]
  std::set<double> potentialBreakpoints;

  for (const auto& p : f_TW.points) {
    if (is_greater(p.y, y0) && is_less(p.y, B))
      potentialBreakpoints.insert(p.y);
  }
  for (const auto& p : h_inv.breakpoints) {
    if (is_greater(p.battery_level, y0) && is_less(p.battery_level, B))
      potentialBreakpoints.insert(p.battery_level);
  }

  // 2. Iterate through sorted breakpoints to find where slope_f > slope_h
  for (double bp : potentialBreakpoints) {
    double slope_f = f_TW.get_right_hand_derivative(bp);
    double slope_h = h_inv.get_right_hand_derivative(bp);

    // If arrival function slope becomes steeper than charging slope, stop [4]
    if (is_greater(slope_f, slope_h)) {
      return bp;
    }
  }

  // 3. If no such point is found, return battery capacity B [4]
  return B;
}

// Implementation of Line 14, algorithm1 [4]
double find_y1_charge(double y0, double B, double t0, const Pwlf& f_TW,
                      const models::ChargingFunction& h_inv) {
  // 1. Collect all potential points of policy change (Breakpoints > y0) [3]
  std::set<double> breakpoints;
  breakpoints.insert(y0);
  breakpoints.insert(B);

  for (const auto& p : f_TW.points) {
    if (is_greater(p.y, y0) && is_less(p.y, B)) breakpoints.insert(p.y);
  }
  for (const auto& p : h_inv.breakpoints) {
    if (is_greater(p.battery_level, y0) && is_less(p.battery_level, B))
      breakpoints.insert(p.battery_level);
  }

  // h_inv(y0) to compute the charging ramp T(y) = t0 + h_inv(y) - h_inv(y0)
  double h_y0 = h_inv.evaluate(y0);

  // 2. Iterate through sorted breakpoints to find the intersection [2]
  auto it = breakpoints.begin();
  double y_prev = *it;
  ++it;

  for (; it != breakpoints.end(); ++it) {
    double y_curr = *it;

    double m_f = f_TW.get_right_hand_derivative(y_prev);
    double m_h = h_inv.get_right_hand_derivative(y_prev);

    double f_prev = f_TW.evaluate(y_prev);
    double h_prev = h_inv.evaluate(y_prev);
    double T_prev = t0 + h_prev - h_y0;

    // We look for y in [y_prev, y_curr] such that T(y) = f_TW(y)
    // T_prev + m_h * (y - y_prev) = f_prev + m_f * (y - y_prev)
    // (m_h - m_f) * (y - y_prev) = f_prev - T_prev

    double diff_slopes = m_h - m_f;
    double diff_times = f_prev - T_prev;

    if (is_equal(diff_slopes, 0.0)) {
      if (is_equal(diff_times, 0.0)) {
        // They coincide on this segment.
        // If y_prev > y0, then y_prev is the first intersection point.
        if (is_greater(y_prev, y0)) return y_prev;
      }
    } else {
      double delta_y = diff_times / diff_slopes;
      if (is_greater_equal(delta_y, 0.0)) {
        double y_star = y_prev + delta_y;
        // Check if y_star is within the current segment and > y0
        if (is_less_equal(y_star, y_curr) && is_greater(y_star, y0)) {
          // Intersection point found. Check slope condition: f'(y*+) <= h'(y*+)
          // [1]
          if (is_less_equal(f_TW.get_right_hand_derivative(y_star),
                            h_inv.get_right_hand_derivative(y_star))) {
            return y_star;
          }
        }
      }
    }
    y_prev = y_curr;
  }

  // 4. Edge Case: If no intersection satisfies the conditions, return B [4]
  return B;
}

Pwlf Frvcp::compute_fk_charging_station(const Pwlf& fk_1,
                                        const int& current_node,
                                        const int& next_node,
                                        const models::Node* next_node_ptr) {
  auto [e, travel_t] = get_energy_and_time(current_node, next_node);
  double B = this->problem_ptr->fleet.battery_capacity;

  // 1. Pre-compute the Arrival Function f_arrival(y) = TW(fk_1(y+e) + travel_t)
  std::vector<PwlfPoint> arrival_points;
  for (size_t i = 0; i < fk_1.points.size(); ++i) {
    const auto& p_curr = fk_1.points[i];

    if (is_less(p_curr.y, e)) {
      continue;
    }

    // Identify crossing segment for interpolation to find time at SoC 0
    if (i > 0 && is_less(fk_1.points[i - 1].y, e)) {
      const auto& p_prev = fk_1.points[i - 1];
      double ratio = (e - p_prev.y) / (p_curr.y - p_prev.y);
      double t_star = p_prev.t + ratio * (p_curr.t - p_prev.t);

      double t_at_station =
          time_window_adjustment(t_star + travel_t, next_node_ptr);
      if (is_less(t_at_station, std::numeric_limits<double>::infinity())) {
        arrival_points.push_back({0.0, round_to(t_at_station, 7)});
      }
    }

    double t_at_station =
        time_window_adjustment(p_curr.t + travel_t, next_node_ptr);
    if (is_less(t_at_station, std::numeric_limits<double>::infinity())) {
      double y_at_station = p_curr.y - e;
      // Avoid duplicate at y=0 if p_curr.y was exactly e
      if (arrival_points.empty() ||
          !is_equal(arrival_points.back().y, y_at_station)) {
        arrival_points.push_back(
            {round_to(y_at_station, 7), round_to(t_at_station, 7)});
      }
    }
  }

  // If the station is unreachable, return an empty function
  if (arrival_points.empty()) {
    return Pwlf();
  }

  Pwlf f_arrival;
  f_arrival.fill(std::move(arrival_points));

  double y0 = 0.0;
  Pwlf fk;

  // Initial time at y0=0
  double t_y0 = f_arrival.evaluate(y0);
  fk.add_point(y0, t_y0);

  const models::ChargingStation* cs_ptr =
      static_cast<const models::ChargingStation*>(next_node_ptr);
  const models::ChargingFunction& h =
      this->problem_ptr->fleet.charging_functions.at(cs_ptr->charging_type);

  // Initial state check
  CS_State state = CS_State::no_charge;
  if (is_greater(f_arrival.get_right_hand_derivative(y0),
                 h.get_right_hand_derivative(y0))) {
    state = CS_State::charge;
  }

  // 2. Main loop: sweep through battery levels [y0, B]
  while (is_less(y0, B)) {
    if (state == CS_State::no_charge) {
      double y1 = find_y1_no_charge(y0, B, f_arrival, h);

      // Add all arrival breakpoints in (y0, y1]
      for (const auto& p : f_arrival.points) {
        if (is_greater(p.y, y0) && is_less_equal(p.y, y1)) {
          fk.add_point(p.y, p.t);
        }
      }

      // Ensure y1 itself is added
      if (is_greater(y1, y0) && !is_equal(fk.points.back().y, y1)) {
        fk.add_point(y1, f_arrival.evaluate(y1));
      }

      y0 = y1;
      state = CS_State::charge;
    } else {  // CS_State::charge
      double t_start = fk.points.back().t;
      double y1 = find_y1_charge(y0, B, t_start, f_arrival, h);

      double h_y0 = h.evaluate(y0);
      // Add all charging breakpoints of h in (y0, y1]
      for (const auto& bp : h.breakpoints) {
        if (is_greater(bp.battery_level, y0) &&
            is_less_equal(bp.battery_level, y1)) {
          double t_at_y = t_start + bp.charging_time - h_y0;
          fk.add_point(bp.battery_level, t_at_y);
        }
      }

      // Ensure y1 itself is added
      if (is_greater(y1, y0) && !is_equal(fk.points.back().y, y1)) {
        double t_at_y1 = t_start + h.evaluate(y1) - h_y0;
        fk.add_point(y1, t_at_y1);
      }

      y0 = y1;
      state = CS_State::no_charge;
    }
  }

  clip_to_max_time(fk, this->problem_ptr->fleet.max_travel_time);
  return fk;
}

Pwlf Frvcp::compute_fk_customer(const Pwlf& fk_1, const int& current_node,
                                const int& next_node,
                                const models::Node* next_node_ptr) {
  auto [e, travel_t] = get_energy_and_time(current_node, next_node);
  std::vector<PwlfPoint> shifted_points;

  for (size_t i = 0; i < fk_1.points.size(); ++i) {
    const auto& p_curr = fk_1.points[i];

    if (is_less(p_curr.y, e)) {
      continue;
    }

    // Identify crossing segment for interpolation to find time at SoC 0
    if (i > 0 && is_less(fk_1.points[i - 1].y, e)) {
      const auto& p_prev = fk_1.points[i - 1];
      double ratio = (e - p_prev.y) / (p_curr.y - p_prev.y);
      double t_star = p_prev.t + ratio * (p_curr.t - p_prev.t);

      double arrival_t = t_star + travel_t;
      double adjusted_t = time_window_adjustment(arrival_t, next_node_ptr);
      if (is_less(adjusted_t, std::numeric_limits<double>::infinity())) {
        double departure_t = adjusted_t + next_node_ptr->service_time;
        if (is_less(departure_t, this->problem_ptr->fleet.max_travel_time)) {
          shifted_points.push_back({0.0, round_to(departure_t, 7)});
        }
      }
    }

    // Normal shift for feasible SoC (p_curr.y >= e)
    double arrival_t = p_curr.t + travel_t;
    double adjusted_t = time_window_adjustment(arrival_t, next_node_ptr);
    if (is_less(adjusted_t, std::numeric_limits<double>::infinity())) {
      double departure_t = adjusted_t + next_node_ptr->service_time;
      if (is_less(departure_t, this->problem_ptr->fleet.max_travel_time)) {
        double new_y = p_curr.y - e;
        // Avoid duplicate at y=0 if p_curr.y was exactly e
        if (shifted_points.empty() ||
            !is_equal(shifted_points.back().y, new_y)) {
          shifted_points.push_back(
              {round_to(new_y, 7), round_to(departure_t, 7)});
        }
      }
    }
  }

  return Pwlf{std::move(shifted_points)};
}

Pwlf Frvcp::compute_fk(const Pwlf& fk_1, const int& current_node,
                       const int& next_node) {
  const models::Node* next_node_ptr = this->all_nodes.at(next_node);

  if (next_node_ptr->type == 2) {
    return compute_fk_charging_station(fk_1, current_node, next_node,
                                       next_node_ptr);
  } else {
    return compute_fk_customer(fk_1, current_node, next_node, next_node_ptr);
  }
}

}  // namespace solvers::ils
