#pragma once

#include <utility>
#include <vector>

#include "helpers/helpers.h"
#include "models/models.h"

namespace solvers::ils {

struct PwlfPoint {
  double y;
  double t;

  PwlfPoint shift_point(double e, double t) const {
    return PwlfPoint{round_to(this->y - e, 7), round_to(this->t + t, 7)};
  }
};

struct Pwlf {
  std::vector<PwlfPoint> points;

  void fill(std::vector<PwlfPoint> pts) { this->points = std::move(pts); }

  void add_point(double y, double t) {
    this->points.push_back({round_to(y, 7), round_to(t, 7)});
  }

  double evaluate(double y) const;
  double get_right_hand_derivative(double y) const;
  bool dominates(const Pwlf& other) const;
};

double time_window_adjustment(const double& t, const models::Node* n);
double find_y1_no_charge(double y0, double B, const Pwlf& f_TW,
                         const models::ChargingFunction& h_inv);
double find_y1_charge(double y0, double B, double t0, const Pwlf& f_TW,
                      const models::ChargingFunction& h_inv);

}  // namespace solvers::ils
