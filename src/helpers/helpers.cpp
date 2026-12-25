#include "helpers.h"

#include <cmath>

void fast_remove(std::vector<int>& v, int value_to_remove) {
  v.erase(std::remove(v.begin(), v.end(), value_to_remove), v.end());
}

std::vector<int> route_without_depot(const std::vector<int>& route) {
  std::vector<int> sliced(route.begin() + 1, route.end() - 1);
  return sliced;
}

std::string vector_to_string(const std::vector<int>& v) {
  std::string res;
  for (int i : v) {
    res += std::to_string(i) + "| ";
  }
  return res;
}

void quick_remove(std::vector<int>& v, int value) {
  auto it = std::find(v.begin(), v.end(), value);
  if (it != v.end()) {
    *it = v.back();
    v.pop_back();
  }
}

bool check_in(std::vector<int>& v, int value) {
  auto it = std::find(v.begin(), v.end(), value);
  return (it != v.end());
}

bool check_in_set(const int& value, const std::unordered_set<int>& s) {
  return s.find(value) != s.end();
}

bool is_equal(double a, double b) { return std::abs(a - b) < EPS; }

bool is_greater(double a, double b) { return a > b + EPS; }

bool is_less(double a, double b) { return a < b - EPS; }

bool is_greater_equal(double a, double b) { return a > b - EPS; }

bool is_less_equal(double a, double b) { return a < b + EPS; }

double round_to(double value, int precision) {
  double multiplier = std::pow(10, precision);
  return std::round(value * multiplier) / multiplier;
}