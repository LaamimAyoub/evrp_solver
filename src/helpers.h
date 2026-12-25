#pragma once

#include <algorithm>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

const double EPS = 1e-9;

void fast_remove(std::vector<int>& v, int value_to_remove);
std::vector<int> route_without_depot(const std::vector<int>& route);
std::string vector_to_string(const std::vector<int>& v);
void quick_remove(std::vector<int>& v, int value);

bool check_in(std::vector<int>& v, int value);
bool check_in_set(const int& value, const std::unordered_set<int>& s);

bool is_equal(double a, double b);
bool is_greater(double a, double b);
bool is_less(double a, double b);
bool is_greater_equal(double a, double b);
bool is_less_equal(double a, double b);

double round_to(double value, int precision);