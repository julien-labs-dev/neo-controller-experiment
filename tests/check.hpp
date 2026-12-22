// SPDX-License-Identifier: MIT
#pragma once
#include <stdexcept>
#include <string>

#define CHECK(condition)                                                                           \
  do {                                                                                             \
    if (!(condition))                                                                              \
      throw std::runtime_error(std::string(__FILE__) + ":" + std::to_string(__LINE__) +            \
                               " failed " #condition);                                             \
  } while (false)

template <class Function> void rejects(Function f) {
  try {
    f();
  } catch (const std::invalid_argument &) {
    return;
  }
  throw std::runtime_error("Expected std::invalid_argument");
}
