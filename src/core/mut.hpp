#pragma once
// THROWAWAY BRANCH: one deliberate bug per run, chosen by CPPWRF_MUT
#include <cstdlib>
#include <cstring>
namespace cppwrf {
inline bool mut(const char* n) {
  const char* e = std::getenv("CPPWRF_MUT");
  return e && std::strcmp(e, n) == 0;
}
}  // namespace cppwrf
