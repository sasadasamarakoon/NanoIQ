#pragma once
#include <stdint.h>
// Purely numerical dry run. No peripheral access, no RF packet output.
namespace model {
constexpr int length=1808*8;
void compare(uint32_t *workspace);
}
