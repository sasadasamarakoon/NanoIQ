#pragma once
#include <stdint.h>
// Offline LTE PRACH format 0. No RF functions or peripheral access.
namespace prach {
constexpr unsigned length=1920;
void generate(uint32_t *out);
}
