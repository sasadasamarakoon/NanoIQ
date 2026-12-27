#pragma once
#include <stdint.h>
namespace wired {
void sendOnce(const uint32_t *words, uint32_t *readback);
}
