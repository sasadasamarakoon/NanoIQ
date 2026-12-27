#pragma once
#include <stdint.h>
namespace sib {
struct Identity { char mcc[4],mnc[4]; };
struct Network {
  Identity ids[6];
  int size;
  uint32_t crc;
  unsigned count;
  uint8_t block[25];
};
void clearAnchor();
unsigned cancelled();
unsigned combined();
void reset(int id=47,int residualHz=-380000);
bool add(const uint32_t *raw,int late,Network &out);
}
