#pragma once
#include <stdint.h>
namespace pbch {
struct Result {
    float score;
    int position;
    uint32_t payload;
    int crc,sfn,ports;
};
struct Detection {
    int pci,half;
    float primary,secondary;
    bool hasMib;
    Result mib;
};
bool readBlock(const uint32_t *raw,Result &result);
bool neighbour(const Result &anchor,Detection &found);
bool target(int id,Detection &d);
bool follow(const uint32_t *raw,int if100,int predicted,Detection &found);
bool search(const uint32_t *raw,int if100,Detection &found);
}
