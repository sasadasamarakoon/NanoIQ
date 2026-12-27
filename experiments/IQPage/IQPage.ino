#include <Arduino.h>
#include <nrf.h>
#if !defined(NRF52840_XXAA)
#error Requires nRF52840
#endif

// Probe only the RADIO peripheral. No TX task, flash writes or field sweep in active mode.
// Baseline IQ pointer and length offsets follow iracigt/nrf52-iqcap (MIT).
namespace {
alignas(8192) uint32_t samples[16384];
alignas(4) uint32_t packet[128];

volatile uint32_t &field(unsigned offset) {
  return *reinterpret_cast<volatile uint32_t *>(NRF_RADIO_BASE + offset);
}

void resetBlock() {
  NRF_RADIO->POWER = 0;
  delayMicroseconds(30);
  NRF_RADIO->POWER = 1;
  NRF_RADIO->SHORTS = 0;
  NRF_RADIO->INTENCLR = 0xffffffff;
  NRF_RADIO->PACKETPTR = (uint32_t)packet;
  field(0xa34) = (uint32_t)samples;
  field(0xa38) = 512;
}

bool disabled() {
  return NRF_RADIO->STATE == RADIO_STATE_STATE_Disabled && !NRF_RADIO->SHORTS;
}

bool inspect(unsigned offset, bool control) {
  resetBlock();
  const uint32_t original = field(offset);
  if (!disabled() || (!control && original != 0)) return false;
  uint32_t retained = 0;
  uint32_t otherChanges = 0;
  for (unsigned bit = 0; bit < 32; bit++) {
    resetBlock();
    if (!disabled() || field(offset) != original) return false;
    const uint32_t mask = 1UL << bit;
    field(offset) = original ^ mask;
    __DSB();
    const uint32_t delta = field(offset) ^ original;
    const bool idle = disabled();
    field(offset) = original;
    __DSB();
    NRF_RADIO->POWER = 0;
    if (!idle) return false;
    retained |= delta & mask;
    otherChanges |= delta & ~mask;
  }
  char line[90];
  snprintf(line, sizeof(line), "%s %03X %08lX %08lX %08lX",
           control ? "CONTROL" : "FIELD", offset, original, retained, otherChanges);
  Serial.println(line);
  return true;
}

bool survey() {
  // Controls for a writable length and a hardware-updated count.
  if (!inspect(0xa38, true) || !inspect(0xa3c, true)) return false;
  for (unsigned offset = 0xa00; offset <= 0xafc; offset += 4) {
    if (offset >= 0xa10 && offset <= 0xa60) continue;
    if (!Serial || !inspect(offset, false)) return false;
  }
  return true;
}
}

void setup() {
  Serial.begin(115200);
}

void loop() {
  if (!Serial || !Serial.available()) {
    delay(5);
    return;
  }
  char command[24];
  command[Serial.readBytesUntil('\n', command, sizeof(command)-1)] = 0;
  if (strcmp(command, "readback-page") != 0) return;
  Serial.println("BEGIN");
  const bool ok = survey();
  NRF_RADIO->POWER = 0;
  Serial.println(ok ? "DONE" : "STOPPED");
}
