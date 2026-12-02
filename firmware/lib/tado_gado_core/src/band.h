// Where the node may send. The proxy sends only in the 868.0-868.6 MHz band, where a
// short-range device may use 25 mW e.r.p. for 1% of the time (ERC Rec 70-03, annex 1).
// The CC1101 tunes from 863 to 870 MHz, but most of that range allows 0.1% or less,
// and the duty-cycle budget of the proxy is the one of this band.
//
// The Arduino core for the ESP32 compiles in C++11, so each constexpr function here is a
// single return statement.
#pragma once

#include <cstddef>
#include <cstdint>

#include "phy.h"

namespace tadogado {

constexpr int64_t kBandLowHz = 868000000;
constexpr int64_t kBandHighHz = 868600000;
// Half the width of a frame on air. Carson's rule gives about 50 kHz for 49.99 kBaud
// 2-GFSK with 25.39 kHz deviation; the rest covers a crystal 10 ppm off.
constexpr int64_t kHalfWidthHz = 60000;
constexpr int64_t kRadioXtalHz = 26000000;

// The value of a register in kPhyRegisters, searched from index i; 0 if it is not there.
constexpr uint8_t phyValue(uint8_t address, size_t i = 0) {
  return i == sizeof(kPhyRegisters) / sizeof(kPhyRegisters[0]) ? 0
         : kPhyRegisters[i].address == address                 ? kPhyRegisters[i].value
                                                               : phyValue(address, i + 1);
}

// FREQ2..FREQ0, in units of the crystal / 2^16.
constexpr int64_t freqWord() {
  return static_cast<int64_t>(phyValue(0x0D)) << 16 | static_cast<int64_t>(phyValue(0x0E)) << 8 | phyValue(0x0F);
}

// The channel spacing in units of the crystal / 2^18: (256 + CHANSPC_M) * 2^CHANSPC_E.
constexpr int64_t channelSpacing() { return (256 + phyValue(0x14)) * (int64_t{1} << (phyValue(0x13) & 0x03)); }

// The carrier for a channel and a crystal trim, from the registers and a 26 MHz crystal.
// In units of the crystal / 2^18; FSCTRL0 counts in steps of the crystal / 2^14.
constexpr int64_t carrierHz(uint8_t channel, int8_t fsctrl0) {
  return kRadioXtalHz * (freqWord() * 4 + channelSpacing() * channel + int64_t{16} * fsctrl0) / (int64_t{1} << 18);
}

constexpr bool transmitAllowed(uint8_t channel, int8_t fsctrl0) {
  return carrierHz(channel, fsctrl0) - kHalfWidthHz >= kBandLowHz &&
         carrierHz(channel, fsctrl0) + kHalfWidthHz <= kBandHighHz;
}

static_assert(transmitAllowed(kDefaultChannel, 0), "the default channel must be in the band");

}  // namespace tadogado
