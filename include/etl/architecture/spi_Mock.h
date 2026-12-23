/// @file spi_Mock.h
/// @date 22/12/2026
/// @author Ambroise Leclerc
/// @brief Simulated SPI peripheral for host tests, with the register layout of the ATmega328P.
//
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved.
//
//   Redistribution and use in source and binary forms, with or without
//   modification, are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//   * Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in
//     the documentation and/or other materials provided with the
//     distribution.
//   * Neither the name of the copyright holders nor the names of
//     contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
//  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS 'AS IS'
//  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
//  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
//  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
//  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
//  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
//  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
//  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
//  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
//  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
//  POSSIBILITY OF SUCH DAMAGE.
#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <vector>

namespace etl {

/// Pins of the simulated SPI peripheral, on Port0.
struct SpiPins {
    using Ss = Pin10;
    using Mosi = Pin11;
    using Miso = Pin12;
    using Sck = Pin13;
};

/// The simulated peripheral, at byte level: tests read what the master sent and choose what it receives.
/// An exchanged byte is answered by the device model if one is wired, else by the next injected response,
/// else by idleLevel (a MISO line which nothing drives).
struct MockSpi {
    inline static uint8_t control = 0; ///< SPCR
    inline static uint8_t status = 0;  ///< SPSR
    inline static std::vector<uint8_t> sent;
    inline static std::deque<uint8_t> responses;
    /// Model of the device on the bus: receives each byte of the master and returns the byte it shifts out.
    inline static std::function<uint8_t(uint8_t)> device;
    inline static uint8_t idleLevel = 0xff;
    /// Bytes exchanged while the peripheral was not an enabled master: they are still answered.
    inline static unsigned exchangesWhileDisabled = 0;

    static void reset() {
        control = 0;
        status = 0;
        sent.clear();
        responses.clear();
        device = nullptr;
        idleLevel = 0xff;
        exchangesWhileDisabled = 0;
    }

    static uint8_t exchange(uint8_t out) {
        if ((control & (SpiControl::enable | SpiControl::master)) != (SpiControl::enable | SpiControl::master)) {
            ++exchangesWhileDisabled;
        }
        sent.push_back(out);
        if (device) {
            return device(out);
        }
        if (!responses.empty()) {
            const uint8_t in = responses.front();
            responses.pop_front();
            return in;
        }
        return idleLevel;
    }
};

struct SpiHardware {
    static void configure(uint8_t control, uint8_t status) {
        MockSpi::control = control;
        MockSpi::status = status;
    }

    static uint8_t exchange(uint8_t out) { return MockSpi::exchange(out); }
};

} // namespace etl
