/// @file spi.h
/// @date 04/12/2026
/// @author Ambroise Leclerc
/// @brief SPI master of the target, and its SPI registers. Empty if the target has no SPI peripheral
//
// Copyright (c) 2018, Ambroise Leclerc and Cecile Thiebaut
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

#include <stdint.h>

namespace etl {

/// Clock polarity and phase, as numbered by most data sheets.
enum class SpiMode : uint8_t {
    Mode0, ///< Clock idle low, data sampled on the rising (leading) edge.
    Mode1, ///< Clock idle low, data sampled on the falling (trailing) edge.
    Mode2, ///< Clock idle high, data sampled on the falling (leading) edge.
    Mode3, ///< Clock idle high, data sampled on the rising (trailing) edge.
};

enum class SpiBitOrder : uint8_t { MsbFirst, LsbFirst };

/// Bits of the SPI control register (SPCR).
struct SpiControl {
    static constexpr uint8_t enable = 1 << 6;               ///< SPE
    static constexpr uint8_t lsbFirst = 1 << 5;             ///< DORD
    static constexpr uint8_t master = 1 << 4;               ///< MSTR
    static constexpr uint8_t clockIdleHigh = 1 << 3;        ///< CPOL
    static constexpr uint8_t sampleOnTrailingEdge = 1 << 2; ///< CPHA
    static constexpr uint8_t clockRateMask = 0b11;          ///< SPR1:0
};

/// Bits of the SPI status register (SPSR).
struct SpiStatus {
    static constexpr uint8_t transferComplete = 1 << 7; ///< SPIF
    static constexpr uint8_t doubleSpeed = 1 << 0;      ///< SPI2X
};

} // namespace etl

#if defined(__AVR_Dummy__)
#define ETL_NO_SPI_MASTER
#elif defined(__AVR_ATmega32U4__)
#include "architecture/spi_ATmega32U4.h"
#elif defined(__AVR_ATmega48A__)
#include "architecture/spi_ATmega48A.h"
#elif defined(__AVR_ATmega48PA__)
#include "architecture/spi_ATmega48PA.h"
#elif defined(__AVR_ATmega88A__)
#include "architecture/spi_ATmega88A.h"
#elif defined(__AVR_ATmega88PA__)
#include "architecture/spi_ATmega88PA.h"
#elif defined(__AVR_ATmega168A__)
#include "architecture/spi_ATmega168A.h"
#elif defined(__AVR_ATmega168PA__)
#include "architecture/spi_ATmega168PA.h"
#elif defined(__AVR_ATmega168P__)
#include "architecture/spi_ATmega168P.h"
#elif defined(__AVR_ATmega328__)
#include "architecture/spi_ATmega328.h"
#elif defined(__AVR_ATmega328P__)
#include "architecture/spi_ATmega328P.h"
#elif defined(__AVR_ATmega644P__)
#include "architecture/spi_ATmega644P.h"
#elif defined(__AVR_ATmega644A__)
#include "architecture/spi_ATmega644A.h"
#elif defined(__AVR__) || defined(__ESP_ESP8266__) || defined(__ESP_ESP07__)
// No SPI peripheral (the ATtiny84 has a USI), or none that ETL drives
#define ETL_NO_SPI_MASTER
#elif defined(__Mock_Mock__) || __has_include(<MockDevice.h>)
#include "gpio.h" // Pins of spi_Mock.h
#include "architecture/spi_Mock.h"
#else
#define ETL_NO_SPI_MASTER
#endif

#ifndef ETL_NO_SPI_MASTER

namespace etl {

#if defined(__AVR__)
/// The SPI peripheral of the AVR devices, over the registers of the device header.
struct SpiHardware {
    static void configure(uint8_t control, uint8_t status) {
        SpiSpcr::Assign(control);
        SpiSpsr::Assign(status);
    }

    /// In master mode a transfer always ends, 8 SPI clock periods after the write to SPDR.
    static uint8_t exchange(uint8_t out) {
        SpiSpdr::Assign(out);
        while (!SpiSpsr::TestBits(SpiStatus::transferComplete)) {
        }
        return SpiSpdr::Get();
    }
};
#endif

/// SPI master on the hardware SPI peripheral. All its methods are static and its settings are template
/// parameters, checked at compile time. The pins are those of the device: SpiPins::Mosi, Miso, Sck and Ss.
///
/// It drives no chip select: each device driver handles its own pin, which can be SpiPins::Ss.
///
/// An AVR SPI in master mode drops to slave mode when its SS pin is an input and is driven low, and a
/// transfer then never ends. start() therefore makes SS an output, driven high. The application may
/// drive SS as it wants afterwards, but must keep it an output for as long as the master is started.
///
/// @tparam ClockDivider SPI clock = CPU clock / ClockDivider: 2, 4, 8, 16, 32, 64 or 128
/// @tparam Mode clock polarity and phase
/// @tparam BitOrder most or least significant bit first
template <uint8_t ClockDivider = 4, SpiMode Mode = SpiMode::Mode0, SpiBitOrder BitOrder = SpiBitOrder::MsbFirst>
class SpiMaster {
    static constexpr uint8_t noDivider = 0xff;

    /// SPI2X in bit 2, SPR1:0 in bits 1:0
    static constexpr uint8_t dividerBits() {
        switch (ClockDivider) {
        case 2: return 0b100;
        case 4: return 0b000;
        case 8: return 0b101;
        case 16: return 0b001;
        case 32: return 0b110;
        case 64: return 0b010;
        case 128: return 0b011;
        default: return noDivider;
        }
    }

    static_assert(dividerBits() != noDivider, "the SPI clock divider is 2, 4, 8, 16, 32, 64 or 128");

public:
    static constexpr uint8_t clockDivider = ClockDivider;
    static constexpr uint32_t clockFrequency = Device::McuFrequency / ClockDivider;
    static constexpr SpiMode mode = Mode;
    static constexpr SpiBitOrder bitOrder = BitOrder;

    /// Value written to SPCR by start().
    static constexpr uint8_t controlBits =
        SpiControl::enable | SpiControl::master | (BitOrder == SpiBitOrder::LsbFirst ? SpiControl::lsbFirst : 0) |
        (Mode == SpiMode::Mode2 || Mode == SpiMode::Mode3 ? SpiControl::clockIdleHigh : 0) |
        (Mode == SpiMode::Mode1 || Mode == SpiMode::Mode3 ? SpiControl::sampleOnTrailingEdge : 0) |
        (dividerBits() & SpiControl::clockRateMask);
    /// Value written to SPSR by start().
    static constexpr uint8_t statusBits = (dividerBits() & 0b100) != 0 ? SpiStatus::doubleSpeed : 0;

    /// Configures the pins, then enables the peripheral as a master.
    /// SS becomes an output driven high before the master is enabled (see the class description).
    static void start() {
        SpiPins::Ss::set();
        SpiPins::Ss::setOutput();
        SpiPins::Mosi::setOutput();
        SpiPins::Sck::setOutput();
        SpiPins::Miso::setInput();
        SpiHardware::configure(controlBits, statusBits);
    }

    /// Disables the peripheral. The pins keep their direction.
    static void stop() { SpiHardware::configure(0, 0); }

    /// Sends a byte and returns the byte received meanwhile.
    static uint8_t transfer(uint8_t out) { return SpiHardware::exchange(out); }

    /// Sends length bytes and discards what is received.
    static void write(const uint8_t *data, uint16_t length) {
        while (length-- != 0) {
            SpiHardware::exchange(*data++);
        }
    }

    /// Receives length bytes, sending filler for each.
    static void read(uint8_t *data, uint16_t length, uint8_t filler = 0) {
        while (length-- != 0) {
            *data++ = SpiHardware::exchange(filler);
        }
    }
};

} // namespace etl

#endif // ETL_NO_SPI_MASTER
