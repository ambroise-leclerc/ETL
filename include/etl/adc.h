/// @file adc.h
/// @date 04/12/2026
/// @author Ambroise Leclerc
/// @brief Analog to digital converter, with all settings resolved at compile time.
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

#include <etl/interrupt.h>
#include <etl/ioports.h>

#include <cstdint>
#include <type_traits>

namespace etl {

/// Voltage reference of the converter. Each device only has some of them.
enum class AdcReference : uint8_t {
    External,     ///< Voltage applied to the AREF pin.
    Vcc,          ///< AVcc (VCC on the ATtiny84).
    Internal1V1,  ///< Internal 1.1 V reference.
    Internal2V56, ///< Internal 2.56 V reference.
};

enum class AdcResolution : uint8_t { Bits8, Bits10 };

/// Analog input number N, as in ADCN. Port pins with an analog function can be used instead.
template <uint8_t N> struct AdcInput {};
struct AdcBandgap {};     ///< Internal 1.1 V bandgap voltage.
struct AdcGround {};      ///< 0 V.
struct AdcTemperature {}; ///< On-chip temperature sensor, on the devices that have one.

/// Multiplexer settings of a source, specialized by the device for each source it can convert.
template <typename Source> struct AdcTraits {};

/// A source of the multiplexer.
/// @tparam Mux value of the MUX bits
/// @tparam DigitalInput bit of the digital input buffer in DIDR0 (0..7) or DIDR2 (8..15), -1 if none
template <uint8_t Mux, int8_t DigitalInput = -1> struct AdcMux {
    static constexpr uint8_t mux = Mux;
    static constexpr int8_t digitalInput = DigitalInput;
};

/// A source that is only valid with one voltage reference.
template <uint8_t Mux, AdcReference Reference> struct AdcMuxWithReference : AdcMux<Mux> {
    static constexpr AdcReference requiredReference = Reference;
};

template <typename Source>
concept AdcSource = requires { AdcTraits<Source>::mux; };

/// Bit positions of ADCSRA, common to all supported devices.
struct AdcControl {
    static constexpr uint8_t enable = 1 << 7;          ///< ADEN
    static constexpr uint8_t startConversion = 1 << 6; ///< ADSC
    static constexpr uint8_t interruptFlag = 1 << 4;   ///< ADIF, cleared by writing one
    static constexpr uint8_t interruptEnable = 1 << 3; ///< ADIE
};

} // namespace etl

#if defined(__AVR_ATmega48A__) || defined(__AVR_ATmega48PA__) || defined(__AVR_ATmega88A__) || defined(__AVR_ATmega88PA__) ||  \
    defined(__AVR_ATmega168A__) || defined(__AVR_ATmega168P__) || defined(__AVR_ATmega168PA__) ||                              \
    defined(__AVR_ATmega328__) || defined(__AVR_ATmega328P__)
#include "architecture/adc_ATmegax8.h"
#elif defined(__AVR_ATmega644A__) || defined(__AVR_ATmega644P__)
#include "architecture/adc_ATmega644.h"
#elif defined(__AVR_ATmega32U4__)
#include "architecture/adc_ATmega32U4.h"
#elif defined(__AVR_ATtiny84__)
#include "architecture/adc_ATtiny84.h"
#elif defined(__ESP_ESP8266__) || defined(__ESP_ESP07__)
// No ADC support
#define ETL_NO_ADC
#elif defined(__AVR__)
// A device which ETL describes without its converter: the Mock one is for host builds
#define ETL_NO_ADC
#else
#include "architecture/adc_Mock.h"
#endif

#ifndef ETL_NO_ADC

namespace etl {

/// The analog to digital converter, in single conversion mode. All settings are template parameters
/// and all methods are static, e.g.:
///     using Sensor = etl::Adc<>;                 // AVcc reference, 10 bits
///     Sensor::enable();
///     uint16_t value = Sensor::read<PinC0>();
///
/// @tparam Reference voltage reference, applied by enable() and select()
/// @tparam Resolution 10 bits need an ADC clock of 50 to 200 kHz; 8 bits allow up to 1 MHz
/// @tparam CpuFrequency system clock in Hz, from which the ADC prescaler is derived
template <AdcReference Reference = AdcReference::Vcc, AdcResolution Resolution = AdcResolution::Bits10,
          uint32_t CpuFrequency = Device::McuFrequency>
class Adc {
    static constexpr bool is8Bits = Resolution == AdcResolution::Bits8;

    static constexpr uint8_t prescalerBits() {
        uint8_t bits = 1; // ADPS 1 to 7 divide the clock by 2 to 128
        while (bits < 7 && CpuFrequency > (maxClock << bits)) {
            ++bits;
        }
        return bits;
    }

public:
    using Result = std::conditional_t<is8Bits, uint8_t, uint16_t>;
    /// Vector of the conversion complete interrupt, for etl::Interrupt.
    using ConversionComplete = AdcHardware::ConversionComplete;

    static constexpr uint32_t minClock = 50000;
    static constexpr uint32_t maxClock = is8Bits ? 1000000 : 200000;
    /// Smallest division factor that keeps the ADC clock at or below maxClock.
    static constexpr uint8_t prescaler = 1 << prescalerBits();
    static constexpr uint32_t clock = CpuFrequency / prescaler;

    static_assert(CpuFrequency <= maxClock * 128, "CPU clock too fast: the ADC clock exceeds its maximum");
    static_assert(CpuFrequency >= minClock * prescaler, "CPU clock too slow: the ADC clock is below 50 kHz");
    static_assert(AdcHardware::referenceBits(Reference) != AdcHardware::noReference,
                  "this voltage reference does not exist on this device");

    /// Powers the converter on, with the ground selected until select() or read<Source>() is called.
    /// The PRADC bit of the power reduction register must be clear, as it is after reset.
    static void enable() {
        select<AdcGround>();
        AdcHardware::control() = AdcControl::enable | prescalerBits();
    }

    /// Powers the converter off: stops a running conversion and disables its interrupt.
    static void disable() { AdcHardware::control() = AdcControl::interruptFlag; }

    /// Selects the source of the next conversions, with this converter's reference and resolution.
    /// The first conversion after a reference change, and conversions of the bandgap or of the
    /// temperature sensor before they have settled, can be inaccurate.
    /// It does not configure the pin, which must be left as an input.
    template <AdcSource Source> static void select() {
        if constexpr (requires { AdcTraits<Source>::requiredReference; }) {
            static_assert(AdcTraits<Source>::requiredReference == Reference, "this source needs another voltage reference");
        }
        AdcHardware::select<AdcTraits<Source>::mux, AdcHardware::referenceBits(Reference), is8Bits>();
    }

    /// Starts a conversion of the selected source and returns immediately.
    static void start() { writeControl(AdcControl::startConversion, 0); }

    /// @return true when no conversion is running
    static bool ready() { return (AdcHardware::control() & AdcControl::startConversion) == 0; }

    /// Result of the last completed conversion, right aligned. Only valid when ready().
    static Result result() {
        if constexpr (is8Bits) {
            return AdcHardware::resultHigh();
        } else {
            return AdcHardware::result();
        }
    }

    /// Converts the selected source and waits for the result.
    static Result read() {
        start();
        while (!ready()) {
            AdcHardware::wait();
        }
        return result();
    }

    /// Selects a source, converts it and waits for the result.
    template <AdcSource Source> static Result read() {
        select<Source>();
        return read();
    }

    /// Enables the conversion complete interrupt, discarding the flag of earlier conversions. Attach a
    /// handler with etl::Interrupt<ConversionComplete>::attach() and enable interrupts globally.
    static void enableInterrupt() { AdcHardware::control() |= AdcControl::interruptEnable | AdcControl::interruptFlag; }

    static void disableInterrupt() { writeControl(0, AdcControl::interruptEnable); }

    /// Turns off the digital input buffers of analog pins, to save power. The pins then read as zero.
    template <AdcSource... Sources> static void disableDigitalInput() {
        AdcHardware::disableDigitalInputs<digitalInputs<Sources...>()>();
    }

    template <AdcSource... Sources> static void enableDigitalInput() {
        AdcHardware::enableDigitalInputs<digitalInputs<Sources...>()>();
    }

private:
    /// Read-modify-write of ADCSRA. ADIF is written as zero, which leaves it unchanged: writing back a
    /// set flag would clear it and lose a pending interrupt.
    static void writeControl(uint8_t set, uint8_t clear) {
        AdcHardware::control() = static_cast<uint8_t>(
            (AdcHardware::control() & ~(clear | AdcControl::interruptFlag)) | set);
    }

    template <typename... Sources> static constexpr uint16_t digitalInputs() {
        static_assert(((AdcTraits<Sources>::digitalInput >= 0) && ...), "source without digital input buffer");
        return static_cast<uint16_t>(((1U << AdcTraits<Sources>::digitalInput) | ... | 0U));
    }
};

} // namespace etl

#endif // ETL_NO_ADC
