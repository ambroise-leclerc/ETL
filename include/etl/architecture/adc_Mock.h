/// @file adc_Mock.h
/// @date 04/12/2026
/// @author Ambroise Leclerc
/// @brief Simulated ADC for host tests, with the register layout of the ATmega328P.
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

#include <array>

namespace etl {

/// Registers of the simulated converter. Tests set the 10-bit value of each multiplexer setting in
/// inputs, and complete a conversion with complete().
struct MockAdc {
    inline static volatile uint8_t admux = 0;
    inline static volatile uint8_t adcsra = 0;
    inline static volatile uint8_t didr0 = 0;
    inline static uint16_t data = 0; ///< ADCH:ADCL
    inline static std::array<uint16_t, 16> inputs{};

    static void reset() {
        admux = 0;
        adcsra = 0;
        didr0 = 0;
        data = 0;
        inputs = {};
    }

    /// Ends the running conversion, if any, and raises its interrupt when enabled.
    static void complete();
};

struct AdcHardware {
    using ConversionComplete = InterruptVector<21>;
    static constexpr uint8_t noReference = 0xff;

    static constexpr uint8_t referenceBits(AdcReference reference) {
        switch (reference) {
        case AdcReference::External: return 0;
        case AdcReference::Vcc: return 0x40;
        case AdcReference::Internal1V1: return 0xc0;
        default: return noReference;
        }
    }

    template <uint8_t mux, uint8_t reference, bool leftAdjust> static void select() {
        MockAdc::admux = reference | (leftAdjust ? 0x20 : 0) | mux;
    }

    static volatile uint8_t &control() { return MockAdc::adcsra; }
    static uint16_t result() { return MockAdc::data; }
    static uint8_t resultHigh() { return static_cast<uint8_t>(MockAdc::data >> 8); }
    static void wait() { MockAdc::complete(); }

    template <uint16_t mask> static void disableDigitalInputs() { MockAdc::didr0 |= mask; }
    template <uint16_t mask> static void enableDigitalInputs() { MockAdc::didr0 &= static_cast<uint8_t>(~mask); }
};

inline void MockAdc::complete() {
    if ((adcsra & AdcControl::startConversion) == 0) {
        return;
    }
    const uint16_t value = inputs[admux & 0x0f] & 0x3ff;
    data = (admux & 0x20) != 0 ? static_cast<uint16_t>(value << 6) : value;
    adcsra &= static_cast<uint8_t>(~AdcControl::startConversion);
    adcsra |= AdcControl::interruptFlag;
    if ((adcsra & AdcControl::interruptEnable) != 0 && Interrupts::enabled()) {
        adcsra &= static_cast<uint8_t>(~AdcControl::interruptFlag);
        Interrupt<AdcHardware::ConversionComplete>::raise();
    }
}

template <uint8_t N>
    requires(N < 8)
struct AdcTraits<AdcInput<N>> : AdcMux<N, N> {};
template <> struct AdcTraits<Pin0> : AdcTraits<AdcInput<0>> {};
template <> struct AdcTraits<Pin1> : AdcTraits<AdcInput<1>> {};
template <> struct AdcTraits<Pin2> : AdcTraits<AdcInput<2>> {};
template <> struct AdcTraits<Pin3> : AdcTraits<AdcInput<3>> {};
template <> struct AdcTraits<Pin4> : AdcTraits<AdcInput<4>> {};
template <> struct AdcTraits<Pin5> : AdcTraits<AdcInput<5>> {};
template <> struct AdcTraits<Pin6> : AdcTraits<AdcInput<6>> {};
template <> struct AdcTraits<Pin7> : AdcTraits<AdcInput<7>> {};
template <> struct AdcTraits<AdcTemperature> : AdcMuxWithReference<8, AdcReference::Internal1V1> {};
template <> struct AdcTraits<AdcBandgap> : AdcMux<14> {};
template <> struct AdcTraits<AdcGround> : AdcMux<15> {};

} // namespace etl
