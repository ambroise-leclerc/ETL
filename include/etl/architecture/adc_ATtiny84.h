/// @file adc_ATtiny84.h
/// @date 04/12/2026
/// @author Ambroise Leclerc
/// @brief ADC of the ATtiny84. Included by etl/adc.h.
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

namespace etl {

struct AdcHardware {
    using ConversionComplete = InterruptVector<ADC_vect_num>;
    static constexpr uint8_t noReference = 0xff;

    /// @return the REFS bits of ADMUX for a reference, noReference if the device does not have it
    static constexpr uint8_t referenceBits(AdcReference reference) {
        switch (reference) {
        case AdcReference::Vcc: return 0;
        case AdcReference::External: return 1 << REFS0;
        case AdcReference::Internal1V1: return 1 << REFS1;
        default: return noReference;
        }
    }

    /// Unlike the ATmega, MUX5 is in ADMUX and ADLAR is in ADCSRB.
    template <uint8_t mux, uint8_t reference, bool leftAdjust> static void select() {
        if constexpr (leftAdjust) {
            ADCSRB |= (1 << ADLAR);
        } else {
            ADCSRB &= static_cast<uint8_t>(~(1 << ADLAR));
        }
        ADMUX = reference | mux;
    }

    static volatile uint8_t &control() { return ADCSRA; }
    static uint16_t result() { return ADCW; }
    static uint8_t resultHigh() { return ADCH; }
    static void wait() {}

    template <uint16_t mask> static void disableDigitalInputs() {
        if constexpr ((mask & 0xff) != 0) {
            DIDR0 |= (mask & 0xff);
        }
    }

    template <uint16_t mask> static void enableDigitalInputs() {
        if constexpr ((mask & 0xff) != 0) {
            DIDR0 &= static_cast<uint8_t>(~(mask & 0xff));
        }
    }
};

// Single ended inputs only: the differential channels are not modelled. PA0 is also AREF.
template <uint8_t N>
    requires(N < 8)
struct AdcTraits<AdcInput<N>> : AdcMux<N, N> {};
template <> struct AdcTraits<PinA0> : AdcTraits<AdcInput<0>> {};
template <> struct AdcTraits<PinA1> : AdcTraits<AdcInput<1>> {};
template <> struct AdcTraits<PinA2> : AdcTraits<AdcInput<2>> {};
template <> struct AdcTraits<PinA3> : AdcTraits<AdcInput<3>> {};
template <> struct AdcTraits<PinA4> : AdcTraits<AdcInput<4>> {};
template <> struct AdcTraits<PinA5> : AdcTraits<AdcInput<5>> {};
template <> struct AdcTraits<PinA6> : AdcTraits<AdcInput<6>> {};
template <> struct AdcTraits<PinA7> : AdcTraits<AdcInput<7>> {};
template <> struct AdcTraits<AdcGround> : AdcMux<0x20> {};
template <> struct AdcTraits<AdcBandgap> : AdcMux<0x21> {};
template <> struct AdcTraits<AdcTemperature> : AdcMuxWithReference<0x22, AdcReference::Internal1V1> {};

} // namespace etl
