/// @file adc_ATmega32U4.h
/// @date 04/12/2026
/// @author Ambroise Leclerc
/// @brief ADC of the ATmega32U4. Included by etl/adc.h.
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
        case AdcReference::External: return 0;
        case AdcReference::Vcc: return 1 << REFS0;
        case AdcReference::Internal2V56: return (1 << REFS1) | (1 << REFS0);
        default: return noReference;
        }
    }

    /// MUX5 is in ADCSRB, and is written first: the write of ADMUX applies the whole selection.
    template <uint8_t mux, uint8_t reference, bool leftAdjust> static void select() {
        if constexpr ((mux & 0x20) != 0) {
            ADCSRB |= (1 << MUX5);
        } else {
            ADCSRB &= static_cast<uint8_t>(~(1 << MUX5));
        }
        ADMUX = reference | (leftAdjust ? (1 << ADLAR) : 0) | (mux & 0x1f);
    }

    static volatile uint8_t &control() { return ADCSRA; }
    static uint16_t result() { return ADCW; }
    static uint8_t resultHigh() { return ADCH; }
    static void wait() {}

    template <uint16_t mask> static void disableDigitalInputs() {
        if constexpr ((mask & 0xff) != 0) {
            DIDR0 |= (mask & 0xff);
        }
        if constexpr ((mask >> 8) != 0) {
            DIDR2 |= (mask >> 8);
        }
    }

    template <uint16_t mask> static void enableDigitalInputs() {
        if constexpr ((mask & 0xff) != 0) {
            DIDR0 &= static_cast<uint8_t>(~(mask & 0xff));
        }
        if constexpr ((mask >> 8) != 0) {
            DIDR2 &= static_cast<uint8_t>(~(mask >> 8));
        }
    }
};

// There is no ADC2 nor ADC3. ADC8 to ADC13 are selected with MUX5, and their buffers are in DIDR2.
template <uint8_t N>
    requires(N < 14 && N != 2 && N != 3)
struct AdcTraits<AdcInput<N>> : AdcMux<(N < 8 ? N : 0x20 + N - 8), N> {};
template <> struct AdcTraits<PinF0> : AdcTraits<AdcInput<0>> {};
template <> struct AdcTraits<PinF1> : AdcTraits<AdcInput<1>> {};
template <> struct AdcTraits<PinF4> : AdcTraits<AdcInput<4>> {};
template <> struct AdcTraits<PinF5> : AdcTraits<AdcInput<5>> {};
template <> struct AdcTraits<PinF6> : AdcTraits<AdcInput<6>> {};
template <> struct AdcTraits<PinF7> : AdcTraits<AdcInput<7>> {};
template <> struct AdcTraits<PinD4> : AdcTraits<AdcInput<8>> {};
template <> struct AdcTraits<PinD6> : AdcTraits<AdcInput<9>> {};
template <> struct AdcTraits<PinD7> : AdcTraits<AdcInput<10>> {};
template <> struct AdcTraits<PinB4> : AdcTraits<AdcInput<11>> {};
template <> struct AdcTraits<PinB5> : AdcTraits<AdcInput<12>> {};
template <> struct AdcTraits<PinB6> : AdcTraits<AdcInput<13>> {};
template <> struct AdcTraits<AdcTemperature> : AdcMuxWithReference<0x27, AdcReference::Internal2V56> {};
template <> struct AdcTraits<AdcBandgap> : AdcMux<0x1e> {};
template <> struct AdcTraits<AdcGround> : AdcMux<0x1f> {};

} // namespace etl
