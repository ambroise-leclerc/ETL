/// @file uart_ATtiny84.h
/// @date 21/09/2016 21:17:16
/// @author Ambroise Leclerc and Cecile Thiebaut
/// @brief ATtiny84 USART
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
#include <avr/io.h>
#include <type_traits>
#include <etl/CircularBuffer.h>
#include <etl/interrupt.h>
#include "gpio_ATtiny84.h"

namespace etl {

template <typename> struct is_uart_txd_capable : std::false_type {};
template <typename> struct is_uart_rxd_capable : std::false_type {};
enum FrameFormat {
    _5N1 = 0b00000,
    _5N2 = 0b000001,
    _5E1 = 0b00010,
    _5E2 = 0b00011,
    _5O1 = 0b00100,
    _5O2 = 0b00101, // Encoding 5-N-1 : nbBits - no, even or odd parity - 1 or 2 stop bits : 0b00 - 00 - 0
    _6N1 = 0b01000,
    _6N2 = 0b010001,
    _6E1 = 0b01010,
    _6E2 = 0b01011,
    _6O1 = 0b01100,
    _6O2 = 0b01101,
    _7N1 = 0b10000,
    _7N2 = 0b100001,
    _7E1 = 0b10010,
    _7E2 = 0b10011,
    _7O1 = 0b10100,
    _7O2 = 0b10101,
    _8N1 = 0b11000,
    _8N2 = 0b110001,
    _8E1 = 0b11010,
    _8E2 = 0b11011,
    _8O1 = 0b11100,
    _8O2 = 0b11101,
    NbBitsMask = 0b11000,
    ParityMask = 0b00110,
    StopBitMask = 0b00001
};

} // namespace etl
