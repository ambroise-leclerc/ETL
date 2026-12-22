/// @file gpio.h
/// @date 04/12/2026
/// @author Ambroise Leclerc
/// @brief Ports and pins of the target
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

#if defined(__AVR_Dummy__)
#elif defined(__ESP_ESP8266__)
#include "architecture/gpio_ESP8266.h"
#elif defined(__ESP_ESP07__)
#include "architecture/gpio_ESP07.h"
#elif defined(__Mock_Mock__)
#include "architecture/gpio_Mock.h"
#elif defined(__AVR_ATmega32U4__)
#include "architecture/gpio_ATmega32U4.h"
#elif defined(__AVR_ATmega48A__)
#include "architecture/gpio_ATmega48A.h"
#elif defined(__AVR_ATmega48PA__)
#include "architecture/gpio_ATmega48PA.h"
#elif defined(__AVR_ATmega88A__)
#include "architecture/gpio_ATmega88A.h"
#elif defined(__AVR_ATmega88PA__)
#include "architecture/gpio_ATmega88PA.h"
#elif defined(__AVR_ATmega168A__)
#include "architecture/gpio_ATmega168A.h"
#elif defined(__AVR_ATmega168PA__)
#include "architecture/gpio_ATmega168PA.h"
#elif defined(__AVR_ATmega168P__)
#include "architecture/gpio_ATmega168P.h"
#elif defined(__AVR_ATmega328__)
#include "architecture/gpio_ATmega328.h"
#elif defined(__AVR_ATmega328P__)
#include "architecture/gpio_ATmega328P.h"
#elif defined(__AVR_ATmega644P__)
#include "architecture/gpio_ATmega644P.h"
#elif defined(__AVR_ATmega644A__)
#include "architecture/gpio_ATmega644A.h"
#elif defined(__AVR_ATtiny84__)
#include "architecture/gpio_ATtiny84.h"
#elif defined(__AVR_ATtiny1616__)
#include "architecture/gpio_ATtiny1616.h"
#elif defined(__AVR_AVR128DA48__)
#include "architecture/gpio_AVR128DA48.h"
#elif defined(__AVR__)
// The Mock implementation is for host builds: on a target it would compile, and drive nothing.
#error "ETL does not describe this AVR device (-mmcu): see 'Supported AVR devices' in README.md"
#else
#include "architecture/gpio_Mock.h"
#endif
