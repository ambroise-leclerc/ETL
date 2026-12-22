// Echoes raw Ethernet frames through an ENC28J60: every frame received is sent back to its sender.
// Reference program of the size budgets of docs/network.md for the SPI master and the driver: the frame
// goes from the receive ring to the transmit buffer of the controller through 16 bytes of stack, and the
// program must link no allocation function.
//
// Wiring: SCK, MOSI and MISO of the SPI peripheral, CS on its SS pin, INT on INT0. The controller is a
// 3.3 V part (see the README).
#include <etl/drivers/enc28j60.h>
#include <etl/interrupt.h>
#include <etl/spi.h>

#ifndef ETL_NO_SPI_MASTER

namespace {

// The fastest SPI clock: the oldest revisions of the controller want 8 MHz or more
using Spi = etl::SpiMaster<2>;
// A locally administered address
using Ethernet = etl::Enc28j60<etl::SpiPins::Ss, Spi, etl::MacAddress{{0x02, 0x00, 0x00, 0x45, 0x54, 0x4c}}>;
using IntLine = etl::InterruptVector<INT0_vect_num>;

void start() {
    while (!Ethernet::start()) {
        etl::delayMicroseconds<100000>();
    }
    Ethernet::enableInterrupt<IntLine>();
}

void echo() {
    const uint16_t length = Ethernet::frameLength();
    if (length < 14 || !Ethernet::transmitBegin()) {
        return; // a transmission which does not end is stopped by transmitWait()
    }
    uint8_t chunk[16];
    // Destination: the sender of the frame. Source: this station.
    Ethernet::receive(6, 6, chunk);
    for (uint8_t index = 0; index < 6; ++index) {
        chunk[6 + index] = Ethernet::macAddress.octets[index];
    }
    bool written = Ethernet::transmitWrite(chunk, 12);
    for (uint16_t offset = 12; written && offset < length; offset += sizeof(chunk)) {
        written = Ethernet::transmitWrite(chunk, Ethernet::receive(offset, sizeof(chunk), chunk));
    }
    if (written && Ethernet::transmitEnd()) {
        Ethernet::transmitWait();
    }
}

} // namespace

int main() {
    Spi::start();
    start();
    // INT0 on its falling edge: the controller holds INT low while frames are pending
    EICRA = (EICRA & ~((1 << ISC01) | (1 << ISC00))) | (1 << ISC01);
    EIMSK |= 1 << INT0;
    etl::Device::enableInterrupts();

    uint16_t idle = 0;
    for (;;) {
        // The interrupt is a hint: the frames are also polled from time to time
        if (Ethernet::interruptPending() || ++idle == 0) {
            while (Ethernet::nextFrame()) {
                echo();
            }
            if (Ethernet::fault()) {
                start();
            }
        }
    }
}

#else

// No SPI peripheral on this MCU
int main() { return 0; }

#endif
