// ATmega328P USART0 transmission through the ETL driver and its data-register-empty interrupt. The
// message is longer than the 32-byte queue, so write() must wait for the interrupt to drain it.
#include <etl.h>

#include <avr/interrupt.h>
#include <avr/sleep.h>
#include <util/delay.h>

using Serial = etl::Uart0<9600, etl::FrameFormat::_8N1, char>;

static void send(const char *text) {
    while (*text)
        Serial::write(*text++);
}

int main() {
    Serial::start();
    sei();
    send("ETL uart: 0123456789 abcdefghijklmnopqrstuvwxyz ABCDEFGHIJ\n");
    send("done\n");
    _delay_ms(100); // 33 bytes at most remain queued: 35 ms at 9600 baud
    cli();
    set_sleep_mode(SLEEP_MODE_PWR_DOWN);
    sleep_enable();
    for (;;)
        sleep_cpu();
}
