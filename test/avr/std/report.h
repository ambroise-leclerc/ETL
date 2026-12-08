/// @brief Reports the checks of a program which ends in its terminate handler, and stops the simulator
#pragma once

#include "../../libstd_harness/harness.h"

[[noreturn]] inline void report_and_stop() {
    etl_harness::put(etl_harness::checks);
    etl_harness::put(" checks, ");
    etl_harness::put(etl_harness::failures);
    etl_harness::put(" failed");
    etl_harness::endLine();
    etl_harness::put(etl_harness::failures == 0 ? "PASS" : "FAIL");
    etl_harness::endLine();
    cli();
    set_sleep_mode(SLEEP_MODE_PWR_DOWN);
    sleep_enable();
    for (;;)
        sleep_cpu();
}
