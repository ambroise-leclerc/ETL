/* Description of the simulated MCU, read by simavr from the .mmcu section of the ELF file. */
#include <avr/io.h>
#include <avr/avr_mcu_section.h>

AVR_MCU(F_CPU, ETL_SIM_MCU);
AVR_MCU_SIMAVR_CONSOLE(&GPIOR0);

#ifdef ETL_SIM_VCD_PORT
AVR_MCU_VCD_FILE("trace.vcd", 1000);
const struct avr_mmcu_vcd_trace_t etl_sim_traces[] _MMCU_ = {
    { AVR_MCU_VCD_SYMBOL(ETL_SIM_VCD_NAME), .what = (void *)&ETL_SIM_VCD_PORT, },
};
#endif
