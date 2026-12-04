#include <etlstd/platform.h>

int main(void) {
    etlstd_critical_leave(etlstd_critical_enter());
    return ETLSTD_PLATFORM_ABI_VERSION - 1;
}
