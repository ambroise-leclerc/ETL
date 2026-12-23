// timers.h must compile on its own
#include <etl/timers.h>

#include <type_traits>
#if defined(__AVR__) && !defined(__AVR_XMEGA__) // nothing yet for the timers of the tinyAVR 0/1/2 and AVR Dx/Ex
static_assert(std::is_class_v<etl::Timer0> && std::is_class_v<etl::Timer1>);
#endif
