// timers.h must compile on its own
#include <etl/timers.h>

#include <type_traits>
#if defined(__AVR__)
static_assert(std::is_class_v<etl::Timer0> && std::is_class_v<etl::Timer1>);
#endif
