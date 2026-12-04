// uart.h must compile on its own
#include <etl/uart.h>

#include <type_traits>
#if defined(__AVR__) || defined(__Mock_Mock__)
static_assert(std::is_enum_v<etl::FrameFormat>);
#endif
