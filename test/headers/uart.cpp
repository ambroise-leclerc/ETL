// uart.h must compile on its own
#include <etl/uart.h>

#include <type_traits>
#if (defined(__AVR__) && !defined(__AVR_XMEGA__)) || defined(__Mock_Mock__) // no USART of the tinyAVR 0/1/2, AVR Dx/Ex yet
static_assert(std::is_enum_v<etl::FrameFormat>);
#endif
