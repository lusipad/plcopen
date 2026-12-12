#pragma once

#if defined(_WIN32)
#include "win32_serial.h"
namespace plcopen::tools::so101
{
using NativeSerial = Win32Serial;
inline constexpr const char *DefaultSerialDeviceExample = "COM3";
} // namespace plcopen::tools::so101
#else
#include "posix_serial.h"
namespace plcopen::tools::so101
{
using NativeSerial = PosixSerial;
inline constexpr const char *DefaultSerialDeviceExample = "/dev/ttyACM0";
} // namespace plcopen::tools::so101
#endif
