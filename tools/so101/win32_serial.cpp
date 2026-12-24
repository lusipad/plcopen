#include "win32_serial.h"

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include <cstdio>

#include "win32_port_path.h"

namespace plcopen::tools::so101
{

Win32Serial::~Win32Serial()
{
    close_handle();
}

void Win32Serial::close_handle()
{
    if(handle_ != nullptr && handle_ != INVALID_HANDLE_VALUE) {
        ::CloseHandle(static_cast<HANDLE>(handle_));
    }
    handle_ = nullptr;
    configured_read_timeout_ms_ = 0;
    rx_pos_ = 0;
    rx_size_ = 0;
}

bool Win32Serial::open_port(const char *path)
{
    close_handle();

    char device_path[64] = {};
    if(!format_win32_com_path(path, device_path, sizeof(device_path))) {
        error_code_ = ERROR_INVALID_PARAMETER;
        return false;
    }

    HANDLE raw = ::CreateFileA(device_path, GENERIC_READ | GENERIC_WRITE, 0,
                               nullptr, OPEN_EXISTING, 0, nullptr);
    if(raw == INVALID_HANDLE_VALUE) {
        error_code_ = ::GetLastError();
        return false;
    }
    handle_ = raw;

    (void)::SetupComm(raw, 4096, 4096);

    DCB dcb{};
    dcb.DCBlength = sizeof(dcb);
    if(!::GetCommState(raw, &dcb)) {
        error_code_ = ::GetLastError();
        close_handle();
        return false;
    }

    dcb.BaudRate = 1000000;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fParity = FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDtrControl = DTR_CONTROL_DISABLE;
    dcb.fRtsControl = RTS_CONTROL_DISABLE;
    dcb.fDsrSensitivity = FALSE;
    dcb.fTXContinueOnXoff = TRUE;
    dcb.fOutX = FALSE;
    dcb.fInX = FALSE;
    dcb.fErrorChar = FALSE;
    dcb.fNull = FALSE;
    dcb.fAbortOnError = FALSE;

    if(!::SetCommState(raw, &dcb)) {
        error_code_ = ::GetLastError();
        close_handle();
        return false;
    }

    COMMTIMEOUTS timeouts{};
    timeouts.ReadIntervalTimeout = MAXDWORD;
    timeouts.ReadTotalTimeoutMultiplier = MAXDWORD;
    timeouts.ReadTotalTimeoutConstant = 50;
    timeouts.WriteTotalTimeoutMultiplier = 0;
    timeouts.WriteTotalTimeoutConstant = 1000;
    if(!::SetCommTimeouts(raw, &timeouts)) {
        error_code_ = ::GetLastError();
        close_handle();
        return false;
    }
    configured_read_timeout_ms_ = 50;

    if(!discard_input()) {
        close_handle();
        return false;
    }
    return true;
}

bool Win32Serial::discard_input()
{
    if(handle_ == nullptr || handle_ == INVALID_HANDLE_VALUE) {
        error_code_ = ERROR_INVALID_HANDLE;
        return false;
    }
    rx_pos_ = 0;
    rx_size_ = 0;
    if(!::PurgeComm(static_cast<HANDLE>(handle_), PURGE_RXCLEAR)) {
        error_code_ = ::GetLastError();
        return false;
    }
    return true;
}

bool Win32Serial::write_all(const std::uint8_t *bytes, std::size_t size)
{
    if(handle_ == nullptr || handle_ == INVALID_HANDLE_VALUE ||
       bytes == nullptr || size == 0) {
        error_code_ = ERROR_INVALID_PARAMETER;
        return false;
    }
    HANDLE raw = static_cast<HANDLE>(handle_);
    std::size_t offset = 0;
    while(offset < size) {
        const std::size_t remaining = size - offset;
        const DWORD chunk = remaining > 4096u
                                ? 4096u
                                : static_cast<DWORD>(remaining);
        DWORD written = 0;
        if(!::WriteFile(raw, bytes + offset, chunk, &written, nullptr)) {
            error_code_ = ::GetLastError();
            return false;
        }
        if(written == 0) {
            error_code_ = WAIT_TIMEOUT;
            return false;
        }
        offset += static_cast<std::size_t>(written);
    }
    return true;
}

ReadResult Win32Serial::read_byte(std::uint8_t &byte, int timeout_ms)
{
    if(handle_ == nullptr || handle_ == INVALID_HANDLE_VALUE ||
       timeout_ms <= 0) {
        error_code_ = ERROR_INVALID_PARAMETER;
        return ReadResult::error;
    }

    if(rx_pos_ < rx_size_) {
        byte = rx_buffer_[rx_pos_++];
        return ReadResult::byte;
    }

    HANDLE raw = static_cast<HANDLE>(handle_);
    const DWORD clamped_ms =
        timeout_ms > 60000 ? 60000u : static_cast<DWORD>(timeout_ms);
    if(clamped_ms != configured_read_timeout_ms_) {
        COMMTIMEOUTS timeouts{};
        timeouts.ReadIntervalTimeout = MAXDWORD;
        timeouts.ReadTotalTimeoutMultiplier = MAXDWORD;
        timeouts.ReadTotalTimeoutConstant = clamped_ms;
        timeouts.WriteTotalTimeoutMultiplier = 0;
        timeouts.WriteTotalTimeoutConstant = 1000;
        if(!::SetCommTimeouts(raw, &timeouts)) {
            error_code_ = ::GetLastError();
            return ReadResult::error;
        }
        configured_read_timeout_ms_ = clamped_ms;
    }

    DWORD bytes_read = 0;
    if(!::ReadFile(raw, rx_buffer_, static_cast<DWORD>(sizeof(rx_buffer_)),
                   &bytes_read, nullptr)) {
        error_code_ = ::GetLastError();
        return ReadResult::error;
    }
    if(bytes_read == 0) {
        return ReadResult::timeout;
    }

    rx_size_ = static_cast<std::size_t>(bytes_read);
    rx_pos_ = 1;
    byte = rx_buffer_[0];
    return ReadResult::byte;
}

const char *Win32Serial::error_text() const
{
    const DWORD flags =
        FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS;
    const DWORD len = ::FormatMessageA(
        flags, nullptr, error_code_,
        MAKELANGID(LANG_ENGLISH, SUBLANG_ENGLISH_US),
        error_buffer_, static_cast<DWORD>(sizeof(error_buffer_) - 1), nullptr);
    if(len == 0) {
        std::snprintf(error_buffer_, sizeof(error_buffer_),
                      "win32_error_%lu", error_code_);
        return error_buffer_;
    }
    std::size_t end = static_cast<std::size_t>(len);
    while(end > 0 &&
          (error_buffer_[end - 1] == '\r' || error_buffer_[end - 1] == '\n' ||
           error_buffer_[end - 1] == ' ')) {
        error_buffer_[--end] = '\0';
    }
    return error_buffer_;
}

} // namespace plcopen::tools::so101
