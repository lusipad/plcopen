#pragma once

#include <cstddef>
#include <cstdint>

#include "read_only_probe.h"

namespace plcopen::tools::so101
{

class Win32Serial
{
public:
    Win32Serial() = default;
    ~Win32Serial();

    Win32Serial(const Win32Serial &) = delete;
    Win32Serial &operator=(const Win32Serial &) = delete;

    bool open_port(const char *path);
    bool discard_input();
    bool write_all(const std::uint8_t *bytes, std::size_t size);
    ReadResult read_byte(std::uint8_t &byte, int timeout_ms);

    const char *error_text() const;

private:
    void close_handle();

    void *handle_ = nullptr;
    unsigned long error_code_ = 0;
    unsigned long configured_read_timeout_ms_ = 0;
    std::uint8_t rx_buffer_[256] = {};
    std::size_t rx_pos_ = 0;
    std::size_t rx_size_ = 0;
    mutable char error_buffer_[160] = {};
};

} // namespace plcopen::tools::so101
