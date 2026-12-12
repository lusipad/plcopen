#pragma once

#include <cstddef>
#include <cstring>

namespace plcopen::tools::so101
{

inline bool format_win32_com_path(const char *input, char *output,
                                  std::size_t capacity)
{
    if(input == nullptr || output == nullptr || capacity == 0 ||
       input[0] == '\0') {
        return false;
    }

    if(std::strncmp(input, "\\\\.\\", 4) == 0) {
        const std::size_t len = std::strlen(input);
        if(len <= 4 || len + 1 > capacity) return false;
        std::memcpy(output, input, len + 1);
        return true;
    }

    const bool is_com =
        (input[0] == 'C' || input[0] == 'c') &&
        (input[1] == 'O' || input[1] == 'o') &&
        (input[2] == 'M' || input[2] == 'm');
    if(!is_com || input[3] == '\0') return false;

    std::size_t digits = 0;
    while(input[3 + digits] != '\0') {
        const char ch = input[3 + digits];
        if(ch < '0' || ch > '9') return false;
        ++digits;
    }

    const std::size_t needed = 7 + digits + 1; // "\\.\COM" + digits + '\0'
    if(needed > capacity) return false;

    std::memcpy(output, "\\\\.\\COM", 7);
    std::memcpy(output + 7, input + 3, digits);
    output[7 + digits] = '\0';
    return true;
}

} // namespace plcopen::tools::so101
