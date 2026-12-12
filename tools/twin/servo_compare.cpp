#include "servo_response.h"

#include <cstring>
#include <iostream>

int main(int argc, char **argv)
{
    if (argc > 2 || (argc == 2 && std::strcmp(argv[1], "--trace") != 0))
    {
        std::cerr << "Usage: plcopen_servo_compare [--trace]\n";
        return 2;
    }
    if (!plcopen::tools::twin::write_comparison(std::cout, argc == 2) || !std::cout.flush())
    {
        std::cerr << "Failed to generate or write the SIM-1 comparison\n";
        return 1;
    }
    return 0;
}
