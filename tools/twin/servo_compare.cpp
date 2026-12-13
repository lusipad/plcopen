#include "mechanical_load.h"

#include <cstring>
#include <iostream>

int main(int argc, char **argv)
{
    bool load = false;
    bool trace = false;
    for (int i = 1; i < argc; ++i)
    {
        if (!load && std::strcmp(argv[i], "--load") == 0)
            load = true;
        else if (!trace && std::strcmp(argv[i], "--trace") == 0)
            trace = true;
        else
        {
            std::cerr << "Usage: plcopen_servo_compare [--load] [--trace]\n";
            return 2;
        }
    }
    using namespace plcopen::tools::twin;
    const bool ok = load ? write_load_comparison(std::cout, trace) : write_comparison(std::cout, trace);
    if (!ok || !std::cout.flush())
    {
        std::cerr << "Failed to generate or write the servo comparison\n";
        return 1;
    }
    return 0;
}
