#include "feedback_link.h"
#include "mechanical_load.h"
#include "parameter_identification.h"
#include "parameter_sweep.h"

#include <cstring>
#include <iostream>

int main(int argc, char **argv)
{
    bool load = false;
    bool feedback = false;
    bool sweep = false;
    bool identify = false;
    bool trace = false;
    for (int i = 1; i < argc; ++i)
    {
        const bool mode_set = load || feedback || sweep || identify;
        if (!mode_set && std::strcmp(argv[i], "--load") == 0)
            load = true;
        else if (!mode_set && std::strcmp(argv[i], "--feedback") == 0)
            feedback = true;
        else if (!mode_set && std::strcmp(argv[i], "--sweep") == 0)
            sweep = true;
        else if (!mode_set && std::strcmp(argv[i], "--identify") == 0)
            identify = true;
        else if (!trace && std::strcmp(argv[i], "--trace") == 0)
            trace = true;
        else
        {
            std::cerr << "Usage: plcopen_servo_compare [--load | --feedback | --sweep | --identify] [--trace]\n";
            return 2;
        }
    }
    using namespace plcopen::tools::twin;
    bool ok = false;
    if (identify)
        ok = write_identification_comparison(std::cout, trace);
    else if (sweep)
        ok = write_sweep_comparison(std::cout, trace);
    else if (feedback)
        ok = write_feedback_comparison(std::cout, trace);
    else if (load)
        ok = write_load_comparison(std::cout, trace);
    else
        ok = write_comparison(std::cout, trace);
    if (!ok || !std::cout.flush())
    {
        std::cerr << "Failed to generate or write the servo comparison\n";
        return 1;
    }
    return 0;
}
