#include "feedback_link.h"
#include "mechanical_load.h"

#include <cstring>
#include <iostream>

int main(int argc, char **argv)
{
    bool load = false;
    bool feedback = false;
    bool trace = false;
    for (int i = 1; i < argc; ++i)
    {
        if (!load && !feedback && std::strcmp(argv[i], "--load") == 0)
            load = true;
        else if (!feedback && !load && std::strcmp(argv[i], "--feedback") == 0)
            feedback = true;
        else if (!trace && std::strcmp(argv[i], "--trace") == 0)
            trace = true;
        else
        {
            std::cerr << "Usage: plcopen_servo_compare [--load | --feedback] [--trace]\n";
            return 2;
        }
    }
    using namespace plcopen::tools::twin;
    bool ok = false;
    if (feedback)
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
