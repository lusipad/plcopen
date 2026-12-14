#include "cia402_single_axis_runner.h"

int main(int argc, char **argv)
{
    return plcopen::core::demo::run_cia402_single_axis_cli(
        argc, const_cast<const char *const *>(argv), stdout, stderr);
}
