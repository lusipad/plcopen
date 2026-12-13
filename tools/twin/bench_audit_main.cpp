#include "bench_audit.h"

#include <iostream>

int main(int argc, char **argv)
{
    return plcopen::tools::twin::run_bench_audit_cli(argc, argv, std::cout, std::cerr);
}
