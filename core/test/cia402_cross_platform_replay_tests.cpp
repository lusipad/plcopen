#include "../demo/cia402_single_axis_runner.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace
{

using namespace plcopen::core;

int fail(const char *reason)
{
    std::printf("FAIL KB-122 %s\n", reason);
    return 1;
}

int check_64_cycle_dual_topology_scenario()
{
    static demo::Cia402SingleAxisScenarioReport rep_a{};
    static demo::Cia402SingleAxisScenarioReport rep_b{};
    if (!demo::run_cia402_single_axis_scenario(rep_a) ||
        !demo::run_cia402_single_axis_scenario(rep_b))
    {
        return fail("run_cia402_single_axis_scenario returned false");
    }
    if (!rep_a.dc_locked || !rep_a.timing_gate_passed ||
        std::llabs(rep_a.steady_dc_phase_error_ns) > 2000LL)
    {
        return fail("DC phase lock or timing gate did not converge");
    }
    if (!rep_a.static_admitted || !rep_a.initial_aligned || !rep_a.probe_verified ||
        rep_a.probe_abs_diff_mm > 1e-4 || !rep_a.glitch_held || !rep_a.wkc_fault_latched ||
        !rep_a.fault_recovered || !rep_a.direct_ipc_matched)
    {
        return fail("64-cycle lifecycle flags incomplete");
    }
    if (rep_a.pdo_digest != demo::ExpectedCia402DemoPdoDigest || rep_b.pdo_digest != rep_a.pdo_digest)
    {
        std::printf("INFO observed pdo_digest=0x%016llx expected=0x%016llx\n",
                    static_cast<unsigned long long>(rep_a.pdo_digest),
                    static_cast<unsigned long long>(demo::ExpectedCia402DemoPdoDigest));
        return fail("canonical 64-cycle PDO digest mismatch");
    }
    if (!adapters::compare_pdo_traces(rep_a.direct_traces.data(), rep_a.direct_traces.size(),
                                      rep_a.ipc_traces.data(), rep_a.ipc_traces.size())
             .matched ||
        !adapters::compare_pdo_traces(rep_a.direct_traces.data(), rep_a.direct_traces.size(),
                                      rep_b.direct_traces.data(), rep_b.direct_traces.size())
             .matched)
    {
        return fail("direct vs X5 IPC or repeat run PDO trace mismatch");
    }
    return 0;
}

int check_cli_argument_rejection()
{
    const char *bad_unknown[] = {"plcopen_core_cia402_single_axis_demo", "--unknown"};
    const char *bad_conflict[] = {"plcopen_core_cia402_single_axis_demo", "--dump-pdo-csv",
                                  "--dump-bench-csv"};
    const char *bad_dup[] = {"plcopen_core_cia402_single_axis_demo", "--check", "--check"};
    if (demo::run_cia402_single_axis_cli(2, bad_unknown, nullptr, nullptr) != 2 ||
        demo::run_cia402_single_axis_cli(3, bad_conflict, nullptr, nullptr) != 2 ||
        demo::run_cia402_single_axis_cli(3, bad_dup, nullptr, nullptr) != 2)
    {
        return fail("CLI did not reject invalid/conflicting arguments with exit code 2");
    }
    return 0;
}

} // namespace

int main()
{
    if (check_64_cycle_dual_topology_scenario() != 0 || check_cli_argument_rejection() != 0)
    {
        return 1;
    }
    return 0;
}
