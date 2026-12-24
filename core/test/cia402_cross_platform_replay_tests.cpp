#include "../demo/cia402_single_axis_runner.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>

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
        !rep_a.fault_reset_emitted || !rep_a.fault_recovered || !rep_a.direct_ipc_matched)
    {
        return fail("64-cycle lifecycle flags incomplete");
    }
    // SPEC-6: Verify Cycle 48 enters Fault (0x0208), Cycle 49 emits 0x0080 rising edge,
    // and Cycle 50 receives Switch On Disabled (0x0240) and completes reset.
    if (adapters::read_pdo_le_u16(rep_a.direct_traces[48].tx_bytes, 25U, 2U).value() != 0x0208U ||
        adapters::read_pdo_le_u16(rep_a.direct_traces[49].rx_bytes, 19U, 0U).value() !=
            adapters::Cia402CwFaultReset ||
        rep_a.direct_traces[49].outcome != adapters::Cia402StepOutcome::latched_fault ||
        rep_a.direct_traces[49].axis_status != axis::AxisStatus::errorstop ||
        adapters::read_pdo_le_u16(rep_a.direct_traces[50].tx_bytes, 25U, 2U).value() != 0x0240U ||
        rep_a.direct_traces[50].outcome != adapters::Cia402StepOutcome::reset_complete ||
        adapters::read_pdo_le_u16(rep_a.direct_traces[50].rx_bytes, 19U, 0U).value() !=
            adapters::Cia402CwDisableVoltage)
    {
        return fail("SPEC-6 Phase 5/6 genuine fault and 0x0080 rising-edge reset trace");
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

int check_cli_failure_diagnostics()
{
    const auto temp_path =
        std::filesystem::temp_directory_path() / "plcopen_kb122_diag_test_stderr.txt";
    std::error_code ec;
    std::filesystem::remove(temp_path, ec);

    demo::Cia402SingleAxisScenarioReport fake{};
    fake.failure_stage = "direct_ipc_mismatch";
    fake.direct_ipc_matched = false;
    fake.direct_ipc_compare.matched = false;
    fake.direct_ipc_compare.record_index = 17U;
    fake.direct_ipc_compare.field = adapters::Cia402TraceMismatchField::rx_pdo_bytes;
    fake.direct_ipc_compare.byte_offset = 3U;
    fake.pdo_digest = 0x1234ULL;

    const std::string path_str = temp_path.string();
    std::FILE *fp = std::fopen(path_str.c_str(), "wb");
    if (fp == nullptr)
    {
        return fail("open temp file for stderr diagnostic check");
    }
    demo::write_cia402_demo_failure(fake, demo::ExpectedCia402DemoPdoDigest, fp);
    std::fclose(fp);

    fp = std::fopen(path_str.c_str(), "rb");
    if (fp == nullptr)
    {
        std::filesystem::remove(temp_path, ec);
        return fail("reopen temp file for stderr diagnostic check");
    }
    char buf[512] = {};
    const std::size_t n = std::fread(buf, 1U, sizeof(buf) - 1U, fp);
    std::fclose(fp);
    std::filesystem::remove(temp_path, ec);

    const std::string text(buf, n);
    if (text.find("stage=direct_ipc_mismatch") == std::string::npos ||
        text.find("mismatch_cycle=17") == std::string::npos ||
        text.find("mismatch_byte=3") == std::string::npos)
    {
        return fail("SPEC-6 CLI stderr diagnostic missing stage or mismatch location");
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
    if (check_64_cycle_dual_topology_scenario() != 0 || check_cli_argument_rejection() != 0 ||
        check_cli_failure_diagnostics() != 0)
    {
        return 1;
    }
    return 0;
}
