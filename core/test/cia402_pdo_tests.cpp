#include "virtual_cia402_slave.h"

#include <cstdio>
#include <limits>

namespace
{

using plcopen::core::test::VirtualCia402Slave;
using Pdo = VirtualCia402Slave::Pdo;

// Compare the complete TxPDO against literal wire bytes, independently of the codec.
bool expect_tx(VirtualCia402Slave &slave, const char *step, const Pdo &expected)
{
    const Pdo actual = slave.transmit();
    if (actual == expected)
        return true;
    for (std::size_t i = 0; i < actual.size(); ++i)
    {
        if (actual[i] != expected[i])
        {
            std::printf("FAIL %s: TxPDO[%zu] expected %02x, got %02x\n", step, i,
                        static_cast<unsigned>(expected[i]), static_cast<unsigned>(actual[i]));
            break;
        }
    }
    return false;
}

bool check_power_ladder()
{
    VirtualCia402Slave slave;
    // Disabled and fault states receive a different target so an unintended write is observable.
    auto step =
        [&](const char *name, std::uint8_t control, std::uint8_t status, std::uint8_t actual)
    {
        const std::uint8_t target = status == 0x27 ? 42 : 99;
        slave.receive({control, 0, target, 0, 0, 0});
        return expect_tx(slave, name, {status, 0, actual, 0, 0, 0});
    };
    if (!step("boot", 0x06, 0x00, 0))
        return false;
    slave.power.initialize();
    if (!step("enable before shutdown", 0x0f, 0x40, 0) || !step("shutdown", 0x06, 0x21, 0) ||
        !step("switch on", 0x07, 0x23, 0) || !step("enable operation", 0x0f, 0x27, 42) ||
        !step("disable operation", 0x07, 0x23, 42) || !step("disable voltage", 0x0d, 0x40, 42) ||
        !step("shutdown with don't-care bits", 0x7e, 0x21, 42) ||
        !step("combined switch on and enable", 0x0f, 0x27, 42) ||
        !step("quick stop", 0x0b, 0x07, 42) || !step("resume from quick stop", 0x0f, 0x27, 42) ||
        !step("quick stop again", 0x02, 0x07, 42))
        return false;
    slave.power.quick_stop_complete();
    if (!expect_tx(slave, "quick stop complete", {0x40, 0, 42, 0, 0, 0}))
        return false;

    slave.power.fault_event();
    if (!step("early reset during fault reaction", 0x80, 0x0f, 42))
        return false;
    slave.power.fault_reaction_complete();
    return step("held reset in fault", 0x80, 0x08, 42) && step("release reset", 0x00, 0x08, 42) &&
           step("rising reset", 0x8f, 0x40, 42) && step("shutdown after reset", 0x06, 0x21, 42) &&
           step("re-enable after reset", 0x0f, 0x27, 42);
}

bool check_position_images()
{
    VirtualCia402Slave slave;
    slave.power.initialize();
    slave.receive({0x06, 0, 0, 0, 0, 0});
    slave.receive({0x07, 0, 0, 0, 0, 0});
    struct Example
    {
        Pdo rx;
        std::int32_t counts;
        Pdo tx;
    };
    const Example examples[] = {
        {{0x0f, 0x40, 0x78, 0x56, 0x34, 0x12}, 305419896, {0x27, 0, 0x78, 0x56, 0x34, 0x12}},
        {{0x0f, 0, 0xfe, 0xdc, 0xba, 0x98}, -1732584194, {0x27, 0, 0xfe, 0xdc, 0xba, 0x98}},
        {{0x0f, 0, 0, 0, 0, 0x80},
         std::numeric_limits<std::int32_t>::min(),
         {0x27, 0, 0, 0, 0, 0x80}},
        {{0x0f, 0, 0xff, 0xff, 0xff, 0x7f},
         std::numeric_limits<std::int32_t>::max(),
         {0x27, 0, 0xff, 0xff, 0xff, 0x7f}},
    };
    for (const auto &example : examples)
    {
        slave.receive(example.rx);
        if (slave.actual_position() != example.counts)
        {
            std::printf("FAIL RxPDO target position: expected %lld, got %lld\n",
                        static_cast<long long>(example.counts),
                        static_cast<long long>(slave.actual_position()));
            return false;
        }
        if (!expect_tx(slave, "TxPDO signed actual position", example.tx))
            return false;
    }
    slave.receive({0x02, 0, 0, 0, 0, 0});
    return expect_tx(slave, "quick stop holds last position", {0x07, 0, 0xff, 0xff, 0xff, 0x7f});
}

} // namespace

int main() { return check_power_ladder() && check_position_images() ? 0 : 1; }
