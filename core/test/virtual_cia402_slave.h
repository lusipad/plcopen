#pragma once

#include <array>
#include <cstdint>
#include <cstring>

#include "adapters/cia402.h"
#include "adapters/servo.h"

namespace plcopen::core::test
{

class VirtualCia402Slave
{
  public:
    using Pdo = std::array<std::uint8_t, 6>;

    // Test-side drive events (boot, fault and stop completion).
    adapters::Cia402Machine power;

    // RxPDO: 6040:00 controlword, 607A:00 target position (little endian).
    void receive(const Pdo &rx)
    {
        apply_controlword(rx[0]); // All FSA command bits are in the low byte.
        if (power.operational())
        {
            const std::uint32_t raw = std::uint32_t{rx[2]} | (std::uint32_t{rx[3]} << 8) |
                                      (std::uint32_t{rx[4]} << 16) | (std::uint32_t{rx[5]} << 24);
            std::int32_t counts;
            std::memcpy(&counts, &raw, sizeof(counts));
            adapters::ServoSetpoints target{};
            target.position = counts;
            drive_.write_setpoints(target);
        }
    }

    // TxPDO: 6041:00 statusword (FSA bits only), 6064:00 actual position.
    Pdo transmit()
    {
        const auto raw = static_cast<std::uint32_t>(actual_position());
        return {statusword(),
                0,
                static_cast<std::uint8_t>(raw),
                static_cast<std::uint8_t>(raw >> 8),
                static_cast<std::uint8_t>(raw >> 16),
                static_cast<std::uint8_t>(raw >> 24)};
    }

    std::int32_t actual_position()
    {
        adapters::ServoFeedback feedback{};
        drive_.read_feedback(feedback);
        return static_cast<std::int32_t>(feedback.position);
    }

  private:
    void apply_controlword(std::uint8_t control)
    {
        using Command = adapters::Cia402Command;
        using State = adapters::Cia402State;
        const bool reset = (control & 0x80U) != 0;
        if (reset)
        {
            if (!reset_high_)
                power.command(Command::fault_reset);
        }
        else if ((control & 0x02U) == 0)
        {
            power.command(Command::disable_voltage);
        }
        else if ((control & 0x04U) == 0)
        {
            power.command(Command::quick_stop);
        }
        else if ((control & 0x01U) == 0)
        {
            power.command(Command::shutdown);
        }
        else if ((control & 0x08U) == 0)
        {
            power.command(power.operational() ? Command::disable_operation : Command::switch_on);
        }
        else
        {
            // 0x0f from Ready to switch on requests transitions 3 and 4.
            if (power.state() == State::ready_to_switch_on)
                power.command(Command::switch_on);
            power.command(Command::enable_operation);
        }
        reset_high_ = reset;
    }

    std::uint8_t statusword() const
    {
        using State = adapters::Cia402State;
        switch (power.state())
        {
        case State::not_ready_to_switch_on:
            return 0x00;
        case State::switch_on_disabled:
            return 0x40;
        case State::ready_to_switch_on:
            return 0x21;
        case State::switched_on:
            return 0x23;
        case State::operation_enabled:
            return 0x27;
        case State::quick_stop_active:
            return 0x07;
        case State::fault_reaction_active:
            return 0x0f;
        case State::fault:
            return 0x08;
        }
        return 0;
    }

    adapters::ServoSim drive_;
    bool reset_high_ = false;
};

} // namespace plcopen::core::test
