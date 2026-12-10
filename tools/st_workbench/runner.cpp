// Local ST workbench host. A complete ST scan advances the virtual XYZ axes once.
#include "axis/group.h"
#include "rt/error_text.h"
#include "st/st.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <ostream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#include <sstream>
#else
#include <filesystem>
#include <fstream>
#include <iostream>
#endif

namespace
{
using namespace plcopen::core;
constexpr int ScanBudget = 100000;
constexpr std::size_t SourceLimit = 65536;
constexpr std::size_t CommandLimit = 127;
using Point = std::array<double, 3>;

void write_json_string(std::ostream &output, std::string_view text)
{
    output << '"';
    for(std::size_t i = 0; i < text.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(text[i]);
        if(c >= 128) {
            // A diagnostic from the lexer can quote a single offending UTF-8 byte.
            std::size_t bytes = 0;
            const auto scalar = st::language_detail::decode_utf8(text, i, bytes);
            const bool valid = (bytes == 2 && scalar >= 0x80) ||
                               (bytes == 3 && scalar >= 0x800 && !(scalar >= 0xd800 && scalar <= 0xdfff)) ||
                               (bytes == 4 && scalar >= 0x10000 && scalar <= 0x10ffff);
            if(valid) output << text.substr(i, bytes);
            else output << "\\ufffd";
            i += bytes - 1;
            continue;
        }
        if(c == '"' || c == '\\') output << '\\';
        if(c < 32) {
            constexpr char hex[] = "0123456789abcdef";
            output << "\\u00" << hex[c >> 4] << hex[c & 15];
        } else {
            output << static_cast<char>(c);
        }
    }
    output << '"';
}

void diagnostic(std::ostream &output, int line, int column, std::string_view message)
{
    output << "{\"line\":" << line << ",\"column\":" << column << ",\"message\":";
    write_json_string(output, message);
    output << '}';
}

void error(std::ostream &output, std::string_view message)
{
    output << "{\"ok\":false,\"diagnostics\":[";
    diagnostic(output, 0, 0, message);
    output << "]}" << std::endl;
}

// resume() replays a paused probe before executing its statement. Skip it
// exactly once so a breakpoint inside a loop still fires on the next visit.
class SourceProbe final : public st::RuntimeDebugHooks
{
public:
    int breakpoint = 0;
    std::uint32_t breakpoint_column = 0;
    bool stepping = false;
    bool skip_first = false;
    const st::SourceMapEntry *current = nullptr;

    bool on_probe(std::size_t, const st::SourceMapEntry &entry, std::uint32_t) noexcept override
    {
        current = &entry;
        if(skip_first) {
            skip_first = false;
            return false;
        }
        return stepping || (breakpoint > 0 && entry.line == static_cast<unsigned>(breakpoint) &&
                            entry.column == breakpoint_column);
    }
    void on_task_boundary(const void *, std::size_t, bool) noexcept override {}
    void on_debug_event(const void *, std::size_t, st::DebugEventKind, std::uint32_t,
                        const st::SourceMapEntry *, const st::InstructionId *) noexcept override {}
    void on_scheduler_boundary() noexcept override {}
    void on_runtime_detach() noexcept override {}
};

void number(std::ostream &output, double value)
{
    if(std::isfinite(value)) output << value;
    else write_json_string(output, std::isnan(value) ? "NaN" : (value > 0 ? "Infinity" : "-Infinity"));
}

void point_values(std::ostream &output, const Point &point)
{
    number(output, point[0]);
    output << ',';
    number(output, point[1]);
    output << ',';
    number(output, point[2]);
}

// Physical fixture state, driven only by the VM's committed output image.
// These masks are the first-byte wiring of the virtual gantry cell.
constexpr unsigned char StartInput = 1U << 0;
constexpr unsigned char StopInput = 1U << 1;
constexpr unsigned char OpenedInput = 1U << 4;
constexpr unsigned char ResetInput = 1U << 5;
constexpr unsigned char ContourOutput = 1U << 1;
constexpr int ClampCycles = 60;

constexpr unsigned char io_bit(unsigned bit)
{
    return static_cast<unsigned char>(1U << bit);
}

struct CellLayout
{
    unsigned part_bit = 2;
    unsigned closed_bit = 3;
    unsigned opened_bit = 4;
    unsigned clamp_bit = 0;
    bool senses_part = true;
    bool senses_closed = true;
    bool senses_opened = true;
};

struct MachineSetup
{
    std::array<int, 3> axis_max{};
    int workpiece_width;
    int workpiece_depth;
    int left_jaw_x;
    int right_jaw_x;
    int fixture_y;
    int part_x = 57;
    int part_y = 37;
    CellLayout layout{};
};

template<std::size_t Count>
std::optional<MachineSetup> parse_setup(std::string_view text)
{
    static_assert(Count == 8 || Count == 20);
    std::array<int, Count> values{};
    for(std::size_t index = 0; index < values.size(); ++index) {
        const auto space = text.find(' ');
        const auto word = text.substr(0, space);
        if((space == text.npos) != (index + 1 == values.size()) ||
           word.empty() || word.size() > 3)
            return std::nullopt;
        const auto *end = word.data() + word.size();
        const auto parsed = std::from_chars(word.data(), end, values[index]);
        if(parsed.ec != std::errc{} || parsed.ptr != end ||
           values[index] < (index < 5 ? 1 : 0) || values[index] > 300)
            return std::nullopt;
        if(space != text.npos) text.remove_prefix(space + 1);
    }
    const int left = values[5], right = values[6], fixture_y = values[7];
    MachineSetup setup{{values[0], values[1], values[2]}, values[3], values[4], left, right, fixture_y};
    if constexpr(Count == 8) {
        if(left >= 57 || right <= 57) return std::nullopt;
    } else {
        const auto sensor_bit = [](int bit) {
            return bit == 2 || bit == 3 || bit == 4 || bit == 6 || bit == 7;
        };
        const int part_bit = values[16], closed_bit = values[17], opened_bit = values[18], clamp_bit = values[19];
        if(left >= right || !sensor_bit(part_bit) || !sensor_bit(closed_bit) ||
           !sensor_bit(opened_bit) || part_bit == closed_bit || part_bit == opened_bit ||
           closed_bit == opened_bit || (clamp_bit != 0 && clamp_bit != 6 && clamp_bit != 7))
            return std::nullopt;
        setup.part_x = values[8];
        setup.part_y = values[9];
        setup.layout = {
            static_cast<unsigned>(part_bit), static_cast<unsigned>(closed_bit),
            static_cast<unsigned>(opened_bit), static_cast<unsigned>(clamp_bit),
            2 * std::abs(values[10] - setup.part_x) <= setup.workpiece_width &&
                2 * std::abs(values[11] - setup.part_y) <= setup.workpiece_depth,
            values[12] >= left - 8 && values[12] <= left + 2 && std::abs(values[13] - fixture_y) <= 8,
            values[14] >= right - 2 && values[14] <= right + 8 && std::abs(values[15] - fixture_y) <= 8,
        };
    }
    return setup;
}

std::optional<int> clamp_contact_cycles(const MachineSetup &setup)
{
    // Each jaw moves 7 units and covers Y +/- 6.
    // Twice the distances preserve half-unit contacts and the exact scan ceiling.
    const int left_gap = 2 * (setup.part_x - setup.left_jaw_x) - setup.workpiece_width;
    const int right_gap = 2 * (setup.right_jaw_x - setup.part_x) - setup.workpiece_width;
    if(left_gap < 0 || left_gap > 14 || right_gap < 0 || right_gap > 14 ||
       2 * std::abs(setup.fixture_y - setup.part_y) >= setup.workpiece_depth + 12)
        return std::nullopt;
    return std::max(1, (std::max(left_gap, right_gap) * ClampCycles + 13) / 14);
}

struct CellIo
{
    unsigned char inputs = OpenedInput;
    unsigned char outputs = 0;
    int travel = 0;

    double clamp() const { return static_cast<double>(travel) / ClampCycles; }
};

struct Sample
{
    Point position;
    CellIo io;
    bool part_present;
};

class Session
{
public:
    Session(const st::Program &program, std::ostream &output)
        : program_(program), output_(output), storage_((program.required_bytes() + 7) / 8)
    {}

    bool open(std::string_view source)
    {
        auto *buffer = reinterpret_cast<unsigned char *>(storage_.data());
        const auto buffer_size = storage_.size() * sizeof(storage_[0]);
        rt::ErrorCode loaded;
        if(mapped_io()) {
            loaded = image_.load(program_, image_storage_.data(), image_storage_.size());
            if(loaded == rt::ErrorCode::ok)
                loaded = vm_.load(program_, buffer, buffer_size, 1000000, &image_);
            if(loaded == rt::ErrorCode::ok) loaded = read_outputs();
        } else {
            loaded = vm_.load(program_, buffer, buffer_size, 1000000);
        }
        if(loaded != rt::ErrorCode::ok) {
            error(output_, rt::to_string(loaded));
            return false;
        }
        for(auto &axis : axes_) {
            axis.set_power(true);
            group_.add_axis(axis);
        }
        group_.enable();
        for(const auto &var : program_.vars) {
            const auto *desc = program_.types.get(var.type_id);
            if(!desc || desc->kind != st::TypeKind::ref) continue;
            auto result = st::BindingError::unknown;
            if(var.type_id == st::binding_type::group_ref && var.lower == "g")
                result = vm_.bind_group(var.name.c_str(), &group_);
            if(var.type_id == st::binding_type::axis_ref) {
                constexpr const char *names[] = {"axisx", "axisy", "axisz"};
                for(std::size_t i = 0; i < axes_.size(); ++i) {
                    if(var.lower == names[i]) result = vm_.bind_axis(var.name.c_str(), &axes_[i]);
                }
            }
            if(result != st::BindingError::ok) {
                error(output_, "No simulated binding for " + var.name + " (available: G, AxisX, AxisY, AxisZ)");
                return false;
            }
        }
        // Resolve source-level PROGRAM declarations once. The compiled vars
        // array also contains storage introduced when inlining FUNCTION/FBs.
        for(const auto &segment : st::language_detail::segment_pous(source)) {
            if(segment.symbol_class != st::language_detail::SymbolClass::program) continue;
            const auto pou = st::language_detail::parse_pou(segment.content, segment.base, segment.end);
            for(const auto &symbol : pou.symbols) {
                const int index = vm_.find(symbol.name.c_str());
                if(index < 0) continue;
                const auto type_id = program_.vars[index].type_id;
                const auto *desc = program_.types.get(type_id);
                if(type_id <= st::builtin::last ||
                   (desc && (desc->kind == st::TypeKind::enum_ || desc->kind == st::TypeKind::subrange)))
                    watched_.push_back(static_cast<std::size_t>(index));
            }
        }
        vm_.set_debug_hooks(&probe_, 0);
        report({});
        return true;
    }

    void configure_machine(std::string_view text, bool modelled)
    {
        if(tick_ != 0 || vm_.running() || fault_ != st::ScanError::ok ||
           part_present_ || pulse_ || fixture_fault_ != "none") {
            error(output_, "Configure the machine after compilation and before loading or scanning");
            return;
        }
        const auto setup = modelled ? parse_setup<20>(text) : parse_setup<8>(text);
        if(!setup) {
            error(output_, modelled ? "Invalid layout geometry or I/O addresses" :
                                      "Expected setup X Y Z W D L R FY within the machine configuration ranges");
            return;
        }
        if(modelled && !validate_layout_bindings(setup->layout)) return;
        axis::GroupSWLimits limits{};
        limits.count = setup->axis_max.size();
        for(std::size_t i = 0; i < limits.count; ++i)
            limits.value[i] = {0.0, static_cast<double>(setup->axis_max[i]), true, true};
        const auto written = group_.write_group_sw_limits(limits);
        if(written != rt::ErrorCode::ok) {
            error(output_, rt::to_string(written));
            return;
        }
        fixture_contact_cycles_ = clamp_contact_cycles(*setup);
        layout_ = setup->layout;
        modelled_ = modelled;
        io_.inputs = layout_.senses_opened ? io_bit(layout_.opened_bit) : 0;
        machine_configured_ = true;
        report({});
    }

    void operate_fixture(std::string_view action)
    {
        if(!mapped_io()) {
            error(output_, "This program does not map virtual cell I/O");
            return;
        }
        if(action == "load") {
            part_present_ = true;
        } else if(action == "unload") {
            if(io_.travel != 0 || (io_.outputs & (io_bit(layout_.clamp_bit) | ContourOutput))) {
                error(output_, "Wait until the fixture has opened before removing the workpiece");
                return;
            }
            part_present_ = false;
        } else if(action == "stop") {
            pulse_ = StopInput;
        } else if(action == "reset") {
            if(pulse_ != StopInput) pulse_ = ResetInput;
        } else if(action == "start") {
            if(pulse_ == 0) pulse_ = StartInput;
        } else if(action == "clear") {
            fixture_fault_ = "none";
        } else if(action == "jam" || action == "drop") {
            if(fixture_fault_ != "none" && fixture_fault_ != action) {
                error(output_, "Clear the existing fixture fault before injecting another");
                return;
            }
            const bool closed = fixture_closed();
            if(action == "jam" && closed) {
                error(output_, "Inject a jam before the fixture is fully closed");
                return;
            }
            if(action == "drop" && !closed) {
                error(output_, "Wait until the fixture is fully closed to drop its feedback");
                return;
            }
            fixture_fault_ = action == "jam" ? "jam" : "drop";
        } else {
            error(output_, "Expected io load, unload, start, stop, reset, jam, drop or clear");
            return;
        }
        report({});
    }

    void breakpoint(int line)
    {
        if(line) {
            std::uint32_t column = UINT32_MAX;
            for(const auto &entry : program_.source_map.entries)
                if(entry.line == static_cast<unsigned>(line)) column = std::min(column, entry.column);
            if(column == UINT32_MAX) {
                error(output_, "No executable statement at this line");
                return;
            }
            probe_.breakpoint_column = column;
        }
        probe_.breakpoint = line;
        report({});
    }

    void advance(int count, bool step)
    {
        std::vector<Sample> samples;
        probe_.stepping = step;
        probe_.skip_first = vm_.running() || step;
        for(int n = 0; n < count && fault_ == st::ScanError::ok; ++n) {
            if(!vm_.running()) {
                if(mapped_io() && begin_inputs() != rt::ErrorCode::ok) {
                    fault_ = st::ScanError::invalid_argument;
                    break;
                }
                fault_ = vm_.begin(ScanBudget);
            }
            std::int64_t executed = 0;
            if(fault_ == st::ScanError::ok)
                fault_ = vm_.resume(std::numeric_limits<std::int64_t>::max(), executed);
            if(fault_ == st::ScanError::paused) {
                fault_ = st::ScanError::ok;
                break;
            }
            if(fault_ != st::ScanError::ok) break;
            if(mapped_io()) {
                if(read_outputs() != rt::ErrorCode::ok) {
                    fault_ = st::ScanError::invalid_argument;
                    break;
                }
                if(io_.outputs & io_bit(layout_.clamp_bit)) {
                    const int contact = workpiece_contact().value_or(ClampCycles);
                    const int travel_limit = fixture_fault_ == "jam" ?
                                                 std::min(ClampCycles / 2, contact - 1) :
                                                 contact;
                    if(io_.travel < travel_limit) ++io_.travel;
                } else {
                    io_.travel = std::max(0, io_.travel - 1);
                }
            }
            group_.cycle();
            for(std::size_t i = 0; i < axes_.size(); ++i) {
                axes_[i].cycle();
                position_[i] = axes_[i].snapshot().command_position;
            }
            ++tick_;
            samples.push_back({position_, io_, part_present_});
        }
        report(samples);
    }

private:
    bool mapped_io() const { return !program_.process_image.variables.empty(); }

    bool validate_layout_bindings(const CellLayout &layout) const
    {
        const auto check = [&](st::ProcessArea area, unsigned bit, std::string_view device) {
            for(const auto &slot : program_.process_image.variables) {
                if(slot.area == area && slot.byte_offset == 0 && slot.bit_address &&
                   slot.bit == bit && slot.type_id == st::builtin::bool_) return true;
            }
            const char *prefix = area == st::ProcessArea::input ? "%IX0." : "%QX0.";
            error(output_, std::string(device) + " requires an ST BOOL AT " + prefix + std::to_string(bit));
            return false;
        };
        return check(st::ProcessArea::input, layout.part_bit, "Workpiece sensor") &&
               check(st::ProcessArea::input, layout.closed_bit, "Clamped sensor") &&
               check(st::ProcessArea::input, layout.opened_bit, "Released sensor") &&
               check(st::ProcessArea::output, layout.clamp_bit, "Fixture");
    }

    std::optional<int> workpiece_contact() const
    {
        if(machine_configured_ && !part_present_) return std::nullopt;
        return fixture_contact_cycles_;
    }

    bool fixture_closed() const
    {
        return io_.travel == workpiece_contact().value_or(-1);
    }

    rt::ErrorCode begin_inputs()
    {
        // A paused bytecode scan keeps its latched input; subsequently queued
        // commands belong to the next scan.
        io_.inputs = std::exchange(pulse_, 0);
        if(part_present_ && layout_.senses_part) io_.inputs |= io_bit(layout_.part_bit);
        if(layout_.senses_closed && fixture_closed() && fixture_fault_ != "drop")
            io_.inputs |= io_bit(layout_.closed_bit);
        if(io_.travel == 0 && layout_.senses_opened) io_.inputs |= io_bit(layout_.opened_bit);
        return image_.submit_input(&io_.inputs, program_.process_image.input_bytes, tick_ + 1);
    }

    rt::ErrorCode read_outputs()
    {
        std::size_t written = 0;
        std::uint64_t version = 0;
        return image_.output_snapshot(&io_.outputs, program_.process_image.output_bytes,
                                      written, version);
    }

    void write_watch() const
    {
        bool first = true;
        for(const std::size_t i : watched_) {
            const auto &var = program_.vars[i];
            if(!first) output_ << ',';
            first = false;
            write_json_string(output_, var.name);
            output_ << ':';
            if(var.type == st::Type::bool_) output_ << (vm_.value_bool(i) ? "true" : "false");
            else if(st::is_real_family(var.type)) number(output_, vm_.value_f64(i));
            else if(st::is_unsigned_int(var.type) || st::is_bitstring(var.type))
                output_ << static_cast<std::uint64_t>(vm_.value_i64(i));
            else output_ << vm_.value_i64(i);
        }
    }

    void report(const std::vector<Sample> &samples) const
    {
        const bool fault = fault_ != st::ScanError::ok;
        const auto *location = fault || vm_.running() ? probe_.current : nullptr;
        output_ << "{\"ok\":" << (fault ? "false" : "true") << ",\"state\":\""
                  << (fault ? "fault" : (vm_.running() ? "paused" : "ready"))
                  << "\",\"line\":" << (location ? location->line : 0)
                  << ",\"tick\":" << tick_ << ",\"xyz\":[";
        point_values(output_, position_);
        output_ << "],\"watch\":{";
        write_watch();
        output_ << "},\"samples\":[";
        for(std::size_t i = 0; i < samples.size(); ++i) {
            if(i) output_ << ',';
            output_ << '[' << tick_ - samples.size() + i + 1 << ',';
            point_values(output_, samples[i].position);
            output_ << ']';
        }
        output_ << ']';
        if(mapped_io()) {
            output_ << ",\"io\":{\"inputs\":" << static_cast<unsigned>(io_.inputs)
                      << ",\"outputs\":" << static_cast<unsigned>(io_.outputs)
                      << ",\"clamp\":" << io_.clamp()
                      << ",\"partPresent\":" << (part_present_ ? "true" : "false")
                      << ",\"canClamp\":" << (fixture_contact_cycles_ && layout_.senses_closed ? "true" : "false")
                      << ",\"fault\":";
            write_json_string(output_, fixture_fault_);
            output_ << "},\"ioSamples\":[";
            for(std::size_t i = 0; i < samples.size(); ++i) {
                if(i) output_ << ',';
                const auto &io = samples[i].io;
                output_ << '[' << tick_ - samples.size() + i + 1
                          << ',' << static_cast<unsigned>(io.inputs)
                          << ',' << static_cast<unsigned>(io.outputs)
                          << ',' << io.clamp();
                if(modelled_) output_ << ',' << (samples[i].part_present ? "true" : "false");
                output_ << ']';
            }
            output_ << ']';
        }
        output_ << ",\"diagnostics\":[";
        if(fault) diagnostic(output_, location ? location->line : 0,
                             location ? location->column : 0, st::to_string(fault_));
        output_ << "]}" << std::endl;
    }

    const st::Program &program_;
    std::ostream &output_;
    std::vector<std::uint64_t> storage_;
    std::vector<std::size_t> watched_;
    std::array<axis::AxisModel, 3> axes_;
    axis::AxisGroup group_;
    SourceProbe probe_;
    std::array<unsigned char, 2> image_storage_{};
    st::ProcessImage image_;
    CellIo io_;
    CellLayout layout_;
    std::optional<int> fixture_contact_cycles_ = ClampCycles;
    std::string_view fixture_fault_ = "none";
    unsigned char pulse_ = 0;
    bool part_present_ = false;
    bool machine_configured_ = false;
    bool modelled_ = false;
    st::Instance vm_;
    std::uint64_t tick_ = 0;
    Point position_{};
    st::ScanError fault_ = st::ScanError::ok;
};

class Workbench
{
public:
    explicit Workbench(std::ostream &output) : output_(output)
    {
        output_.precision(std::numeric_limits<double>::max_digits10);
    }

    bool compile(const char *data, std::size_t size)
    {
        close();
        if(size > SourceLimit) {
            error(output_, "Cannot read ST source (limit: 65536 bytes)");
            return false;
        }
        std::string_view source(data, size);
        if(source.substr(0, 3) == "\xef\xbb\xbf") source.remove_prefix(3);
        st::CompileOptions options;
        options.source_name = "workbench.st";
        options.debug_mode = st::DebugMode::enabled;
        auto result = st::compile(source, options);
        if(!result.ok) {
            output_ << "{\"ok\":false,\"diagnostics\":[";
            bool first = true;
            for(const auto &d : result.diagnostics) {
                if(!first) output_ << ',';
                first = false;
                diagnostic(output_, d.line, d.column,
                           d.message.empty() ? st::to_string(d.code) : d.message);
            }
            output_ << "]}" << std::endl;
            return false;
        }
        if(result.program.programs.size() > 1 || !result.program.configurations.empty()) {
            error(output_, "This simulator runs one PROGRAM with virtual axes");
            return false;
        }
        const auto &layout = result.program.process_image;
        if(layout.input_bytes > 1 || layout.output_bytes > 1 || layout.memory_bytes != 0) {
            error(output_, "Virtual cell I/O supports only %I and %Q byte 0");
            return false;
        }
        // Session keeps the compiled program and its debug source map alive.
        // Keep the group and its fixed-capacity planning buffers off the stack.
        program_ = std::move(result.program);
        session_ = std::make_unique<Session>(program_, output_);
        if(session_->open(source)) return true;
        close();
        return false;
    }

    bool command(const char *data, std::size_t size)
    {
        if(size > CommandLimit) {
            error(output_, "Command is too long");
            return true;
        }
        const std::string_view text(data, size);
        if(text == "quit") {
            close();
            output_ << "{\"ok\":true,\"state\":\"closed\"}" << std::endl;
            return false;
        }
        if(!session_) {
            error(output_, "Compile an ST program before sending commands");
            return true;
        }
        if(text == "step") {
            session_->advance(1, true);
            return true;
        }
        if(text.substr(0, 3) == "io ") {
            session_->operate_fixture(text.substr(3));
            return true;
        }
        if(text.substr(0, 6) == "setup ") {
            session_->configure_machine(text.substr(6), false);
            return true;
        }
        if(text.substr(0, 7) == "layout ") {
            session_->configure_machine(text.substr(7), true);
            return true;
        }
        const auto space = text.find(' ');
        if(space != text.npos) {
            int n = -1;
            const char *end = text.data() + text.size();
            const auto parsed = std::from_chars(text.data() + space + 1, end, n);
            if(parsed.ec == std::errc{} && parsed.ptr == end && n >= 0) {
                if(text.substr(0, space) == "break") {
                    session_->breakpoint(n);
                    return true;
                }
                if(text.substr(0, space) == "scan" && n >= 1 && n <= 64) {
                    session_->advance(n, false);
                    return true;
                }
            }
        }
        error(output_, "Expected step, scan 1..64, break LINE, io ACTION, setup/layout PARAMETERS, or quit");
        return true;
    }

private:
    void close()
    {
        session_.reset();
        program_ = {};
    }

    std::ostream &output_;
    st::Program program_;
    std::unique_ptr<Session> session_;
};

#ifdef __EMSCRIPTEN__
std::array<char, SourceLimit> wasm_buffer;
std::ostringstream wasm_output;
Workbench wasm_workbench(wasm_output);
std::string wasm_reply;

void clear_wasm_output()
{
    wasm_output.str({});
    wasm_output.clear();
}

const char *wasm_result()
{
    wasm_reply = wasm_output.str();
    return wasm_reply.c_str();
}
#else
int run(const std::filesystem::path &file)
{
    std::ifstream input(file, std::ios::binary | std::ios::ate);
    const auto size = input.tellg();
    if(size < 0 || size > static_cast<std::streamoff>(SourceLimit)) {
        error(std::cout, "Cannot read ST source (limit: 65536 bytes)");
        return 1;
    }
    std::string source(static_cast<std::size_t>(size), '\0');
    input.seekg(0);
    if(!input.read(source.data(), static_cast<std::streamsize>(size))) {
        error(std::cout, "Cannot read ST source");
        return 1;
    }
    Workbench workbench(std::cout);
    if(!workbench.compile(source.data(), source.size())) return 1;
    char buffer[CommandLimit + 1];
    while(std::cin.getline(buffer, sizeof(buffer))) {
        const std::string_view command(buffer);
        if(!workbench.command(command.data(), command.size())) return 0;
    }
    if(!std::cin.eof()) {
        error(std::cout, "Command is too long");
        return 1;
    }
    return 0;
}
#endif
} // namespace

#ifdef __EMSCRIPTEN__
extern "C"
{
// JavaScript fills the fixed buffer with UTF-8 and passes its byte count.
// The returned NUL-terminated JSON remains valid until the next call.
EMSCRIPTEN_KEEPALIVE char *plcopen_demo_buffer()
{
    return wasm_buffer.data();
}

EMSCRIPTEN_KEEPALIVE const char *plcopen_demo_compile(std::size_t size)
{
    clear_wasm_output();
    wasm_workbench.compile(wasm_buffer.data(), size);
    return wasm_result();
}

EMSCRIPTEN_KEEPALIVE const char *plcopen_demo_command(std::size_t size)
{
    clear_wasm_output();
    wasm_workbench.command(wasm_buffer.data(), size);
    return wasm_result();
}
}
#else
#ifdef _WIN32
int wmain(int argc, wchar_t **argv)
#else
int main(int argc, char **argv)
#endif
{
    if(argc == 2) return run(argv[1]);
    error(std::cout, "Usage: plcopen_st_workbench_runner PROGRAM.st");
    return 1;
}
#endif
