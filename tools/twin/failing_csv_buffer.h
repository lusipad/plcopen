#pragma once

#include <sstream>

// Simulate a read error immediately after a valid CSV prefix without exceptions or files.
class FailingCsvBuffer : public std::stringbuf
{
public:
    using std::stringbuf::stringbuf;
    std::istream stream{this};

private:
    int_type underflow() override
    {
        const auto ch = std::stringbuf::underflow();
        if (traits_type::eq_int_type(ch, traits_type::eof()))
            stream.setstate(std::ios::badbit);
        return ch;
    }
};
