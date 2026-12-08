#pragma once

#include <array>

namespace chaos {

using FourCC = std::array<char, 4>;

consteval FourCC fourcc(const char (&s)[5]) { return {s[0], s[1], s[2], s[3]}; }

}  // namespace chaos
