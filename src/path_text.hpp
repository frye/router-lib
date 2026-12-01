#pragma once

#include <filesystem>
#include <string>

namespace sailroute::detail {

inline std::string utf8_path(const std::filesystem::path& path) {
    const auto bytes = path.u8string();
    return {reinterpret_cast<const char*>(bytes.data()), bytes.size()};
}

}  // namespace sailroute::detail
