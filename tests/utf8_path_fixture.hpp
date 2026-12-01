#pragma once

#include <atomic>
#include <chrono>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <string_view>

namespace sailroute::test {

class UnicodePathDirectory {
public:
    static constexpr std::string_view marker =
        "\xc3\xa9-\xe8\x88\xb9-\xf0\x9f\x9a\xa2";

    UnicodePathDirectory()
        : path_(std::filesystem::current_path() /
            std::filesystem::path{u8"sailroute-assets-\u00e9-\u8239-\U0001f6a2-"}) {
        static std::atomic<unsigned int> sequence{};
        path_ += std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
            "-" + std::to_string(sequence.fetch_add(1U));
        if (!std::filesystem::create_directory(path_)) {
            throw std::runtime_error("unable to create Unicode asset directory");
        }
    }

    ~UnicodePathDirectory() {
        std::error_code ignored;
        std::filesystem::remove(path_, ignored);
    }

    UnicodePathDirectory(const UnicodePathDirectory&) = delete;
    UnicodePathDirectory& operator=(const UnicodePathDirectory&) = delete;

    const std::filesystem::path& path() const noexcept { return path_; }

private:
    std::filesystem::path path_;
};

}  // namespace sailroute::test
