#pragma once
#include <filesystem>

namespace lab {
int bench(const std::filesystem::path& csvPath, bool measure);
int interactive(bool smokeTest);
int capture(const std::filesystem::path& destination);
}
