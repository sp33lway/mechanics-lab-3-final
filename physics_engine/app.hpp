#pragma once
#include <filesystem>

namespace lab {
// проверяет физику, а при measure = true ещё и замеряет её скорость
int bench(const std::filesystem::path& csvPath, bool measure);
// открывает окно, а в режиме проверки рисует один кадр и выходит
int interactive(bool smokeTest);
// сохраняет кадры сцен в указанную папку
int capture(const std::filesystem::path& destination);
}
