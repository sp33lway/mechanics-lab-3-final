#include "app.hpp"
#include "physics.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace lab {
namespace {
using Clock = std::chrono::steady_clock;
// сравниваем режимы за одинаковое время, 600 кадров составляют 10 секунд физики
constexpr double dt = 1.0 / 60;
constexpr int steps = 600;
constexpr int repetitions = 7;

// одна строка задаёт режим, частоту и число шагов за сравниваемый кадр
struct Config {
    const char* name;
    Mode mode;
    int substeps = 1;
    double stepTime = dt;
};

constexpr Config configs[]{
    Config{"DCD60", Mode::discrete},
    Config{"DCD240", Mode::discrete, 4, dt / 4},
    Config{"CCD60", Mode::ccd},
    Config{"MULTI", Mode::multiRate, 4}
};

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

StepStats frame(World& world, const Config& config) {
    StepStats total;
    // каждый режим моделирует один и тот же интервал 1/60 секунды
    const int fullSteps = config.mode == Mode::multiRate ? 1 : config.substeps;
    for (int i = 0; i < fullSteps; ++i) {
        // при 240 гц делаем четыре полных шага, в multi-rate подшаги идут внутри одного вызова
        const auto next = world.step(config.stepTime, config.mode, config.substeps);
        total.contacts += next.contacts;
        total.fastStaticContacts += next.fastStaticContacts;
        total.fastSlowContacts += next.fastSlowContacts;
        total.fastSteps += next.fastSteps;
        total.eventLimitHits += next.eventLimitHits;
    }
    return total;
}

double elapsedMs(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

double median(std::vector<double> samples) {
    std::sort(samples.begin(), samples.end());
    // берём средний по порядку замер, чтобы редкий скачок времени меньше влиял
    return samples[samples.size() / 2];
}

struct ArenaRun {
    std::uint64_t trajectory = 14695981039346656037ull;
    int fastStatic = 0, fastSlow = 0, eventLimits = 0, fastSteps = 0;
    double msPerFrame = 0;
};

ArenaRun runArena(const Config& config) {
    World world(Scene::arena);
    ArenaRun result;
    for (int i = 0; i < steps; ++i) {
        const auto start = Clock::now();
        auto stats = frame(world, config);
        result.msPerFrame += elapsedMs(start);
        // добавляем состояние каждого кадра в общий отпечаток траектории
        result.trajectory = (result.trajectory ^ world.stateHash()) * 1099511628211ull;
        result.fastStatic += stats.fastStaticContacts;
        result.fastSlow += stats.fastSlowContacts;
        result.eventLimits += stats.eventLimitHits;
        result.fastSteps += stats.fastSteps;
    }
    result.msPerFrame /= steps;
    return result;
}

struct StackRun {
    double drift = 0, penetration = 0, speed = 0;
    bool ordered = true;
};

StackRun runStack(const Config& config) {
    World world(Scene::stack);
    StackRun result;
    double minTop = 10000, maxTop = -10000;
    for (int i = 0; i < steps; ++i) {
        frame(world, config);
        // первые пять секунд даём стопке осесть
        if (i < 300) continue;
        const auto& bodies = world.bodies();
        // запоминаем крайние положения верхнего круга, чтобы измерить дрожание
        minTop = std::min(minTop, bodies[7].y);
        maxTop = std::max(maxTop, bodies[7].y);
        for (int level = 0; level < 4; ++level) {
            const auto& upper = bodies[4 + level];
            const auto& lower = bodies[level == 0 ? 0 : 3 + level];
            // отрицательный зазор означает, что круги или круг и опора перекрылись
            const double gap = lower.y - lower.halfHeight - (upper.y + upper.halfHeight);
            result.penetration = std::max(result.penetration, -gap);
            result.speed = std::max(result.speed, std::abs(upper.vy));
            result.ordered = result.ordered && upper.y < lower.y && upper.x == 150;
        }
    }
    result.drift = maxTop - minTop;
    return result;
}

double benchWall(const Config& config) {
    constexpr int size = 3000;
    std::vector<double> samples;
    for (int run = 0; run < repetitions; ++run) {
        std::vector<World> worlds;
        worlds.reserve(size);
        for (int i = 0; i < size; ++i) worlds.emplace_back(Scene::wall);
        // запускаем таймер после создания миров, чтобы измерить только физику
        const auto start = Clock::now();
        for (auto& world : worlds) frame(world, config);
        samples.push_back(elapsedMs(start) / size);
    }
    return median(samples);
}

void writeHeader(std::ostream& out) {
    out << "mode,wall_x,wall_vx,wall_contacts,wall_ms_frame,wall_ms_step,"
           "arena_ms_frame,arena_ms_step,fast_substeps_per_frame,fast_static,fast_slow,"
           "deterministic,trajectory_hash,stack_drift_px,stack_penetration_px,"
           "stack_max_speed_px_s,stack_ordered,ccd_event_limit_hits\n";
    out << std::fixed << std::setprecision(9);
}
}

int bench(const std::filesystem::path& csvPath, bool measure) {
    std::ofstream file;
    if (!csvPath.empty()) {
        file.open(csvPath);
        require(static_cast<bool>(file), "Could not open CSV");
    }
    // если путь задан, пишем результаты в файл, иначе выводим в консоль
    auto& out = file.is_open() ? static_cast<std::ostream&>(file) : std::cout;
    writeHeader(out);
    for (const auto& config : configs) {
        World wall(Scene::wall);
        const auto wallStats = frame(wall, config);
        const auto& shot = wall.bodies()[1];
        const std::string_view name = config.name;
        // при обычных 60 гц ждём пролёт, в остальных режимах ждём один отскок
        if (name == "DCD60") {
            require(shot.x > passingX && shot.vx == 2000 && wallStats.contacts == 0,
                    "60 Hz baseline must tunnel");
        } else {
            require(shot.vx == -1600 && wallStats.contacts == 1, "Expected a single reflection");
        }
        // по итоговой координате проверяем, что после удара обработан остаток шага
        if (name == "CCD60") {
            require(std::abs(shot.x - (wallLeft - shotRadius - 1600 * (dt - shotGap / 2000))) < 1e-8,
                    "CCD must integrate the remainder after the exact hit");
        }

        const auto first = runArena(config);
        if (name == "MULTI") {
            require(first.fastSteps == 4 * steps, "Expected four substeps per macro step");
            require(first.fastStatic > 0 && first.fastSlow > 0,
                    "Arena must show both fast/static and fast/slow contacts");
        }
        bool reproducible = true;
        std::vector<double> times{first.msPerFrame};
        const int repeats = measure ? repetitions : 3;
        for (int i = 1; i < repeats; ++i) {
            const auto other = runArena(config);
            times.push_back(other.msPerFrame);
            // сравниваем отпечатки траекторий при повторном запуске
            reproducible = reproducible && first.trajectory == other.trajectory;
        }
        // стопка должна сохранить порядок и почти не дрожать или перекрываться
        const auto stack = runStack(config);
        require(reproducible && stack.ordered && stack.drift < 0.1 && stack.penetration < 0.1,
                "Determinism or resting stack check failed");
        require(first.eventLimits == 0, "Arena exceeded the CCD event budget");

        const double wallMs = measure ? benchWall(config) : 0;
        const double frameMs = measure ? median(times) : 0;
        const int fullSteps = config.mode == Mode::multiRate ? 1 : config.substeps;
        out << name << ',' << shot.x << ',' << shot.vx << ',' << wallStats.contacts
            << ',' << wallMs << ',' << wallMs / fullSteps
            << ',' << frameMs << ',' << frameMs / fullSteps
            << ',' << first.fastSteps / steps << ',' << first.fastStatic << ',' << first.fastSlow
            << ',' << reproducible << ',' << first.trajectory << ',' << stack.drift
            << ',' << stack.penetration << ',' << stack.speed << ',' << stack.ordered
            << ',' << first.eventLimits << '\n';
    }

    // ниже отдельные проверки для пограничных случаев
    World hz120(Scene::wall);
    require(hz120.step(1.0 / 120, Mode::discrete).contacts == 1
            && hz120.bodies()[1].vx == -1600,
            "The 120 Hz defense example must catch the 2000 px/s shot");
    // быстрый круг может проскочить даже на подшаге 240 гц
    World extreme(Scene::wall, 8000);
    extreme.step(dt, Mode::multiRate);
    require(extreme.bodies()[1].x > passingX && extreme.bodies()[1].vx == 8000,
            "Multi-rate must still tunnel when a substep is too long");
    World zeroRestitution(Scene::wall, 2000, 0);
    zeroRestitution.step(dt, Mode::ccd);
    require(zeroRestitution.bodies()[1].x == wallLeft - shotRadius && zeroRestitution.bodies()[1].vx == 0,
            "Zero restitution must stop the projectile at contact");
    // при лобовом упругом ударе равные круги обмениваются скоростями
    World discs(std::vector<Body>{{0, 0, 5, 5, 1000, 0, 1, 1},
                                  {20, 0, 5, 5, 0, 0, 1, 1}});
    const auto discsStats = discs.step(0.02, Mode::ccd);
    require(discsStats.contacts == 1 && std::abs(discs.bodies()[0].x - 10) < 1e-8
            && std::abs(discs.bodies()[1].x - 30) < 1e-8,
            "Equal-mass discs must exchange normal velocities");

    // при ударе об угол проверяем обе составляющие скорости отскока
    World corner(std::vector<Body>{{0, 0, 10, 10, 0, 0, 0},
                                   {-20, -16, 10, 10, 1000, 0, 1, 1}});
    const auto cornerStats = corner.step(0.006, Mode::ccd);
    require(cornerStats.contacts == 1
            && std::abs(corner.bodies()[1].vx + 280) < 1e-8
            && std::abs(corner.bodies()[1].vy + 960) < 1e-8,
            "Corner impact must use the rounded boundary normal");
    return 0;
}
}

