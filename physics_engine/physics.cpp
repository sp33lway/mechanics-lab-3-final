#include "physics.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <utility>

namespace lab {
namespace {
// допуск, чтобы мелкие ошибки округления не считались движением или перекрытием
constexpr double epsilon = 1e-8;
constexpr double gravity = 620;
// ограничиваем число проходов решателя и число событий CCD за шаг
constexpr int solverIterations = 18;
constexpr int maxEvents = 64;

// нормаль направлена от первого тела ко второму, depth задаёт глубину перекрытия
struct Contact {
    double nx, ny, depth;
};

// время до первого касания внутри шага и нормаль в точке контакта
struct Hit {
    double time, nx, ny;
};

void move(Body& body, double dt) {
    // путь за это время равен скорости, умноженной на dt
    body.x += body.vx * dt;
    body.y += body.vy * dt;
}

void accelerate(Body& body, double dt) {
    // сила тяжести увеличивает скорость вниз
    if (body.gravity) body.vy += gravity * dt;
}

bool circleCircleOverlap(const Body& a, const Body& b, Contact& contact) {
    const double dx = b.x - a.x, dy = b.y - a.y;
    // круги касаются, когда расстояние между центрами равно сумме радиусов
    const double radius = a.halfWidth + b.halfWidth;
    const double distance = std::hypot(dx, dy);
    if (distance > radius + epsilon) return false;
    contact = distance > epsilon
        ? Contact{dx / distance, dy / distance, std::max(0.0, radius - distance)}
        : Contact{1, 0, radius};
    return true;
}

bool circleBoxOverlap(const Body& disc, const Body& box, Contact& contact) {
    const double x = disc.x - box.x, y = disc.y - box.y;
    // ищем ближайшую к центру круга точку прямоугольника
    const double dx = std::clamp(x, -box.halfWidth, box.halfWidth) - x;
    const double dy = std::clamp(y, -box.halfHeight, box.halfHeight) - y;
    const double distance = std::hypot(dx, dy);
    const double radius = disc.halfWidth;
    if (distance > radius + epsilon) return false;
    if (distance > epsilon) {
        contact = {dx / distance, dy / distance, std::max(0.0, radius - distance)};
    } else {
        const double edgeX = box.halfWidth - std::abs(x);
        const double edgeY = box.halfHeight - std::abs(y);
        // если центр внутри, выталкиваем круг к ближайшей грани
        if (edgeX < edgeY) contact = {x < 0 ? 1.0 : -1.0, 0, radius + edgeX};
        else contact = {0, y < 0 ? 1.0 : -1.0, radius + edgeY};
    }
    return true;
}

bool overlap(const Body& a, const Body& b, Contact& contact) {
    // подвижные тела считаем кругами, неподвижные опоры считаем прямоугольниками
    if (a.inverseMass != 0 && b.inverseMass != 0) return circleCircleOverlap(a, b, contact);
    if (a.inverseMass != 0) return circleBoxOverlap(a, b, contact);
    if (!circleBoxOverlap(b, a, contact)) return false;
    contact.nx = -contact.nx;
    contact.ny = -contact.ny;
    return true;
}

bool resolve(Body& a, Body& b, Contact contact) {
    const double inverseMass = a.inverseMass + b.inverseMass;
    // убираем перекрытие пропорционально обратным массам
    if (contact.depth > epsilon) {
        const double correction = contact.depth / inverseMass;
        a.x -= correction * a.inverseMass * contact.nx;
        a.y -= correction * a.inverseMass * contact.ny;
        b.x += correction * b.inverseMass * contact.nx;
        b.y += correction * b.inverseMass * contact.ny;
    }

    // берём только относительную скорость вдоль нормали к контакту
    const double normalSpeed = (b.vx - a.vx) * contact.nx
                             + (b.vy - a.vy) * contact.ny;
    // импульс нужен только пока тела сближаются
    if (normalSpeed >= -epsilon) return false;

    // убираем слабые отскоки, чтобы стопка не подпрыгивала
    const double restitution = normalSpeed < -35
        ? std::max(a.restitution, b.restitution) : 0;
    // импульсы противоположны, у более лёгкого тела скорость меняется сильнее
    const double j = -(1 + restitution) * normalSpeed / inverseMass;
    a.vx -= j * a.inverseMass * contact.nx;
    a.vy -= j * a.inverseMass * contact.ny;
    b.vx += j * b.inverseMass * contact.nx;
    b.vy += j * b.inverseMass * contact.ny;
    return true;
}

void countContact(const Body& a, const Body& b, StepStats& stats) {
    ++stats.contacts;
    if (a.fast || b.fast) {
        if (a.inverseMass == 0 || b.inverseMass == 0) ++stats.fastStaticContacts;
        else if (a.fast != b.fast) ++stats.fastSlowContacts;
    }
}

bool entryTime(double px, double py, double vx, double vy, double radius, double& time) {
    // ищем t, при котором квадрат расстояния до цели равен квадрату радиуса
    const double a = vx * vx + vy * vy;
    const double approach = px * vx + py * vy;
    const double c = px * px + py * py - radius * radius;
    const double discriminant = approach * approach - a * c;
    // отбрасываем отсутствие сближения, начальное перекрытие и касание без входа
    if (a < epsilon || approach >= 0 || c < -epsilon || discriminant <= 0) return false;
    // так считаем меньший корень без вычитания почти равных чисел
    time = std::max(0.0, c) / (-approach + std::sqrt(discriminant));
    return true;
}

bool circleCircleSweep(const Body& a, const Body& b, double duration, Hit& hit) {
    // смотрим на второй круг из системы отсчёта первого
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double vx = b.vx - a.vx, vy = b.vy - a.vy;
    const double radius = a.halfWidth + b.halfWidth;
    double time = 0;
    if (!entryTime(dx, dy, vx, vy, radius, time) || time > duration + epsilon) return false;
    time = std::min(time, duration);
    hit = {time, (dx + vx * time) / radius, (dy + vy * time) / radius};
    return true;
}

bool circleBoxSweep(const Body& disc, const Body& box, double duration, Hit& hit) {
    const double x = disc.x - box.x, y = disc.y - box.y;
    const double vx = disc.vx - box.vx, vy = disc.vy - box.vy;
    const double r = disc.halfWidth;
    bool found = false;
    auto consider = [&](double time, double nx, double ny) {
        if (time < -epsilon || time > duration + epsilon) return;
        if (found && time >= hit.time - epsilon) return;
        if (vx * nx + vy * ny <= epsilon) return;
        hit = {std::clamp(time, 0.0, duration), nx, ny};
        found = true;
    };
    // сначала проверяем касание граней
    // смещаем границу на радиус, потому что рассчитываем путь центра круга
    if (std::abs(vx) > epsilon) {
        const double sign = vx > 0 ? 1.0 : -1.0;
        const double t = (-sign * (box.halfWidth + r) - x) / vx;
        if (std::abs(y + vy * t) <= box.halfHeight + epsilon) consider(t, sign, 0);
    }
    if (std::abs(vy) > epsilon) {
        const double sign = vy > 0 ? 1.0 : -1.0;
        const double t = (-sign * (box.halfHeight + r) - y) / vy;
        if (std::abs(x + vx * t) <= box.halfWidth + epsilon) consider(t, 0, sign);
    }
    // для угла ищем момент, когда центр круга окажется в одном радиусе от вершины
    for (double cornerX : {-box.halfWidth, box.halfWidth}) {
        for (double cornerY : {-box.halfHeight, box.halfHeight}) {
            const double px = x - cornerX, py = y - cornerY;
            double t = 0;
            if (entryTime(px, py, vx, vy, r, t)) {
                consider(t, -(px + vx * t) / r, -(py + vy * t) / r);
            }
        }
    }
    return found;
}

bool sweep(const Body& a, const Body& b, double duration, Hit& hit) {
    bool found;
    if (a.inverseMass != 0 && b.inverseMass != 0) {
        found = circleCircleSweep(a, b, duration, hit);
    } else if (a.inverseMass != 0) {
        found = circleBoxSweep(a, b, duration, hit);
    } else {
        found = circleBoxSweep(b, a, duration, hit);
        if (found) {
            hit.nx = -hit.nx;
            hit.ny = -hit.ny;
        }
    }
    if (!found) return false;
    const double closingSpeed = (a.vx - b.vx) * hit.nx + (a.vy - b.vy) * hit.ny;
    // почти неподвижные контакты обрабатывает решатель перекрытий
    return hit.time > epsilon || closingSpeed >= 2.0;
}
}

namespace {
std::vector<Body> makeScene(Scene scene, double shotSpeed, double restitution) {
    // верхний опыт состоит из стенки и одного горизонтально летящего круга
    if (scene == Scene::wall) {
        return {{wallLeft + wallWidth / 2, 205, wallWidth / 2, 95, 0, 0, 0},
                {shotStart, 205, shotRadius, shotRadius, shotSpeed, 0, 1, restitution, true, false}};
    }

    std::vector<Body> bodies;
    // в нижней сцене ставим четыре опоры и раскладываем над ними круги
    for (double x : {150.0, 310.0, 470.0, 630.0}) {
        bodies.push_back({x, 397, 24, 24, 0, 0, 0});
    }
    for (int platform = 0; platform < 4; ++platform) {
        const int height = platform == 0 ? 4 : 2;
        for (int level = 0; level < height; ++level) {
            bodies.push_back({150.0 + platform * 160, 360.6 - level * 24.5,
                              12, 12, 0, 0, 1, 0, false, true});
        }
    }
    // только на арене добавляем два быстрых круга для ударов об опору и стопку
    if (scene == Scene::arena) {
        bodies.push_back({50, 397, shotRadius, shotRadius, shotSpeed, 0, 1, restitution, true, false});
        bodies.push_back({735, 336, shotRadius, shotRadius, -0.5 * shotSpeed, 0, 4, restitution, true, false});
    }
    return bodies;
}
}

World::World(Scene scene, double shotSpeed, double restitution)
    : World(makeScene(scene, shotSpeed, restitution)) {}

World::World(std::vector<Body> bodies) : bodies_(std::move(bodies)) {
    for (int i = 0; i < static_cast<int>(bodies_.size()); ++i) {
        if (bodies_[i].inverseMass == 0) continue;
        (bodies_[i].fast ? fast_ : ordinary_).push_back(i);
    }
    // заранее собираем пары и пропускаем пары из двух неподвижных опор
    const int count = static_cast<int>(bodies_.size());
    for (int a = 0; a < count; ++a) {
        for (int b = a + 1; b < count; ++b) {
            if (bodies_[a].inverseMass == 0 && bodies_[b].inverseMass == 0) continue;
            auto& pairs = (bodies_[a].fast || bodies_[b].fast) ? fastPairs_ : ordinaryPairs_;
            pairs.push_back(a * count + b);
        }
    }
}

void World::solveOverlaps(bool onlyFast, bool allPairs, StepStats& stats) {
    const int count = static_cast<int>(bodies_.size());
    // после исправления одной пары могут измениться соседние контакты
    for (int iteration = 0; iteration < solverIterations; ++iteration) {
        bool changed = false;
        auto solvePairs = [&](const std::vector<int>& pairs) {
            for (int pair : pairs) {
                // пара хранится одним числом, деление и остаток возвращают два индекса
                Body& a = bodies_[pair / count];
                Body& b = bodies_[pair % count];
                Contact contact{};
                if (!overlap(a, b, contact)) continue;
                const bool impulse = resolve(a, b, contact);
                if (impulse) countContact(a, b, stats);
                changed = changed || impulse || contact.depth > epsilon;
            }
        };
        if (allPairs || !onlyFast) solvePairs(ordinaryPairs_);
        if (allPairs || onlyFast) solvePairs(fastPairs_);
        if (!changed) break;
    }
}

void World::stepContinuous(double dt, StepStats& stats) {
    // сначала решаем перекрытия, которые уже есть в начале шага
    solveOverlaps(false, true, stats);
    double remaining = dt;
    const int count = static_cast<int>(bodies_.size());
    for (int event = 0; event < maxEvents && remaining > epsilon; ++event) {
        int first = -1, second = -1;
        // ищем ближайшее столкновение в оставшейся части шага
        Hit earliest{remaining, 0, 0};
        for (int a = 0; a < count; ++a) {
            for (int b = a + 1; b < count; ++b) {
                if (bodies_[a].inverseMass == 0 && bodies_[b].inverseMass == 0) continue;
                Hit hit{};
                if (!sweep(bodies_[a], bodies_[b], remaining, hit)) continue;
                if (first < 0 || hit.time < earliest.time - epsilon) {
                    first = a;
                    second = b;
                    earliest = hit;
                }
            }
        }
        // доводим все тела до первого удара или до конца оставшегося времени
        for (auto& body : bodies_) move(body, earliest.time);
        if (first < 0) {
            solveOverlaps(false, true, stats);
            return;
        }
        // после удара пересчитываем движение на остатке шага
        remaining -= earliest.time;
        auto& a = bodies_[first];
        auto& b = bodies_[second];
        if (resolve(a, b, {earliest.nx, earliest.ny, 0})) countContact(a, b, stats);

        // перед новым поиском обрабатываем контакты, на которые повлиял удар
        solveOverlaps(false, true, stats);
    }
    if (remaining > epsilon) {
        // при достижении лимита событий оставляем тела на текущих позициях
        ++stats.eventLimitHits;
    }
}

void World::stepMultiRate(double dt, int substeps, StepStats& stats) {
    const double smallDt = dt / substeps;
    // запоминаем последнюю известную позицию обычного тела и время этой позиции
    struct Anchor { double x, y, time; };
    std::vector<Anchor> anchors;
    anchors.reserve(ordinary_.size());
    for (int i : ordinary_) anchors.push_back({bodies_[i].x, bodies_[i].y, 0});

    for (int sub = 1; sub <= substeps; ++sub) {
        const double time = dt * sub / substeps;
        for (std::size_t n = 0; n < ordinary_.size(); ++n) {
            auto& body = bodies_[ordinary_[n]];
            const auto& anchor = anchors[n];
            // прогнозируем положение обычного тела на момент подшага
            body.x = anchor.x + body.vx * (time - anchor.time);
            body.y = anchor.y + body.vy * (time - anchor.time);
        }
        for (int i : fast_) {
            accelerate(bodies_[i], smallDt);
            move(bodies_[i], smallDt);
        }
        // на подшаге решаем только пары с быстрым телом
        solveOverlaps(true, false, stats);

        for (std::size_t n = 0; n < ordinary_.size(); ++n) {
            const auto& body = bodies_[ordinary_[n]];
            auto& anchor = anchors[n];
            const double predictedX = anchor.x + body.vx * (time - anchor.time);
            const double predictedY = anchor.y + body.vy * (time - anchor.time);
            // после изменения движения запоминаем новую точку для прогноза
            if (body.x != predictedX || body.y != predictedY) {
                anchor = {body.x, body.y, time};
            }
        }
        ++stats.fastSteps;
    }
    // пары без быстрых тел решаем один раз в конце основного шага
    solveOverlaps(false, false, stats);
}

StepStats World::step(double dt, Mode mode, int substeps) {
    StepStats stats;
    // сначала обновляем скорость, потом положение
    for (int i : ordinary_) accelerate(bodies_[i], dt);
    if (mode == Mode::multiRate) {
        stepMultiRate(dt, substeps, stats);
    } else {
        for (int i : fast_) accelerate(bodies_[i], dt);
        if (mode == Mode::ccd) {
            stepContinuous(dt, stats);
        } else {
            // дискретный режим проверяет перекрытия только после перемещения
            for (auto& body : bodies_) move(body, dt);
            solveOverlaps(false, true, stats);
        }
    }
    return stats;
}

std::uint64_t World::stateHash() const {
    std::uint64_t hash = 14695981039346656037ull;
    for (const auto& body : bodies_) {
        for (double value : {body.x, body.y, body.vx, body.vy}) {
            // смешиваем биты координат и скоростей в одно число
            hash ^= std::bit_cast<std::uint64_t>(value);
            hash *= 1099511628211ull;
        }
    }
    return hash;
}

std::string_view modeName(Mode mode) {
    switch (mode) {
        case Mode::discrete: return "Discrete";
        case Mode::ccd: return "CCD";
        case Mode::multiRate: return "Multi-rate";
    }
    return "";
}

std::string_view sceneName(Scene scene) {
    switch (scene) {
        case Scene::wall: return "Wall test";
        case Scene::arena: return "Arena";
        case Scene::stack: return "Stack test";
    }
    return "";
}
}


