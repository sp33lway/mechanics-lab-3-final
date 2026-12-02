#include "physics.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <utility>

namespace lab {
namespace {
constexpr double epsilon = 1e-8;
constexpr double gravity = 620;
constexpr int solverIterations = 18;
constexpr int maxEvents = 64;

struct Contact {
    double nx, ny, depth;
};

struct Hit {
    double time, nx, ny;
};

void move(Body& body, double dt) {
    body.x += body.vx * dt;
    body.y += body.vy * dt;
}

void accelerate(Body& body, double dt) {
    if (body.gravity) body.vy += gravity * dt;
}

bool circleCircleOverlap(const Body& a, const Body& b, Contact& contact) {
    const double dx = b.x - a.x, dy = b.y - a.y;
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
        // The center is inside the box. Push the circle toward the nearest face.
        if (edgeX < edgeY) contact = {x < 0 ? 1.0 : -1.0, 0, radius + edgeX};
        else contact = {0, y < 0 ? 1.0 : -1.0, radius + edgeY};
    }
    return true;
}

bool overlap(const Body& a, const Body& b, Contact& contact) {
    if (a.inverseMass != 0 && b.inverseMass != 0) return circleCircleOverlap(a, b, contact);
    if (a.inverseMass != 0) return circleBoxOverlap(a, b, contact);
    if (!circleBoxOverlap(b, a, contact)) return false;
    contact.nx = -contact.nx;
    contact.ny = -contact.ny;
    return true;
}

bool resolve(Body& a, Body& b, Contact contact) {
    const double inverseMass = a.inverseMass + b.inverseMass;
    if (contact.depth > epsilon) {
        const double correction = contact.depth / inverseMass;
        a.x -= correction * a.inverseMass * contact.nx;
        a.y -= correction * a.inverseMass * contact.ny;
        b.x += correction * b.inverseMass * contact.nx;
        b.y += correction * b.inverseMass * contact.ny;
    }

    const double normalSpeed = (b.vx - a.vx) * contact.nx
                             + (b.vy - a.vy) * contact.ny;
    if (normalSpeed >= -epsilon) return false;

    const double restitution = normalSpeed < -35
        ? std::max(a.restitution, b.restitution) : 0;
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
    const double a = vx * vx + vy * vy;
    const double approach = px * vx + py * vy;
    const double c = px * px + py * py - radius * radius;
    const double discriminant = approach * approach - a * c;
    if (a < epsilon || approach >= 0 || c < -epsilon || discriminant <= 0) return false;
    // This form of the smaller quadratic root avoids subtracting two near-equal numbers.
    time = std::max(0.0, c) / (-approach + std::sqrt(discriminant));
    return true;
}

bool circleCircleSweep(const Body& a, const Body& b, double duration, Hit& hit) {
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
    // The overlap solver treats almost-resting contacts before and after the sweep.
    return hit.time > epsilon || closingSpeed >= 2.0;
}
}

namespace {
std::vector<Body> makeScene(Scene scene, double shotSpeed, double restitution) {
    if (scene == Scene::wall) {
        return {{wallLeft + wallWidth / 2, 205, wallWidth / 2, 95, 0, 0, 0},
                {shotStart, 205, shotRadius, shotRadius, shotSpeed, 0, 1, restitution, true, false}};
    }

    std::vector<Body> bodies;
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
    for (int iteration = 0; iteration < solverIterations; ++iteration) {
        bool changed = false;
        auto solvePairs = [&](const std::vector<int>& pairs) {
            for (int pair : pairs) {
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
    solveOverlaps(false, true, stats);
    double remaining = dt;
    const int count = static_cast<int>(bodies_.size());
    for (int event = 0; event < maxEvents && remaining > epsilon; ++event) {
        int first = -1, second = -1;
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
        for (auto& body : bodies_) move(body, earliest.time);
        if (first < 0) {
            solveOverlaps(false, true, stats);
            return;
        }
        remaining -= earliest.time;
        auto& a = bodies_[first];
        auto& b = bodies_[second];
        if (resolve(a, b, {earliest.nx, earliest.ny, 0})) countContact(a, b, stats);

        // A hit can transfer speed to a body that was already touching a neighbor.
        // Settle those contacts before searching the remaining interval.
        solveOverlaps(false, true, stats);
    }
    if (remaining > epsilon) {
        // Preserve the last safe positions if the scene exceeds the contact budget.
        ++stats.eventLimitHits;
    }
}

void World::stepMultiRate(double dt, int substeps, StepStats& stats) {
    const double smallDt = dt / substeps;
    struct Anchor { double x, y, time; };
    std::vector<Anchor> anchors;
    anchors.reserve(ordinary_.size());
    for (int i : ordinary_) anchors.push_back({bodies_[i].x, bodies_[i].y, 0});

    for (int sub = 1; sub <= substeps; ++sub) {
        const double time = dt * sub / substeps;
        for (std::size_t n = 0; n < ordinary_.size(); ++n) {
            auto& body = bodies_[ordinary_[n]];
            const auto& anchor = anchors[n];
            body.x = anchor.x + body.vx * (time - anchor.time);
            body.y = anchor.y + body.vy * (time - anchor.time);
        }
        for (int i : fast_) {
            accelerate(bodies_[i], smallDt);
            move(bodies_[i], smallDt);
        }
        // Only pairs with a fast body are solved on this smaller time grid.
        solveOverlaps(true, false, stats);

        for (std::size_t n = 0; n < ordinary_.size(); ++n) {
            const auto& body = bodies_[ordinary_[n]];
            auto& anchor = anchors[n];
            const double predictedX = anchor.x + body.vx * (time - anchor.time);
            const double predictedY = anchor.y + body.vy * (time - anchor.time);
            if (body.x != predictedX || body.y != predictedY) {
                anchor = {body.x, body.y, time};
            }
        }
        ++stats.fastSteps;
    }
    solveOverlaps(false, false, stats);
}

StepStats World::step(double dt, Mode mode, int substeps) {
    StepStats stats;
    for (int i : ordinary_) accelerate(bodies_[i], dt);
    if (mode == Mode::multiRate) {
        stepMultiRate(dt, substeps, stats);
    } else {
        for (int i : fast_) accelerate(bodies_[i], dt);
        if (mode == Mode::ccd) {
            stepContinuous(dt, stats);
        } else {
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


