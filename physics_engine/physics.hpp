#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace lab {
enum class Mode { discrete, ccd, multiRate };
enum class Scene { wall, arena, stack };

inline constexpr double wallLeft = 300;
inline constexpr double wallWidth = 10;
inline constexpr double shotStart = 285;
inline constexpr double shotRadius = 5;
inline constexpr double shotGap = wallLeft - shotStart - shotRadius;
inline constexpr double passingX = wallLeft + wallWidth + shotRadius;

struct Body {
    double x, y;
    double halfWidth, halfHeight; // Radii are equal for dynamic discs.
    double vx = 0, vy = 0;
    double inverseMass = 1;
    double restitution = 0;
    bool fast = false;
    bool gravity = false;
};

struct StepStats {
    int contacts = 0;
    int fastStaticContacts = 0;
    int fastSlowContacts = 0;
    int fastSteps = 0;
    int eventLimitHits = 0;
};

class World {
public:
    explicit World(Scene scene, double shotSpeed = 2000, double restitution = 0.8);
    explicit World(std::vector<Body> bodies);
    StepStats step(double dt, Mode mode, int substeps = 4);
    std::uint64_t stateHash() const;
    const std::vector<Body>& bodies() const { return bodies_; }

private:
    std::vector<Body> bodies_;
    std::vector<int> ordinary_, fast_;
    std::vector<int> fastPairs_, ordinaryPairs_;

    void solveOverlaps(bool onlyFast, bool allPairs, StepStats& stats);
    void stepContinuous(double dt, StepStats& stats);
    void stepMultiRate(double dt, int substeps, StepStats& stats);
};

std::string_view modeName(Mode mode);
std::string_view sceneName(Scene scene);
}

