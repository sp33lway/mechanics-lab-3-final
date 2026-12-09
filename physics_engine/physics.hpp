#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace lab {
// режим задаёт способ расчёта, сцена задаёт начальные тела
enum class Mode { discrete, ccd, multiRate };
enum class Scene { wall, arena, stack };

// размеры и начальные координаты опыта со стенкой в пикселях
inline constexpr double wallLeft = 300;
inline constexpr double wallWidth = 10;
inline constexpr double shotStart = 285;
inline constexpr double shotRadius = 5;
// расстояние от правого края круга до левой грани стенки
inline constexpr double shotGap = wallLeft - shotStart - shotRadius;
// при x больше этого значения круг целиком оказывается за стенкой
inline constexpr double passingX = wallLeft + wallWidth + shotRadius;

struct Body {
    // координаты центра тела, ось y направлена вниз
    double x, y;
    double halfWidth, halfHeight; // для подвижного круга обе величины равны радиусу
    double vx = 0, vy = 0;
    double inverseMass = 1; // у неподвижной опоры обратная масса равна нулю
    // доля скорости сближения, которая возвращается при отскоке по нормали
    double restitution = 0;
    // быстрые тела получают короткие подшаги в multi-rate
    bool fast = false;
    // гравитация включена для падающих кругов в нижней сцене
    bool gravity = false;
};

// счётчики за шаг, contacts считает только контакты с импульсом
struct StepStats {
    int contacts = 0;
    int fastStaticContacts = 0;
    int fastSlowContacts = 0;
    int fastSteps = 0;
    int eventLimitHits = 0;
};

class World {
public:
    // можно создать готовую сцену или передать свой набор тел для проверки
    explicit World(Scene scene, double shotSpeed = 2000, double restitution = 0.8);
    explicit World(std::vector<Body> bodies);
    // продвигает всю сцену на dt секунд выбранным способом
    StepStats step(double dt, Mode mode, int substeps = 4);
    // возвращает отпечаток координат и скоростей для проверки повторяемости
    std::uint64_t stateHash() const;
    const std::vector<Body>& bodies() const { return bodies_; }

private:
    std::vector<Body> bodies_;
    // индексы обычных и быстрых подвижных тел
    std::vector<int> ordinary_, fast_;
    // пары с быстрым телом и остальные пары
    std::vector<int> fastPairs_, ordinaryPairs_;

    void solveOverlaps(bool onlyFast, bool allPairs, StepStats& stats);
    void stepContinuous(double dt, StepStats& stats);
    void stepMultiRate(double dt, int substeps, StepStats& stats);
};

std::string_view modeName(Mode mode);
std::string_view sceneName(Scene scene);
}

