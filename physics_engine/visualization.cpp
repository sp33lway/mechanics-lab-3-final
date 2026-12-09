#include "app.hpp"
#include "physics.hpp"

#include <SFML/Graphics.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

namespace lab {
namespace {
constexpr unsigned width = 960;
constexpr unsigned height = 640;
constexpr double wallPlaybackSpeed = 1.0 / 24;
const sf::Color background(30, 31, 33);
const sf::Color divider(86, 89, 92);
const sf::Color wallColor(232, 232, 232);
const sf::Color platformColor(140, 148, 157);
const sf::Color regularColor(91, 207, 142);
const sf::Color fastColor(245, 169, 79);
const sf::Color projectileColor(239, 106, 105);

// хранит тела одной сцены, накопленное время и счётчики ударов
struct Demo {
    explicit Demo(Scene selected) : scene(selected), world(selected) {}
    Scene scene;
    World world;
    int contacts = 0, fastStatic = 0, fastSlow = 0;
    double accumulator = 0;

    void reset(double speed, double restitution) {
        // создаём тела заново и обнуляем время и счётчики
        world = World(scene, speed, restitution);
        contacts = fastStatic = fastSlow = 0;
        accumulator = 0;
    }

    void advance(double dt, Mode mode, int substeps) {
        // просим физику сделать шаг и прибавляем найденные удары
        const auto stats = world.step(dt, mode, substeps);
        contacts += stats.contacts;
        fastStatic += stats.fastStaticContacts;
        fastSlow += stats.fastSlowContacts;
    }

    bool wallFinished() const {
        // опыт завершился ударом или круг целиком прошёл стенку
        return scene == Scene::wall && (contacts || world.bodies()[1].x > passingX);
    }

    bool wallPlaybackFinished() const {
        if (!wallFinished()) return false;
        // оставляем круг на экране после отскока или пролёта
        const auto& shot = world.bodies()[1];
        return shot.vx == 0 || shot.x < wallLeft - 55 || shot.x > wallLeft + 55;
    }
};

// хранит настройки и две сцены, которые видны в одном окне
struct Display {
    Mode mode = Mode::discrete;
    // здесь можно поменять стартовую скорость, отскок и частоту для защиты
    double speed = 2000, restitution = 0.8;
    int rate = 60;
    Demo wall{Scene::wall};
    Demo lower{Scene::arena};

    void reset() {
        wall.reset(speed, restitution);
        lower.reset(speed, restitution);
    }

    void advance(Demo& demo) const {
        // у быстрого тела остаётся 240 гц: четыре подшага при 60 гц и два при 120 гц
        demo.advance(1.0 / rate, mode, 240 / rate);
    }

    void update(Demo& demo, double elapsed) const {
        if (demo.wallPlaybackFinished()) return;
        const double step = 1.0 / rate;
        // копим время кадра, а физику считаем фиксированными шагами
        demo.accumulator += std::min(elapsed, 0.1);
        while (demo.accumulator >= step && !demo.wallPlaybackFinished()) {
            demo.accumulator -= step;
            advance(demo);
        }
    }
};

void rectangle(sf::RenderTarget& target, float x, float y, float w, float h, sf::Color color) {
    sf::RectangleShape shape({w, h});
    shape.setPosition(x, y);
    shape.setFillColor(color);
    target.draw(shape);
}

void circle(sf::RenderTarget& target, float x, float y, float radius, sf::Color color) {
    sf::CircleShape shape(radius, 36);
    shape.setOrigin(radius, radius);
    shape.setPosition(x, y);
    shape.setFillColor(color);
    target.draw(shape);
}

void draw(sf::RenderTarget& target, const Display& view) {
    target.clear(background);
    rectangle(target, 0, 306, static_cast<float>(width), 2, divider);
    // увеличиваем верхний опыт на экране, чтобы смещение круга было видно
    auto topX = [](double x) { return static_cast<float>(585 + (x - 305) * 2.2); };
    const auto& wall = view.wall.world.bodies()[0];
    const auto& shot = view.wall.world.bodies()[1];
    const float left = topX(wall.x - wall.halfWidth);
    const float right = topX(wall.x + wall.halfWidth);
    rectangle(target, left, 76, right - left, 140, wallColor);
    const float shotX = topX(shot.x);
    if (shotX > 11 && shotX < width - 11) {
        circle(target, shotX, 146, static_cast<float>(shot.halfWidth * 2.2), projectileColor);
    }

    // переводим координаты арены в координаты нижней половины окна
    constexpr double scale = 1.08;
    auto lowerX = [](double x) { return static_cast<float>(45 + x * scale); };
    auto lowerY = [](double y) { return static_cast<float>(150 + y * scale); };
    for (const auto& body : view.lower.world.bodies()) {
        const float x = lowerX(body.x), y = lowerY(body.y);
        const float a = static_cast<float>(body.halfWidth * scale);
        const float b = static_cast<float>(body.halfHeight * scale);
        if (x - a < 0 || x + a > width || y - b < 310 || y + b > height) continue;
        // опоры рисуем прямоугольниками, остальные тела кругами
        if (body.inverseMass == 0) rectangle(target, x - a, y - b, 2 * a, 2 * b, platformColor);
        else circle(target, x, y, a, body.fast ? fastColor : regularColor);
    }
}

std::string status(const Display& view) {
    std::ostringstream title;
    title << "Collision Lab | " << modeName(view.mode) << ' ' << view.rate << " Hz";
    if (view.mode == Mode::multiRate) title << "/240 Hz";
    title << " | " << sceneName(view.lower.scene)
          << " | " << std::fixed << std::setprecision(0) << view.speed << " px/s, e="
          << std::setprecision(1) << view.restitution;
    // показываем итог верхнего опыта в заголовке окна
    if (view.wall.contacts) title << " | Hit";
    else if (view.wall.wallFinished()) title << " | Tunneling";
    if (view.lower.scene == Scene::arena) {
        title << " | Fast contacts " << view.lower.fastStatic + view.lower.fastSlow;
    }
    title << " | 1-3 modes, W replay";
    return title.str();
}

void saveFrame(sf::RenderTexture& render, const Display& view, const std::filesystem::path& path) {
    draw(render, view);
    render.display();
    if (!render.getTexture().copyToImage().saveToFile(path.string())) {
        throw std::runtime_error("Could not save an SFML capture");
    }
}
}

int interactive(bool smokeTest) {
    sf::RenderWindow window(sf::VideoMode(width, height), "Collision Lab",
                            sf::Style::Titlebar | sf::Style::Close);
    if (!window.isOpen()) throw std::runtime_error("Could not open the SFML window");
    if (smokeTest) window.setVisible(false);
    // это частота отрисовки, частота физики задаётся отдельно
    window.setFramerateLimit(60);
    window.setKeyRepeatEnabled(false);

    Display view;
    view.reset();
    auto last = std::chrono::steady_clock::now();
    std::string lastTitle;
    while (window.isOpen()) {
        sf::Event event{};
        // сначала обрабатываем клавиши и закрытие окна
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed) window.close();
            if (event.type != sf::Event::KeyPressed) continue;
            bool reset = true;
            switch (event.key.code) {
                case sf::Keyboard::Escape: window.close(); reset = false; break;
                case sf::Keyboard::Num1: view.mode = Mode::discrete; break;
                case sf::Keyboard::Num2: view.mode = Mode::ccd; break;
                case sf::Keyboard::Num3: view.mode = Mode::multiRate; break;
                case sf::Keyboard::W:
                    view.wall.reset(view.speed, view.restitution);
                    reset = false;
                    break;
                case sf::Keyboard::A: case sf::Keyboard::S:
                    view.lower.scene = event.key.code == sf::Keyboard::A ? Scene::arena : Scene::stack;
                    view.lower.reset(view.speed, view.restitution);
                    reset = false;
                    break;
                case sf::Keyboard::F: view.rate = view.rate == 60 ? 120 : 60; break;
                case sf::Keyboard::Hyphen: view.speed = std::max(500.0, view.speed - 500); break;
                case sf::Keyboard::Equal: case sf::Keyboard::Add:
                    view.speed = std::min(8000.0, view.speed + 500); break;
                case sf::Keyboard::LBracket: view.restitution = std::max(0.0, view.restitution - 0.1); break;
                case sf::Keyboard::RBracket: view.restitution = std::min(1.0, view.restitution + 0.1); break;
                case sf::Keyboard::R: break;
                default: reset = false; break;
            }
            // после смены режима или параметра начинаем новый опыт
            if (reset) view.reset();
        }

        if (!window.isOpen()) break;
        // измеряем время с предыдущего кадра, чтобы продвинуть сцены
        const auto now = std::chrono::steady_clock::now();
        const double elapsed = std::chrono::duration<double>(now - last).count();
        last = now;
        // замедляем только показ верхней сцены, шаг физики тот же
        view.update(view.wall, elapsed * wallPlaybackSpeed);
        view.update(view.lower, elapsed);
        const auto title = status(view);
        if (title != lastTitle) {
            window.setTitle(title);
            lastTitle = title;
        }
        draw(window, view);
        window.display();
        if (smokeTest) return 0;
    }
    return 0;
}

int capture(const std::filesystem::path& destination) {
    sf::RenderTexture render;
    if (!render.create(width, height)) throw std::runtime_error("Could not create an SFML capture surface");
    std::filesystem::create_directories(destination);
    const auto save = [&](const Display& view, const std::string& filename) {
        saveFrame(render, view, destination / (filename + ".png"));
    };

    // сохраняем верхнюю сцену до и после одного шага в каждом режиме
    for (const auto& [mode, tag] : std::array{
            std::pair{Mode::discrete, "dcd"}, std::pair{Mode::ccd, "ccd"}, std::pair{Mode::multiRate, "multi"}}) {
        Display view;
        view.mode = mode;
        view.reset();
        save(view, std::string(tag) + "_0");
        view.advance(view.wall);
        save(view, std::string(tag) + "_1");
    }
    // сохраняем серию кадров арены и кадр осевшей стопки
    Display arena;
    arena.mode = Mode::multiRate;
    arena.reset();
    arena.advance(arena.wall);
    for (int i = 0; i < 36; ++i) {
        save(arena, "arena_" + std::to_string(i));
        const int steps = i < 15 ? 1 : 8;
        for (int j = 0; j < steps; ++j) arena.advance(arena.lower);
    }
    Display stack;
    stack.mode = Mode::ccd;
    stack.lower.scene = Scene::stack;
    stack.reset();
    for (int i = 0; i < 600; ++i) stack.advance(stack.lower);
    save(stack, "stack");
    return 0;
}
}



