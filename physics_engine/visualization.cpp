#include "app.hpp"
#include "physics.hpp"

#include <SFML/Graphics.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>

namespace lab {
namespace {
constexpr unsigned width = 960;
constexpr unsigned height = 640;
const sf::Color background(30, 31, 33);
const sf::Color divider(86, 89, 92);
const sf::Color wallColor(232, 232, 232);
const sf::Color platformColor(140, 148, 157);
const sf::Color regularColor(91, 207, 142);
const sf::Color fastColor(245, 169, 79);
const sf::Color projectileColor(239, 106, 105);

struct Demo {
    explicit Demo(Scene selected) : scene(selected), world(selected) {}
    Scene scene;
    World world;
    bool paused = true;
    int contacts = 0, fastStatic = 0, fastSlow = 0;
    double accumulator = 0;

    void reset(double speed, double restitution, bool pause) {
        world = World(scene, speed, restitution);
        paused = pause;
        contacts = fastStatic = fastSlow = 0;
        accumulator = 0;
    }

    void advance(double dt, Mode mode, int substeps) {
        const auto stats = world.step(dt, mode, substeps);
        contacts += stats.contacts;
        fastStatic += stats.fastStaticContacts;
        fastSlow += stats.fastSlowContacts;

    }

    bool wallFinished() const {
        return scene == Scene::wall && (contacts || world.bodies()[1].x > passingX);
    }
};

struct Display {
    Mode mode = Mode::discrete;
    double speed = 2000, restitution = 0.8;
    int rate = 60;
    bool focusWall = true;
    Demo wall{Scene::wall};
    Demo lower{Scene::arena};

    void reset() {
        wall.reset(speed, restitution, true);
        lower.reset(speed, restitution, false);
    }

    void advance(Demo& demo) const {
        demo.advance(1.0 / rate, mode, 240 / rate);
    }

    void update(Demo& demo, double elapsed) const {
        if (demo.paused) return;
        const double step = 1.0 / rate;
        demo.accumulator += std::min(elapsed, 0.1);
        while (demo.accumulator >= step) {
            demo.accumulator -= step;
            advance(demo);
            if (demo.wallFinished()) {
                demo.paused = true;
                demo.accumulator = 0;
                break;
            }
        }
    }

    Demo& focused() { return focusWall ? wall : lower; }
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

    constexpr double scale = 1.08;
    auto lowerX = [](double x) { return static_cast<float>(45 + x * scale); };
    auto lowerY = [](double y) { return static_cast<float>(150 + y * scale); };
    for (const auto& body : view.lower.world.bodies()) {
        const float x = lowerX(body.x), y = lowerY(body.y);
        const float a = static_cast<float>(body.halfWidth * scale);
        const float b = static_cast<float>(body.halfHeight * scale);
        if (x - a < 0 || x + a > width || y - b < 310 || y + b > height) continue;
        if (body.inverseMass == 0) rectangle(target, x - a, y - b, 2 * a, 2 * b, platformColor);
        else circle(target, x, y, a, body.fast ? fastColor : regularColor);
    }
}

std::string status(const Display& view) {
    std::ostringstream title;
    title << "Collision Lab | " << modeName(view.mode) << ' ' << view.rate << " Hz";
    if (view.mode == Mode::multiRate) title << "/240 Hz";
    title << " | " << (view.focusWall ? "Wall" : sceneName(view.lower.scene))
          << " | " << std::fixed << std::setprecision(0) << view.speed << " px/s, e="
          << std::setprecision(1) << view.restitution;
    if (view.wall.contacts) title << " | Hit";
    else if (view.wall.wallFinished()) title << " | Tunneling";
    if (!view.focusWall) title << " | Fast contacts " << view.lower.fastStatic + view.lower.fastSlow;
    title << " | 1-3 modes, N step";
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
    window.setFramerateLimit(60);
    window.setKeyRepeatEnabled(false);

    Display view;
    view.reset();
    auto last = std::chrono::steady_clock::now();
    std::string lastTitle;
    while (window.isOpen()) {
        sf::Event event{};
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed) window.close();
            if (event.type != sf::Event::KeyPressed) continue;
            bool reset = true;
            switch (event.key.code) {
                case sf::Keyboard::Escape: window.close(); reset = false; break;
                case sf::Keyboard::Num1: view.mode = Mode::discrete; break;
                case sf::Keyboard::Num2: view.mode = Mode::ccd; break;
                case sf::Keyboard::Num3: view.mode = Mode::multiRate; break;
                case sf::Keyboard::W: view.focusWall = true; reset = false; break;
                case sf::Keyboard::A: case sf::Keyboard::S:
                    view.focusWall = false;
                    view.lower.scene = event.key.code == sf::Keyboard::A ? Scene::arena : Scene::stack;
                    view.lower.reset(view.speed, view.restitution, false);
                    reset = false;
                    break;
                case sf::Keyboard::F: view.rate = view.rate == 60 ? 120 : 60; break;
                case sf::Keyboard::Hyphen: view.speed = std::max(500.0, view.speed - 500); break;
                case sf::Keyboard::Equal: case sf::Keyboard::Add:
                    view.speed = std::min(8000.0, view.speed + 500); break;
                case sf::Keyboard::LBracket: view.restitution = std::max(0.0, view.restitution - 0.1); break;
                case sf::Keyboard::RBracket: view.restitution = std::min(1.0, view.restitution + 0.1); break;
                case sf::Keyboard::R: break;
                case sf::Keyboard::N: {
                    auto& demo = view.focused();
                    demo.paused = true;
                    if (!demo.wallFinished()) view.advance(demo);
                    reset = false;
                    break;
                }
                case sf::Keyboard::Space: {
                    auto& demo = view.focused();
                    if (demo.wallFinished()) demo.reset(view.speed, view.restitution, false);
                    else demo.paused = !demo.paused;
                    reset = false;
                    break;
                }
                default: reset = false; break;
            }
            if (reset) view.reset();
        }

        if (!window.isOpen()) break;
        const auto now = std::chrono::steady_clock::now();
        const double elapsed = std::chrono::duration<double>(now - last).count();
        last = now;
        view.update(view.wall, elapsed);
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

    for (const auto& [mode, tag] : std::array{
            std::pair{Mode::discrete, "dcd"}, std::pair{Mode::ccd, "ccd"}, std::pair{Mode::multiRate, "multi"}}) {
        Display view;
        view.mode = mode;
        view.reset();
        save(view, std::string(tag) + "_0");
        view.advance(view.wall);
        save(view, std::string(tag) + "_1");
    }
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



