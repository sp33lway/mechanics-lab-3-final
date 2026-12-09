#include "app.hpp"

#include <exception>
#include <iostream>
#include <string_view>

int main(int argc, char** argv) {
    try {
        // без аргументов запускаем обычное окно симуляции
        if (argc == 1) return lab::interactive(false);
        // первый аргумент выбирает команду, второй задаёт путь для вывода
        const std::string_view command = argv[1];
        if (command == "--check" && argc == 2) return lab::bench({}, false);
        if (command == "--bench" && argc <= 3) return lab::bench(argc == 3 ? argv[2] : "", true);
        if (command == "--capture" && argc == 3) return lab::capture(argv[2]);
        if (command == "--smoke-ui" && argc == 2) return lab::interactive(true);
        std::cerr << "Usage: lab3 [--check | --bench [CSV] | --capture DIR | --smoke-ui]\n";
        return 2;
    } catch (const std::exception& error) {
        // при ошибке выводим её причину в консоль
        std::cerr << "lab3: " << error.what() << '\n';
        return 1;
    }
}
