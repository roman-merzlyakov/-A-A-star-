// grid.h - клеточное поле с препятствиями и генераторы тестовых данных
#pragma once
#include <vector>
#include <random>

// Поле n x n. Клетка с номером i = row * n + col.
// wall[i] == 1 - клетка занята препятствием.
struct Grid {
    int n;
    int start;
    int goal;
    std::vector<char> wall;
};

// Пустое поле. Старт - левый верхний угол, цель - правый нижний.
inline Grid makeEmpty(int n) {
    Grid g;
    g.n = n;
    g.start = 0;
    g.goal = n * n - 1;
    g.wall.assign(n * n, 0);
    return g;
}

// Случайное поле: каждая клетка занята с вероятностью p.
// Старт и цель всегда свободны.
inline Grid makeRandom(int n, double p, std::mt19937& rng) {
    Grid g = makeEmpty(n);
    std::uniform_real_distribution<double> dist(0.0, 1.0);
    for (int i = 0; i < n * n; ++i) {
        g.wall[i] = (dist(rng) < p) ? 1 : 0;
    }
    g.wall[g.start] = 0;
    g.wall[g.goal] = 0;
    return g;
}

// "Ловушка": вертикальная стена посередине поля с проходом у верхней границы.
// Старт и цель лежат на одной горизонтали по краям поля, поэтому эвристика
// (манхэттенское расстояние) ведёт прямо в стену, а реальный путь - в обход.
inline Grid makeTrap(int n) {
    Grid g;
    g.n = n;
    g.wall.assign(n * n, 0);
    int mid = n / 2;
    g.start = mid * n + 0;
    g.goal = mid * n + (n - 1);
    for (int row = 2; row < n; ++row) {
        g.wall[row * n + mid] = 1;
    }
    return g;
}
