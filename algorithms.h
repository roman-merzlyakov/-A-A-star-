// algorithms.h - поиск в ширину (BFS) и A* на клеточном поле (ходы в 4 стороны)
#pragma once
#include <vector>
#include <climits>
#include <cstdlib>
#include <algorithm>
#include "grid.h"

struct Result {
    int length;          // длина кратчайшего пути, -1 если пути нет
    long long expanded;  // сколько вершин извлечено из очереди (раскрыто)
};

struct Node {
    int f;     // f = g + h
    int g;     // стоимость пути от старта
    int cell;  // номер клетки
};

// Рабочая память. Выделяется один раз, чтобы выделение памяти
// не попадало в измеряемое время.
struct Workspace {
    std::vector<int> dist;    // расстояние от старта
    std::vector<int> queue;   // очередь BFS
    std::vector<Node> heap;   // открытый список A* (двоичная куча)

    explicit Workspace(int cells) {
        dist.assign(cells, -1);
        queue.reserve(cells);
        heap.reserve(cells);
    }
};

const int DR[4] = {-1, 1, 0, 0};
const int DC[4] = {0, 0, -1, 1};

// ---------------------------------------------------------------- BFS
inline Result bfs(const Grid& g, Workspace& w) {
    const int n = g.n;
    long long expanded = 0;
    size_t head = 0;

    w.queue.clear();
    w.dist[g.start] = 0;
    w.queue.push_back(g.start);

    while (head < w.queue.size()) {
        int cur = w.queue[head++];
        ++expanded;
        if (cur == g.goal) {
            return {w.dist[cur], expanded};
        }
        int row = cur / n;
        int col = cur % n;
        for (int k = 0; k < 4; ++k) {
            int r = row + DR[k];
            int c = col + DC[k];
            if (r < 0 || r >= n || c < 0 || c >= n) continue;
            int next = r * n + c;
            if (g.wall[next] || w.dist[next] != -1) continue;
            w.dist[next] = w.dist[cur] + 1;
            w.queue.push_back(next);
        }
    }
    return {-1, expanded};
}

// ----------------------------------------------------------------- A*
// Сравнение для кучи: true, если a имеет МЕНЬШИЙ приоритет, чем b.
inline bool lowerPriorityTie(const Node& a, const Node& b) {
    if (a.f != b.f) return a.f > b.f;
    return a.g < b.g;  // при равных f раньше берём вершину с большим g
}
inline bool lowerPriorityPlain(const Node& a, const Node& b) {
    return a.f > b.f;  // равные f не различаем
}

inline int manhattan(int cell, int goal, int n) {
    return std::abs(cell / n - goal / n) + std::abs(cell % n - goal % n);
}

// preferLargeG = true  - при равных f выбирается вершина с большим g
// preferLargeG = false - равные f не различаются (для эксперимента)
inline Result astar(const Grid& g, Workspace& w, bool preferLargeG = true) {
    const int n = g.n;
    long long expanded = 0;
    auto cmp = preferLargeG ? lowerPriorityTie : lowerPriorityPlain;

    w.heap.clear();
    w.dist[g.start] = 0;
    w.heap.push_back({manhattan(g.start, g.goal, n), 0, g.start});

    while (!w.heap.empty()) {
        std::pop_heap(w.heap.begin(), w.heap.end(), cmp);
        Node cur = w.heap.back();
        w.heap.pop_back();

        if (cur.g > w.dist[cur.cell]) continue;  // устаревшая запись в куче
        ++expanded;
        if (cur.cell == g.goal) {
            return {cur.g, expanded};
        }
        int row = cur.cell / n;
        int col = cur.cell % n;
        for (int k = 0; k < 4; ++k) {
            int r = row + DR[k];
            int c = col + DC[k];
            if (r < 0 || r >= n || c < 0 || c >= n) continue;
            int next = r * n + c;
            if (g.wall[next]) continue;
            int ng = cur.g + 1;
            if (ng < w.dist[next]) {
                w.dist[next] = ng;
                w.heap.push_back({ng + manhattan(next, g.goal, n), ng, next});
                std::push_heap(w.heap.begin(), w.heap.end(), cmp);
            }
        }
    }
    return {-1, expanded};
}

// Подготовка массива расстояний перед запуском (в измерение не входит).
inline void resetForBfs(Workspace& w)   { std::fill(w.dist.begin(), w.dist.end(), -1); }
inline void resetForAstar(Workspace& w) { std::fill(w.dist.begin(), w.dist.end(), INT_MAX); }
