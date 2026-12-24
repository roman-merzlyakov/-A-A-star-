// tests.cpp - проверка корректности BFS и A*
// Эталон: наивное релаксационное вычисление расстояний (без очередей и куч).
#include <iostream>
#include <random>
#include "algorithms.h"

int naiveDistance(const Grid& g) {
    const int n = g.n;
    const int INF = 1000000000;
    std::vector<int> d(n * n, INF);
    d[g.start] = 0;
    bool changed = true;
    while (changed) {
        changed = false;
        for (int cur = 0; cur < n * n; ++cur) {
            if (d[cur] == INF) continue;
            int row = cur / n, col = cur % n;
            for (int k = 0; k < 4; ++k) {
                int r = row + DR[k], c = col + DC[k];
                if (r < 0 || r >= n || c < 0 || c >= n) continue;
                int next = r * n + c;
                if (g.wall[next]) continue;
                if (d[cur] + 1 < d[next]) { d[next] = d[cur] + 1; changed = true; }
            }
        }
    }
    return d[g.goal] == INF ? -1 : d[g.goal];
}

int main() {
    int failed = 0, total = 0;
    auto check = [&](const Grid& g, const char* name) {
        Workspace w(g.n * g.n);
        resetForBfs(w);   Result rb = bfs(g, w);
        resetForAstar(w); Result ra = astar(g, w, true);
        resetForAstar(w); Result rp = astar(g, w, false);
        int ref = naiveDistance(g);
        ++total;
        if (rb.length != ref || ra.length != ref || rp.length != ref) {
            ++failed;
            std::cout << "FAIL " << name << ": ref=" << ref << " bfs=" << rb.length
                      << " astar=" << ra.length << " astar_plain=" << rp.length << "\n";
        }
    };

    // Известные ответы
    { Grid g = makeEmpty(10); Workspace w(100); resetForBfs(w);
      ++total; if (bfs(g, w).length != 18) { ++failed; std::cout << "FAIL empty 10\n"; } }
    { Grid g = makeEmpty(1); Workspace w(1); resetForBfs(w);
      ++total; if (bfs(g, w).length != 0) { ++failed; std::cout << "FAIL 1x1\n"; } }
    { Grid g = makeEmpty(3);                       // закрытая цель
      g.wall[1] = g.wall[3] = 1; check(g, "closed start"); }

    for (int n : {2, 3, 5, 8, 13, 21, 40}) { check(makeEmpty(n), "empty"); }
    for (int n : {4, 6, 10, 30, 41})        { check(makeTrap(n), "trap"); }

    std::mt19937 rng(2026);
    for (int iter = 0; iter < 3000; ++iter) {
        int n = 2 + iter % 30;
        double p = (iter % 7) * 0.08;   // 0 ... 0.48
        check(makeRandom(n, p, rng), "random");
    }
    std::cout << "tests: " << total << ", failed: " << failed << "\n";
    return failed == 0 ? 0 : 1;
}
