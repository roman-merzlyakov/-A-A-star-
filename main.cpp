// main.cpp - экспериментальное сравнение BFS и A* на клеточных полях
//
// Запуск:  ./bench            полный эксперимент (results/results.csv, results/tiebreak.csv)
//          ./bench --quick    быстрая проверка (в 10 раз меньше наборов данных)
//          ./bench --demo     данные для иллюстрации (results/demo.txt)
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <random>
#include <string>
#include "algorithms.h"

using Clock = std::chrono::steady_clock;

// Накопитель статистики для одной серии измерений.
struct Stats {
    double sum = 0, sumSq = 0;
    void add(double x) { sum += x; sumSq += x * x; }
    double mean(int cnt) const { return sum / cnt; }
    double stddev(int cnt) const {
        double m = sum / cnt;
        double v = sumSq / cnt - m * m;
        return v > 0 ? std::sqrt(v) : 0.0;
    }
};

// Время одного запуска, мкс. Таймер вокруг ТОЛЬКО рабочей функции.
template <typename F>
double timeUs(F&& run, Result& out) {
    auto t0 = Clock::now();
    out = run();
    auto t1 = Clock::now();
    return std::chrono::duration<double, std::micro>(t1 - t0).count();
}

int setsFor(int n, bool quick) {
    int s = (n <= 100) ? 1000 : (n == 200 ? 500 : (n == 500 ? 200 : 100));
    return quick ? s / 10 : s;
}

Grid makeScenario(const std::string& name, int n, std::mt19937& rng) {
    if (name == "empty")    return makeEmpty(n);
    if (name == "random20") return makeRandom(n, 0.20, rng);
    if (name == "random30") return makeRandom(n, 0.30, rng);
    return makeTrap(n);  // "trap"
}

// Серия измерений: время и число раскрытых вершин обоих алгоритмов.
struct Series {
    int count = 0;
    Stats tb, ta, eb, ea;
    void add(double t1, double t2, long long e1, long long e2) {
        ++count;
        tb.add(t1); ta.add(t2); eb.add((double)e1); ea.add((double)e2);
    }
};

// Печать серии: среднее время BFS, sd, среднее время A*, sd, раскрытые BFS, раскрытые A*.
void printSeries(std::ostream& out, const Series& s) {
    if (s.count == 0) { out << "0,0,0,0,0,0"; return; }
    out << s.tb.mean(s.count) << ',' << s.tb.stddev(s.count) << ','
        << s.ta.mean(s.count) << ',' << s.ta.stddev(s.count) << ','
        << s.eb.mean(s.count) << ',' << s.ea.mean(s.count);
}

void runMain(bool quick) {
    const std::string scenarios[] = {"empty", "random20", "random30", "trap"};
    const int sizes[] = {10, 20, 50, 100, 200, 500, 1000};
    std::ofstream out("results/results.csv");
    // reach_* - наборы, где путь существует; none_* - наборы, где пути нет
    out << "scenario,n,sets,reach_count,"
           "reach_bfs_us,reach_bfs_sd,reach_astar_us,reach_astar_sd,reach_bfs_exp,reach_astar_exp,"
           "none_count,"
           "none_bfs_us,none_bfs_sd,none_astar_us,none_astar_sd,none_bfs_exp,none_astar_exp,"
           "mismatches\n";

    for (const std::string& sc : scenarios) {
        for (int n : sizes) {
            int sets = setsFor(n, quick);
            std::mt19937 rng(12345 + n);
            Workspace w(n * n);
            Series reach, none;
            int mismatches = 0;

            // прогрев (не учитывается)
            { Grid g = makeScenario(sc, n, rng);
              resetForBfs(w); bfs(g, w); resetForAstar(w); astar(g, w); }

            for (int s = 0; s < sets; ++s) {
                Grid g = makeScenario(sc, n, rng);   // генерация - вне таймера
                Result rb, ra;

                resetForBfs(w);                       // инициализация - вне таймера
                double t1 = timeUs([&] { return bfs(g, w); }, rb);
                resetForAstar(w);
                double t2 = timeUs([&] { return astar(g, w); }, ra);

                if (rb.length != ra.length) ++mismatches;
                if (rb.length >= 0) reach.add(t1, t2, rb.expanded, ra.expanded);
                else                none.add(t1, t2, rb.expanded, ra.expanded);
            }
            out << sc << ',' << n << ',' << sets << ',' << reach.count << ',';
            printSeries(out, reach);
            out << ',' << none.count << ',';
            printSeries(out, none);
            out << ',' << mismatches << '\n';
            std::cout << sc << " n=" << n << " done\n" << std::flush;
        }
    }
}

// Влияние правила разрешения равенства f в A* (только наборы, где путь есть).
void runTieBreak(bool quick) {
    const std::string scenarios[] = {"empty", "random20"};
    const int sizes[] = {10, 20, 50, 100, 200, 500, 1000};
    std::ofstream out("results/tiebreak.csv");
    out << "scenario,n,count,tie_us,tie_expanded,plain_us,plain_expanded\n";
    for (const std::string& sc : scenarios) {
        for (int n : sizes) {
            int sets = setsFor(n, quick);
            std::mt19937 rng(777 + n);
            Workspace w(n * n);
            Stats t1, t2, e1, e2;
            int cnt = 0;
            { Grid g = makeScenario(sc, n, rng); resetForAstar(w); astar(g, w); }
            for (int s = 0; s < sets; ++s) {
                Grid g = makeScenario(sc, n, rng);
                Result r1, r2;
                resetForAstar(w);
                double a = timeUs([&] { return astar(g, w, true); }, r1);
                resetForAstar(w);
                double b = timeUs([&] { return astar(g, w, false); }, r2);
                if (r1.length < 0) continue;
                ++cnt;
                t1.add(a); t2.add(b);
                e1.add((double)r1.expanded); e2.add((double)r2.expanded);
            }
            out << sc << ',' << n << ',' << cnt << ',' << t1.mean(cnt) << ',' << e1.mean(cnt)
                << ',' << t2.mean(cnt) << ',' << e2.mean(cnt) << '\n';
        }
    }
}

// Данные для рисунка: поле 40x40, обнаруженные клетки для BFS и A*.
void runDemo() {
    std::ofstream out("results/demo.txt");
    for (const std::string sc : {"random20", "trap"}) {
        std::mt19937 rng(42);
        int n = 40;
        Grid g = makeScenario(sc, n, rng);
        Workspace w(n * n);
        resetForBfs(w);   Result rb = bfs(g, w);
        std::vector<int> db = w.dist;
        resetForAstar(w); Result ra = astar(g, w);
        std::vector<int> da = w.dist;
        out << sc << ' ' << n << ' ' << g.start << ' ' << g.goal << ' '
            << rb.length << ' ' << rb.expanded << ' ' << ra.expanded << '\n';
        for (int i = 0; i < n * n; ++i) out << (int)g.wall[i];
        out << '\n';
        for (int i = 0; i < n * n; ++i) out << (db[i] != -1 ? 1 : 0);
        out << '\n';
        for (int i = 0; i < n * n; ++i) out << (da[i] != INT_MAX ? 1 : 0);
        out << '\n';
    }
}

int main(int argc, char** argv) {
    std::string mode = argc > 1 ? argv[1] : "";
    if (mode == "--demo") { runDemo(); return 0; }
    bool quick = (mode == "--quick");
    runMain(quick);
    runTieBreak(quick);
    return 0;
}
