// main.cpp：负责调用地图、Q 表、Q-learning 三个模块，训练并把结果保存，
// 然后用保存到 TXT 的 Q 表寻路并输出行走路线。
//
// 编译： g++ -std=c++17 -O2 -Wall -Wextra main.cpp -o robot.exe
// 运行： ./robot.exe map.txt output

#include "Map.h"
#include "QLearning.h"
#include "QTable.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace std;

// 加载并校验训练记录 CSV
bool loadTrainingLog(const string& path) {
    ifstream fin(path);
    if (!fin) {
        cerr << "[ERROR] Cannot open training log: " << path << "\n";
        return false;
    }

    string line;
    if (!getline(fin, line)) {
        cerr << "[ERROR] Empty training log\n";
        return false;
    }
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line != "seed,episode,steps,success,epsilon,total_reward") {
        cerr << "[ERROR] Unexpected training log header: " << line << "\n";
        return false;
    }

    long long records = 0;
    long long successRecords = 0;
    long long sumSteps = 0;

    while (getline(fin, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;

        stringstream ss(line);
        vector<string> fields;
        string item;
        while (getline(ss, item, ',')) fields.push_back(item);
        if (fields.size() != 6) {
            cerr << "[ERROR] Invalid training log line: " << line << "\n";
            return false;
        }

        try {
            unsigned long seed = stoul(fields[0]);
            int ep = stoi(fields[1]);
            int steps = stoi(fields[2]);
            int success = stoi(fields[3]);
            double eps = stod(fields[4]);
            double total = stod(fields[5]);
            (void)seed;
            (void)eps;
            (void)total;
            if (ep <= 0 || steps < 0 || (success != 0 && success != 1)) {
                throw runtime_error("value out of range");
            }
            ++records;
            successRecords += success;
            sumSteps += steps;
        } catch (const exception&) {
            cerr << "[ERROR] Invalid training log values: " << line << "\n";
            return false;
        }
    }

    cout << "[Load training log] records=" << records
         << " success=" << successRecords << " total_steps=" << sumSteps
         << "\n";
    return true;
}

// 把相邻两步的位移转换成方向字母
char moveLetter(int dr, int dc) {
    if (dr == -1 && dc == 0) return 'U';
    if (dr == 1 && dc == 0) return 'D';
    if (dr == 0 && dc == -1) return 'L';
    if (dr == 0 && dc == 1) return 'R';
    return 'X';  // 撞墙，原地不动
}

// 把坐标路径转换成方向字符序列
string pathMoves(const vector<pair<int, int>>& path) {
    string moves;
    if (path.size() > 1) moves.reserve(path.size() - 1);
    for (size_t i = 1; i < path.size(); ++i) {
        int dr = path[i].first - path[i - 1].first;
        int dc = path[i].second - path[i - 1].second;
        moves += moveLetter(dr, dc);
    }
    return moves;
}

// 生成带路线标记的字符图：走过的可通行格标为 '*'
void makeRouteDisplay(const Map& m, const PathResult& res,
                      char display[MAX_R][MAX_C]) {
    for (int r = 0; r < m.rows; ++r) {
        for (int c = 0; c < m.cols; ++c) {
            display[r][c] = m.grid[r][c];
        }
    }
    for (const auto& pos : res.path) {
        int r = pos.first, c = pos.second;
        if (display[r][c] == FREE) display[r][c] = '*';
    }
}

// 输出寻路结果：坐标序列、方向序列，以及标出路线后的地图
void printRoute(const Map& m, const PathResult& res) {
    cout << "\n[Route] success=" << (res.success ? 1 : 0)
         << " steps=" << res.steps << " reward=" << res.totalReward << "\n";

    cout << "[Route] coordinates: ";
    for (size_t i = 0; i < res.path.size(); ++i) {
        if (i > 0) cout << " -> ";
        cout << '(' << res.path[i].first << ',' << res.path[i].second << ')';
    }
    cout << "\n";

    cout << "[Route] moves: " << pathMoves(res.path) << "\n";

    char display[MAX_R][MAX_C]{};
    makeRouteDisplay(m, res, display);
    cout << "[Route] map:\n";
    for (int r = 0; r < m.rows; ++r) {
        for (int c = 0; c < m.cols; ++c) cout << display[r][c];
        cout << '\n';
    }
}

// 把路线图、所走步数和 BFS 最短路径输出为 TXT 文件
bool saveRouteMap(const string& path, const Map& m, const PathResult& res,
                  int bfsShortest, const vector<pair<int, int>>& bfsRoute) {
    char display[MAX_R][MAX_C]{};
    makeRouteDisplay(m, res, display);

    ofstream fout(path);
    if (!fout) {
        cerr << "[ERROR] Cannot write route map: " << path << "\n";
        return false;
    }
    fout << "steps=" << res.steps << '\n';
    fout << "bfs_shortest=" << bfsShortest << '\n';
    fout << "bfs_path=";
    for (size_t i = 0; i < bfsRoute.size(); ++i) {
        if (i > 0) fout << " -> ";
        fout << '(' << bfsRoute[i].first << ',' << bfsRoute[i].second << ')';
    }
    fout << '\n';
    fout << "bfs_moves=" << pathMoves(bfsRoute) << '\n';
    fout << "map:\n";
    for (int r = 0; r < m.rows; ++r) {
        for (int c = 0; c < m.cols; ++c) fout << display[r][c];
        fout << '\n';
    }
    if (!fout) {
        cerr << "[ERROR] Failed while writing route map: " << path << "\n";
        return false;
    }
    return true;
}

// 读取用户输入的随机种子；直接回车或输入流结束则使用默认种子列表
bool readSeedFromInput(Config& cfg) {
    cout << "Enter random seed (nonnegative integer; press Enter for default seeds 1 2 3 4 5): ";
    cout.flush();

    string line;
    while (getline(cin, line)) {
        size_t begin = line.find_first_not_of(" \t\r\n");
        if (begin == string::npos) return false;  // 直接回车，使用默认种子
        size_t end = line.find_last_not_of(" \t\r\n");
        string token = line.substr(begin, end - begin + 1);

        bool digitsOnly = true;
        for (char ch : token) {
            if (ch < '0' || ch > '9') {
                digitsOnly = false;
                break;
            }
        }

        if (digitsOnly) {
            try {
                unsigned long long value = stoull(token);
                if (value <= numeric_limits<unsigned int>::max()) {
                    cfg.seeds.assign(1, static_cast<unsigned int>(value));
                    return true;
                }
            } catch (const exception&) {
                // 超出范围，按非法输入处理
            }
        }

        cout << "[INPUT ERROR] Seed must be an integer in [0, "
             << numeric_limits<unsigned int>::max()
             << "]. Try again (or press Enter for default seeds): ";
    }

    return false;  // 输入流结束，使用默认种子
}

int main(int argc, char* argv[]) {
    string mapPath = "map.txt";
    string outDir = "output";
    if (argc >= 2) mapPath = argv[1];
    if (argc >= 3) outDir = argv[2];

    Config cfg;

    // 在程序开始时读取用户输入的随机种子
    if (readSeedFromInput(cfg)) {
        cout << "[Seed] Using input seed: " << cfg.seeds.front() << "\n";
    } else {
        cout << "[Seed] Using default seeds: 1 2 3 4 5\n";
    }

    // 参数合法性检查
    if (!std::isfinite(cfg.alpha) || cfg.alpha <= 0.0 || cfg.alpha > 1.0 ||
        !std::isfinite(cfg.gamma) || cfg.gamma < 0.0 || cfg.gamma >= 1.0 ||
        !std::isfinite(cfg.epsilon) || cfg.epsilon < 0.0 ||
        cfg.epsilon > 1.0 || cfg.episodes <= 0 || cfg.maxSteps <= 0 ||
        cfg.seeds.empty()) {
        cerr << "[ERROR] Invalid configuration\n";
        return 1;
    }

    Map m;
    if (!loadMap(mapPath, m)) return 1;

    vector<pair<int, int>> bfsRoute = bfsPath(m);
    int shortest = bfsRoute.empty() ? -1 : static_cast<int>(bfsRoute.size()) - 1;
    if (shortest < 0) {
        cerr << "[ERROR] Goal is unreachable from start; check the map\n";
        return 1;
    }
    cout << "[Map] rows=" << m.rows << " cols=" << m.cols << " start=("
         << m.sr << "," << m.sc << ") goal=(" << m.gr << "," << m.gc
         << ") BFS=" << shortest << " steps\n";
    cout << "[Config] alpha=" << cfg.alpha << " gamma=" << cfg.gamma
         << " epsilon=" << cfg.epsilon << " episodes=" << cfg.episodes
         << " maxSteps=" << cfg.maxSteps << "\n";

    try {
        filesystem::create_directories(outDir);
    } catch (const filesystem::filesystem_error& e) {
        cerr << "[ERROR] Cannot create output directory: " << e.what() << "\n";
        return 1;
    }
    filesystem::path out(outDir);

    // 演示“地图保存”
    if (!saveMap((out / "map_copy.txt").string(), m)) return 1;

    // 保存本次运行的参数
    ofstream cfgOut((out / "config_used.txt").string());
    if (cfgOut) {
        cfgOut << "map=" << mapPath << '\n'
               << "alpha=" << cfg.alpha << '\n'
               << "gamma=" << cfg.gamma << '\n'
               << "epsilon=" << cfg.epsilon << '\n'
               << "episodes=" << cfg.episodes << '\n'
               << "maxSteps=" << cfg.maxSteps << '\n'
               << "seeds=";
        for (size_t i = 0; i < cfg.seeds.size(); ++i) {
            if (i > 0) cfgOut << ',';
            cfgOut << cfg.seeds[i];
        }
        cfgOut << '\n';
    }

    string logPath = (out / "training_log.csv").string();
    string evalPath = (out / "eval_results.csv").string();
    string qtablePath = (out / "qtable.txt").string();

    ofstream log(logPath);
    if (!log) {
        cerr << "[ERROR] Cannot write training log: " << logPath << "\n";
        return 1;
    }
    log << "seed,episode,steps,success,epsilon,total_reward\n";
    log << fixed << setprecision(6);

    ofstream evalOut(evalPath);
    if (!evalOut) {
        cerr << "[ERROR] Cannot write evaluation results: " << evalPath << "\n";
        return 1;
    }
    evalOut << "seed,bfs_shortest,success,steps,total_reward\n";
    evalOut << fixed << setprecision(6);

    int successfulSeeds = 0;
    long long successfulSteps = 0;

    for (unsigned int seed : cfg.seeds) {
        QTable qt{};
        vector<EpisodeRecord> history;
        trainQTable(m, cfg, seed, qt, history);

        // 显示并保存每个回合的步数和成功情况
        for (const EpisodeRecord& rec : history) {
            cout << "[Train] seed=" << seed << " ep=" << rec.episode
                 << " steps=" << rec.steps
                 << " success=" << (rec.success ? 1 : 0)
                 << " reward=" << rec.totalReward << '\n';
            log << seed << ',' << rec.episode << ',' << rec.steps << ','
                << (rec.success ? 1 : 0) << ',' << rec.epsilon << ','
                << rec.totalReward << '\n';
        }

        // 每个种子单独保存一份 Q 表 TXT
        string seedQPath =
            (out / ("qtable_seed" + to_string(seed) + ".txt")).string();
        if (!saveQTable(seedQPath, m, qt)) return 1;

        // 第一个种子的 Q 表另外保存为 qtable.txt，用于后面的寻路演示
        if (seed == cfg.seeds.front()) {
            if (!saveQTable(qtablePath, m, qt)) return 1;
        }

        // 用当前种子的 Q 表评估一次（关闭探索）
        mt19937 evalRng(seed ^ 0x9e3779b9u);
        PathResult res = findPath(m, qt, cfg.maxSteps, evalRng);

        evalOut << seed << ',' << shortest << ',' << (res.success ? 1 : 0)
                << ',' << res.steps << ',' << res.totalReward << '\n';

        if (res.success) {
            ++successfulSeeds;
            successfulSteps += res.steps;
        }

        cout << "[Eval] seed=" << seed << " success=" << (res.success ? 1 : 0)
             << " steps=" << res.steps << " reward=" << res.totalReward
             << " bfs=" << shortest << "\n";
    }

    log.close();
    evalOut.close();

    double successRate =
        static_cast<double>(successfulSeeds) / cfg.seeds.size();
    double avgSteps =
        successfulSeeds
            ? static_cast<double>(successfulSteps) / successfulSeeds
            : 0.0;

    cout << fixed << setprecision(3);
    cout << "\n[Summary] seeds=" << cfg.seeds.size()
         << " success_rate=" << successRate
         << " avg_steps_success=" << avgSteps << " bfs_shortest=" << shortest
         << " avg_gap=" << (successfulSeeds ? avgSteps - shortest : 0.0)
         << "\n";

    // 从 TXT 文件重新加载 Q 表，再用它寻路并输出路线
    QTable trained{};
    if (!loadQTable(qtablePath, m, trained)) return 1;
    cout << "\n[Load QTable] loaded trained Q table from: " << qtablePath
         << "\n";

    mt19937 routeRng(cfg.seeds.front() ^ 0x9e3779b9u);
    PathResult route = findPath(m, trained, cfg.maxSteps, routeRng);
    string routeMapPath = (out / "route_map.txt").string();
    if (!saveRouteMap(routeMapPath, m, route, shortest, bfsRoute)) return 1;
    printRoute(m, route);
    cout << "[Route] route map with steps and BFS shortest path saved to: "
         << routeMapPath << "\n";

    // 演示“训练记录加载与校验”
    if (!loadTrainingLog(logPath)) return 1;
    return 0;
}
