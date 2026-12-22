// Map.h：地图的读取、保存，以及机器人“行走”（环境交互）
#ifndef MAP_H
#define MAP_H

#include <algorithm>
#include <fstream>
#include <iostream>
#include <queue>
#include <string>
#include <utility>
#include <vector>

constexpr int MAX_R = 50;
constexpr int MAX_C = 50;
constexpr int ACTIONS = 4;

constexpr char WALL = '#';
constexpr char FREE = '.';
constexpr char START = 'S';
constexpr char GOAL = 'G';

// 动作编号：0=上，1=下，2=左，3=右
const int DR[ACTIONS] = {-1, 1, 0, 0};
const int DC[ACTIONS] = {0, 0, -1, 1};

struct Map {
    int rows = 0, cols = 0;
    char grid[MAX_R][MAX_C]{};  // 题目要求的二维字符数组
    int sr = -1, sc = -1;       // 起点
    int gr = -1, gc = -1;       // 终点
};

// 从文本文件读取地图，并检查格式是否合法
inline bool loadMap(const std::string& path, Map& m) {
    std::ifstream fin(path);
    if (!fin) {
        std::cerr << "[ERROR] Cannot open map file: " << path << "\n";
        return false;
    }
    if (!(fin >> m.rows >> m.cols)) {
        std::cerr << "[ERROR] Map header must be: rows cols\n";
        return false;
    }
    if (m.rows <= 0 || m.rows > MAX_R || m.cols <= 0 || m.cols > MAX_C) {
        std::cerr << "[ERROR] Map size out of range (max " << MAX_R << "x"
                  << MAX_C << ")\n";
        return false;
    }

    int startCount = 0, goalCount = 0;
    for (int r = 0; r < m.rows; ++r) {
        std::string line;
        if (!(fin >> line)) {
            std::cerr << "[ERROR] Missing map row " << (r + 1) << "\n";
            return false;
        }
        if (static_cast<int>(line.size()) != m.cols) {
            std::cerr << "[ERROR] Row " << (r + 1) << " length is "
                      << line.size() << ", expected " << m.cols << "\n";
            return false;
        }
        for (int c = 0; c < m.cols; ++c) {
            char ch = line[c];
            if (ch != WALL && ch != FREE && ch != START && ch != GOAL) {
                std::cerr << "[ERROR] Invalid map char '" << ch << "' at ("
                          << r << "," << c << ")\n";
                return false;
            }
            m.grid[r][c] = ch;
            if (ch == START) {
                ++startCount;
                m.sr = r;
                m.sc = c;
            } else if (ch == GOAL) {
                ++goalCount;
                m.gr = r;
                m.gc = c;
            }
        }
    }
    if (startCount != 1 || goalCount != 1) {
        std::cerr << "[ERROR] Map must contain exactly one S and one G\n";
        return false;
    }
    return true;
}

// 把当前地图写回文本文件
inline bool saveMap(const std::string& path, const Map& m) {
    std::ofstream fout(path);
    if (!fout) {
        std::cerr << "[ERROR] Cannot write map file: " << path << "\n";
        return false;
    }
    fout << m.rows << ' ' << m.cols << '\n';
    for (int r = 0; r < m.rows; ++r) {
        for (int c = 0; c < m.cols; ++c) {
            fout << m.grid[r][c];
        }
        fout << '\n';
    }
    if (!fout) {
        std::cerr << "[ERROR] Failed while writing map file: " << path << "\n";
        return false;
    }
    return true;
}

// 机器人在 (r,c) 执行动作 action 的结果
struct StepResult {
    int nr, nc;        // 下一位置
    double reward;     // 即时奖励
    bool done;         // 是否到达终点
};

inline StepResult step(const Map& m, int r, int c, int action) {
    int nr = r + DR[action];
    int nc = c + DC[action];
    double reward = -1.0;  // 每走一步的代价

    if (nr < 0 || nr >= m.rows || nc < 0 || nc >= m.cols ||
        m.grid[nr][nc] == WALL) {
        // 撞墙或越界：原地不动，并额外惩罚
        nr = r;
        nc = c;
        reward -= 1.0;
    }

    bool done = (nr == m.gr && nc == m.gc);
    return {nr, nc, reward, done};
}

// BFS 求起点到终点的最短路径（坐标序列）；不可达返回空路径
inline std::vector<std::pair<int, int>> bfsPath(const Map& m) {
    int parentR[MAX_R][MAX_C];
    int parentC[MAX_R][MAX_C];
    for (int r = 0; r < m.rows; ++r) {
        for (int c = 0; c < m.cols; ++c) {
            parentR[r][c] = -1;
            parentC[r][c] = -1;
        }
    }

    std::queue<std::pair<int, int>> q;
    parentR[m.sr][m.sc] = m.sr;
    parentC[m.sr][m.sc] = m.sc;
    q.push({m.sr, m.sc});

    bool reached = false;
    while (!q.empty()) {
        auto [r, c] = q.front();
        q.pop();
        if (r == m.gr && c == m.gc) {
            reached = true;
            break;
        }

        for (int a = 0; a < ACTIONS; ++a) {
            int nr = r + DR[a], nc = c + DC[a];
            if (nr < 0 || nr >= m.rows || nc < 0 || nc >= m.cols) continue;
            if (m.grid[nr][nc] == WALL || parentR[nr][nc] != -1) continue;
            parentR[nr][nc] = r;
            parentC[nr][nc] = c;
            q.push({nr, nc});
        }
    }
    if (!reached) return {};

    std::vector<std::pair<int, int>> path;
    int r = m.gr, c = m.gc;
    while (true) {
        path.push_back({r, c});
        if (r == m.sr && c == m.sc) break;
        int pr = parentR[r][c], pc = parentC[r][c];
        if (pr < 0 || pc < 0) return {};
        r = pr;
        c = pc;
    }
    std::reverse(path.begin(), path.end());
    return path;
}

// BFS 求起点到终点的最短步数；不可达返回 -1
inline int bfsShortest(const Map& m) {
    auto path = bfsPath(m);
    return path.empty() ? -1 : static_cast<int>(path.size()) - 1;
}

#endif  // MAP_H
