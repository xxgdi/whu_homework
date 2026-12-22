// QTable.h：Q 表的数据结构，以及 Q 表到 TXT 文件的保存/加载
#ifndef QTABLE_H
#define QTABLE_H

#include "Map.h"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

// Q 表：Q[行][列][动作]
struct QTable {
    double q[MAX_R][MAX_C][ACTIONS]{};
};

// 保存为独立的 TXT 文件：
//   第一行：行数 列数
//   之后每个格子一行，依次为 4 个动作的 Q 值
inline bool saveQTable(const std::string& path, const Map& m,
                       const QTable& qt) {
    std::ofstream fout(path);
    if (!fout) {
        std::cerr << "[ERROR] Cannot write Q table: " << path << "\n";
        return false;
    }
    fout << m.rows << ' ' << m.cols << '\n';
    fout << std::fixed << std::setprecision(17);
    for (int r = 0; r < m.rows; ++r) {
        for (int c = 0; c < m.cols; ++c) {
            for (int a = 0; a < ACTIONS; ++a) {
                if (a > 0) fout << ' ';
                fout << qt.q[r][c][a];
            }
            fout << '\n';
        }
    }
    if (!fout) {
        std::cerr << "[ERROR] Failed while writing Q table: " << path << "\n";
        return false;
    }
    return true;
}

// 从 TXT 文件加载 Q 表，并校验尺寸和数值是否合法
inline bool loadQTable(const std::string& path, const Map& m, QTable& qt) {
    std::ifstream fin(path);
    if (!fin) {
        std::cerr << "[ERROR] Cannot open Q table: " << path << "\n";
        return false;
    }

    int rows = 0, cols = 0;
    if (!(fin >> rows >> cols)) {
        std::cerr << "[ERROR] Bad Q table header\n";
        return false;
    }
    if (rows != m.rows || cols != m.cols) {
        std::cerr << "[ERROR] Q table size (" << rows << "x" << cols
                  << ") does not match map (" << m.rows << "x" << m.cols
                  << ")\n";
        return false;
    }

    QTable tmp{};  // 先读到临时表，全部成功后再覆盖，避免半加载
    for (int r = 0; r < m.rows; ++r) {
        for (int c = 0; c < m.cols; ++c) {
            for (int a = 0; a < ACTIONS; ++a) {
                double v = 0.0;
                if (!(fin >> v) || !std::isfinite(v)) {
                    std::cerr << "[ERROR] Bad Q value at (" << r << "," << c
                              << ") action " << a << "\n";
                    return false;
                }
                tmp.q[r][c][a] = v;
            }
        }
    }

    qt = tmp;
    return true;
}

#endif  // QTABLE_H
