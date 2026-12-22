// QLearning.h：Q-learning 的训练实现，以及用训练好的 Q 表进行寻路
#ifndef QLEARNING_H
#define QLEARNING_H

#include "QTable.h"

#include <algorithm>
#include <cmath>
#include <random>
#include <utility>
#include <vector>

// 训练参数
struct Config {
    double alpha = 0.2;           // 学习率
    double gamma = 0.9;           // 折扣因子
    double epsilon = 0.2;         // 固定探索率
    int episodes = 3000;          // 每个种子的训练回合数
    int maxSteps = 200;           // 每回合最大步数
    std::vector<unsigned int> seeds = {1, 2, 3, 4, 5};  // 固定随机种子
};

// 一个训练回合的记录，用于输出和保存训练日志
struct EpisodeRecord {
    int episode = 0;
    int steps = 0;
    bool success = false;
    double epsilon = 0.0;
    double totalReward = 0.0;
};

// 下一状态所有动作中最大的 Q 值
inline double maxQ(const QTable& qt, int r, int c) {
    double best = qt.q[r][c][0];
    for (int a = 1; a < ACTIONS; ++a) {
        best = std::max(best, qt.q[r][c][a]);
    }
    return best;
}

// 贪心动作；并列时随机选一个
inline int bestAction(const QTable& qt, int r, int c, std::mt19937& rng) {
    double best = maxQ(qt, r, c);
    int candidates[ACTIONS];
    int count = 0;
    for (int a = 0; a < ACTIONS; ++a) {
        if (std::fabs(qt.q[r][c][a] - best) <= 1e-12) {
            candidates[count++] = a;
        }
    }
    std::uniform_int_distribution<int> pick(0, count - 1);
    return candidates[pick(rng)];
}

// ε-greedy：以 epsilon 概率随机探索，否则贪心
inline int epsilonGreedy(const QTable& qt, int r, int c, double epsilon,
                         std::mt19937& rng) {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    if (u(rng) < epsilon) {
        std::uniform_int_distribution<int> pick(0, ACTIONS - 1);
        return pick(rng);
    }
    return bestAction(qt, r, c, rng);
}

// 用一个固定的随机种子训练 Q 表。
// 每次调用都从全 0 的 Q 表开始；history 返回每个回合的记录。
inline void trainQTable(const Map& m, const Config& cfg, unsigned int seed,
                        QTable& qt, std::vector<EpisodeRecord>& history) {
    qt = QTable{};  // 每个种子独立训练；如需从旧 Q 表继续，可注释掉这一行
    history.clear();
    history.reserve(cfg.episodes);

    std::mt19937 rng(seed);  // 每个种子只初始化一次随机数生成器

    for (int ep = 1; ep <= cfg.episodes; ++ep) {
        int r = m.sr, c = m.sc;
        int steps = 0;
        bool success = false;
        double totalReward = 0.0;

        for (int t = 1; t <= cfg.maxSteps; ++t) {
            int a = epsilonGreedy(qt, r, c, cfg.epsilon, rng);
            StepResult res = step(m, r, c, a);

            double target;
            if (res.done) {
                // 到达终点：不再计算后续价值
                target = res.reward;
            } else {
                // 非终点：正常 bootstrap。
                // 若本回合因 maxSteps 被截断，最后一步仍按非终点处理。
                target = res.reward + cfg.gamma * maxQ(qt, res.nr, res.nc);
            }

            double& cur = qt.q[r][c][a];
            cur += cfg.alpha * (target - cur);

            totalReward += res.reward;
            steps = t;
            r = res.nr;
            c = res.nc;
            if (res.done) {
                success = true;
                break;
            }
        }

        history.push_back({ep, steps, success, cfg.epsilon, totalReward});
    }
}

// 使用训练好的 Q 表寻路（不再探索，只做贪心选择）
struct PathResult {
    bool success = false;
    int steps = 0;
    double totalReward = 0.0;
    std::vector<std::pair<int, int>> path;
};

inline PathResult findPath(const Map& m, const QTable& qt, int maxSteps,
                           std::mt19937& rng) {
    PathResult res;
    res.path.push_back({m.sr, m.sc});

    int r = m.sr, c = m.sc;
    for (int t = 1; t <= maxSteps; ++t) {
        int a = bestAction(qt, r, c, rng);  // ε = 0
        StepResult s = step(m, r, c, a);
        res.totalReward += s.reward;
        res.steps = t;
        r = s.nr;
        c = s.nc;
        res.path.push_back({r, c});
        if (s.done) {
            res.success = true;
            break;
        }
    }
    return res;
}

#endif  // QLEARNING_H
