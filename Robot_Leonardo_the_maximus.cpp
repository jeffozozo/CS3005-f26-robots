#include "RobotBase.h"
#include "RadarObj.h"

#include <algorithm>
#include <cstdlib>
#include <limits>
#include <vector>

#ifndef BOT_MOVE
#define BOT_MOVE 2
#define BOT_SCAN 0
#define BOT_MOVE_POLICY 0
#define BOT_WEAPON grenade
#define BOT_START_SCAN 6
#endif

class Robot_Vanguard final : public RobotBase {
    int radar_direction = BOT_START_SCAN;
    int target_row = -1;
    int target_col = -1;
    // Remember static hazards so later moves can route around them.
    std::vector<RadarObj> known_hazards;
    std::vector<RadarObj> visible_robots;
    std::vector<RadarObj> visible_blockers;
    int last_target_row = -1, last_target_col = -1;

    bool in_bounds(int row, int col) const {
        return row >= 0 && col >= 0 && row < m_board_row_max && col < m_board_col_max;
    }

    static bool aligned(int row_delta, int col_delta) {
        return row_delta == 0 || col_delta == 0 ||
               std::abs(row_delta) == std::abs(col_delta);
    }

    bool remembered_hazard(int row, int col) const {
        for (const RadarObj& obj : known_hazards) {
            if (obj.m_row == row && obj.m_col == col) return true;
        }
        return false;
    }

    bool visible_robot_at(int row, int col) const {
        for (const RadarObj& obj : visible_blockers) {
            if (obj.m_row == row && obj.m_col == col) return true;
        }
        return false;
    }

public:
    Robot_Vanguard() : RobotBase(BOT_MOVE, 7 - BOT_MOVE, BOT_WEAPON) {
        m_name = "Leonardo the maximus";
    }

    void get_radar_direction(int& direction) override {
        if (BOT_SCAN == 1 && last_target_row >= 0) {
            int row, col;
            get_current_location(row, col);
            int dr = (last_target_row > row) - (last_target_row < row);
            int dc = (last_target_col > col) - (last_target_col < col);
            for (int i = 1; i <= 8; ++i) {
                if (directions[i].first == dr && directions[i].second == dc) {
                    direction = i;
                    return;
                }
            }
        }
        direction = radar_direction;
        radar_direction = radar_direction % 8 + 1;
    }

    void process_radar_results(const std::vector<RadarObj>& results) override {
        target_row = target_col = -1;
        last_target_row = last_target_col = -1;
        visible_robots.clear();
        visible_blockers.clear();
        int row, col;
        get_current_location(row, col);
        int closest = m_board_row_max + m_board_col_max;

        for (const RadarObj& obj : results) {
            if (!in_bounds(obj.m_row, obj.m_col) ||
                (obj.m_row == row && obj.m_col == col)) continue;

            if (obj.m_type == 'R' || obj.m_type == 'X') visible_blockers.push_back(obj);
            if (obj.m_type == 'R') {
                visible_robots.push_back(obj);
                int dr = obj.m_row - row;
                int dc = obj.m_col - col;
                int distance = std::max(std::abs(dr), std::abs(dc));
                if ((get_weapon() == grenade || aligned(dr, dc)) && distance < closest) {
                    closest = distance;
                    target_row = obj.m_row;
                    target_col = obj.m_col;
                    last_target_row = obj.m_row;
                    last_target_col = obj.m_col;
                }
            } else if (obj.m_type == 'M' || obj.m_type == 'P' || obj.m_type == 'F') {
                auto found = std::find_if(known_hazards.begin(), known_hazards.end(),
                    [&](const RadarObj& old) {
                        return old.m_row == obj.m_row && old.m_col == obj.m_col;
                    });
                if (found == known_hazards.end()) known_hazards.push_back(obj);
            }
        }
        if (get_weapon() == grenade && !visible_robots.empty()) {
            int best_hits = -1, best_distance = m_board_row_max + m_board_col_max;
            for (const RadarObj& enemy : visible_robots) {
                for (int row = std::max(0, enemy.m_row - 1); row <= std::min(m_board_row_max - 1, enemy.m_row + 1); ++row) {
                    for (int col = std::max(0, enemy.m_col - 1); col <= std::min(m_board_col_max - 1, enemy.m_col + 1); ++col) {
                        int hits = 0;
                        for (const RadarObj& other : visible_robots)
                            if (std::abs(other.m_row - row) <= 1 && std::abs(other.m_col - col) <= 1) ++hits;
                        int distance = std::max(std::abs(row - target_row), std::abs(col - target_col));
                        if (hits > best_hits || (hits == best_hits && distance < best_distance)) {
                            best_hits = hits;
                            best_distance = distance;
                            target_row = row;
                            target_col = col;
                        }
                    }
                }
            }
        }
    }

    bool get_shot_location(int& shot_row, int& shot_col) override {
        if (target_row < 0 || target_col < 0 ||
            !in_bounds(target_row, target_col)) return false;
        int row, col;
        get_current_location(row, col);
        int distance = std::max(std::abs(target_row - row), std::abs(target_col - col));
        if (get_weapon() == hammer && distance != 1) return false;
        if (get_weapon() == flamethrower && distance > 4) return false;
        if (get_weapon() != grenade && !aligned(target_row - row, target_col - col)) return false;
        shot_row = target_row;
        shot_col = target_col;
        return true;
    }

    void get_move_direction(int& direction, int& distance) override {
        direction = 0;
        distance = 0;
        const int speed = get_move_speed();
        if (speed <= 0 || m_board_row_max <= 0 || m_board_col_max <= 0) return;

        int row, col;
        get_current_location(row, col);
        if (BOT_MOVE_POLICY == 3) return;
        if (BOT_MOVE_POLICY == 2 && !visible_robots.empty()) return;
        int best_score = BOT_MOVE_POLICY == 1 ? std::numeric_limits<int>::max() : -1;
        int best_direction = 0;
        int best_distance = 0;

        for (int candidate = 1; candidate <= 8; ++candidate) {
            int steps = 0;
            int end_row = row;
            int end_col = col;
            for (int step = 1; step <= speed; ++step) {
                int next_row = row + directions[candidate].first * step;
                int next_col = col + directions[candidate].second * step;
                if (!in_bounds(next_row, next_col) ||
                    remembered_hazard(next_row, next_col) ||
                    visible_robot_at(next_row, next_col)) break;
                ++steps;
                end_row = next_row;
                end_col = next_col;
            }
            if (steps == 0) continue;

            int score = 0;
            if (!visible_robots.empty()) {
                int nearest = m_board_row_max + m_board_col_max;
                for (const RadarObj& enemy : visible_robots) {
                    nearest = std::min(nearest,
                        std::max(std::abs(enemy.m_row - end_row),
                                 std::abs(enemy.m_col - end_col)));
                }
                score = (BOT_MOVE_POLICY == 0 ? nearest : -nearest) * 16;
            }
            // When no enemy is visible, rotate exploration instead of repeating a path.
            score += (candidate + 8 - radar_direction) % 8;
            if (score > best_score) {
                best_score = score;
                best_direction = candidate;
                best_distance = steps;
            }
        }

        direction = best_direction;
        distance = best_distance;
    }
};

extern "C" RobotBase* create_robot() {
    return new Robot_Vanguard();
}
