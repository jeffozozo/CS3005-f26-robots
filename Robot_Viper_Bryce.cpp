#include "RobotBase.h"
#include <vector>
#include <set>
#include <utility>
#include <cmath>
#include <cstdlib>
#include <algorithm>

class Robot_Viper : public RobotBase {
private:
    int m_scan_dir = 1;
    bool m_locked = false;
    int m_target_r = -1;
    int m_target_c = -1;
    std::set<std::pair<int, int>> m_blocked;

    bool is_safe(int r, int c) const {
        if (r < 0 || r >= m_board_row_max || c < 0 || c >= m_board_col_max) return false;
        return m_blocked.find({r, c}) == m_blocked.end();
    }

public:
    Robot_Viper() : RobotBase(3, 4, railgun) {}

    void get_radar_direction(int& radar_direction) override {
        radar_direction = m_scan_dir;
        if (!m_locked) {
            m_scan_dir = (m_scan_dir % 8) + 1;
        }
    }

    void process_radar_results(const std::vector<RadarObj>& radar_results) override {
        int my_r, my_c;
        get_current_location(my_r, my_c);

        m_target_r = -1;
        m_target_c = -1;
        m_locked = false;
        int best_dist = 9999;

        for (const auto& obj : radar_results) {
            if (obj.m_type == 'M' || obj.m_type == 'P' || obj.m_type == 'F') {
                m_blocked.insert({obj.m_row, obj.m_col});
            } else if (obj.m_type == 'R') {
                int dist = std::abs(obj.m_row - my_r) + std::abs(obj.m_col - my_c);
                if (dist < best_dist) {
                    best_dist = dist;
                    m_target_r = obj.m_row;
                    m_target_c = obj.m_col;
                    m_locked = true;
                }
            }
        }
    }

    bool get_shot_location(int& shot_row, int& shot_col) override {
        if (m_target_r == -1 || m_target_c == -1) return false;

        int my_r, my_c;
        get_current_location(my_r, my_c);

        int dr = m_target_r - my_r;
        int dc = m_target_c - my_c;

        if (dr == 0 || dc == 0 || std::abs(dr) == std::abs(dc)) {
            shot_row = m_target_r;
            shot_col = m_target_c;
            return true;
        }
        return false;
    }

    void get_move_direction(int& direction, int& distance) override {
        int my_r, my_c;
        get_current_location(my_r, my_c);
        int speed = get_move_speed();

        if (m_target_r != -1 && m_target_c != -1) {
            int dr = (m_target_r > my_r) ? 1 : (m_target_r < my_r) ? -1 : 0;
            int dc = (m_target_c > my_c) ? 1 : (m_target_c < my_c) ? -1 : 0;

            for (int dir = 1; dir <= 8; ++dir) {
                if (directions[dir].first == dr && directions[dir].second == dc) {
                    if (is_safe(my_r + dr, my_c + dc)) {
                        direction = dir;
                        distance = speed;
                        return;
                    }
                }
            }
        }

        for (int i = 0; i < 8; ++i) {
            int dir = ((m_scan_dir + i) % 8) + 1;
            int nr = my_r + directions[dir].first;
            int nc = my_c + directions[dir].second;
            if (is_safe(nr, nc)) {
                direction = dir;
                distance = 1;
                return;
            }
        }

        direction = 0;
        distance = 0;
    }
};

extern "C" RobotBase* create_robot() {
    return new Robot_Viper();
}