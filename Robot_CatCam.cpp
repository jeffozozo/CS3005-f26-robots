#include "RobotBase.h"
#include <algorithm>
#include <cmath>

class CatCam : public RobotBase
{
private:
    int m_radar = 0;
    int m_next_scan = 1;
    int m_search_scans = 0;
    int m_target_row = -1, m_target_col = -1;
    int m_last_enemy_row = -1, m_last_enemy_col = -1;
    int m_enemy_age = 100;
    int m_failed_row = -1, m_failed_col = -1;
    int m_expected_row = -1, m_expected_col = -1;
    bool m_follow_target = false;
    bool m_move_pending = false;
    std::vector<RadarObj> m_obstacles;
    std::vector<RadarObj> m_visible;
    std::vector<std::pair<int, int>> m_history;

    bool inBounds(int row, int col) const
    {
        return row >= 0 && row < m_board_row_max &&
               col >= 0 && col < m_board_col_max;
    }

    int distance(int r1, int c1, int r2, int c2) const
    {
        return std::max(std::abs(r1 - r2), std::abs(c1 - c2));
    }

    bool safeCell(int row, int col) const
    {
        if (!inBounds(row, col) || (row == m_failed_row && col == m_failed_col))
            return false;
        for (const RadarObj& obj : m_obstacles)
            if (obj.m_row == row && obj.m_col == col)
                return false;
        for (const RadarObj& obj : m_visible)
            if (obj.m_row == row && obj.m_col == col)
                return false;
        return true;
    }

    void rememberObstacle(const RadarObj& obj)
    {
        for (const RadarObj& known : m_obstacles)
            if (known.m_row == obj.m_row && known.m_col == obj.m_col)
                return;
        m_obstacles.push_back(obj);
    }

    // Count visible opponents along the same railgun trajectory.
    int countHits(int row, int col, const RadarObj& target) const
    {
        int dr = target.m_row - row;
        int dc = target.m_col - col;
        int length = std::max(std::abs(dr), std::abs(dc));
        if (length == 0)
            return 0;
        int hits = 0;
        for (const RadarObj& obj : m_visible)
        {
            if (obj.m_type != 'R')
                continue;
            int step = std::abs(dr) >= std::abs(dc) ?
                obj.m_row - row : obj.m_col - col;
            if ((std::abs(dr) >= std::abs(dc) ? dr : dc) < 0)
                step = -step;
            if (step <= 0)
                continue;
            int r = static_cast<int>(std::round(row + static_cast<double>(dr) * step / length));
            int c = static_cast<int>(std::round(col + static_cast<double>(dc) * step / length));
            if (r == obj.m_row && c == obj.m_col)
                hits++;
        }
        return hits;
    }

    int moveScore(int row, int col, int next_row, int next_col) const
    {
        int visits = 0;
        for (const auto& position : m_history)
            if (position.first == next_row && position.second == next_col)
                visits++;
        int score = -4 * visits;
        // Keep space from the last observed opponent when it was nearby.
        if (m_enemy_age <= 3 && distance(row, col, m_last_enemy_row, m_last_enemy_col) <= 5)
            score += 6 * (distance(next_row, next_col, m_last_enemy_row, m_last_enemy_col) -
                          distance(row, col, m_last_enemy_row, m_last_enemy_col));
        int edge = std::min(std::min(next_row, m_board_row_max - 1 - next_row),
                            std::min(next_col, m_board_col_max - 1 - next_col));
        score += std::min(edge, 3);
        return score;
    }

public:
    CatCam() : RobotBase(2, 5, railgun)
    {
        m_name = "CatCam";
    }

    void get_radar_direction(int& radar_direction) override
    {
        int row, col;
        get_current_location(row, col);
        if (m_move_pending)
        {
            if (row != m_expected_row || col != m_expected_col)
            {
                m_failed_row = m_expected_row;
                m_failed_col = m_expected_col;
            }
            else
            {
                m_failed_row = -1;
                m_failed_col = -1;
            }
            m_move_pending = false;
        }
        if (m_history.empty() || m_history.back() != std::make_pair(row, col))
        {
            m_history.push_back(std::make_pair(row, col));
            if (m_history.size() > 24)
                m_history.erase(m_history.begin());
        }
        if (m_enemy_age < 100)
            m_enemy_age++;

        // Keep scanning a direction while it contains a target.
        if (!m_follow_target)
        {
            if (m_search_scans == 0 && get_move_speed() > 0)
                m_radar = 0;
            else
            {
                for (int i = 0; i < 8; i++)
                {
                    m_radar = m_next_scan;
                    m_next_scan = m_next_scan % 8 + 1;
                    if (inBounds(row + directions[m_radar].first,
                                 col + directions[m_radar].second))
                        break;
                }
            }
            m_search_scans = (m_search_scans + 1) % 4;
        }
        radar_direction = m_radar;
    }

    void process_radar_results(const std::vector<RadarObj>& radar_results) override
    {
        m_visible = radar_results;
        m_target_row = -1;
        m_target_col = -1;
        int row, col;
        get_current_location(row, col);
        int best_hits = 0;
        int best_distance = 0;
        for (const RadarObj& obj : m_visible)
        {
            if (!inBounds(obj.m_row, obj.m_col))
                continue;
            if (obj.m_type == 'M' || obj.m_type == 'P' ||
                obj.m_type == 'F' || obj.m_type == 'X')
                rememberObstacle(obj);
            if (obj.m_type != 'R')
                continue;
            int range = distance(row, col, obj.m_row, obj.m_col);
            if (range == 0)
                continue;
            int hits = countHits(row, col, obj);
            if (hits > best_hits || (hits == best_hits && range < best_distance))
            {
                best_hits = hits;
                best_distance = range;
                m_target_row = obj.m_row;
                m_target_col = obj.m_col;
            }
        }
        bool found = m_target_row != -1;
        if (found)
        {
            m_last_enemy_row = m_target_row;
            m_last_enemy_col = m_target_col;
            m_enemy_age = 0;
        }
        else if (m_follow_target)
            m_search_scans = 0;
        m_follow_target = found;
    }

    bool get_shot_location(int& shot_row, int& shot_col) override
    {
        if (m_target_row == -1)
            return false;
        shot_row = m_target_row;
        shot_col = m_target_col;
        return true;
    }

    void get_move_direction(int& direction, int& steps) override
    {
        direction = 0;
        steps = 0;
        if (m_target_row != -1 || get_move_speed() == 0)
            return;
        int row, col;
        get_current_location(row, col);
        int best_score = -100000;
        // Only enter cells covered by this turn's radar.
        if (m_radar == 0)
        {
            for (int d = 1; d <= 8; d++)
            {
                int r = row + directions[d].first;
                int c = col + directions[d].second;
                if (!safeCell(r, c))
                    continue;
                int score = moveScore(row, col, r, c);
                if (score > best_score)
                {
                    best_score = score;
                    direction = d;
                    steps = 1;
                }
            }
        }
        else if (m_search_scans == 0)
        {
            // Move along the scanned center line after a sweep of empty scans.
            for (int step = 1; step <= get_move_speed(); step++)
            {
                int r = row + step * directions[m_radar].first;
                int c = col + step * directions[m_radar].second;
                if (!safeCell(r, c))
                    break;
                int score = moveScore(row, col, r, c) + step;
                if (score > best_score)
                {
                    best_score = score;
                    direction = m_radar;
                    steps = step;
                }
            }
            if (best_score < 0)
                direction = steps = 0;
        }
        if (steps > 0)
        {
            m_expected_row = row + steps * directions[direction].first;
            m_expected_col = col + steps * directions[direction].second;
            m_move_pending = true;
        }
        else
        {
            // A failed move is only a temporary restriction.
            m_failed_row = -1;
            m_failed_col = -1;
        }
    }
};

extern "C" RobotBase* create_robot()
{
    return new CatCam();
}