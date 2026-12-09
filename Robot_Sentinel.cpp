// Robot_Sentinel
//
// Strategy: railgun sniper that digs into a corner.
//   * Railgun: unlimited ammo, shoots through everything, can hit any cell on the board.
//   * Armor 5 / Move 2: maximum damage reduction; it only needs to walk to a corner once.
//   * Corners cut the number of radar beams that can ever see us from 8 down to 3.
//   * Remembers every mound, pit, flamethrower and wreck it sees and never walks onto one.
//   * Always shoots a robot it can see this turn, choosing the shot line that hits the most robots.
//   * Remembers robots that sit still (campers, robots trapped in pits) and keeps shooting them
//     even when the radar is pointed elsewhere.

#include "RobotBase.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <map>
#include <utility>
#include <vector>

class Robot_Sentinel : public RobotBase
{
private:
    using Cell = std::pair<int, int>;

    struct Sighting
    {
        int row;
        int col;
        int last_seen;      // turn number of the last confirmation
        int stable;         // times seen again in the same cell
        int blind_shots;    // shots fired at it since the last confirmation
        bool in_pit;        // standing on a known pit: it can never leave
    };

    int m_turn = 0;
    int m_radar_dir = 1;
    int m_last_scanned[9] = {0};

    int m_seen_max_row = 0;     // largest coordinates ever observed - used to sanity check bounds
    int m_seen_max_col = 0;

    std::map<Cell, char> m_terrain;     // M, P, F, X cells we know about
    std::vector<Sighting> m_enemies;    // remembered robot positions
    std::vector<Cell> m_fresh;          // robots seen by this turn's radar

    Cell m_last_target{-1, -1};

    int m_corner = -1;          // 0..3 - which corner we are heading for
    int m_stuck = 0;            // turns we tried to move but did not
    int m_quiet = 0;            // turns since we last saw a live robot
    Cell m_last_pos{-1, -1};
    bool m_tried_move = false;

    // ------------------------------------------------------------------ board

    int rows() const
    {
        int r = (m_board_row_max > 0 && m_board_row_max < 100000) ? m_board_row_max : 0;
        return std::max(r, m_seen_max_row + 1);
    }

    int cols() const
    {
        int c = (m_board_col_max > 0 && m_board_col_max < 100000) ? m_board_col_max : 0;
        return std::max(c, m_seen_max_col + 1);
    }

    bool in_bounds(int r, int c) const
    {
        return r >= 0 && c >= 0 && r < rows() && c < cols();
    }

    void note_coordinate(int r, int c)
    {
        m_seen_max_row = std::max(m_seen_max_row, r);
        m_seen_max_col = std::max(m_seen_max_col, c);
    }

    Cell here()
    {
        int r = 0;
        int c = 0;
        get_current_location(r, c);
        return {r, c};
    }

    static int chebyshev(int r1, int c1, int r2, int c2)
    {
        return std::max(std::abs(r1 - r2), std::abs(c1 - c2));
    }

    // Cells covered by a 3-wide radar beam in a direction (1-8).
    std::vector<Cell> beam_cells(int r0, int c0, int dir) const
    {
        std::vector<Cell> cells;
        const int dr = directions[dir].first;
        const int dc = directions[dir].second;
        const int reach = std::max(rows(), cols());
        for (int k = 1; k <= reach; ++k)
        {
            const int r = r0 + k * dr;
            const int c = c0 + k * dc;
            Cell side_a;
            Cell side_b;
            if (dr == 0)
            {
                side_a = {r - 1, c};
                side_b = {r + 1, c};
            }
            else if (dc == 0)
            {
                side_a = {r, c - 1};
                side_b = {r, c + 1};
            }
            else
            {
                side_a = {r - dr, c};
                side_b = {r, c - dc};
            }
            for (const Cell& cell : {Cell{r, c}, side_a, side_b})
            {
                if (in_bounds(cell.first, cell.second) && !(cell.first == r0 && cell.second == c0))
                {
                    cells.push_back(cell);
                }
            }
        }
        return cells;
    }

    // The railgun's path from us through a target to the edge of the board.
    std::vector<Cell> shot_path(int r0, int c0, int tr, int tc) const
    {
        std::vector<Cell> path;
        const int dr = tr - r0;
        const int dc = tc - c0;
        const int steps = std::max(std::abs(dr), std::abs(dc));
        if (steps == 0)
        {
            return path;
        }
        const int limit = rows() + cols();
        for (int k = 1; k <= limit; ++k)
        {
            const int r = r0 + static_cast<int>(std::lround(static_cast<double>(k) * dr / steps));
            const int c = c0 + static_cast<int>(std::lround(static_cast<double>(k) * dc / steps));
            if (!in_bounds(r, c))
            {
                break;
            }
            path.emplace_back(r, c);
        }
        return path;
    }

    // --------------------------------------------------------------- movement

    bool known_hazard(int r, int c) const
    {
        if (m_terrain.count({r, c}))
        {
            return true;    // mound, pit, flamethrower or wreck - never step there
        }
        for (const auto& e : m_enemies)
        {
            if (e.row == r && e.col == c && m_turn - e.last_seen <= 2)
            {
                return true;
            }
        }
        return false;
    }

    Cell corner_cell(int corner) const
    {
        return {(corner & 1) ? rows() - 1 : 0, (corner & 2) ? cols() - 1 : 0};
    }

    // Best open cell near our chosen corner.
    Cell goal_cell(const Cell& pos)
    {
        // Nobody in sight for a long time: the survivors are hiding outside our beams.
        // Relocate to the next corner (clockwise) to sweep a different part of the board.
        if (m_corner >= 0 && m_quiet >= 25)
        {
            static const int next_corner[4] = {2, 0, 3, 1};   // TL -> TR -> BR -> BL -> TL
            m_corner = next_corner[m_corner];
            m_quiet = 0;
        }

        if (m_corner < 0 || m_stuck >= 4)
        {
            // pick the nearest corner, but move on to another one if we keep getting stuck
            int best = -1;
            int best_dist = 1 << 30;
            for (int k = 0; k < 4; ++k)
            {
                if (m_stuck >= 4 && k == m_corner)
                {
                    continue;
                }
                const Cell cc = corner_cell(k);
                const int d = chebyshev(pos.first, pos.second, cc.first, cc.second);
                if (d < best_dist)
                {
                    best_dist = d;
                    best = k;
                }
            }
            m_corner = best;
            m_stuck = 0;
        }

        const Cell corner = corner_cell(m_corner);
        Cell best = pos;
        int best_score = 1 << 30;
        for (int r = corner.first - 3; r <= corner.first + 3; ++r)
        {
            for (int c = corner.second - 3; c <= corner.second + 3; ++c)
            {
                if (!in_bounds(r, c))
                {
                    continue;
                }
                if (known_hazard(r, c) && !(r == pos.first && c == pos.second))
                {
                    continue;
                }
                const int score = chebyshev(r, c, corner.first, corner.second) * 10 +
                                  chebyshev(r, c, pos.first, pos.second);
                if (score < best_score)
                {
                    best_score = score;
                    best = {r, c};
                }
            }
        }
        return best;
    }

    // How far we can safely go in a direction (stops before any known hazard).
    int safe_distance(const Cell& pos, int dir, int max_steps) const
    {
        int steps = 0;
        int r = pos.first;
        int c = pos.second;
        for (int i = 0; i < max_steps; ++i)
        {
            r += directions[dir].first;
            c += directions[dir].second;
            if (!in_bounds(r, c) || known_hazard(r, c))
            {
                break;
            }
            ++steps;
        }
        return steps;
    }

    // The move that gets us closest to the goal without touching a known hazard.
    // Returns {direction, distance}; {0, 0} means stay put.
    std::pair<int, int> plan_move(const Cell& pos)
    {
        const int speed = get_move_speed();
        if (speed <= 0)
        {
            return {0, 0};
        }

        const Cell goal = goal_cell(pos);
        const int current = chebyshev(pos.first, pos.second, goal.first, goal.second);
        if (current == 0)
        {
            return {0, 0};
        }

        int best_dir = 0;
        int best_dist = 0;
        int best_score = current * 100;     // must improve on standing still
        for (int dir = 1; dir <= 8; ++dir)
        {
            const int reach = safe_distance(pos, dir, speed);
            for (int d = 1; d <= reach; ++d)
            {
                const int r = pos.first + directions[dir].first * d;
                const int c = pos.second + directions[dir].second * d;
                // chebyshev first, manhattan as a tie breaker so we head straight in
                const int score = chebyshev(r, c, goal.first, goal.second) * 100 +
                                  std::abs(r - goal.first) + std::abs(c - goal.second);
                if (score < best_score)
                {
                    best_score = score;
                    best_dir = dir;
                    best_dist = d;
                }
            }
        }
        return {best_dir, best_dist};
    }

    bool at_goal(const Cell& pos)
    {
        return get_move_speed() <= 0 || plan_move(pos).first == 0;
    }

public:
    Robot_Sentinel() : RobotBase(2, 5, railgun)
    {
        m_name = "Sentinel";
    }

    void get_radar_direction(int& radar_direction) override
    {
        ++m_turn;
        const Cell pos = here();
        note_coordinate(pos.first, pos.second);

        // Did last turn's move fail? Count it so we can pick another corner.
        if (m_tried_move)
        {
            m_stuck = (pos == m_last_pos) ? m_stuck + 1 : 0;
        }
        m_tried_move = false;
        m_last_pos = pos;

        const int planned_dir = plan_move(pos).first;

        int best_dir = 0;
        double best_score = -1.0;
        for (int dir = 1; dir <= 8; ++dir)
        {
            const std::vector<Cell> cells = beam_cells(pos.first, pos.second, dir);
            if (cells.empty())
            {
                continue;   // pointing into a wall
            }

            const int staleness = std::min(m_turn - m_last_scanned[dir], 10);
            double score = static_cast<double>(cells.size()) * (1 + staleness);

            // Strongly prefer beams covering robots we saw recently.
            for (const auto& e : m_enemies)
            {
                const int age = m_turn - e.last_seen;
                if (age > 6 && e.stable == 0)
                {
                    continue;
                }
                if (std::find(cells.begin(), cells.end(), Cell{e.row, e.col}) != cells.end())
                {
                    score += 2000.0 / (1 + age);
                }
            }

            // Look where we are about to walk.
            if (dir == planned_dir && m_turn - m_last_scanned[dir] > 0)
            {
                score += 400.0;
            }

            if (score > best_score)
            {
                best_score = score;
                best_dir = dir;
            }
        }

        m_radar_dir = (best_dir == 0) ? 0 : best_dir;
        if (m_radar_dir != 0)
        {
            m_last_scanned[m_radar_dir] = m_turn;
        }
        radar_direction = m_radar_dir;
    }

    void process_radar_results(const std::vector<RadarObj>& radar_results) override
    {
        const Cell pos = here();
        m_fresh.clear();

        for (const auto& obj : radar_results)
        {
            note_coordinate(obj.m_row, obj.m_col);
        }

        for (const auto& obj : radar_results)
        {
            const Cell cell{obj.m_row, obj.m_col};
            switch (obj.m_type)
            {
                case 'M':
                case 'P':
                case 'F':
                case 'X':
                    m_terrain[cell] = obj.m_type;
                    break;
                case 'R':
                    if (cell != pos)
                    {
                        m_fresh.push_back(cell);
                    }
                    break;
                default:
                    break;
            }
        }

        m_quiet = m_fresh.empty() ? m_quiet + 1 : 0;

        // Forget robots that should have shown up in this scan but did not, and dead ones.
        std::vector<Cell> scanned;
        if (m_radar_dir == 0)
        {
            for (int dr = -1; dr <= 1; ++dr)
            {
                for (int dc = -1; dc <= 1; ++dc)
                {
                    scanned.emplace_back(pos.first + dr, pos.second + dc);
                }
            }
        }
        else
        {
            scanned = beam_cells(pos.first, pos.second, m_radar_dir);
        }

        m_enemies.erase(std::remove_if(m_enemies.begin(), m_enemies.end(), [&](const Sighting& e)
        {
            const Cell cell{e.row, e.col};
            const bool seen_now = std::find(m_fresh.begin(), m_fresh.end(), cell) != m_fresh.end();
            const bool was_scanned = std::find(scanned.begin(), scanned.end(), cell) != scanned.end();
            const auto terrain = m_terrain.find(cell);
            const bool wrecked = terrain != m_terrain.end() && terrain->second == 'X';
            const bool too_old = (m_turn - e.last_seen > 8) && e.stable == 0;
            return wrecked || too_old || (was_scanned && !seen_now);
        }), m_enemies.end());

        // Record what we just saw.
        for (const Cell& cell : m_fresh)
        {
            auto it = std::find_if(m_enemies.begin(), m_enemies.end(), [&](const Sighting& e)
            {
                return e.row == cell.first && e.col == cell.second;
            });
            const auto terrain = m_terrain.find(cell);
            const bool on_pit = terrain != m_terrain.end() && terrain->second == 'P';
            if (it != m_enemies.end())
            {
                it->stable += 1;
                it->last_seen = m_turn;
                it->blind_shots = 0;
                it->in_pit = it->in_pit || on_pit;
            }
            else
            {
                m_enemies.push_back({cell.first, cell.second, m_turn, 0, 0, on_pit});
            }
        }
    }

    bool get_shot_location(int& shot_row, int& shot_col) override
    {
        const Cell pos = here();

        // 1. Something visible right now: pick the line that hits the most robots.
        if (!m_fresh.empty())
        {
            Cell best = m_fresh.front();
            int best_score = -1;
            for (const Cell& target : m_fresh)
            {
                const std::vector<Cell> path = shot_path(pos.first, pos.second, target.first, target.second);
                int hits = 0;
                for (const Cell& other : m_fresh)
                {
                    if (std::find(path.begin(), path.end(), other) != path.end())
                    {
                        ++hits;
                    }
                }
                int score = hits * 1000;
                if (target == m_last_target)
                {
                    score += 500;   // keep pounding the robot we already damaged
                }
                auto it = std::find_if(m_enemies.begin(), m_enemies.end(), [&](const Sighting& e)
                {
                    return e.row == target.first && e.col == target.second;
                });
                if (it != m_enemies.end())
                {
                    score += std::min(it->stable, 5) * 20;  // campers are reliable targets
                }
                // slight preference for close robots: they are the most dangerous
                score += 50 - std::min(50, chebyshev(pos.first, pos.second, target.first, target.second));
                if (score > best_score)
                {
                    best_score = score;
                    best = target;
                }
            }
            shot_row = best.first;
            shot_col = best.second;
            m_last_target = best;
            return true;
        }

        // 2. Nothing visible. If we are not going anywhere, shooting is free:
        //    fire at a robot that we know sits still.
        if (at_goal(pos))
        {
            Sighting* best = nullptr;
            for (auto& e : m_enemies)
            {
                if (e.row == pos.first && e.col == pos.second)
                {
                    continue;
                }
                const int limit = e.in_pit ? 25 : (e.stable >= 2 ? 10 : (e.stable == 1 ? 4 : 0));
                if (e.blind_shots >= limit)
                {
                    continue;
                }
                if (!best || e.in_pit > best->in_pit || (e.in_pit == best->in_pit && e.stable > best->stable))
                {
                    best = &e;
                }
            }
            if (best)
            {
                best->blind_shots += 1;
                shot_row = best->row;
                shot_col = best->col;
                m_last_target = {best->row, best->col};
                return true;
            }
        }

        return false;
    }

    void get_move_direction(int& direction, int& distance) override
    {
        const Cell pos = here();
        const auto [dir, dist] = plan_move(pos);
        direction = dir;
        distance = dist;
        m_tried_move = (dir != 0 && dist > 0);
    }
};

extern "C" RobotBase* create_robot()
{
    return new Robot_Sentinel();
}
