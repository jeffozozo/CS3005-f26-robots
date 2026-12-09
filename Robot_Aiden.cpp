#include "RobotBase.h"
#include <vector>
#include <cstdlib>
#include <algorithm>

// Robot_Aiden: an armored railgun sniper.
//  - Stats: move 2, armor 5 (max armor), railgun (unlimited ammo, hits everything in a line).
//  - Stays still and fires every turn: at a robot it can see, at the last place it saw one,
//    or "blind" along lines that rake across the whole board.
//  - When it gets hit, it spends its next turn dodging 2 cells instead of shooting.
class Robot_Aiden : public RobotBase
{
private:
    struct Target
    {
        int row;
        int col;
    };

    std::vector<std::vector<char>> known;
    std::vector<Target> enemies;

    int last_row = -1;
    int last_col = -1;
    int last_age = 1000;

    int radar_index = 0;
    int sweep_index = 0;
    int prev_health = 100;
    bool was_hit = false;

    void make_map()
    {
        if (known.empty())
            known.assign(m_board_row_max, std::vector<char>(m_board_col_max, '.'));
    }

    bool on_board(int row, int col) const
    {
        return row >= 0 && row < m_board_row_max && col >= 0 && col < m_board_col_max;
    }

    static int sign_of(int value)
    {
        if (value > 0)
            return 1;
        if (value < 0)
            return -1;
        return 0;
    }

    static int distance(int r1, int c1, int r2, int c2)
    {
        return std::max(std::abs(r1 - r2), std::abs(c1 - c2));
    }

    void border_cell(int k, int& row, int& col)
    {
        int R = m_board_row_max;
        int C = m_board_col_max;
        if (k < C)
        {
            row = 0;
            col = k;
        }
        else if (k < C + R - 1)
        {
            row = k - C + 1;
            col = C - 1;
        }
        else if (k < 2 * C + R - 2)
        {
            row = R - 1;
            col = C - 1 - (k - (C + R - 1));
        }
        else
        {
            row = R - 1 - (k - (2 * C + R - 2));
            col = 0;
        }
    }

public:
    Robot_Aiden()
        : RobotBase(2, 5, railgun)
    {
        m_name = "Aiden";
        m_character = 'A';
    }

    void get_radar_direction(int& radar_direction) override
    {
        make_map();
        last_age++;


        was_hit = get_health() < prev_health;
        prev_health = get_health();

        int row, col;
        get_current_location(row, col);

        // look back toward the last robot we saw
        if (last_age <= 3)
        {
            int dr = sign_of(last_row - row);
            int dc = sign_of(last_col - col);
            for (int d = 1; d <= 8; d++)
            {
                if (directions[d].first == dr && directions[d].second == dc)
                {
                    radar_direction = d;
                    return;
                }
            }
        }

        // otherwise sweep the radar around all 8 directions
        radar_direction = 1 + (radar_index % 8);
        radar_index++;
    }

    void process_radar_results(const std::vector<RadarObj>& radar_results) override
    {
        make_map();
        enemies.clear();

        for (const RadarObj& obj : radar_results)
        {
            if (!on_board(obj.m_row, obj.m_col))
                continue;

            if (obj.m_type == 'M' || obj.m_type == 'F' || obj.m_type == 'P' || obj.m_type == 'X')
                known[obj.m_row][obj.m_col] = obj.m_type;
            else if (obj.m_type == 'R')
                enemies.push_back({obj.m_row, obj.m_col});
        }

        int row, col;
        get_current_location(row, col);
        // move the closest robot to the front of the list
        size_t nearest = 0;
        for (size_t i = 1; i < enemies.size(); i++)
        {
            if (distance(row, col, enemies[i].row, enemies[i].col) <
                distance(row, col, enemies[nearest].row, enemies[nearest].col))
            {
                nearest = i;
            }
        }
        if (!enemies.empty())
        {
            Target closest = enemies[nearest];
            enemies[nearest] = enemies[0];
            enemies[0] = closest;
        }

        if (!enemies.empty())
        {
            last_row = enemies[0].row;
            last_col = enemies[0].col;
            last_age = 0;
        }
    }

    bool get_shot_location(int& shot_row, int& shot_col) override
    {
        int row, col;
        get_current_location(row, col);

        // got hit last turn: skip shooting and dodge instead
        if (was_hit && get_move_speed() > 0)
            return false;

        // 1. a robot we can see right now
        if (!enemies.empty())
        {
            shot_row = enemies[0].row;
            shot_col = enemies[0].col;
            return true;
        }

        // 2. where we saw one recently
        if (last_age <= 6 && !(last_row == row && last_col == col))
        {
            shot_row = last_row;
            shot_col = last_col;
            return true;
        }

        // 3. blind fire
        int perimeter = 2 * (m_board_row_max + m_board_col_max) - 4;
        for (int tries = 0; tries < perimeter; tries++)
        {
            int tr, tc;
            border_cell(sweep_index % perimeter, tr, tc);
            sweep_index++;
            if (tr == row && tc == col)
                continue;
            shot_row = tr;
            shot_col = tc;
            return true;
        }
        return false;
    }

    void get_move_direction(int& move_direction, int& move_distance) override
    {
        make_map();
        move_direction = 0;
        move_distance = 0;

        if (!was_hit)
            return;

        // dodge
        int row, col;
        get_current_location(row, col);
        int best = -1;

        for (int d = 1; d <= 8; d++)
        {
            int r = row, c = col, steps = 0;
            for (int s = 0; s < std::min(2, get_move_speed()); s++)
            {
                int nr = r + directions[d].first;
                int nc = c + directions[d].second;
                if (!on_board(nr, nc) || known[nr][nc] != '.')
                    break;
                r = nr;
                c = nc;
                steps++;
            }
            if (steps == 0)
                continue;

            int moved = std::abs(r - row) + std::abs(c - col);
            if (moved > best)
            {
                best = moved;
                move_direction = d;
                move_distance = steps;
            }
        }
    }
};

extern "C" RobotBase* create_robot()
{
    return new Robot_Aiden();
}