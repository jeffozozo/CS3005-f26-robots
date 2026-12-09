#include "RobotBase.h"

#include <algorithm>
#include <cstdlib>
#include <utility>
#include <vector>

// A defensive railgun robot designed for the stock RobotWarz interface.
// It uses only RobotBase and RadarObj; it does not depend on a particular Arena.
class Robot_Bartha : public RobotBase
{
private:
    int next_radar_direction = 1;
    int preferred_move_direction = 1;

    int target_row = -1;
    int target_col = -1;
    bool target_found = false;

    // Remember permanent or dangerous cells that the radar has revealed.
    // R is deliberately not remembered because other robots can move.
    std::vector<std::pair<int, int>> known_danger;

    bool is_known_danger(int row, int col) const
    {
        return std::find(
            known_danger.begin(),
            known_danger.end(),
            std::make_pair(row, col)
        ) != known_danger.end();
    }

    void remember_danger(const RadarObj& obj)
    {
        if (obj.m_type == 'M' || obj.m_type == 'P' ||
            obj.m_type == 'F' || obj.m_type == 'X')
        {
            std::pair<int, int> location(obj.m_row, obj.m_col);

            if (!is_known_danger(location.first, location.second))
            {
                known_danger.push_back(location);
            }
        }
    }

public:
    // RobotBase allows 7 total points between movement and armor.
    // This robot chooses maximum armor and uses the railgun for long-range attacks.
    Robot_Bartha() : RobotBase(2, 5, railgun)
    {
    }

    // Sweep all eight radar directions instead of repeatedly looking one way.
    void get_radar_direction(int& radar_direction) override
    {
        radar_direction = next_radar_direction;
        next_radar_direction++;

        if (next_radar_direction > 8)
        {
            next_radar_direction = 1;
        }
    }

    // Update obstacle knowledge and select the closest enemy in this scan.
    void process_radar_results(
        const std::vector<RadarObj>& radar_results
    ) override
    {
        target_found = false;
        target_row = -1;
        target_col = -1;

        int current_row = 0;
        int current_col = 0;
        get_current_location(current_row, current_col);

        int closest_distance = 1000000;

        for (const RadarObj& obj : radar_results)
        {
            remember_danger(obj);

            if (obj.m_type == 'R')
            {
                int row_distance = std::abs(obj.m_row - current_row);
                int col_distance = std::abs(obj.m_col - current_col);
                int distance = row_distance + col_distance;

                if (distance < closest_distance)
                {
                    closest_distance = distance;
                    target_row = obj.m_row;
                    target_col = obj.m_col;
                    target_found = true;
                }
            }
        }
    }

    // The railgun can shoot along the line selected by the target location.
    // The Arena determines the actual path and which robots are hit.
    bool get_shot_location(int& shot_row, int& shot_col) override
    {
        if (!target_found)
        {
            return false;
        }

        shot_row = target_row;
        shot_col = target_col;

        // Do not reuse a stale target on the next turn.
        target_found = false;
        return true;
    }

    // If no enemy was found by this radar scan, move through a safe,
    // legal direction. The Arena still performs the final collision checks.
    void get_move_direction(
        int& move_direction,
        int& move_distance
    ) override
    {
        move_direction = 0;
        move_distance = 0;

        int speed = get_move_speed();
        if (speed <= 0 || m_board_row_max <= 0 || m_board_col_max <= 0)
        {
            return;
        }

        int current_row = 0;
        int current_col = 0;
        get_current_location(current_row, current_col);

        int best_direction = 0;
        int best_distance = 0;
        int best_score = -1000000;

        // Rotate the order used to examine directions so the robot does not
        // repeatedly favor the same direction when several choices are equal.
        for (int offset = 0; offset < 8; offset++)
        {
            int direction =
                ((preferred_move_direction - 1 + offset) % 8) + 1;

            int row_step = directions[direction].first;
            int col_step = directions[direction].second;

            int safe_steps = 0;

            // Check each cell along the proposed path, up to the robot's speed.
            for (int step = 1; step <= speed; step++)
            {
                int next_row = current_row + row_step * step;
                int next_col = current_col + col_step * step;

                if (next_row < 0 || next_row >= m_board_row_max ||
                    next_col < 0 || next_col >= m_board_col_max)
                {
                    break;
                }

                if (is_known_danger(next_row, next_col))
                {
                    break;
                }

                safe_steps++;
            }

            if (safe_steps == 0)
            {
                continue;
            }

            // Prefer paths with more safe cells. As a small tie-breaker,
            // prefer moving toward the center rather than hugging an edge.
            int center_row = m_board_row_max / 2;
            int center_col = m_board_col_max / 2;

            int old_center_distance =
                std::abs(current_row - center_row) +
                std::abs(current_col - center_col);

            int new_row = current_row + row_step * safe_steps;
            int new_col = current_col + col_step * safe_steps;

            int new_center_distance =
                std::abs(new_row - center_row) +
                std::abs(new_col - center_col);

            int score = safe_steps * 100 +
                        (old_center_distance - new_center_distance);

            if (score > best_score)
            {
                best_score = score;
                best_direction = direction;
                best_distance = safe_steps;
            }
        }

        if (best_direction != 0)
        {
            move_direction = best_direction;
            move_distance = best_distance;

            preferred_move_direction = (best_direction % 8) + 1;
        }
    }
};

// Required factory function. Keep this exact name and C linkage so the
// instructor's Arena can find and create the robot with dlsym().
extern "C" RobotBase* create_robot()
{
    return new Robot_Bartha();
}
