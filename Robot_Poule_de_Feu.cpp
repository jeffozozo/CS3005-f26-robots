#include "RobotBase.h"
#include <cstdlib>
#include <ctime>
#include <set>
#include <cmath>
#include <limits>
#include <utility>

class Robot_Poule_de_Feu : public RobotBase 
{
private:
    bool target_found = false;
    int target_row = -1;
    int target_col = -1;

    int radar_direction = 1; // Radar scanning direction (1-8)
    bool fixed_radar = false; // Tracks whether radar is locked on a target
    const int max_range = 4; // Maximum range of the flamethrower
    std::set<std::pair<int, int>> obstacles_memory; // Memory of obstacles
    int arena_location = 0;

    // Helper function to calculate Manhattan distance
    int calculate_distance(int row1, int col1, int row2, int col2) const 
    {
        return std::abs(row1 - row2) + std::abs(col1 - col2);
    }

    // Find the closest enemy from the radar results
    void find_closest_enemy(const std::vector<RadarObj>& radar_results, int current_row, int current_col) 
    {
        target_found = false;
        int closest_distance = std::numeric_limits<int>::max();

        for (const auto& obj : radar_results) 
        {
            if (obj.m_type == 'R') // Enemy robot
            {
                int distance = calculate_distance(current_row, current_col, obj.m_row, obj.m_col);
                if (distance <= max_range && distance < closest_distance) 
                {
                    closest_distance = distance;
                    target_row = obj.m_row;
                    target_col = obj.m_col;
                    target_found = true;
                    fixed_radar = true; // Lock the radar on this direction
                }
            }
        }
    }

    // Update the memory of obstacles
    void update_obstacle_memory(const std::vector<RadarObj>& radar_results) 
    {
        for (const auto& obj : radar_results) 
        {
            if (obj.m_type == 'M' || obj.m_type == 'P' || obj.m_type == 'F' || obj.m_type == 'X') 
            {
                obstacles_memory.insert({obj.m_row, obj.m_col});
            }
        }
    }

    // Check if a cell is passable
    bool is_passable(int row, int col) const 
    {
        return obstacles_memory.find({row, col}) == obstacles_memory.end();
    }

public:
    Robot_Poule_de_Feu() : RobotBase(2, 5, flamethrower) 
    {
        std::srand(static_cast<unsigned int>(std::time(nullptr))); // Seed for random movement
    }

    // Set the radar direction for scanning
    virtual void get_radar_direction(int& radar_direction_out) override 
    {
        if (fixed_radar && target_found) 
        {
            // Keep scanning the same direction if a target is found
            radar_direction_out = radar_direction;
        } 
        else
        {
	    if (arena_location == 0)
	    {
	        radar_direction += 3;
	    }
	    else if (arena_location % 2 == 1)
            {
                radar_direction += 2;
		if (abs(radar_direction - arena_location) < 2) radar_direction -= 5;
	    } 
	    else
	    {
		radar_direction += 1;
		if (abs(radar_direction - arena_location) < 3) radar_direction -= 3;
	    }
	    if (radar_direction < 1) radar_direction += 8;
	    if (radar_direction > 8) radar_direction -= 8;
            radar_direction_out = radar_direction;
    
	}
    }

    // Process the radar results and update the target and obstacles
    virtual void process_radar_results(const std::vector<RadarObj>& radar_results) override 
    {
        target_found = false; // Reset target state
        int current_row, current_col;
        get_current_location(current_row, current_col);

        // Update obstacle memory
        update_obstacle_memory(radar_results);

        // Look for the closest enemy in the radar results
        find_closest_enemy(radar_results, current_row, current_col);

        if (!target_found) 
        {
            fixed_radar = false; // Unlock radar if no target is found
        }
    }

    // Get the location for shooting, if applicable
    virtual bool get_shot_location(int& shot_row, int& shot_col) override 
    {
        if (target_found) 
        {
            int current_row, current_col;
            get_current_location(current_row, current_col);

            // Check if target is within range
            if (calculate_distance(current_row, current_col, target_row, target_col) <= max_range) 
            {
                // Shoot at the target
                shot_row = target_row;
                shot_col = target_col;
                return true;
            } 
            else 
            {
                // Target is out of range
                target_found = false;
                fixed_radar = false;
            }
        }
	if (get_move_speed() == 0) {
		shot_row = std::rand() % (m_board_row_max+1);
		shot_col = std::rand() % (m_board_col_max+1);
        	return true; // No valid target to shoot
	}
	return false;
    }

    // Get the movement direction and distance
    virtual void get_move_direction(int& move_direction, int& move_distance) override 
    {
        int current_row, current_col;
        get_current_location(current_row, current_col);

        if (target_found) 
        {
            // Move toward the target while avoiding obstacles
            int row_step = (target_row > current_row) ? 1 : (target_row < current_row) ? -1 : 0;
            int col_step = (target_col > current_col) ? 1 : (target_col < current_col) ? -1 : 0;

            // Prioritize row movement, then column movement
            if (is_passable(current_row + row_step, current_col)) 
            {
                move_direction = (row_step > 0) ? 5 : 1; // Down or Up
                move_distance = 1;
            } 
            else if (is_passable(current_row, current_col + col_step)) 
            {
                move_direction = (col_step > 0) ? 3 : 7; // Right or Left
                move_distance = 1;
            } 
            else 
            {
                // Stay in place if movement is blocked
                move_direction = 0;
                move_distance = 0;
            }

            return;
        }

        // Random movement if no target is found
        move_direction = (std::rand() % 8) + 1; // Random direction (1-8)
        move_distance = 1; // Move 1 space
    }
};

// Factory function to create Robot_Flame_e_o
extern "C" RobotBase* create_robot() 
{
    return new Robot_Poule_de_Feu();
}
