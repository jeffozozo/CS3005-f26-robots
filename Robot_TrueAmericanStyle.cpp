#include "RobotBase.h"
#include <cstdlib>
#include <ctime>
#include <set>
#include <cmath>
#include <limits>
#include <utility>

class TrueAmericanStyle : public RobotBase 
{
private:
	
    bool target_found = false;
    int target_row = -1;
    int target_col = -1;
    std::vector<std::pair<int, int>> robots_memory1;
    std::vector<std::pair<int, int>> robots_memory2;
    std::vector<std::pair<int, int>> robots_memory3;
    int scan1 = 1;
    int scan2 = 1;
    int scan3 = 1;
    int radar_direction = 1; // Radar scanning direction (1-8)
    bool fixed_radar = false; // Tracks whether radar is locked on a target
    std::set<std::pair<int, int>> obstacles_memory; // Memory of obstacles
    bool target_scan = false;
    // Helper function to calculate Manhattan distance
    int calculate_distance(int row1, int col1, int row2, int col2) const 
    {
        return std::abs(row1 - row2) + std::abs(col1 - col2);
    }

    // Find the closest enemy from the radar results
    /*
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
*/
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

    void update_robot_memory(const std::vector<RadarObj>& radar_results) 
    {
	robots_memory3 = robots_memory2;
	robots_memory2 = robots_memory1;
	std::vector<std::pair<int,int>> robots;
        for (const auto& obj : radar_results) 
        {
            if (obj.m_type == 'R') 
            {
                robots.push_back({obj.m_row, obj.m_col});
            }
        }
	robots_memory1 = robots;
    }

    void update_scan(int i)
{
scan3 = scan2;
scan2 = scan1;
scan1 = i;
}

    // Check if a cell is passable
    bool is_passable(int row, int col) const 
    {
        return obstacles_memory.find({row, col}) == obstacles_memory.end();
    }

int countrobots()
{
return static_cast<int>(robots_memory1.size()+robots_memory2.size()+robots_memory3.size());

}

public:
    TrueAmericanStyle() : RobotBase(3, 4, hammer) 
    {
        std::srand(static_cast<unsigned int>(std::time(nullptr))); // Seed for random movement
    }

    // Set the radar direction for scanning
    virtual void get_radar_direction(int& radar_direction_out) override 
    {
	if(target_scan&&countrobots() == 1)
	{
	target_scan == false;
	if(static_cast<int>(robots_memory1.size()))
	{
	update_scan(scan1);
	radar_direction_out = scan1;
	return;
	}
	if(static_cast<int>(robots_memory2.size()))
	{
	update_scan(scan2);
	radar_direction_out = scan2;
	return;
	}
	if(static_cast<int>(robots_memory3.size()))
	{
	update_scan(scan3);
	radar_direction_out = scan3;
	return;
	}
	}
	else
	{
	target_scan == true;
	int num;
	while(true)
	{
	num = (rand() % 8)+1;
	if(num != scan1 || num != scan2 || num != scan3)
	{
	update_scan(num);
	radar_direction_out = num;
	return;
	}
	}
	}

    }

    // Process the radar results and update the target and obstacles
    virtual void process_radar_results(const std::vector<RadarObj>& radar_results) override 
    {
	update_robot_memory(radar_results);
	update_obstacle_memory(radar_results);
	if(countrobots() == 1)
	{
	if(static_cast<int>(robots_memory1.size()) == 1)
	{
	target_row = robots_memory1[0].first;
	target_col = robots_memory1[0].second;
	}
	if(static_cast<int>(robots_memory2.size()) == 1)
	{
	target_row = robots_memory2[0].first;
	target_col = robots_memory2[0].second;
	}
	if(static_cast<int>(robots_memory3.size()) == 1)
	{
	target_row = robots_memory3[0].first;
	target_col = robots_memory3[0].second;
	}
	}
    }

    // Get the location for shooting, if applicable
    virtual bool get_shot_location(int& shot_row, int& shot_col) override 
    {
        int current_row, current_col;
        get_current_location(current_row, current_col);
	if(std::abs(current_row - target_row) <= 1 && std::abs(current_col - target_col) <= 1)
	{
shot_row = target_row;
shot_col = target_col;
return true;
	}
	return false;
    }

    // Get the movement direction and distance
    virtual void get_move_direction(int& move_direction, int& move_distance) override 
    {
	
	 for(int i = 0; i <3; i++)
	 {
        int current_row, current_col;
        get_current_location(current_row, current_col);

        if(countrobots() == 1)
        {
            int row_step = (target_row > current_row) ? 1 : (target_row < current_row) ? -1 : 0;
            int col_step = (target_col > current_col) ? 1 : (target_col < current_col) ? -1 : 0;

            // Prioritize row movement, then column movement
            if (is_passable(current_row + row_step + i, current_col)) 
            {
                move_direction = (row_step > 0) ? 5 : 1; // Down or Up
                move_distance++;
            } 
            else if (is_passable(current_row, current_col + col_step + i)) 
            {
                move_direction = (col_step > 0) ? 3 : 7; // Right or Left
                move_distance++;
            } 
            else 
            {
               target_col = (rand() % 20);
	      	target_col = (rand() % 20); 
            int row_step = (target_row > current_row) ? 1 : (target_row < current_row) ? -1 : 0;
            int col_step = (target_col > current_col) ? 1 : (target_col < current_col) ? -1 : 0;

            // Prioritize row movement, then column movement
            if (is_passable(current_row + row_step + i, current_col)) 
            {
                move_direction = (row_step > 0) ? 5 : 1; // Down or Up
                move_distance++;
            } 
            else if (is_passable(current_row, current_col + col_step + i)) 
            {
                move_direction = (col_step > 0) ? 3 : 7; // Right or Left
                move_distance++;
            } 
               
            }

            return;
        }
	 
        // Random movement if no target is found
	
               target_col = (rand() % 20);
	      	target_col = (rand() % 20); 
        
            int row_step = (target_row > current_row) ? 1 : (target_row < current_row) ? -1 : 0;
            int col_step = (target_col > current_col) ? 1 : (target_col < current_col) ? -1 : 0;

            // Prioritize row movement, then column movement
            if (is_passable(current_row + row_step + i, current_col)) 
            {
                move_direction = (row_step > 0) ? 5 : 1; // Down or Up
                move_distance++;
            } 
            else if (is_passable(current_row, current_col + col_step + i)) 
            {
                move_direction = (col_step > 0) ? 3 : 7; // Right or Left
                move_distance++;
            } 
	    break;

    }
    }
};

// Factory function to create Robot_Flame_e_o
extern "C" RobotBase* create_robot() 
{
    return new TrueAmericanStyle();
}
