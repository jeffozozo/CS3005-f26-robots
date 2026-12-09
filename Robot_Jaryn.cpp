#include "RobotBase.h"
#include <vector>
#include <iostream>
#include <algorithm> // For std::find_if

class Robot_Main : public RobotBase 
{
private:
    bool m_moving_down = true; // Tracks vertical movement direction
    int to_shoot_row = -1;   // Tracks the row of the next target to shoot
    int to_shoot_col = -1;   // Tracks the column of the next target to shoot
    int round = 0; // Tracks the current round number
    int wallnext_to = 0; // Tracks which wall the robot is next to (0: none, 1: top, 2: right, 3: bottom, 4: left)
    int target_pos_row = -1; // Tracks the row of the current target to move to
    int target_pos_col = -1; // Tracks the column of the current target to move to
    std::vector<RadarObj> last_radar_results; // Stores the last radar results
    std::vector<RadarObj> second_last_radar_results; // Stores the second to last radar results
    std::vector<RadarObj> third_last_radar_results; // Stores the third to last radar results
    std::vector<int> previous_radar_directions; // Stores the previous radar directions
    std::vector<RadarObj> known_obstacles; // Permanent obstacle list
    // bot plan
    // have it scan towards nearest wall to then safely navigate towards it while gaining info on surroundings, have it move around the outside of the board to avoid getting trapped in the middle of the board, have it shoot at any enemies it sees while moving around the outside of the board, have it avoid obstacles and pits and fire



    // Helper function to determine if a cell is an obstacle
    bool is_obstacle(int row, int col) const 
    {
        return std::any_of(known_obstacles.begin(), known_obstacles.end(), 
                           [&](const RadarObj& obj) {
                               return obj.m_row == row && obj.m_col == col;
                           });
    }
    bool are_obsticales(int direction, int distance, int current_row, int current_col) const
    {
        for (int i = 1; i <= distance; ++i) {
            int new_row = current_row + directions[direction].first * i;
            int new_col = current_col + directions[direction].second * i;
            if (is_obstacle(new_row, new_col)) {
                return true; // Obstacle found in the path
            }
        }
        return false; // No obstacles in the path
    }
    // Clears the target when no enemy is found
    void clear_target() 
    {
        to_shoot_row = -1;
        to_shoot_col = -1;
    }

    // Helper function to add an obstacle to the list if it's not already there
    void add_obstacle(const RadarObj& obj) 
    {
        if (obj.m_type == 'M' || obj.m_type == 'P' || obj.m_type == 'F' && 
            !is_obstacle(obj.m_row, obj.m_col)) 
        {
            known_obstacles.push_back(obj);
        }
    }

public:
    Robot_Main() : RobotBase(2, 5, railgun) {} // Initialize with 2 movement, 5 armor, railgun

    // Radar location for scanning in one of the 8 directions
    virtual void get_radar_direction(int& radar_direction) override 
    {

        int current_row, current_col;
        get_current_location(current_row, current_col);
        //check if close to wall and set current wall next to variable accordingly, if not close to wall, set it to 0
        if (current_row <= 2) {
            wallnext_to = 1; // Top wall
        } else if (current_col >= m_board_col_max - 3) {
            wallnext_to = 2; // Right wall
        } else if (current_row >= m_board_row_max - 3) {
            wallnext_to = 3; // Bottom wall
        } else if (current_col <= 2) {
            wallnext_to = 4; // Left wall
        } else {
            wallnext_to = 0; // Not close to any wall
        }
        // decide location to scan based on what I will set for how I want the bot to act
        // Example: scan towards the nearest wall unless already scanned that direction
        // Implement the logic for determining the radar direction based on the bot's strategy
        //if not at a wall
        // find which wall is closest and scan towards it, if already scanned that direction, scan in a different direction
        int min_distance = std::min({current_row, current_col, m_board_row_max - current_row, m_board_col_max - current_col});
        //if the last 3 radar results match what this current one would do pick something else.
        //gets the info from the last 3 radar results and compares it to what this current one would do, if it is the same or similar, pick a different direction.
        //vector of positions covered by the last 3 radar results
        std::vector<std::pair<int, int>> last_3_radar_positions;
        for (const auto& obj : last_radar_results) {
            last_3_radar_positions.emplace_back(obj.m_row, obj.m_col);
        }
        for (const auto& obj : second_last_radar_results) {
            last_3_radar_positions.emplace_back(obj.m_row, obj.m_col);
        }
        for (const auto& obj : third_last_radar_results) {
            last_3_radar_positions.emplace_back(obj.m_row, obj.m_col);
        }

        //if the last 3 radar results match what this current one would do pick something else
        std::vector<std::pair<int, int>> current_radar_positions;
        //check if overlap is over half of what this one would get between last 3 radar positions and current radar positions, if so, pick a different direction
        int current_direction = 0;
        if (min_distance >= 3 and wallnext_to == 0) {
            if (min_distance == current_row) {
                current_direction = 1; // Up second pick Up Left then Up Right
                for (const auto& pos : last_3_radar_positions) {
                    if (pos.first == current_row - 1 && pos.second == current_col) {
                        current_direction = 2; // Up Right
                        break;
                    }
                }
                for (const auto& pos : last_3_radar_positions) {
                    if (pos.first == current_row - 1 && pos.second == current_col + 1) {
                        current_direction = 8; // Up Left
                        break;
                    }
                }
            } else if (min_distance == current_col) {
                current_direction = 7; // Left second pick Left Down then Left Up
                for (const auto& pos : last_3_radar_positions) {
                    if (pos.first == current_row && pos.second == current_col - 1) {
                        current_direction = 6; // Left Up
                        break;
                    }
                }
                for (const auto& pos : last_3_radar_positions) {
                    if (pos.first == current_row + 1 && pos.second == current_col - 1) {
                        current_direction = 4; // Left Down
                        break;
                    }
                }
            } else if (min_distance == m_board_row_max - current_row) {
                current_direction = 5; // Down second pick Down Right then Down Left
                for (const auto& pos : last_3_radar_positions) {
                    if (pos.first == current_row + 1 && pos.second == current_col) {
                        current_direction = 4; // Down Left
                        break;
                    }
                }
                for (const auto& pos : last_3_radar_positions) {
                    if (pos.first == current_row + 1 && pos.second == current_col + 1) {
                        current_direction = 6; // Down Right
                        break;
                    }
                }
            } else {
                current_direction = 3; // Right second pick Right Up then Right Down
                for (const auto& pos : last_3_radar_positions) {
                    if (pos.first == current_row && pos.second == current_col + 1) {
                        current_direction = 2; // Right Up
                        break;
                    }
                }
                for (const auto& pos : last_3_radar_positions) {
                    if (pos.first == current_row - 1 && pos.second == current_col + 1) {
                        current_direction = 8; // Right Down
                        break;
                    }
                }
            }
        }
        //if at wall or if all 3 main options for scanning have been recently used
        //scan in direction of direction of where it plans on moving (the direction)
        // if on left wall it will go up
        // if on up it goes right
        // if on right it goes down
        // if on down it goes left
        // (this works similarly to how it scanned for the nearest wall, but it will scan in the direction it is moving instead of towards the nearest wall and the next few picks will be pointing away from the wall) (left wall up -> up right -> right)it is on        
        if(wallnext_to != 0 || (std::find(previous_radar_directions.begin(), previous_radar_directions.end(), current_direction) != previous_radar_directions.end())) {
            if (wallnext_to == 1) { // Top wall
                current_direction = 3; // Scan right
                // Next picks would be down right then down
                // check for previos scans and if matches alter which direction to scan in, if all 3 have been scanned, pick a random direction
                if (std::find(previous_radar_directions.begin(), previous_radar_directions.end(), 3) != previous_radar_directions.end()) {
                    current_direction = 4; // Scan down right
                    if (std::find(previous_radar_directions.begin(), previous_radar_directions.end(), 4) != previous_radar_directions.end()) {
                        current_direction = 5; // Scan down
                        if (std::find(previous_radar_directions.begin(), previous_radar_directions.end(), 5) != previous_radar_directions.end()) {
                            current_direction = (std::rand() % 8) + 1; // Random direction (1-8)
                        }
                    }
                }
            } else if (wallnext_to == 2) { // Right wall
                current_direction = 5; // Scan down
                // Next picks would be down left then left
                if (std::find(previous_radar_directions.begin(), previous_radar_directions.end(), 5) != previous_radar_directions.end()) {
                    current_direction = 6; // Scan down left
                    if (std::find(previous_radar_directions.begin(), previous_radar_directions.end(), 6) != previous_radar_directions.end()) {
                        current_direction = 7; // Scan left
                        if (std::find(previous_radar_directions.begin(), previous_radar_directions.end(), 7) != previous_radar_directions.end()) {
                            current_direction = (std::rand() % 8) + 1; // Random direction (1-8)
                        }
                    }
                }
            } else if (wallnext_to == 3) { // Bottom wall
                current_direction = 7; // Scan left
                // Next picks would be up left then up
                if (std::find(previous_radar_directions.begin(), previous_radar_directions.end(), 7) != previous_radar_directions.end()) {
                    current_direction = 8; // Scan up left
                    if (std::find(previous_radar_directions.begin(), previous_radar_directions.end(), 8) != previous_radar_directions.end()) {
                        current_direction = 1; // Scan up
                        if (std::find(previous_radar_directions.begin(), previous_radar_directions.end(), 1) != previous_radar_directions.end()) {
                            current_direction = (std::rand() % 8) + 1; // Random direction (1-8)
                        }
                    }
                }
            } else if (wallnext_to == 4) { // Left wall
                current_direction = 1; // Scan up
                // Next picks would be up right then right
                if (std::find(previous_radar_directions.begin(), previous_radar_directions.end(), 8) != previous_radar_directions.end()) {
                    current_direction = 2; // Scan up left
                    if (std::find(previous_radar_directions.begin(), previous_radar_directions.end(), 1) != previous_radar_directions.end()) {
                        current_direction = 3; // Scan up
                        if (std::find(previous_radar_directions.begin(), previous_radar_directions.end(), 2) != previous_radar_directions.end()) {
                            current_direction = (std::rand() % 8) + 1; // Random direction (1-8)
                        }
                    }
                } 
            }
        }
        
        //every x number of rounds, scan in a random direction to get more info on the board and to avoid getting stuck in a loop of scanning the same direction over and over again.
        if (round % 3 == 0 or current_direction == 0)
        {
            current_direction = (std::rand() % 8) + 1; // Random direction (1-8)
        }
        
        //every y number of rounds, scan directly arournd it
        if (round % 10 == 0) {
            current_direction = 0;
        }
        //when it is done picking the direction, add it to the previous radar directions vector and if it is the same as the last 3, pick a different direction.
        previous_radar_directions.push_back(current_direction);
        if (previous_radar_directions.size() > 3) {
            previous_radar_directions.erase(previous_radar_directions.begin());
        }
        //increment the round counter
        round++;
        radar_direction = current_direction;
    }

    // Processes radar results and updates known obstacles and target
    virtual void process_radar_results(const std::vector<RadarObj>& radar_results) override 
    {
        third_last_radar_results = second_last_radar_results;
        second_last_radar_results = last_radar_results;
        last_radar_results = radar_results;

        clear_target();

        for (const auto& obj : radar_results) 
        {
            // Add static obstacles to the obstacle list
            add_obstacle(obj);

            // Identify the first enemy found as the target
            if (obj.m_type == 'R' && to_shoot_row == -1 && to_shoot_col == -1) 
            {
                to_shoot_row = obj.m_row;
                to_shoot_col = obj.m_col;
            }
        }
    }

    // Determines the next shot location
    virtual bool get_shot_location(int& shot_row, int& shot_col) override 
    {
        if (to_shoot_row != -1 && to_shoot_col != -1) 
        {
            shot_row = to_shoot_row;
            shot_col = to_shoot_col;
            if (std::rand() % 2 == 0){
                clear_target(); // Clear target after shooting
            }
            return true;
        }
        if (std::rand() % 10 == 0) //occasionally shoot the corners to prevent corners from being safe spots for enemies to hide in
        {
            int current_row, current_col;
            get_current_location(current_row, current_col);
            int random_corner = std::rand() % 4; // Random corner (0-3)
            switch (random_corner) {
                case 0: // Top-left corner
                    shot_row = 0;
                    shot_col = 0;
                    break;
                case 1: // Top-right corner
                    shot_row = 0;
                    shot_col = m_board_col_max - 1;
                    break;
                case 2: // Bottom-left corner
                    shot_row = m_board_row_max - 1;
                    shot_col = 0;
                    break;
                case 3: // Bottom-right corner
                    shot_row = m_board_row_max - 1;
                    shot_col = m_board_col_max - 1;
                    break;
            }
            return true;
        }
        if (round % 5 == 0) // Occasionally shoot in a random direction to avoid predictability
        {
            int current_row, current_col;
            get_current_location(current_row, current_col);
            int random_direction = (std::rand() % 8) + 1; // Random direction (1-8)
            int distance = std::min(get_move_speed(), std::max(m_board_row_max, m_board_col_max)); // Shoot as far as possible
            shot_row = current_row + directions[random_direction].first * distance;
            shot_col = current_col + directions[random_direction].second * distance;
            return true;
        }
        return false;
    }

    // Determines the next movement direction
void get_move_direction(int& move_direction, int& move_distance) override 
{
    //if not at or close to a wall, move towards the nearest wall, if at a wall, move along the wall in a clockwise direction, if an obstacle is in the way, move around it.
    int current_row, current_col;
    get_current_location(current_row, current_col);
    // Determine the nearest wall and set the movement direction accordingly
    //make sure to avoid obstacles and pits, if an obstacle or pit is in the way, move around it.
    //use the target_pos_row and target_pos_col to move towards the nearest wall, if they are -1, set them to the nearest wall position, if they are not -1, move towards them. if at the spot they are set to, set them to the next nearest wall position. if at a wall, move along the wall in a clockwise direction, if an obstacle is in the way, move around it.
    if (target_pos_row == -1 && target_pos_col == -1) {
        // Set target position to the nearest wall
        if (current_row < m_board_row_max / 2) {
            target_pos_row = std::rand() % (m_board_row_max / 4); // Move towards top wall
        } else {
            target_pos_row = std::rand() % (m_board_row_max / 4) + (3 * m_board_row_max / 4); // Move towards bottom wall
        }
        if (current_col < m_board_col_max / 2) {
            target_pos_col = std::rand() % (m_board_col_max / 4); // Move towards left wall
        } else {
            target_pos_col = std::rand() % (m_board_col_max / 4) + (3 * m_board_col_max / 4); // Move towards right wall
        }
    }
    if (current_row == target_pos_row && current_col == target_pos_col) {
        // If at the target position, set the next target position along the wall
        if (target_pos_row <= m_board_row_max / 4) {
            target_pos_col = std::rand() % (m_board_col_max / 4) + (3 * m_board_col_max / 4); // Move right along top wall
        } else if (target_pos_row >= (3 * m_board_row_max / 4)) {
            target_pos_col = std::rand() % (m_board_col_max / 4); // Move left along bottom wall
        } else if (target_pos_col <= m_board_col_max / 4) {
            target_pos_row = std::rand() % (m_board_row_max / 4) + (3 * m_board_row_max / 4); // Move down along left wall
        } else if (target_pos_col >= (3 * m_board_col_max / 4)) {
            target_pos_row = std::rand() % (m_board_row_max / 4); // Move up along right wall
        }
        //need to check if at the corner of the wall and if so, move along the wall in a clockwise direction, if an obstacle is in the way, move around it.
        if ((current_row == 0 && current_col == 0) || (current_row == 0 && current_col == m_board_col_max - 1) ||
            (current_row == m_board_row_max - 1 && current_col == 0) || (current_row == m_board_row_max - 1 && current_col == m_board_col_max - 1)) {
            // At a corner, move along the wall in a clockwise direction
            if (current_row == 0 && current_col == 0) {
                target_pos_row = 0; target_pos_col = m_board_col_max - 1; // Move right along top wall
            } else if (current_row == 0 && current_col == m_board_col_max - 1) {
                target_pos_row = m_board_row_max - 1; target_pos_col = m_board_col_max - 1; // Move down along right wall
            } else if (current_row == m_board_row_max - 1 && current_col == m_board_col_max - 1) {
                target_pos_row = m_board_row_max - 1; target_pos_col = 0; // Move left along bottom wall
            } else if (current_row == m_board_row_max - 1 && current_col == 0) {
                target_pos_row = 0; target_pos_col = 0; // Move up along left wall
            }
        }
    }
    // Calculate the direction and distance to move towards the target position
    // remember to include diagonals and to avoid danger
    int direction;
    int distance;
    //get x and y distance to target position and set direction and distance accordingly, if an obstacle or pit is in the way, move around it.
    int row_diff = target_pos_row - current_row;
    int col_diff = target_pos_col - current_col;
    if (row_diff < 0 && col_diff == 0) {
        direction = 1; // Up
    } else if (row_diff < 0 && col_diff > 0) {
        direction = 2; // Up Right
    } else if (row_diff == 0 && col_diff > 0) {
        direction = 3; // Right
    } else if (row_diff > 0 && col_diff > 0) {
        direction = 4; // Down Right
    } else if (row_diff > 0 && col_diff == 0) {
        direction = 5; // Down
    } else if (row_diff > 0 && col_diff < 0) {
        direction = 6; // Down Left
    } else if (row_diff == 0 && col_diff < 0) {
        direction = 7; // Left
    } else if (row_diff < 0 && col_diff < 0) {
        direction = 8; // Up Left
    } else {
        direction = 0; // No movement needed
    }
    distance = std::max(std::abs(row_diff), std::abs(col_diff));
    if (round % 5 == 0 or direction == 0)
    {
        direction = (std::rand() % 8) + 1; // Random direction (1-8)
    }
    //check for obstacles or pits in the way and adjust direction and distance accordingly, if an obstacle or pit is in the way, move around it.
    //%8+1 until no obstical found in the way, if all 8 directions are blocked, stay in place.
    //make sure while checking for all spots that would be in the way, to check for obstacles and pits, if any are found, move around them.
    
    if (are_obsticales(direction, distance, current_row, current_col)) {
        for (int i = 1; i <= 8; ++i) {
            int new_direction = (direction + i - 1) % 8 + 1; // Cycle through directions
            if (!are_obsticales(new_direction, distance, current_row, current_col)) {
                direction = new_direction;
                break;
            }
        }
    }

    move_direction = direction;
    move_distance = std::min(distance, get_move_speed()); // Limit distance to move speed
        
}

};

// Factory function to create Robot_Main
extern "C" RobotBase* create_robot() 
{
    return new Robot_Main();
}