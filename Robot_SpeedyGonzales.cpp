#include "RobotBase.h"
#include <algorithm>
#include <cstdlib>
#include <vector>

class Robot_SpeedyGonzales : public RobotBase {

private:

    int m_scan = 1;
    int m_nextScan = 1;

    int m_targetRow = -1;
    int m_targetCol = -1;

    int m_lastEnemyRow = -1;
    int m_lastEnemyCol = -1;

    bool m_retreat = false;
    bool m_reacquire = false;
    bool m_localScan = false;

    std::vector<RadarObj> m_detected;

    // Calculate distance between two cells
    int getDistance(int r1, int c1, int r2, int c2){
        return std::max(
            std::abs(r1 - r2),
            std::abs(c1 - c2)
        );
    }

    // Calculate which direction to travel
    int directionTo(int dr, int dc){

        int rowStep = (dr > 0) - (dr < 0);
        int colStep = (dc > 0) - (dc < 0);

        for (int i = 1; i <= 8; i++){
            if (directions[i].first == rowStep &&
                directions[i].second == colStep){
                return i;
            }
        }

        return 0;
    }

    // Check how many scanned cells are safe
    int safeDistance(int direction){

        int row, col;
        get_current_location(row, col);

        // Only trust cells scanned by the radar
        if (m_scan != 0 && direction != m_scan){
            return 0;
        }

        int limit = get_move_speed();

        if (m_scan == 0){
            limit = std::min(limit, 1);
        }

        int safe = 0;

        for (int step = 1; step <= limit; step++){

            int r = row + directions[direction].first * step;
            int c = col + directions[direction].second * step;

            if (r < 0 || r >= m_board_row_max ||
                c < 0 || c >= m_board_col_max){
                break;
            }

            bool blocked = false;

            for (const RadarObj& obj : m_detected){
                if (obj.m_row == r && obj.m_col == c){
                    blocked = true;
                    break;
                }
            }

            if (blocked){
                break;
            }

            safe++;
        }

        return safe;
    }

    // Find the best available escape direction
    void findEscape(int& direction, int& distance){

        int row, col;
        get_current_location(row, col);

        direction = 0;
        distance = 0;

        int bestScore = 0;

        for (int i = 1; i <= 8; i++){

            int steps = safeDistance(i);

            if (steps == 0){
                continue;
            }

            int r = row + directions[i].first * steps;
            int c = col + directions[i].second * steps;

            int oldDistance =
                std::abs(row - m_lastEnemyRow) +
                std::abs(col - m_lastEnemyCol);

            int newDistance =
                std::abs(r - m_lastEnemyRow) +
                std::abs(c - m_lastEnemyCol);

            int score = newDistance - oldDistance;

            if (score > bestScore){
                bestScore = score;
                direction = i;
                distance = steps;
            }
        }
    }

public:

    // Movement: 5, Armor: 2
    Robot_SpeedyGonzales() : RobotBase(5, 2, flamethrower){
        m_name = "Speedy Gonzales";
    }

    void get_radar_direction(int& direction) override {

        int row, col;
        get_current_location(row, col);

        if (m_localScan){

            m_scan = 0;
            m_localScan = false;
        }
        else if (m_retreat && get_move_speed() > 0){

            // Scan away from the last enemy
            m_scan = directionTo(
                row - m_lastEnemyRow,
                col - m_lastEnemyCol
            );
        }
        else if (m_reacquire){

            // Search toward the last enemy
            m_scan = directionTo(
                m_lastEnemyRow - row,
                m_lastEnemyCol - col
            );

            m_reacquire = false;
        }
        else{

            // Rotate radar through all eight directions
            m_scan = m_nextScan;
            m_nextScan = m_nextScan % 8 + 1;
        }

        direction = m_scan;
    }

    void process_radar_results(
        const std::vector<RadarObj>& results) override {

        m_detected = results;

        m_targetRow = -1;
        m_targetCol = -1;

        int row, col;
        get_current_location(row, col);

        int closest = -1;

        for (const RadarObj& obj : results){

            if (obj.m_type != 'R'){
                continue;
            }

            int distance = getDistance(
                row, col, obj.m_row, obj.m_col
            );

            if (closest == -1 || distance < closest){

                closest = distance;

                m_targetRow = obj.m_row;
                m_targetCol = obj.m_col;
            }
        }
    }

    bool get_shot_location(int& row, int& col) override {

        if (m_retreat && get_move_speed() > 0){

            int escapeDirection;
            int escapeDistance;

            findEscape(escapeDirection, escapeDistance);

            // Retreat instead of shooting
            if (escapeDistance > 0){
                return false;
            }

            // Look around if the escape route is blocked
            m_localScan = (m_scan != 0);
        }

        if (m_targetRow == -1){
            return false;
        }

        int currentRow, currentCol;
        get_current_location(currentRow, currentCol);

        int distance = getDistance(
            currentRow, currentCol,
            m_targetRow, m_targetCol
        );

        // Flamethrower only reaches four cells
        if (distance > 4){
            return false;
        }

        row = m_targetRow;
        col = m_targetCol;

        m_lastEnemyRow = row;
        m_lastEnemyCol = col;

        // Escape during the following turn
        m_retreat = get_move_speed() > 0;

        m_reacquire = !m_retreat;

        return true;
    }

    void get_move_direction(
        int& direction, int& distance) override {

        direction = 0;
        distance = 0;

        if (get_move_speed() == 0){
            return;
        }

        // Hit-and-run escape
        if (m_retreat){

            findEscape(direction, distance);

            if (distance > 0){

                m_retreat = false;
                m_reacquire = true;

                return;
            }

            m_localScan = (m_scan != 0);
            m_retreat = m_localScan;

            return;
        }

        // Search for a safe movement direction
        int start = rand() % 8;

        for (int i = 0; i < 8; i++){

            int candidate = (start + i) % 8 + 1;

            int steps = safeDistance(candidate);

            if (steps == 0){
                continue;
            }

            direction = candidate;
            distance = steps;

            // Avoid getting unnecessarily close
            if (m_targetRow != -1){

                int row, col;
                get_current_location(row, col);

                int targetDistance = getDistance(
                    row, col,
                    m_targetRow, m_targetCol
                );

                distance = std::min(
                    distance,
                    std::max(1, targetDistance - 3)
                );
            }

            return;
        }

        // Scan nearby cells if movement is blocked
        m_localScan = (m_scan != 0);
    }
};

extern "C" RobotBase* create_robot(){
    return new Robot_SpeedyGonzales();
}
