#include "RobotBase.h"
#include <algorithm>
#include <cmath>
#include <vector>

class Robot_HotDog : public RobotBase {
public:
    Robot_HotDog() : RobotBase(3, 4, flamethrower)
    {
        m_name = "HotDog";
    }

    void get_radar_direction(int& direction) override
    {
        int row, col;
        get_current_location(row, col);
        scanDirection = 0;
        if (enemyRow >= 0) {
            int rowStep = (enemyRow > row) - (enemyRow < row);
            int colStep = (enemyCol > col) - (enemyCol < col);
            for (int i = 1; i <= 8; i++) {
                if (directions[i].first == rowStep && directions[i].second == colStep) {
                    scanDirection = i;
                    break;
                }
            }
        }
        direction = scanDirection;
    }

    void process_radar_results(const std::vector<RadarObj>& results) override
    {
        radar = results;

        int row, col;
        get_current_location(row, col);
        enemyRow = -1;
        enemyCol = -1;
        int closest = std::max(m_board_row_max, m_board_col_max);
        for (const RadarObj& object : radar) {
            if (object.m_type == 'R') {
                int distance = std::max(std::abs(object.m_row - row),
                                        std::abs(object.m_col - col));
                if (distance < closest) {
                    closest = distance;
                    enemyRow = object.m_row;
                    enemyCol = object.m_col;
                }
            }
        }
    }

    bool get_shot_location(int& shotRow, int& shotCol) override
    {
        int row, col;
        get_current_location(row, col);
        std::vector<RadarObj> nearbyEnemies;
        for (const RadarObj& object : radar) {
            if (object.m_type == 'R' && std::abs(object.m_row - row) <= 4
                && std::abs(object.m_col - col) <= 4)
                nearbyEnemies.push_back(object);
        }
        if (nearbyEnemies.empty())
            return false;

        int bestHits = 0;
        for (const RadarObj& enemy : nearbyEnemies) {
            int hits = countHits(nearbyEnemies, row, col, enemy.m_row, enemy.m_col);
            if (hits > bestHits) {
                bestHits = hits;
                shotRow = enemy.m_row;
                shotCol = enemy.m_col;
            }
        }
        if (bestHits == static_cast<int>(nearbyEnemies.size()))
            return true;

        for (int aimRow = 0; aimRow < m_board_row_max; aimRow++) {
            for (int aimCol = 0; aimCol < m_board_col_max; aimCol++) {
                int hits = countHits(nearbyEnemies, row, col, aimRow, aimCol);
                if (hits > bestHits) {
                    bestHits = hits;
                    shotRow = aimRow;
                    shotCol = aimCol;
                    if (bestHits == static_cast<int>(nearbyEnemies.size()))
                        return true;
                }
            }
        }
        return bestHits > 0;
    }

    void get_move_direction(int& direction, int& distance) override
    {
        int row, col;
        get_current_location(row, col);
        direction = 0;
        distance = 0;
        for (int offset = 0; offset < 8; offset++) {
            int i = (moveDirection - 1 + offset) % 8 + 1;
            int nextRow = row + directions[i].first;
            int nextCol = col + directions[i].second;
            if (nextRow < 0 || nextRow >= m_board_row_max
                || nextCol < 0 || nextCol >= m_board_col_max
                || !sawNeighbor(directions[i].first, directions[i].second))
                continue;

            bool clear = true;
            for (const RadarObj& object : radar) {
                if (object.m_row == nextRow && object.m_col == nextCol) {
                    clear = false;
                    break;
                }
            }
            if (clear) {
                moveDirection = i;
                direction = i;
                distance = get_move_speed();
                return;
            }
        }
        enemyRow = -1;
        enemyCol = -1;
    }

private:
    bool sawNeighbor(int rowStep, int colStep) const
    {
        if (scanDirection == 0)
            return true;

        int scanRow = directions[scanDirection].first;
        int scanCol = directions[scanDirection].second;
        for (int offset = -1; offset <= 1; offset++) {
            if (rowStep == scanRow + offset * scanCol
                && colStep == scanCol - offset * scanRow)
                return true;
        }
        return false;
    }

    int countHits(const std::vector<RadarObj>& enemies, int row, int col,
                  int aimRow, int aimCol) const
    {
        int rowDelta = aimRow - row;
        int colDelta = aimCol - col;
        int length = std::max(std::abs(rowDelta), std::abs(colDelta));
        if (length == 0)
            return 0;

        double rowStep = static_cast<double>(rowDelta) / length;
        double colStep = static_cast<double>(colDelta) / length;
        bool mostlyHorizontal = std::abs(colDelta) >= std::abs(rowDelta);
        int hits = 0;
        for (const RadarObj& enemy : enemies) {
            int step = mostlyHorizontal ? (enemy.m_col - col) * (colDelta > 0 ? 1 : -1)
                                        : (enemy.m_row - row) * (rowDelta > 0 ? 1 : -1);
            if (step < 1 || step > 4)
                continue;

            long long centerRow = row + std::llround(step * rowStep);
            long long centerCol = col + std::llround(step * colStep);
            if (mostlyHorizontal && std::abs(enemy.m_row - centerRow) <= 1)
                hits++;
            if (!mostlyHorizontal && std::abs(enemy.m_col - centerCol) <= 1)
                hits++;
        }
        return hits;
    }

    int enemyRow = -1;
    int enemyCol = -1;
    int scanDirection = 0;
    int moveDirection = 1;
    std::vector<RadarObj> radar;
};

extern "C" RobotBase* create_robot()
{
    return new Robot_HotDog();
}
