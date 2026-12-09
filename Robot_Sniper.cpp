#include "RobotBase.h"
#include <cstdlib>

class Robot_Sniper : public RobotBase
{
private:
    int m_direction = 0;
    int m_targetRow = -1;
    int m_targetCol = -1;

    int m_cornerRow = -1;
    int m_cornerCol = -1;

    int m_idleTurns = 0;
    int m_maxIdleTurns = 20;
    int m_previousHealth = 100;

    bool m_foundEnemy = false;
    bool m_takingDamage = false;

    // check arena boundaries
    bool isSafe(int row, int col)
    {
        return row >= 0 && row < m_board_row_max && col >= 0 && col < m_board_col_max;
    }

    // find the nearest corner
    void findCorner()
    {
        int row, col;
        get_current_location(row, col);

        if (row < m_board_row_max / 2)
            m_cornerRow = 0;
        else
            m_cornerRow = m_board_row_max - 1;

        if (col < m_board_col_max / 2)
            m_cornerCol = 0;
        else
            m_cornerCol = m_board_col_max - 1;
    }

public:
    Robot_Sniper() : RobotBase(2, 5, railgun)
    {
    }

    void get_radar_direction(int& radar_direction) override
    {
        int row, col;
        get_current_location(row, col);

        m_takingDamage = get_health() < m_previousHealth;
        m_previousHealth = get_health();

        // keep scanning if an enemy was found
        if (m_foundEnemy)
        {
            radar_direction = m_direction;
            return;
        }

        // skip directions outside the arena
        for (int i = 0; i < 8; i++)
        {
            m_direction = m_direction % 8 + 1;

            int nextRow = row + directions[m_direction].first;
            int nextCol = col + directions[m_direction].second;

            if (isSafe(nextRow, nextCol))
            {
                break;
            }
        }

        radar_direction = m_direction;
    }

    void process_radar_results(
        const std::vector<RadarObj>& radar_results) override
    {
        m_foundEnemy = false;

        // look for an enemy
        for (const RadarObj& obj : radar_results)
        {
            if (obj.m_type == 'R')
            {
                m_targetRow = obj.m_row;
                m_targetCol = obj.m_col;
                m_foundEnemy = true;
                break;
            }
        }

        if (m_foundEnemy)
            m_idleTurns = 0;
        else
            m_idleTurns++;
    }

    bool get_shot_location(int& shot_row, int& shot_col) override
    {
        if (m_foundEnemy)
        {
            shot_row = m_targetRow;
            shot_col = m_targetCol;
            return true;
        }

        return false;
    }

    void get_move_direction(int& direction, int& distance) override
    {
        direction = 0;
        distance = 0;

        int row, col;
        get_current_location(row, col);

        // choose a starting corner
        if (m_cornerRow == -1)
        {
            findCorner();
        }

        // relocate if taking damage or waiting too long
        if (m_takingDamage || m_idleTurns >= m_maxIdleTurns)
        {
            m_cornerRow = m_board_row_max - 1 - m_cornerRow;
            m_cornerCol = m_board_col_max - 1 - m_cornerCol;

            m_idleTurns = 0;
        }

        // stay still in the corner
        if (row == m_cornerRow && col == m_cornerCol)
        {
            return;
        }

        int bestDistance = m_board_row_max + m_board_col_max;

        // find the best move toward the corner
        for (int d = 1; d <= 8; d++)
        {
            int nextRow = row;
            int nextCol = col;

            for (int step = 1; step <= get_move_speed(); step++)
            {
                nextRow += directions[d].first;
                nextCol += directions[d].second;

                if (!isSafe(nextRow, nextCol))
                {
                    break;
                }

                int cornerDistance = std::abs(nextRow - m_cornerRow) + std::abs(nextCol - m_cornerCol);

                if (cornerDistance < bestDistance)
                {
                    bestDistance = cornerDistance;
                    direction = d;
                    distance = step;
                }
            }
        }
    }
};

extern "C" RobotBase* create_robot()
{
    return new Robot_Sniper();
}