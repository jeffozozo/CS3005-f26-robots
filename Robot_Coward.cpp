#include "RobotBase.h"
#include <vector>
#include <algorithm>
#include <cstdlib>
#include <cmath>

class Robot_Coward : public RobotBase {
private:
    int m_last_health = 100; // to notice when we've been hit
    int m_cur_r = -1, m_cur_c = -1; // where we are this turn
    int m_prev_r = -1, m_prev_c = -1; // where we were last turn
    int m_flee_turns = 0; // turns of fleeing left
    int m_hit_streak = 0; // how many turns in a row we've been hit
    std::vector<RadarObj> m_hit_once; // cells where a sniper hit us one time
    std::vector<RadarObj> m_hot; // cells hit twice -> never stop here again
    int m_home_lap = 0; // lap direction from the last time we were on lane 1 (0 = don't know yet)
    std::vector<RadarObj> m_obstacles; // M, P, F: permanent things that don't move
    std::vector<RadarObj> m_robots; // R, X: store this for one turn only since they can move
    int m_asked_dir = 0;                // direction we asked to move last turn (0 = didn't move)
    int m_asked_r = -1, m_asked_c = -1; // where we were when we asked

    // for sweeping so i can shoot people
    int m_radar_tick = 0;
    int m_sweep = 0;

    // direction tables, static so choose_move and get_radar_direction share one copy
    //                                 dir:  0  1  2  3  4  5  6  7  8
    static constexpr int diag_in[9]   = {      0, 8, 0, 2, 0, 4, 0, 6, 0 }; // forward + inward
    static constexpr int diag_out[9]  = {      0, 2, 0, 4, 0, 6, 0, 8, 0 }; // forward + outward
    static constexpr int inward[9]    = {      0, 7, 0, 1, 0, 3, 0, 5, 0 }; // straight inward
    static constexpr int opposite[9]  = {      0, 5, 6, 7, 8, 1, 2, 3, 4 }; // straight backward

    bool in_list(const std::vector<RadarObj>& list, int r, int c) {
        for (const RadarObj& obj : list)
            if (obj.m_row == r && obj.m_col == c) return true;
        return false;
        }
    bool saw_live_robot() {
    for(const RadarObj& robot : m_robots) {
        if(robot.m_type == 'R') {
            return true;
        }}
    return false;
    }

    // how many cells in a row are safe going in dir, up to max (same loop as Rule 2)
    int safe_run(int r, int c, int dir, int max) {
        int safe = 0;
        for (int step = 1; step <= max; ++step) {
            int next_r = r + step * directions[dir].first;
            int next_c = c + step * directions[dir].second;
            if (!is_safe(next_r, next_c)) break;   // stop BEFORE the first unsafe cell
            safe = step;
        }
        return safe;
    }

    // which way to flee: inward by default, or sideways to the closest live robot if we see one
    int flee_direction(int r, int c, int way) {
        int in_dir = inward[way];
        if (m_hit_streak >= 2 && m_hit_streak % 2 == 0) in_dir = way; // hit back to back, inward isn't working so flee forward
        const RadarObj* closest = nullptr;
        int best = 999;
        for (const RadarObj& robot : m_robots) {
            if (robot.m_type != 'R') continue; // skip dead robots
            int dist = std::max(std::abs(robot.m_row - r), std::abs(robot.m_col - c));
            if (dist < best) {
                best = dist;
                closest = &robot;
            }
        }
        if (closest) {
            int dr = closest->m_row - r;
            int dc = closest->m_col - c;
            int cand_a, cand_b;
            if (std::abs(dr) <= std::abs(dc)) { cand_a = 1; cand_b = 5; } // robot is to the side: go up or down
            else                              { cand_a = 3; cand_b = 7; } // robot is above or below: go right or left
            // pick whichever side has more safe room
            int run_a = safe_run(r, c, cand_a, get_move_speed());
            int run_b = safe_run(r, c, cand_b, get_move_speed());
            in_dir = (run_b > run_a) ? cand_b : cand_a;
        }
        return in_dir;
    }



public:
    Robot_Coward() : RobotBase(5, 2, flamethrower) {}   // move 5, armor 2

    
    void process_radar_results(const std::vector<RadarObj>& radar_results) override {
        m_robots.clear();
        for (const RadarObj& obj : radar_results) {
            if (obj.m_type == 'R' || obj.m_type == 'X') {
                m_robots.push_back(obj);
            } else if (!in_list(m_obstacles, obj.m_row, obj.m_col)) {
            if (obj.m_type == 'M' || obj.m_type == 'P' || obj.m_type == 'F') {
                m_obstacles.push_back(obj);}
            }
        }
    }

    bool get_shot_location(int& shot_row, int& shot_col) override {
        int my_r, my_c;
        get_current_location(my_r, my_c);

        int best = 999;
        bool found = false;  // did we find anyone?

        for (const RadarObj& obj : m_robots) {
            if (obj.m_type == 'X') {
                continue; // skip dead robots
            }
            int dist = std::max(std::abs(obj.m_row - my_r), std::abs(obj.m_col - my_c));
            if (dist <= 4 && dist < best) {
                best = dist;
                shot_row = obj.m_row;
                shot_col = obj.m_col;
                found = true;
            }
        }
        return found;
    }

    void plan(int& direction, int& distance) {
        int r, c;
        get_current_location(r, c);
        int lane = std::min({ r, c, m_board_row_max - 1 - r, m_board_col_max - 1 - c });
        int L = (lane >= 1 && lane <= 3) ? lane : 1;
        int top = L, bottom = m_board_row_max - 1 - L;
        int left = L, right = m_board_col_max - 1 - L;

        direction = 0;
        distance = 0; // how far until next corner

        // on second outmost ring, go counterclockwise around the ring
        if (c == left && r < bottom) { // left side: go down
            direction = 5;
            distance = bottom - r;}
        else if (r == bottom && c < right) { // bottom: go right
            direction = 3;
            distance = right - c;} 
        else if (c == right && r > top) { // right side: go up
            direction = 1;
            distance = r - top;}
        else if (r == top && c > left) { // top: go left
            direction = 7;
            distance = c - left;}
        else {
            // not on the ring yet: get onto it
            if(r < top) {
                direction = 5; // go down
                distance = top - r;
            } else if(r > bottom) {
                direction = 1; // go up
                distance = r - bottom;
            } else if(c < left) {
                direction = 3; // go right
                distance = left - c;
            } else if(c > right) {
                direction = 7; // go left
                distance = c - right;
            } else {
                // your in the middle, pick the closest ring side
                int dist_top = r - top;
                int dist_bottom = bottom - r;
                int dist_left = c - left;
                int dist_right = right - c;

                // pick direction with the minimum distance
                int min_dist = std::min({dist_top, dist_bottom, dist_left, dist_right});
                if(min_dist == dist_top) {
                    direction = 1; // go up
                    distance = dist_top;
                } else if(min_dist == dist_bottom) {
                    direction = 5; // go down
                    distance = dist_bottom;
                } else if(min_dist == dist_left) {
                    direction = 7; // go left
                    distance = dist_left;
                } else { // min_dist == dist_right
                    direction = 3; // go right
                    distance = dist_right;
                }
            }
        }

        // never ask for more than our speed (the arena caps it anyway)
        if (distance > get_move_speed()) distance = get_move_speed();
    }

    bool is_safe(int r, int c, bool allow_prev = false) { // Is this cell safe to move into?
        if (r <= 0 || c <= 0 || r >= m_board_row_max - 1 || c >= m_board_col_max - 1) {
            return false;}
        if (in_list(m_obstacles, r, c)) {
            return false;}
        for (const RadarObj& robot : m_robots) {
            if (robot.m_row == r && robot.m_col == c) {
                return false;}}
        if (!allow_prev && r == m_prev_r && c == m_prev_c) {  // allowing stepping back into the cell we just left is optional in case were boxed in
            return false;}
        return true;
    }

    // Decides on the best move direction and distance, goes through rules and first one that works we take.
    void choose_move(int& direction, int& distance) {
        int lap, lap_dist;
        plan(lap, lap_dist);
        int r, c;
        get_current_location(r, c);
        // lane is the number of cells to the nearest edge (0 = on edge, 1 = 1 cell from edge which is our target)
        int lane = std::min({ r, c, m_board_row_max - 1 - r, m_board_col_max - 1 - c });

        direction = 0;
        distance = 0;
        if (lap == 0) return;
        if (lane == 1) m_home_lap = lap; // on our home lane: remember which way we lap
        int way = (lane > 1 && m_home_lap != 0) ? m_home_lap : lap;  // off-lane: trust the memory

        // Rule 0: if we were hit last turn, flee straight inward as far as we can go, up to our move speed
        if (m_flee_turns > 0) {
            m_flee_turns--;
            // count safe cells going straight inward, up to our move speed
            int in_dir = flee_direction(r, c, way);
            int flee = 0;
            for (int step = 1; step <= get_move_speed(); ++step) {
                int next_r = r + step * directions[in_dir].first;
                int next_c = c + step * directions[in_dir].second;
                if (!is_safe(next_r, next_c)) break;   // stop BEFORE the first unsafe cell
                flee = step;}

            // don't END the flee on a cell where a sniper hit us twice
            while (flee > 0 && in_list(m_hot, r + flee * directions[in_dir].first, c + flee * directions[in_dir].second)) {
                flee--;}
            if (flee > 0) {
                direction = in_dir;
                distance = flee;
                return;}
        }

        // Rule 0.5: we see a live robot, hunt it if we're healthy, back off if we're hurt
        const int HUNT_HP = 75; // hunt at or above this health, avoid below it
        const int FLAME_RANGE = 4; // flamethrower range, same as get_shot_location
        const RadarObj* enemy = nullptr;
        int enemy_dist = 999;
        for (const RadarObj& robot : m_robots) { // find the closest live robot
            if (robot.m_type != 'R') continue; // skip dead robots
            int d = std::max(std::abs(robot.m_row - r), std::abs(robot.m_col - c));
            if (d < enemy_dist) { enemy_dist = d; enemy = &robot; }
        }
        if (enemy) {
            int er = enemy->m_row - r;
            int ec = enemy->m_col - c;
            if (get_health() >= HUNT_HP) {
                // hunt: pick the direction that points at it
                int step_r = (er > 0) - (er < 0);
                int step_c = (ec > 0) - (ec < 0);
                int hunt_dir = 0;
                for (int d = 1; d <= 8; ++d)
                    if (directions[d].first == step_r && directions[d].second == step_c) { hunt_dir = d; break; }
                if (hunt_dir != 0) {
                    int run = safe_run(r, c, hunt_dir, get_move_speed());
                    int go = 0; // how far until it's in flame range
                    for (int step = 1; step <= run; ++step) {
                        int nr = r + step * step_r;
                        int nc = c + step * step_c;
                        if (nr == enemy->m_row && nc == enemy->m_col) break; // never land on its cell
                        go = step;
                        if (std::max(std::abs(enemy->m_row - nr), std::abs(enemy->m_col - nc)) <= FLAME_RANGE) break; // in range, stop here
                    }
                    if (go > 0) {
                        direction = hunt_dir;
                        distance = go;
                        return;}
                }
            } else {
                // avoid: only back off if our lap is heading toward it
                if (directions[lap].first * er + directions[lap].second * ec > 0) {
                    int back = opposite[lap];
                    int run = safe_run(r, c, back, get_move_speed());
                    while (run > 0 && in_list(m_hot, r + run * directions[back].first, c + run * directions[back].second)) {
                        run--;} // don't END the retreat on a cell where a sniper hit us twice
                    if (run > 0) {
                        direction = back;
                        distance = run;
                        return;}
                }
            }
        }

        // Rule 1: off our lane? Slide diagonally forward + outward, as far as safe, landing on lane 1
        if (lane > 1) {
            int d = diag_out[way];
            int max_steps = std::min(get_move_speed(), lane - 1); // lane-1 lands exactly on lane 1
            int go = 0;
            for (int step = 1; step <= max_steps; ++step) {
                int next_r = r + step * directions[d].first;
                int next_c = c + step * directions[d].second;

                if (!is_safe(next_r, next_c)) break;   // stop BEFORE the first unsafe cell
                go = step;
            }
            while (go > 0 && in_list(m_hot, r + go * directions[d].first, c + go * directions[d].second)) { 
                go--; // don't END the slide on a cell where a sniper hit us twice
            }
            if (go > 0) {
                direction = d;
                distance = go;
                return;
            }
        }

        // Rule 2: go straight ahead, as far as the cells are known to be safe
        int safe = 0;
        for (int step = 1; step <= lap_dist; ++step) {
            int next_r = r + step * directions[lap].first;
            int next_c = c + step * directions[lap].second;
            if (!is_safe(next_r, next_c)) break;   // stop BEFORE the first unsafe cell
            safe = step;
        } 
        while (safe > 0 && in_list(m_hot, r + safe * directions[lap].first, c + safe * directions[lap].second)) { // don't END the move on a cell where a sniper hit us twice
            safe--; 
        }
        if (safe > 0) {
            direction = lap;
            distance = safe;
            return;}

        // // Rule 3: blocked ahead. Slide diagonally inward, beside the obstacle
        int diag_in_r = r + directions[diag_in[lap]].first;
        int diag_in_c = c + directions[diag_in[lap]].second;
        if (is_safe(diag_in_r, diag_in_c)) {
            direction = diag_in[lap];
            distance = 1;
            return;}

        // // Rule 4: diagonal blocked too. Step straight inward one lane and retry next turn
        int inward_r = r + directions[inward[lap]].first;
        int inward_c = c + directions[inward[lap]].second;
        if (is_safe(inward_r, inward_c)) {
            direction = inward[lap];
            distance = 1;
            return;}

        // Rule 5: boxed in, mark this spot as a dead end (a mound), then back up the way we came.
        m_obstacles.push_back(RadarObj('M', r, c));

        int back_r = r + directions[opposite[lap]].first;
        int back_c = c + directions[opposite[lap]].second;
        if(is_safe(back_r, back_c, true)) { // allow stepping back into the cell we just left
            direction = opposite[lap];
            distance = 1;
            return;}
        else {
            // Rule 6: nothing is known to be safe, so wait
            direction = 0;
            distance = 0;
            return;}
    }

    //run all the move rules, then remember what we asked for and where we were.
    void get_move_direction(int& direction, int& distance) override {
        choose_move(direction, distance); // all the rules
        get_current_location(m_asked_r, m_asked_c);
        m_asked_dir = (distance > 0) ? direction : 0;
    }

    void get_radar_direction(int& radar_direction) override {
        int r, c;
        get_current_location(r, c);

        // asked to move last turn but didn't budge? something we couldn't see blocked us, mark it as a mound
        if (m_asked_dir != 0 && r == m_asked_r && c == m_asked_c) {
            int blocked_r = r + directions[m_asked_dir].first;
            int blocked_c = c + directions[m_asked_dir].second;
            if (!in_list(m_obstacles, blocked_r, blocked_c)) {
                m_obstacles.push_back(RadarObj('M', blocked_r, blocked_c));}
        }
        m_asked_dir = 0; // always reset, on a turn we shot we didn't move so this shouldn't trigger

        if (get_health() < m_last_health) { // hit last turn, then flee 2 turns
            m_flee_turns = 2;
            m_hit_streak++; // one more hit in a row
            if (!saw_live_robot()) { // no robot alive in sight, camper or sniper
                if (!in_list(m_hit_once, r, c)) { 
                    m_hit_once.push_back(RadarObj('H', r, c));
                } else if (!in_list(m_hot, r, c)) { 
                    m_hot.push_back(RadarObj('H', r, c));}}
        } else {
            m_hit_streak = 0; // not hit last turn, streak is broken
        }
        m_last_health = get_health();
        int dir, dist;
        plan(dir, dist);
        if (r != m_cur_r || c != m_cur_c) {   // only if we actually moved
            m_prev_r = m_cur_r;  m_prev_c = m_cur_c;
            m_cur_r = r;         m_cur_c = c;
        }

        // fleeing this turn? look where the flee will actually go, not where the lap goes
        if (m_flee_turns > 0) {
            int lane = std::min({ r, c, m_board_row_max - 1 - r, m_board_col_max - 1 - c });
            int way = (lane > 1 && m_home_lap != 0) ? m_home_lap : dir; // same choice as choose_move
            radar_direction = flee_direction(r, c, way);
            return;
        }

        int ahead_r = r + directions[dir].first;
        int ahead_c = c + directions[dir].second;
        if(dir != 0 && !is_safe(ahead_r, ahead_c)) {
            radar_direction = 0; // if the next cell is not safe, look all around
        } else {
            m_radar_tick++;
            if(m_radar_tick % 2 == 0) { // every even turn look where we're going
                radar_direction = dir;
            } else { // on odd turns look around for enemis
                m_sweep = m_sweep % 8 +1;
                radar_direction = m_sweep;
            }
        }
    }

};

extern "C" RobotBase* create_robot() {
    return new Robot_Coward();
}