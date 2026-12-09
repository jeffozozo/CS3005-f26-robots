#include "RobotBase.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <utility>
#include <vector>

class Robot_Leonardo_the_maximus : public RobotBase
{
private:
    using Position = std::pair<int, int>;

    // Remember terrain separately from temporary enemy sightings.
    struct CellMemory
    {
        char terrain = '?';
        int last_seen = -1000000;
        int enemy_seen = -1000000;
        int blocked_until = -1;
        int visits = 0;
    };

    struct Move
    {
        int direction = 0;
        int distance = 0;
        double score = -std::numeric_limits<double>::infinity();
    };

    std::map<Position, CellMemory> memory;
    std::vector<Position> enemies;
    std::mt19937 generator{std::random_device{}()};
    int turn = 0;
    int scan_direction = 0;
    int last_scan[9] = {};
    Position current = {-1, -1};
    Position last_target = {-1, -1};
    int last_shot_turn = -1000000;
    int last_retreat = -1000000;
    int previous_health = 100;
    int previous_armor = 5;
    int damage_received = 0;
    int armor_lost = 0;
    // Rolling damage history detects repeated small hits before armor is gone.
    std::array<int, 3> recent_damage = {0, 0, 0};
    std::array<int, 3> recent_armor_loss = {0, 0, 0};
    int pressure_turns = 0;
    int quiet_turns = 0;
    bool under_pressure = false;
    Move retreat_move;
    bool movement_pending = false;
    Position move_start = {-1, -1};
    Move attempted_move;
    // V7-C: Opening deployment is independent of the V7-T tracking experiment.
    Move deployment_move;

    bool in_bounds(const Position& p) const
    {
        return p.first >= 0 && p.first < m_board_row_max && p.second >= 0 && p.second < m_board_col_max;
    }

    static int distance_between(const Position& a, const Position& b)
    {
        return std::max(std::abs(a.first - b.first), std::abs(a.second - b.second));
    }

    static Position advance(const Position& p, int direction, int distance)
    {
        return {p.first + directions[direction].first * distance, p.second + directions[direction].second * distance};
    }

    const CellMemory& remembered(const Position& p) const
    {
        static const CellMemory unknown;
        auto found = memory.find(p);
        return found == memory.end() ? unknown : found->second;
    }

    static bool is_hazard(char type)
    {
        return type == 'M' || type == 'P' || type == 'F' || type == 'X';
    }

    // A failed or shortened move provides evidence of an obstruction,
    // but not necessarily a permanent obstacle. Reconsider it later.
    void update_position()
    {
        int row, col;
        get_current_location(row, col);
        Position actual = {row, col};
        if (movement_pending)
        {
            int progress = distance_between(move_start, actual);
            if (progress < attempted_move.distance && actual == advance(move_start, attempted_move.direction, progress))
            {
                Position blocked = advance(move_start, attempted_move.direction, progress + 1);
                if (in_bounds(blocked) && get_move_speed() > 0)
                {
                    memory[blocked].blocked_until = turn + 4;
                }
            }
        }
        movement_pending = false;
        if (in_bounds(actual))
        {
            CellMemory& cell = memory[actual];
            if (actual != current)
            {
                cell.visits++;
            }
            cell.last_seen = turn;
            cell.enemy_seen = -1000000;
            // A stationary robot may be sitting on a pit or flame.
            if (get_move_speed() == 0)
            {
                cell.terrain = 'P';
            }
            else if (cell.terrain == '?')
            {
                cell.terrain = '.';
            }
        }
        current = actual;
    }

    // Use the documented cardinal scan and our arena's diagonal pattern
    // to predict coverage. For empty diagonal cells, only trust the center
    // line: another student's arena may implement the side cells differently.
    std::set<Position> radar_cells(int direction, bool conservative) const
    {
        std::set<Position> cells;
        auto add = [&](const Position& p)
        {
            if (in_bounds(p) && p != current)
            {
                cells.insert(p);
            }
        };
        if (direction == 0)
        {
            for (int d = 1; d <= 8; d++)
            {
                add(advance(current, d, 1));
            }
            return cells;
        }
        int dr = directions[direction].first;
        int dc = directions[direction].second;
        int limit = std::max(m_board_row_max, m_board_col_max);
        for (int step = 1; step <= limit; step++)
        {
            Position p = advance(current, direction, step);
            add(p);
            if (dr == 0)
            {
                add({p.first - 1, p.second});
                add({p.first + 1, p.second});
            }
            else if (dc == 0)
            {
                add({p.first, p.second - 1});
                add({p.first, p.second + 1});
            }
            else if (!conservative)
            {
                add({p.first - dr, p.second});
                add({p.first, p.second - dc});
            }
        }
        return cells;
    }

    // Retain living enemy sightings only briefly; they may move next turn.
    bool recent_enemy(const CellMemory& cell, int age = 2) const
    {
        return turn - cell.enemy_seen <= age;
    }

    int nearest_enemy(const Position& p) const
    {
        int nearest = 1000000;
        for (const Position& enemy : enemies)
        {
            nearest = std::min(nearest, distance_between(p, enemy));
        }
        return nearest;
    }

    // Score potential exposure to observed and recently observed enemies.
    // Radar does not reveal weapon types, so assume nearby robots may be dangerous.
    double threat_cost(const Position& p) const
    {
        double cost = 0.0;
        for (const auto& [location, cell] : memory)
        {
            if (!recent_enemy(cell, 2) || location == current)
            {
                continue;
            }
            int d = distance_between(p, location);
            double weight = cell.enemy_seen == turn ? 1.0 : 0.35;
            // Close-range threats matter more than distant railgun opponents.
            double danger = d <= 1 ? 95.0 : d <= 4 ? 16.0 * (5 - d) : d <= 7 ? 3.0 * (8 - d) : 0.0;
            int dr = std::abs(p.first - location.first);
            int dc = std::abs(p.second - location.second);
            // Straight or diagonal alignment makes detection by common radar scans easier.
            if (dr <= 1 || dc <= 1 || std::abs(dr - dc) <= 1)
            {
                danger += 5.0;
            }
            cost += weight * danger;
        }
        return cost;
    }

    // Never cross known hazards. During emergency retreat, limited exploration
    // of unknown cells is preferable to remaining under concentrated fire.
    Move choose_move(bool escape) const
    {
        Move best;
        double original_threat = threat_cost(current);
        for (int direction = 1; direction <= 8; direction++)
        {
            double path_score = 0.0;
            for (int step = 1; step <= get_move_limit(); step++)
            {
                Position p = advance(current, direction, step);
                if (!in_bounds(p))
                {
                    break;
                }
                const CellMemory& cell = remembered(p);
                if (is_hazard(cell.terrain) || recent_enemy(cell, 1) || cell.blocked_until >= turn)
                {
                    break;
                }
                bool unknown = cell.terrain != '.';
                path_score += unknown ? -6.0 : 2.0;
                if (escape && unknown && step == 1)
                {
                    path_score -= 8.0;
                }
                int edge = std::min({p.first, p.second, m_board_row_max - 1 - p.first, m_board_col_max - 1 - p.second});
                double score = path_score + 12.0 / (1 + cell.visits) - 3.0 * std::min(cell.visits, 8);
                if (escape)
                {
                    score += 1.6 * (original_threat - threat_cost(p)) + 10.0 * step;
                    // Prefer a clear first cell and avoid being cornered.
                    score += 1.5 * std::min(edge, 3);
                    // A nearby enemy can move before the next scan. Prefer
                    // destinations with more distance from all fresh contacts.
                    if (!enemies.empty())
                    {
                        score += 3.0 * std::min(6, nearest_enemy(p));
                    }
                    // Avoid repeating a failed or recent retreat destination.
                    if (damage_received > 0 && !movement_pending && p == move_start)
                    {
                        score -= 15.0;
                    }
                    // Do not move closer to a confirmed immediate threat.
                    if (!enemies.empty() && nearest_enemy(p) <= 1)
                    {
                        continue;
                    }
                }
                else
                {
                    score += 2.0 * step + 0.5 * std::min(edge, 5) - threat_cost(p);
                    score += std::min(8, std::max(0, turn - cell.last_seen)) * 0.5;
                    // Move toward distant, recent contacts when searching for survivors.
                    for (const auto& [location, info] : memory)
                    {
                        if (recent_enemy(info, 3) && distance_between(p, location) > 4)
                        {
                            score += 0.8 * (distance_between(current, location) - distance_between(p, location));
                        }
                    }
                }
                if (score > best.score)
                {
                    best = {direction, step, score};
                }
                if (unknown && !escape)
                {
                    break;
                }
            }
        }
        return best;
    }

    int corner_distance(const Position& p) const
    {
        int row_edge = std::min(p.first, m_board_row_max - 1 - p.first);
        int col_edge = std::min(p.second, m_board_col_max - 1 - p.second);
        return std::max(0, std::max(row_edge, col_edge) - 2);
    }

    bool opening_deployment() const
    {
        return turn <= 5 && move_limit > 0;
    }

    bool deployment_blocked(const Position& p) const
    {
        if (!in_bounds(p))
        {
            return true;
        }
        const CellMemory& cell = remembered(p);
        return is_hazard(cell.terrain) || recent_enemy(cell, 1) || cell.blocked_until >= turn;
    }

    // Scan a promising route before walking it. Only execute a deployment
    // move whose entire path is confirmed clear this turn or the previous turn.
    Move choose_deployment(bool require_clear) const
    {
        Move best;
        int original_distance = corner_distance(current);
        if (original_distance == 0)
        {
            return best;
        }
        for (int d = 1; d <= 8; d++)
        {
            for (int step = 1; step <= move_limit; step++)
            {
                Position p = advance(current, d, step);
                if (deployment_blocked(p))
                {
                    break;
                }
                const CellMemory& cell = remembered(p);
                if (require_clear && (cell.terrain != '.' || turn - cell.last_seen > 1))
                {
                    break;
                }
                // A retreat from immediate danger is handled by the original V6 logic.
                if (nearest_enemy(p) <= 4 || threat_cost(p) > threat_cost(current) + 3.0)
                {
                    break;
                }
                int progress = original_distance - corner_distance(p);
                if (progress <= 0)
                {
                    continue;
                }
                int exits = 0;
                for (int e = 1; e <= 8; e++)
                {
                    if (!deployment_blocked(advance(p, e, 1)))
                    {
                        exits++;
                    }
                }
                // Unknown adjacent cells are possible exits, not guaranteed exits.
                if (exits < 2)
                {
                    continue;
                }
                double score = 12.0 * progress + 0.5 * exits - threat_cost(p) - 2.0 * cell.visits;
                if (!require_clear)
                {
                    score += 2.0 * std::min(5, turn - last_scan[d]);
                }
                if (score > best.score)
                {
                    best = {d, step, score};
                }
            }
        }
        return best;
    }

    int get_move_limit() const
    {
        return move_limit;
    }

    int move_limit = 0;

    // Predict railgun intersections using the same DDA approach as Arena.cpp.
    // Only directly observed opponents are used to select a shot.
    int shot_hits(const Position& target) const
    {
        int dr = target.first - current.first;
        int dc = target.second - current.second;
        int steps = std::max(std::abs(dr), std::abs(dc));
        if (steps == 0)
        {
            return 0;
        }
        double row_increment = static_cast<double>(dr) / steps;
        double col_increment = static_cast<double>(dc) / steps;
        int hits = 0;
        int limit = std::max(m_board_row_max, m_board_col_max);
        for (int step = 1; step <= limit; step++)
        {
            Position p = {current.first + static_cast<int>(std::round(row_increment * step)), current.second + static_cast<int>(std::round(col_increment * step))};
            if (!in_bounds(p))
            {
                break;
            }
            if (std::find(enemies.begin(), enemies.end(), p) != enemies.end())
            {
                hits++;
            }
        }
        return hits;
    }

public:
    Robot_Leonardo_the_maximus() : RobotBase(2, 5, railgun)
    {
        m_name = "Leonardo the maximus";
    }

    void get_radar_direction(int& radar_direction) override
    {
        turn++;
        damage_received = std::max(0, previous_health - get_health());
        armor_lost = std::max(0, previous_armor - get_armor());
        previous_health = get_health();
        previous_armor = get_armor();
        recent_damage[(turn - 1) % 3] = damage_received;
        recent_armor_loss[(turn - 1) % 3] = armor_lost;
        int damage_sum = recent_damage[0] + recent_damage[1] + recent_damage[2];
        int armor_sum = recent_armor_loss[0] + recent_armor_loss[1] + recent_armor_loss[2];
        // Require fresh damage so an old hit does not cause endless retreat.
        under_pressure = damage_received >= 20 || armor_lost >= 2 || (damage_received > 0 && (damage_sum >= 25 || armor_sum >= 2)) || (get_health() <= 35 && damage_received >= 8);
        pressure_turns = under_pressure ? pressure_turns + 1 : 0;
        move_limit = std::max(0, get_move_speed());
        update_position();
        enemies.clear();
        retreat_move = Move{};
        deployment_move = Move{};
        double best_score = -std::numeric_limits<double>::infinity();
        std::uniform_real_distribution<double> tie_break(0.0, 0.5);
        bool tracking = false;
        bool nearby_contact = false;
        for (const auto& [location, cell] : memory)
        {
            if (location != current && recent_enemy(cell, 1))
            {
                tracking = true;
                nearby_contact = nearby_contact || distance_between(current, location) <= 2;
            }
        }
        // V5: Scan for distant targets immediately unless the opening is dangerous.
        // Under pressure, use long-range radar unless a recent nearby contact
        // warrants a local check. A local check must be followed by a long scan.
        bool local_check = (turn == 1 && under_pressure) || (under_pressure && nearby_contact && scan_direction != 0 && turn - last_scan[0] >= 3) || (!under_pressure && !tracking && turn % 6 == 0);
        Move route_scan;
        if (opening_deployment() && !under_pressure && !nearby_contact && corner_distance(current) > 0)
        {
            route_scan = choose_deployment(false);
        }
        if (route_scan.distance > 0)
        {
            scan_direction = route_scan.direction;
        }
        else if (local_check)
        {
            scan_direction = 0;
        }
        else
        {
            for (int direction = 0; direction <= 8; direction++)
            {
                if ((under_pressure || turn == 1) && direction == 0)
                {
                    continue;
                }
                auto cells = radar_cells(direction, false);
                if (cells.empty())
                {
                    continue;
                }
                double score = std::min(12, turn - last_scan[direction]) * (under_pressure ? 5.0 : 2.0) + tie_break(generator);
                if (under_pressure)
                {
                    // Broaden the search when taking fire, instead of repeatedly
                    // scanning a target that may not be the source of the damage.
                    score += direction == scan_direction && pressure_turns > 1 ? -25.0 : 0.0;
                }
                for (const Position& p : cells)
                {
                    const CellMemory& cell = remembered(p);
                    score += cell.terrain == '?' ? 0.8 : 0.1 * std::min(10, std::max(0, turn - cell.last_seen));
                    if (recent_enemy(cell, 1))
                    {
                        score += under_pressure ? 45.0 : 120.0;
                        if (distance_between(current, p) <= 2)
                        {
                            score += under_pressure ? 45.0 : 35.0;
                        }
                    }
                    else if (recent_enemy(cell, 3))
                    {
                        score += 14.0;
                    }
                }
                if (direction == 0)
                {
                    score -= 8.0;
                }
                if (score > best_score)
                {
                    best_score = score;
                    scan_direction = direction;
                }
            }
        }
        last_scan[scan_direction] = turn;
        radar_direction = scan_direction;
    }

    void process_radar_results(const std::vector<RadarObj>& radar_results) override
    {
        enemies.clear();
        std::set<Position> occupied;
        for (const RadarObj& obj : radar_results)
        {
            Position p = {obj.m_row, obj.m_col};
            if (!in_bounds(p) || p == current)
            {
                continue;
            }
            occupied.insert(p);
            CellMemory& cell = memory[p];
            cell.last_seen = turn;
            if (obj.m_type == 'R')
            {
                cell.enemy_seen = turn;
                if (std::find(enemies.begin(), enemies.end(), p) == enemies.end())
                {
                    enemies.push_back(p);
                }
            }
            else if (is_hazard(obj.m_type))
            {
                cell.terrain = obj.m_type;
                cell.enemy_seen = -1000000;
            }
        }
        // An omitted cell in the documented scan is empty, not an enemy.
        // Do not infer empty cells from an ambiguous diagonal side ray.
        for (const Position& p : radar_cells(scan_direction, true))
        {
            if (occupied.count(p) == 0)
            {
                CellMemory& cell = memory[p];
                cell.terrain = '.';
                cell.last_seen = turn;
                cell.enemy_seen = -1000000;
                cell.blocked_until = -1;
            }
        }
    }

    bool get_shot_location(int& shot_row, int& shot_col) override
    {
        // Survival overrides shooting when recent damage suggests concentrated fire.
        // Unlike the first version, emergency retreat is not subject to a cooldown
        // or a requirement that the complete route was previously scanned.
        int nearest = nearest_enemy(current);
        // V6: Do not wait through an unlocated attack that deals at least 10 HP.
        // Keep the existing retreat rules for detected enemies and heavy fire.
        bool unseen_attack = enemies.empty() && damage_received >= 10;
        if (move_limit > 0 && (under_pressure || nearest <= 1 || unseen_attack))
        {
            Move escape = choose_move(true);
            if (escape.distance > 0)
            {
                Position destination = advance(current, escape.direction, escape.distance);
                bool improves = threat_cost(destination) < threat_cost(current) - 5.0;
                bool no_contacts = enemies.empty();
                bool severe = damage_received >= 30 || armor_lost >= 2 || get_health() <= 35;
                // Incoming damage can originate outside the scan. Do not let an
                // unrelated distant contact prevent an emergency reposition.
                bool plausible_escape = escape.distance >= 2 && threat_cost(destination) <= threat_cost(current) + 3.0;
                if (improves || ((under_pressure || unseen_attack) && (no_contacts || (severe && plausible_escape))))
                {
                    retreat_move = escape;
                    last_retreat = turn;
                    quiet_turns = 0;
                    return false;
                }
            }
        }
        // Emergency movement above always takes precedence. Do not abandon
        // multi-target attacks or approach any confirmed close-range enemy.
        if (opening_deployment() && !under_pressure && damage_received < 10 && nearest > 4 && corner_distance(current) > 0)
        {
            Move candidate = choose_deployment(true);
            bool multi_hit = false;
            for (const Position& enemy : enemies)
            {
                multi_hit = multi_hit || shot_hits(enemy) >= 2;
            }
            if (candidate.distance > 0 && !multi_hit)
            {
                deployment_move = candidate;
                quiet_turns = 0;
                return false;
            }
        }
        if (enemies.empty())
        {
            quiet_turns++;
            return false;
        }
        quiet_turns = 0;
        Position target = enemies.front();
        double best_score = -std::numeric_limits<double>::infinity();
        int best_hits = 0;
        for (const Position& enemy : enemies)
        {
            int dr = enemy.first - current.first;
            int dc = enemy.second - current.second;
            if (dr != 0 && dc != 0 && std::abs(dr) != std::abs(dc))
            {
                continue;
            }
            int hits = shot_hits(enemy);
            int distance = distance_between(current, enemy);
            double score = 100.0 * hits + (distance <= 4 ? 25.0 : 0.0) - 0.2 * distance;
            if (enemy == last_target && turn - last_shot_turn <= 1)
            {
                score += 30.0;
            }
            if (score > best_score)
            {
                best_score = score;
                best_hits = hits;
                target = enemy;
            }
        }
        if (best_hits == 0)
        {
            return false;
        }
        // Do not surrender a multi-hit opportunity. Retreat only from an
        // immediate threat when a known clear path substantially improves distance.
        if (best_hits == 1 && nearest <= 2 && move_limit > 0 && turn - last_retreat >= 3)
        {
            Move escape = choose_move(true);
            if (escape.distance > 0 && nearest_enemy(advance(current, escape.direction, escape.distance)) >= nearest + 2)
            {
                retreat_move = escape;
                last_retreat = turn;
                return false;
            }
        }
        shot_row = target.first;
        shot_col = target.second;
        last_target = target;
        last_shot_turn = turn;
        return true;
    }

    void get_move_direction(int& direction, int& distance) override
    {
        direction = 0;
        distance = 0;
        if (move_limit == 0)
        {
            return;
        }
        // In the opening, hold a good corner or wait for a verified route.
        // Never suppress the original emergency escape decision.
        if (opening_deployment() && retreat_move.distance == 0)
        {
            if (deployment_move.distance > 0)
            {
                direction = deployment_move.direction;
                distance = deployment_move.distance;
                move_start = current;
                attempted_move = deployment_move;
                movement_pending = true;
            }
            return;
        }
        // Search from a fixed position for a few turns before relocating.
        // This lets directional radar sweep the area without unnecessary movement.
        if (retreat_move.distance == 0 && !under_pressure && enemies.empty() && quiet_turns % 4 != 0)
        {
            return;
        }
        Move best = retreat_move.distance > 0 ? retreat_move : choose_move(false);
        if (best.distance > 0)
        {
            direction = best.direction;
            distance = best.distance;
            move_start = current;
            attempted_move = best;
            movement_pending = true;
        }
    }
};

extern "C" RobotBase* create_robot()
{
    return new Robot_Leonardo_the_maximus();
}
