#include "RobotBase.h"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <vector>

class Robot_Omega : public virtual RobotBase
{
private:
	int m_turn = 0;
	int m_scan = 0;
	int m_idle = 0;
	int m_burst = 0;
	int m_previous_health = 100;
	int m_damage = 0;
	int m_recent_damage = 0;
	int m_last_seen = -100;
	int m_last_row = -1;
	int m_last_col = -1;
	int m_target_row = -1;
	int m_target_col = -1;
	int m_previous_row = -1;
	int m_previous_col = -1;
	int m_last_evasion = -100;

	int m_scan_age[9] = {};
	int m_activity[9] = {};

	bool m_target = false;
	bool m_evade = false;

	std::set<std::pair<int,int>> m_obstacles;
	std::set<std::pair<int,int>> m_occupied;

	std::map<std::pair<int,int>,int> m_visits;
	std::map<std::pair<int,int>,int> m_clear;

	std::vector<RadarObj> m_enemies;

	int distance(int r1,int c1,int r2,int c2)
	{
		return std::max(
			std::abs(r1-r2),
			std::abs(c1-c2));
	}

	bool inBounds(int r,int c)
	{
		return r>=0 && c>=0 &&
			r<=m_board_row_max &&
			c<=m_board_col_max;
	}

	bool safe(int r,int c)
	{
		return inBounds(r,c) &&
			m_obstacles.count({r,c})==0 &&
			m_occupied.count({r,c})==0;
	}

	int directionTo(int r,int c,int tr,int tc)
	{
		double angle = std::atan2(
			double(tc-c),double(r-tr));

		int d = int(std::round(
			angle/(std::acos(-1.0)/4)));

		return (d+8)%8+1;
	}

	int edgeDistance(int r,int c)
	{
		return std::min(
			std::min(r,c),
			std::min(
				m_board_row_max-r,
				m_board_col_max-c));
	}

	int arenaSize()
	{
		return std::min(
			m_board_row_max+1,
			m_board_col_max+1);
	}

	int countHits(int r,int c,int tr,int tc)
	{
		int length = distance(r,c,tr,tc);

		if(length==0)
		{
			return 0;
		}

		double dr = double(tr-r)/length;
		double dc = double(tc-c)/length;

		int hits = 0;

		for(int step=1; ; step++)
		{
			int nr = r+std::round(dr*step);
			int nc = c+std::round(dc*step);

			if(!inBounds(nr,nc))
			{
				break;
			}

			for(const RadarObj& enemy:m_enemies)
			{
				if(enemy.m_row==nr &&
					enemy.m_col==nc)
				{
					hits++;
				}
			}
		}

		return hits;
	}

	void rememberClear(int r,int c)
	{
		if(safe(r,c))
		{
			m_clear[{r,c}] = m_turn;
		}
	}

	bool recentlyClear(int r,int c)
	{
		auto it = m_clear.find({r,c});

		return it!=m_clear.end() &&
			m_turn-it->second<=5;
	}

	void recordScan(int row,int col)
	{
		if(m_scan==0)
		{
			for(int i=1;i<=8;i++)
			{
				rememberClear(
					row+directions[i].first,
					col+directions[i].second);
			}

			return;
		}

		int dr = directions[m_scan].first;
		int dc = directions[m_scan].second;

		for(int step=1; ; step++)
		{
			int r = row+dr*step;
			int c = col+dc*step;

			if(!inBounds(r,c))
			{
				break;
			}

			rememberClear(r,c);
		}
	}

public:
	Robot_Omega() : RobotBase(2, 5, railgun)
	{
		m_name = "Robot_Omega";
	}

	void get_radar_direction(int& direction) override
	{
		m_turn++;

		m_damage = std::max(
			0,m_previous_health-get_health());

		m_previous_health = get_health();

		m_recent_damage = std::max(
			0,m_recent_damage-4)+m_damage;

		int row,col;
		get_current_location(row,col);

		for(int i=0;i<=8;i++)
		{
			m_scan_age[i]++;

			if(m_turn%5==0)
			{
				m_activity[i] = std::max(
					0,m_activity[i]-1);
			}
		}

		// Maintain contact with a known enemy.
		if(m_target && !m_evade)
		{
			m_scan = directionTo(
				row,col,
				m_target_row,m_target_col);
		}

		// Check nearby cells periodically.
		else if(m_scan_age[0]>=9)
		{
			m_scan = 0;
		}

		// Reacquire recently detected opponents.
		else if(m_turn-m_last_seen<=3 &&
			m_turn%2==0)
		{
			m_scan = directionTo(
				row,col,m_last_row,m_last_col);
		}

		// Prioritize useful and neglected directions.
		else
		{
			int best_score = -1000000;

			for(int i=1;i<=8;i++)
			{
				int r = row+directions[i].first;
				int c = col+directions[i].second;

				if(!inBounds(r,c))
				{
					continue;
				}

				int score = m_scan_age[i]*4;
				score += m_activity[i]*3;

				int reach = 0;

				while(inBounds(
					row+directions[i].first*(reach+1),
					col+directions[i].second*(reach+1)))
				{
					reach++;
				}

				score += std::min(reach,15);

				if(score>best_score)
				{
					best_score = score;
					m_scan = i;
				}
			}
		}

		m_scan_age[m_scan] = 0;
		direction = m_scan;
	}

	void process_radar_results(
		const std::vector<RadarObj>& results) override
	{
		int row,col;
		get_current_location(row,col);

		m_visits[{row,col}]++;

		m_enemies.clear();
		m_occupied.clear();

		m_target = false;
		m_evade = false;

		for(const RadarObj& obj:results)
		{
			if(obj.m_type=='R')
			{
				m_enemies.push_back(obj);

				m_occupied.insert(
					{obj.m_row,obj.m_col});

				m_clear.erase(
					{obj.m_row,obj.m_col});
			}
			else if(obj.m_type=='M' ||
				obj.m_type=='P' ||
				obj.m_type=='F' ||
				obj.m_type=='X')
			{
				m_obstacles.insert(
					{obj.m_row,obj.m_col});

				m_clear.erase(
					{obj.m_row,obj.m_col});
			}
		}

		recordScan(row,col);

		int best_score = -1000000;
		int closest = 1000000;

		for(const RadarObj& enemy:m_enemies)
		{
			int d = distance(
				row,col,enemy.m_row,enemy.m_col);

			closest = std::min(closest,d);

			int hits = countHits(
				row,col,enemy.m_row,enemy.m_col);

			int score = hits*120-d;

			// Prioritize close-range threats.
			if(d<=4)
			{
				score += 45;
			}

			// Maintain fire on the same location.
			if(enemy.m_row==m_target_row &&
				enemy.m_col==m_target_col)
			{
				score += 20;
			}

			if(score>best_score)
			{
				best_score = score;
				m_target_row = enemy.m_row;
				m_target_col = enemy.m_col;
				m_target = true;
			}
		}

		if(m_target)
		{
			m_idle = 0;

			m_last_row = m_target_row;
			m_last_col = m_target_col;
			m_last_seen = m_turn;

			m_activity[m_scan] = std::min(
				10,m_activity[m_scan]+2);
		}
		else
		{
			m_idle++;
		}

		// Evade sustained long-range damage.
		if(get_move_speed()>0 &&
			m_turn-m_last_evasion>=4)
		{
			if(m_target &&
				closest>4 &&
				m_burst>=2 &&
				m_recent_damage>=22 &&
				m_damage>0 &&
				m_enemies.size()==1)
			{
				m_evade = true;
			}

			// Reposition if attacked without seeing anyone.
			if(!m_target &&
				m_recent_damage>=14 &&
				m_damage>0)
			{
				m_evade = true;
			}
		}
	}

	bool get_shot_location(int& row,int& col) override
	{
		if(!m_target || m_evade)
		{
			return false;
		}

		row = m_target_row;
		col = m_target_col;

		m_burst++;

		return true;
	}

	void get_move_direction(
		int& direction,int& amount) override
	{
		direction = 0;
		amount = 0;

		m_burst = 0;

		if(get_move_speed()==0)
		{
			return;
		}

		int row,col;
		get_current_location(row,col);

		int size = arenaSize();

		int hunt_threshold = size<=20 ? 24 :
			(size<=35 ? 18 : 12);

		bool hunting = m_idle>=hunt_threshold;

		bool tracking =
			m_turn-m_last_seen<=6 &&
			m_last_row>=0;

		bool defensive =
			get_health()<40 || size<=20;

		// Bastion-style health conservation.
		if(!m_evade && !hunting &&
			!tracking && m_damage==0)
		{
			return;
		}

		int best_score = -1000000;

		for(int i=1;i<=8;i++)
		{
			int unknown_cells = 0;

			for(int d=1;d<=get_move_speed();d++)
			{
				int r = row+directions[i].first*d;
				int c = col+directions[i].second*d;

				if(!safe(r,c))
				{
					break;
				}

				bool clear = recentlyClear(r,c);

				if(!clear)
				{
					unknown_cells++;
				}

				// Avoid long movements into unknown terrain.
				if(d>1 && !clear)
				{
					break;
				}

				int score = 100;

				score -= 16*m_visits[{r,c}];
				score -= 25*unknown_cells;

				if(clear)
				{
					score += 20;
				}

				if(r==m_previous_row &&
					c==m_previous_col)
				{
					score -= 25;
				}

				int edge = edgeDistance(r,c);

				if(m_evade)
				{
					score += d*25;

					if(m_target || tracking)
					{
						int er = m_last_row-row;
						int ec = m_last_col-col;

						int cross = std::abs(
							er*(c-col)-ec*(r-row));

						score += 100*cross/
							std::max(1,distance(
								row,col,
								m_last_row,m_last_col));

						score += 5*distance(
							r,c,m_last_row,m_last_col);
					}
				}
				else if(tracking)
				{
					// Reacquire without charging into close range.
					int target_distance = distance(
						r,c,m_last_row,m_last_col);

					score -= 8*std::abs(
						target_distance-6);
				}
				else if(hunting)
				{
					score += d*10;
					score += edge*3;
				}

				if(defensive && !hunting)
				{
					score -= 8*std::abs(edge-1);
				}
				else if(!m_evade)
				{
					score += edge;
				}

				if(score>best_score)
				{
					best_score = score;
					direction = i;
					amount = d;
				}
			}
		}

		m_previous_row = row;
		m_previous_col = col;

		if(m_evade && amount>0)
		{
			m_last_evasion = m_turn;
			m_recent_damage = 0;
		}
	}
};

class Robot_Bastion : public virtual RobotBase
{
private:
	int m_scan = 0;
	int m_cursor = 0;
	int m_turn = 0;
	int m_idle = 0;
	int m_burst = 0;
	int m_health_before = 100;
	int m_target_row = -1;
	int m_target_col = -1;
	int m_last_row = -1;
	int m_last_col = -1;
	int m_last_seen = -100;

	bool m_target = false;
	bool m_attacked = false;
	bool m_relocate = false;

	std::set<std::pair<int, int>> m_obstacles;
	std::set<std::pair<int, int>> m_occupied;
	std::map<std::pair<int, int>, int> m_visits;
	std::vector<RadarObj> m_enemies;

	int distance(int r1, int c1, int r2, int c2)
	{
		return std::max(std::abs(r1-r2), std::abs(c1-c2));
	}

	bool safe(int r, int c)
	{
		return r >= 0 && c >= 0 &&
			r <= m_board_row_max &&
			c <= m_board_col_max &&
			m_obstacles.count({r,c}) == 0 &&
			m_occupied.count({r,c}) == 0;
	}

	int directionTo(int row, int col)
	{
		int r, c;
		get_current_location(r,c);

		double angle = std::atan2(double(col-c), double(r-row));
		int d = int(std::round(angle / (std::acos(-1.0)/4)));

		return (d+8)%8+1;
	}

	int countHits(int r, int c, int tr, int tc)
	{
		int length = distance(r,c,tr,tc);

		if(length == 0)
		{
			return 0;
		}

		double dr = double(tr-r)/length;
		double dc = double(tc-c)/length;
		int hits = 0;

		for(int step=1; ; step++)
		{
			int nr = r+std::round(dr*step);
			int nc = c+std::round(dc*step);

			if(nr<0 || nc<0 ||
				nr>m_board_row_max ||
				nc>m_board_col_max)
			{
				break;
			}

			for(const RadarObj& enemy:m_enemies)
			{
				if(enemy.m_row==nr && enemy.m_col==nc)
				{
					hits++;
				}
			}
		}

		return hits;
	}

public:
	Robot_Bastion() : RobotBase(2, 5, railgun)
	{
		m_name = "Robot_Bastion";
	}

	void get_radar_direction(int& direction) override
	{
		m_turn++;
		m_attacked = get_health()<m_health_before;
		m_health_before = get_health();

		if(m_target && !m_relocate)
		{
			m_scan = directionTo(m_target_row,m_target_col);
		}
		else if(m_turn%9==0)
		{
			m_scan = 0;
		}
		else if(2==3 &&
			m_turn-m_last_seen<=3 &&
			m_turn%2==0)
		{
			m_scan = directionTo(m_last_row,m_last_col);
		}
		else
		{
			m_cursor = m_cursor%8+1;
			m_scan = m_cursor;
		}

		direction = m_scan;
	}

	void process_radar_results(
		const std::vector<RadarObj>& results) override
	{
		int row,col;
		get_current_location(row,col);

		m_visits[{row,col}]++;
		m_enemies.clear();
		m_occupied.clear();
		m_target = false;

		for(const RadarObj& obj:results)
		{
			if(obj.m_type=='R')
			{
				m_enemies.push_back(obj);
				m_occupied.insert({obj.m_row,obj.m_col});
			}
			else if(obj.m_type=='M' ||
				obj.m_type=='P' ||
				obj.m_type=='F' ||
				obj.m_type=='X')
			{
				m_obstacles.insert({obj.m_row,obj.m_col});
			}
		}

		int best_score = -1000000;
		int closest = 1000000;

		for(const RadarObj& enemy:m_enemies)
		{
			int d = distance(row,col,enemy.m_row,enemy.m_col);

			if(d<closest)
			{
				closest = d;
				m_last_row = enemy.m_row;
				m_last_col = enemy.m_col;
				m_last_seen = m_turn;
			}

			if(get_weapon()==flamethrower && d>4)
			{
				continue;
			}

			int score = 100-d;

			if(get_weapon()==railgun)
			{
				score += countHits(row,col,
					enemy.m_row,enemy.m_col)*100;
			}

			if(enemy.m_row==m_target_row &&
				enemy.m_col==m_target_col)
			{
				score += 15;
			}

			if(score>best_score)
			{
				best_score = score;
				m_target_row = enemy.m_row;
				m_target_col = enemy.m_col;
				m_target = true;
			}
		}

		if(!m_enemies.empty())
		{
			m_idle = 0;
		}
		else
		{
			m_idle++;
		}

		m_relocate = false;

		if(2==1 && get_move_speed()>0)
		{
			if(m_burst>=3 && m_attacked && closest>4)
			{
				m_relocate = true;
			}
		}
	}

	bool get_shot_location(int& row,int& col) override
	{
		if(!m_target || m_relocate)
		{
			return false;
		}

		row = m_target_row;
		col = m_target_col;
		m_burst++;

		return true;
	}

	void get_move_direction(int& direction,int& amount) override
	{
		direction = 0;
		amount = 0;
		m_burst = 0;

		if(get_move_speed()==0)
		{
			return;
		}

		int row,col;
		get_current_location(row,col);

		// Bastion conserves health until it needs to hunt.
		if(2==2 && !m_attacked && m_idle<24)
		{
			return;
		}

		int best_score = -1000000;

		for(int i=1;i<=8;i++)
		{
			for(int d=1;d<=get_move_speed();d++)
			{
				int r = row+directions[i].first*d;
				int c = col+directions[i].second*d;

				if(!safe(r,c))
				{
					break;
				}

				// Only travel multiple cells along a scanned path.
				if(d>1 && i!=m_scan)
				{
					break;
				}

				// Reaper preserves Sentinel's cautious movement.
				if(2==4 && d>1)
				{
					break;
				}

				int edge = std::min(
					std::min(r,c),
					std::min(m_board_row_max-r,
						m_board_col_max-c));

				int score = 100;
				score -= 20*m_visits[{r,c}];

				if(i==m_scan || m_scan==0)
				{
					score += 50;
				}

				// Phantom: evade across the enemy's firing line.
				if(2==1)
				{
					score -= 8*std::abs(edge-1);

					if(m_relocate && m_target)
					{
						int er = m_target_row-row;
						int ec = m_target_col-col;
						int cross = std::abs(
							er*(c-col)-ec*(r-row));

						score += 100*cross/
							std::max(1,distance(row,col,
								m_target_row,m_target_col));
					}
				}

				// Bastion: move only when necessary.
				if(2==2)
				{
					score += edge*2;

					if(m_attacked)
					{
						score += d*15;
					}
				}

				// Blitz: close distance with remembered enemies.
				if(2==3)
				{
					if(m_turn-m_last_seen<=8)
					{
						score -= 45*distance(r,c,
							m_last_row,m_last_col);
					}
					else
					{
						score += edge*5;
					}

					score += d*15;
				}

				// Reaper: retain Sentinel's center preference.
				if(2==4)
				{
					score += edge;
				}

				if(score>best_score)
				{
					best_score = score;
					direction = i;
					amount = d;
				}
			}
		}
	}
};

class Robot_Phantom_S2A5 : public virtual RobotBase
{
private:
	int m_scan = 0;
	int m_cursor = 0;
	int m_turn = 0;
	int m_idle = 0;
	int m_burst = 0;
	int m_health_before = 100;
	int m_target_row = -1;
	int m_target_col = -1;
	int m_last_row = -1;
	int m_last_col = -1;
	int m_last_seen = -100;

	bool m_target = false;
	bool m_attacked = false;
	bool m_relocate = false;

	std::set<std::pair<int, int>> m_obstacles;
	std::set<std::pair<int, int>> m_occupied;
	std::map<std::pair<int, int>, int> m_visits;
	std::vector<RadarObj> m_enemies;

	int distance(int r1, int c1, int r2, int c2)
	{
		return std::max(std::abs(r1-r2), std::abs(c1-c2));
	}

	bool safe(int r, int c)
	{
		return r >= 0 && c >= 0 &&
			r <= m_board_row_max &&
			c <= m_board_col_max &&
			m_obstacles.count({r,c}) == 0 &&
			m_occupied.count({r,c}) == 0;
	}

	int directionTo(int row, int col)
	{
		int r, c;
		get_current_location(r,c);

		double angle = std::atan2(double(col-c), double(r-row));
		int d = int(std::round(angle / (std::acos(-1.0)/4)));

		return (d+8)%8+1;
	}

	int countHits(int r, int c, int tr, int tc)
	{
		int length = distance(r,c,tr,tc);

		if(length == 0)
		{
			return 0;
		}

		double dr = double(tr-r)/length;
		double dc = double(tc-c)/length;
		int hits = 0;

		for(int step=1; ; step++)
		{
			int nr = r+std::round(dr*step);
			int nc = c+std::round(dc*step);

			if(nr<0 || nc<0 ||
				nr>m_board_row_max ||
				nc>m_board_col_max)
			{
				break;
			}

			for(const RadarObj& enemy:m_enemies)
			{
				if(enemy.m_row==nr && enemy.m_col==nc)
				{
					hits++;
				}
			}
		}

		return hits;
	}

public:
	Robot_Phantom_S2A5() : RobotBase(2, 5, railgun)
	{
		m_name = "Robot_Phantom_S2A5";
	}

	void get_radar_direction(int& direction) override
	{
		m_turn++;
		m_attacked = get_health()<m_health_before;
		m_health_before = get_health();

		if(m_target && !m_relocate)
		{
			m_scan = directionTo(m_target_row,m_target_col);
		}
		else if(m_turn%9==0)
		{
			m_scan = 0;
		}
		else if(1==3 &&
			m_turn-m_last_seen<=3 &&
			m_turn%2==0)
		{
			m_scan = directionTo(m_last_row,m_last_col);
		}
		else
		{
			m_cursor = m_cursor%8+1;
			m_scan = m_cursor;
		}

		direction = m_scan;
	}

	void process_radar_results(
		const std::vector<RadarObj>& results) override
	{
		int row,col;
		get_current_location(row,col);

		m_visits[{row,col}]++;
		m_enemies.clear();
		m_occupied.clear();
		m_target = false;

		for(const RadarObj& obj:results)
		{
			if(obj.m_type=='R')
			{
				m_enemies.push_back(obj);
				m_occupied.insert({obj.m_row,obj.m_col});
			}
			else if(obj.m_type=='M' ||
				obj.m_type=='P' ||
				obj.m_type=='F' ||
				obj.m_type=='X')
			{
				m_obstacles.insert({obj.m_row,obj.m_col});
			}
		}

		int best_score = -1000000;
		int closest = 1000000;

		for(const RadarObj& enemy:m_enemies)
		{
			int d = distance(row,col,enemy.m_row,enemy.m_col);

			if(d<closest)
			{
				closest = d;
				m_last_row = enemy.m_row;
				m_last_col = enemy.m_col;
				m_last_seen = m_turn;
			}

			if(get_weapon()==flamethrower && d>4)
			{
				continue;
			}

			int score = 100-d;

			if(get_weapon()==railgun)
			{
				score += countHits(row,col,
					enemy.m_row,enemy.m_col)*100;
			}

			if(enemy.m_row==m_target_row &&
				enemy.m_col==m_target_col)
			{
				score += 15;
			}

			if(score>best_score)
			{
				best_score = score;
				m_target_row = enemy.m_row;
				m_target_col = enemy.m_col;
				m_target = true;
			}
		}

		if(!m_enemies.empty())
		{
			m_idle = 0;
		}
		else
		{
			m_idle++;
		}

		m_relocate = false;

		if(1==1 && get_move_speed()>0)
		{
			if(m_burst>=3 && m_attacked && closest>4)
			{
				m_relocate = true;
			}
		}
	}

	bool get_shot_location(int& row,int& col) override
	{
		if(!m_target || m_relocate)
		{
			return false;
		}

		row = m_target_row;
		col = m_target_col;
		m_burst++;

		return true;
	}

	void get_move_direction(int& direction,int& amount) override
	{
		direction = 0;
		amount = 0;
		m_burst = 0;

		if(get_move_speed()==0)
		{
			return;
		}

		int row,col;
		get_current_location(row,col);

		// Bastion conserves health until it needs to hunt.
		if(1==2 && !m_attacked && m_idle<24)
		{
			return;
		}

		int best_score = -1000000;

		for(int i=1;i<=8;i++)
		{
			for(int d=1;d<=get_move_speed();d++)
			{
				int r = row+directions[i].first*d;
				int c = col+directions[i].second*d;

				if(!safe(r,c))
				{
					break;
				}

				// Only travel multiple cells along a scanned path.
				if(d>1 && i!=m_scan)
				{
					break;
				}

				// Reaper preserves Sentinel's cautious movement.
				if(1==4 && d>1)
				{
					break;
				}

				int edge = std::min(
					std::min(r,c),
					std::min(m_board_row_max-r,
						m_board_col_max-c));

				int score = 100;
				score -= 20*m_visits[{r,c}];

				if(i==m_scan || m_scan==0)
				{
					score += 50;
				}

				// Phantom: evade across the enemy's firing line.
				if(1==1)
				{
					score -= 8*std::abs(edge-1);

					if(m_relocate && m_target)
					{
						int er = m_target_row-row;
						int ec = m_target_col-col;
						int cross = std::abs(
							er*(c-col)-ec*(r-row));

						score += 100*cross/
							std::max(1,distance(row,col,
								m_target_row,m_target_col));
					}
				}

				// Bastion: move only when necessary.
				if(1==2)
				{
					score += edge*2;

					if(m_attacked)
					{
						score += d*15;
					}
				}

				// Blitz: close distance with remembered enemies.
				if(1==3)
				{
					if(m_turn-m_last_seen<=8)
					{
						score -= 45*distance(r,c,
							m_last_row,m_last_col);
					}
					else
					{
						score += edge*5;
					}

					score += d*15;
				}

				// Reaper: retain Sentinel's center preference.
				if(1==4)
				{
					score += edge;
				}

				if(score>best_score)
				{
					best_score = score;
					direction = i;
					amount = d;
				}
			}
		}
	}
};

class Robot_Reaper_S2A5 : public virtual RobotBase
{
private:
	int m_scan = 0;
	int m_cursor = 0;
	int m_turn = 0;
	int m_idle = 0;
	int m_burst = 0;
	int m_health_before = 100;
	int m_target_row = -1;
	int m_target_col = -1;
	int m_last_row = -1;
	int m_last_col = -1;
	int m_last_seen = -100;

	bool m_target = false;
	bool m_attacked = false;
	bool m_relocate = false;

	std::set<std::pair<int, int>> m_obstacles;
	std::set<std::pair<int, int>> m_occupied;
	std::map<std::pair<int, int>, int> m_visits;
	std::vector<RadarObj> m_enemies;

	int distance(int r1, int c1, int r2, int c2)
	{
		return std::max(std::abs(r1-r2), std::abs(c1-c2));
	}

	bool safe(int r, int c)
	{
		return r >= 0 && c >= 0 &&
			r <= m_board_row_max &&
			c <= m_board_col_max &&
			m_obstacles.count({r,c}) == 0 &&
			m_occupied.count({r,c}) == 0;
	}

	int directionTo(int row, int col)
	{
		int r, c;
		get_current_location(r,c);

		double angle = std::atan2(double(col-c), double(r-row));
		int d = int(std::round(angle / (std::acos(-1.0)/4)));

		return (d+8)%8+1;
	}

	int countHits(int r, int c, int tr, int tc)
	{
		int length = distance(r,c,tr,tc);

		if(length == 0)
		{
			return 0;
		}

		double dr = double(tr-r)/length;
		double dc = double(tc-c)/length;
		int hits = 0;

		for(int step=1; ; step++)
		{
			int nr = r+std::round(dr*step);
			int nc = c+std::round(dc*step);

			if(nr<0 || nc<0 ||
				nr>m_board_row_max ||
				nc>m_board_col_max)
			{
				break;
			}

			for(const RadarObj& enemy:m_enemies)
			{
				if(enemy.m_row==nr && enemy.m_col==nc)
				{
					hits++;
				}
			}
		}

		return hits;
	}

public:
	Robot_Reaper_S2A5() : RobotBase(2, 5, railgun)
	{
		m_name = "Robot_Reaper_S2A5";
	}

	void get_radar_direction(int& direction) override
	{
		m_turn++;
		m_attacked = get_health()<m_health_before;
		m_health_before = get_health();

		if(m_target && !m_relocate)
		{
			m_scan = directionTo(m_target_row,m_target_col);
		}
		else if(m_turn%9==0)
		{
			m_scan = 0;
		}
		else if(4==3 &&
			m_turn-m_last_seen<=3 &&
			m_turn%2==0)
		{
			m_scan = directionTo(m_last_row,m_last_col);
		}
		else
		{
			m_cursor = m_cursor%8+1;
			m_scan = m_cursor;
		}

		direction = m_scan;
	}

	void process_radar_results(
		const std::vector<RadarObj>& results) override
	{
		int row,col;
		get_current_location(row,col);

		m_visits[{row,col}]++;
		m_enemies.clear();
		m_occupied.clear();
		m_target = false;

		for(const RadarObj& obj:results)
		{
			if(obj.m_type=='R')
			{
				m_enemies.push_back(obj);
				m_occupied.insert({obj.m_row,obj.m_col});
			}
			else if(obj.m_type=='M' ||
				obj.m_type=='P' ||
				obj.m_type=='F' ||
				obj.m_type=='X')
			{
				m_obstacles.insert({obj.m_row,obj.m_col});
			}
		}

		int best_score = -1000000;
		int closest = 1000000;

		for(const RadarObj& enemy:m_enemies)
		{
			int d = distance(row,col,enemy.m_row,enemy.m_col);

			if(d<closest)
			{
				closest = d;
				m_last_row = enemy.m_row;
				m_last_col = enemy.m_col;
				m_last_seen = m_turn;
			}

			if(get_weapon()==flamethrower && d>4)
			{
				continue;
			}

			int score = 100-d;

			if(get_weapon()==railgun)
			{
				score += countHits(row,col,
					enemy.m_row,enemy.m_col)*100;
			}

			if(enemy.m_row==m_target_row &&
				enemy.m_col==m_target_col)
			{
				score += 15;
			}

			if(score>best_score)
			{
				best_score = score;
				m_target_row = enemy.m_row;
				m_target_col = enemy.m_col;
				m_target = true;
			}
		}

		if(!m_enemies.empty())
		{
			m_idle = 0;
		}
		else
		{
			m_idle++;
		}

		m_relocate = false;

		if(4==1 && get_move_speed()>0)
		{
			if(m_burst>=3 && m_attacked && closest>4)
			{
				m_relocate = true;
			}
		}
	}

	bool get_shot_location(int& row,int& col) override
	{
		if(!m_target || m_relocate)
		{
			return false;
		}

		row = m_target_row;
		col = m_target_col;
		m_burst++;

		return true;
	}

	void get_move_direction(int& direction,int& amount) override
	{
		direction = 0;
		amount = 0;
		m_burst = 0;

		if(get_move_speed()==0)
		{
			return;
		}

		int row,col;
		get_current_location(row,col);

		// Bastion conserves health until it needs to hunt.
		if(4==2 && !m_attacked && m_idle<24)
		{
			return;
		}

		int best_score = -1000000;

		for(int i=1;i<=8;i++)
		{
			for(int d=1;d<=get_move_speed();d++)
			{
				int r = row+directions[i].first*d;
				int c = col+directions[i].second*d;

				if(!safe(r,c))
				{
					break;
				}

				// Only travel multiple cells along a scanned path.
				if(d>1 && i!=m_scan)
				{
					break;
				}

				// Reaper preserves Sentinel's cautious movement.
				if(4==4 && d>1)
				{
					break;
				}

				int edge = std::min(
					std::min(r,c),
					std::min(m_board_row_max-r,
						m_board_col_max-c));

				int score = 100;
				score -= 20*m_visits[{r,c}];

				if(i==m_scan || m_scan==0)
				{
					score += 50;
				}

				// Phantom: evade across the enemy's firing line.
				if(4==1)
				{
					score -= 8*std::abs(edge-1);

					if(m_relocate && m_target)
					{
						int er = m_target_row-row;
						int ec = m_target_col-col;
						int cross = std::abs(
							er*(c-col)-ec*(r-row));

						score += 100*cross/
							std::max(1,distance(row,col,
								m_target_row,m_target_col));
					}
				}

				// Bastion: move only when necessary.
				if(4==2)
				{
					score += edge*2;

					if(m_attacked)
					{
						score += d*15;
					}
				}

				// Blitz: close distance with remembered enemies.
				if(4==3)
				{
					if(m_turn-m_last_seen<=8)
					{
						score -= 45*distance(r,c,
							m_last_row,m_last_col);
					}
					else
					{
						score += edge*5;
					}

					score += d*15;
				}

				// Reaper: retain Sentinel's center preference.
				if(4==4)
				{
					score += edge;
				}

				if(score>best_score)
				{
					best_score = score;
					direction = i;
					amount = d;
				}
			}
		}
	}
};

class Robot_SkillIssue : public Robot_Omega, public Robot_Bastion, public Robot_Phantom_S2A5, public Robot_Reaper_S2A5
{
private:
	int mode() const
	{
		const int size = std::min(m_board_row_max + 1, m_board_col_max + 1);
		if (size <= 15) return 0;
		if (size <= 25) return 1;
		if (size <= 35) return 2;
		return 3;
	}
public:
	Robot_SkillIssue() : RobotBase(2, 5, railgun)
	{
		m_name = "SkillIssue";
	}
	void get_radar_direction(int& direction) override
	{
		switch (mode())
		{
			case 0: return Robot_Omega::get_radar_direction(direction);
			case 1: return Robot_Bastion::get_radar_direction(direction);
			case 2: return Robot_Phantom_S2A5::get_radar_direction(direction);
			default: return Robot_Reaper_S2A5::get_radar_direction(direction);
		}
	}
	void process_radar_results(const std::vector<RadarObj>& results) override
	{
		switch (mode())
		{
			case 0: return Robot_Omega::process_radar_results(results);
			case 1: return Robot_Bastion::process_radar_results(results);
			case 2: return Robot_Phantom_S2A5::process_radar_results(results);
			default: return Robot_Reaper_S2A5::process_radar_results(results);
		}
	}
	bool get_shot_location(int& row, int& col) override
	{
		switch (mode())
		{
			case 0: return Robot_Omega::get_shot_location(row, col);
			case 1: return Robot_Bastion::get_shot_location(row, col);
			case 2: return Robot_Phantom_S2A5::get_shot_location(row, col);
			default: return Robot_Reaper_S2A5::get_shot_location(row, col);
		}
	}
	void get_move_direction(int& direction, int& amount) override
	{
		switch (mode())
		{
			case 0: return Robot_Omega::get_move_direction(direction, amount);
			case 1: return Robot_Bastion::get_move_direction(direction, amount);
			case 2: return Robot_Phantom_S2A5::get_move_direction(direction, amount);
			default: return Robot_Reaper_S2A5::get_move_direction(direction, amount);
		}
	}
};

extern "C" RobotBase* create_robot()
{
	return new Robot_SkillIssue();
}
