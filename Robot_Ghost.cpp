#include "RobotBase.h"
#include <algorithm>
#include <array>
#include <map>
#include <vector>
#include <cmath>

class Ghost : public RobotBase {
    using Cell = std::pair<int,int>;
    std::map<Cell,char> obstacles;
    std::map<Cell,int> visited, scanned;
    std::vector<RadarObj> enemies;
    std::array<int,9> last_scan{};
    Cell last_enemy{-1,-1};
    int turn=0, enemy_turn=-100, scan=0;
    Cell position() { int r,c; get_current_location(r,c); return {r,c}; }
    bool inside(Cell p) const { return p.first>=0 && p.second>=0 && p.first<m_board_row_max && p.second<m_board_col_max; }
    static int dist(Cell a,Cell b) { return std::max(std::abs(a.first-b.first),std::abs(a.second-b.second)); }
    static Cell step(Cell p,int d,int n=1) { return {p.first+directions[d].first*n,p.second+directions[d].second*n}; }
    bool blocked(Cell p) const {
        if(!inside(p)||obstacles.count(p)) return true;
        for(const auto& e:enemies) if(p==Cell{e.m_row,e.m_col}) return true;
        return false;
    }
    int nearest(Cell p) const {
        int n=100000;
        for(const auto& e:enemies) n=std::min(n,dist(p,{e.m_row,e.m_col}));
        return n;
    }
    std::vector<Cell> ray(Cell p,int d) const {
        std::vector<Cell> cells;
        if(d==0) { for(int i=1;i<=8;++i) if(inside(step(p,i))) cells.push_back(step(p,i)); return cells; }
        for(int n=1;inside(step(p,d,n));++n) {
            Cell q=step(p,d,n); cells.push_back(q);
            // Only infer side cells for cardinal scans, whose geometry is explicit.
            if(d%2==1) for(int s:{-1,1}) {
                Cell x{q.first+s*directions[d].second,q.second+s*directions[d].first};
                if(inside(x)) cells.push_back(x);
            }
        }
        return cells;
    }
    void choose_move(int& direction,int& distance,bool retreat) {
        Cell p=position(); direction=0; distance=0;
        double best=retreat?-1e9:-20;
        for(int d=1;d<=8;++d) {
            double path=0;
            for(int n=1;n<=get_move_speed();++n) {
                Cell q=step(p,d,n); if(blocked(q)) break;
                bool known=scanned.count(q)||visited.count(q);
                if(retreat&&!known) break;
                path+=known?2:-12;
                int exits=0; for(int k=1;k<=8;++k) if(!blocked(step(q,k))) ++exits;
                double score=path+2*exits+3*n;
                if(visited.count(q)) score-=std::max(0,20-(turn-visited.at(q)));
                if(!enemies.empty()) {
                    int nd=nearest(q); score+=8*(nd-nearest(p));
                    if(nd<=4) score-=45;
                    if(retreat&&nd<=4) continue;
                }
                if(score>best) {best=score;direction=d;distance=n;}
            }
        }
    }
public:
    Ghost():RobotBase(3,4,railgun) {m_name="Ghost";}
    void get_radar_direction(int& d) override {
        ++turn; Cell p=position(); visited[p]=turn;
        double best=-1e9; d=0;
        for(int k=0;k<=8;++k) {
            auto cells=ray(p,k); if(cells.empty()) continue;
            double score=std::min(30,turn-last_scan[k])*2;
            for(Cell q:cells) {
                if(!scanned.count(q)) score+=0.8;
                if(turn-enemy_turn<=3 && q==last_enemy) score+=35;
            }
            if(k==0 && turn-last_scan[0]>=4) score+=25;
            if(score>best){best=score;d=k;}
        }
        scan=d;last_scan[d]=turn;
    }
    void process_radar_results(const std::vector<RadarObj>& results) override {
        enemies.clear(); Cell p=position();
        for(Cell q:ray(p,scan)) scanned[q]=turn;
        for(const auto& e:results) {
            Cell q{e.m_row,e.m_col}; if(q==p||!inside(q)) continue;
            scanned[q]=turn;
            if(e.m_type=='R') enemies.push_back(e);
            else if(e.m_type=='M'||e.m_type=='P'||e.m_type=='F'||e.m_type=='X') obstacles[q]=e.m_type;
        }
        if(!enemies.empty()) {
            auto e=std::min_element(enemies.begin(),enemies.end(),[&](const RadarObj& a,const RadarObj& b){return dist(p,{a.m_row,a.m_col})<dist(p,{b.m_row,b.m_col});});
            last_enemy={e->m_row,e->m_col};enemy_turn=turn;
        }
    }
    bool get_shot_location(int& r,int& c) override {
        if(enemies.empty()) return false;
        Cell p=position();
        if(nearest(p)<=4 && get_move_speed()>0) {int d,n;choose_move(d,n,true);if(n>0)return false;}
        double best=-1e9;
        for(const auto& e:enemies) {
            int dr=e.m_row-p.first,dc=e.m_col-p.second;
            double score=20-dist(p,{e.m_row,e.m_col});
            for(const auto& other:enemies) {
                int ar=other.m_row-p.first,ac=other.m_col-p.second;
                if((ar!=dr||ac!=dc)&&1LL*dr*ac==1LL*dc*ar&&1LL*dr*ar+1LL*dc*ac>0) score+=25;
            }
            if(score>best){best=score;r=e.m_row;c=e.m_col;}
        }
        return true;
    }
    void get_move_direction(int& d,int& n) override {
        if(!enemies.empty()&&nearest(position())<=4){choose_move(d,n,true);if(n>0)return;}
        choose_move(d,n,false);
    }
};
extern "C" RobotBase* create_robot(){return new Ghost();}
