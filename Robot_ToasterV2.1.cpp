#include "RobotBase.h"
#include <algorithm>
#include <cmath>
#include <queue>
#include <limits>
#include <tuple>

// Toaster V2.1: uses only information supplied by RobotBase and radar.
class Toaster : public RobotBase {
    using Cell = std::pair<int,int>;
    struct Tile { char terrain='?'; int seen=0, enemy=0, visits=0; };
    struct Move { int dir=0, length=0; };
    std::vector<std::vector<Tile>> map;
    std::vector<Cell> enemies;
    Cell pos{0,0}, target{-1,-1}, previousTarget{-1,-1};
    int turn=0, scan=0, sweep=1, quiet=0, lastSeen=0, misses=0;
    int noShot=0, noMove=0, noDamage=0;
    int hp=100, armor=5, pressure=0, cooldown=0, wrecks=0;
    bool pursuing=false, abort=false, lost=false, damaged=false;
    Move planned;
    bool inside(Cell p) const { return p.first>=0 && p.second>=0 && p.first<m_board_row_max && p.second<m_board_col_max; }
    Tile& tile(Cell p) { return map[p.first][p.second]; }
    const Tile& tile(Cell p) const { return map[p.first][p.second]; }
    static int dist(Cell a, Cell b) { return std::max(std::abs(a.first-b.first),std::abs(a.second-b.second)); }
    static Cell step(Cell p,int d,int n=1) { return {p.first+n*directions[d].first,p.second+n*directions[d].second}; }
    bool safe(Cell p) const { return inside(p) && tile(p).terrain=='.' && tile(p).enemy==0; }
    int bearing(Cell p) const {
        double angle=std::atan2(double(p.second-pos.second),double(pos.first-p.first));
        return (int(std::round(angle/(std::acos(-1.0)/4)))+8)%8+1;
    }
    static int rotate(int d,int offset) { return (d-1+offset+8)%8+1; }
    bool covered(Cell p) const {
        if (!inside(p) || p==pos) return false;
        if (scan==0) return dist(p,pos)==1;
        // Only infer emptiness on the centerline for diagonal scans.
        for (Cell q=step(pos,scan);inside(q);q=step(q,scan)) {
            if (scan%2==0) { if(q==p) return true; }
            else if (directions[scan].first==0) { if(q.second==p.second && std::abs(q.first-p.first)<=1) return true; }
            else if(q.first==p.first && std::abs(q.second-p.second)<=1) return true;
        }
        return false;
    }
    bool hits(Cell from,Cell aim,Cell enemy) const {
        int dr=aim.first-from.first, dc=aim.second-from.second, n=dist(from,aim);
        if(!n) return false;
        for(int i=1;i<=4;++i) {
            Cell q{int(std::round(from.first+double(dr)*i/n)),int(std::round(from.second+double(dc)*i/n))};
            if(!inside(q)) break;
            for(int k=-1;k<=1;++k) {
                Cell hit=q;
                if(std::abs(dc)>std::abs(dr)) hit.first+=k; else hit.second+=k;
                if(hit==enemy) return true;
            }
        }
        return false;
    }
    int exits(Cell p) const { int n=0; for(int d=1;d<=8;++d) n+=safe(step(p,d)); return n; }
    bool hunter() const { return quiet>=20 || noShot>=20 || (turn>=60 && wrecks>=2) || turn>=120; }
    // A* over legal one/two-cell moves. Every intermediate cell must be safe.
    Move route(Cell goal,bool evasive,int limit) const {
        int h=m_board_row_max,w=m_board_col_max;
        const int inf=std::numeric_limits<int>::max()/4;
        std::vector<std::vector<int>> cost(h,std::vector<int>(w,inf));
        std::vector<std::vector<Move>> first(h,std::vector<Move>(w));
        using Node=std::tuple<int,int,int,int>;
        std::priority_queue<Node,std::vector<Node>,std::greater<Node>> open;
        cost[pos.first][pos.second]=0; open.emplace(dist(pos,goal),0,pos.first,pos.second);
        while(!open.empty()) {
            auto [f,g,r,c]=open.top(); open.pop(); (void)f;
            Cell p{r,c}; if(g!=cost[r][c]) continue;
            if(p==goal) return first[r][c];
            for(int d=1;d<=8;++d) for(int n=1;n<=limit;++n) {
                Cell q=step(p,d,n); if(!safe(q)) break;
                int edge=2+std::min(tile(q).visits,4);
                if(evasive && inside(target)) {
                    // Penalize movement along the same line from the enemy.
                    int ar=p.first-target.first, ac=p.second-target.second;
                    int br=q.first-target.first, bc=q.second-target.second;
                    if(std::abs(ar*bc-ac*br)<=std::max(1,dist(p,target)/2)) edge+=4;
                    if(d%2==1) ++edge;
                }
                for(Cell e:enemies) if(e!=target && dist(q,e)<=5) edge+=5;
                int ng=g+edge;
                if(ng>=cost[q.first][q.second]) continue;
                cost[q.first][q.second]=ng;
                first[q.first][q.second]=(p==pos?Move{d,n}:first[r][c]);
                open.emplace(ng+dist(q,goal),ng,q.first,q.second);
            }
        }
        return {};
    }
    // Rank destinations first, then find a reachable one using A*.
    Move choose(bool retreat,bool approach,int limit) const {
        std::vector<std::pair<int,Cell>> goals;
        for(int r=0;r<m_board_row_max;++r) for(int c=0;c<m_board_col_max;++c) {
            Cell p{r,c}; if(!safe(p)||p==pos) continue;
            int score=-2*dist(pos,p)-3*std::min(tile(p).visits,5)+exits(p);
            if(retreat) {
                if(inside(target)) score+=8*(dist(p,target)-dist(pos,target));
                for(Cell e:enemies) score+=5*(dist(p,e)-dist(pos,e));
                if(dist(pos,p)>4) continue;
            } else if(approach) {
                int range=dist(p,target);
                if(range<3) continue;
                score-=12*std::max(0,range-4);
                if(range<=4 && hits(p,target,target)) score+=25;
                if(range>=dist(pos,target)) continue;
            } else {
                for(int d=1;d<=8;++d) { Cell q=step(p,d); if(inside(q)&&tile(q).terrain=='?') score+=4; }
            }
            goals.push_back({score,p});
        }
        std::sort(goals.begin(),goals.end(),std::greater<std::pair<int,Cell>>());
        for(const auto& g:goals) { Move m=route(g.second,retreat||approach,limit); if(m.length) return m; }
        return {};
    }
public:
    Toaster():RobotBase(2,5,flamethrower) { m_name="Toaster"; }
    void get_radar_direction(int& direction) override {
        get_current_location(pos.first,pos.second);
        if(map.empty()) map.assign(m_board_row_max,std::vector<Tile>(m_board_col_max));
        ++turn; ++noShot; ++noMove; ++tile(pos).visits;
        damaged=get_health()<hp || get_armor()<armor;
        noDamage=damaged?0:noDamage+1;
        hp=get_health(); armor=get_armor();
        pressure=damaged?4:std::max(0,pressure-1); cooldown=std::max(0,cooldown-1);
        if(turn==1 || turn%4==0 || damaged || cooldown>0) scan=0;
        else if(turn%4==2 || (pressure>0 && turn%2==1)) { scan=sweep; sweep=sweep%8+1; }
        else if(inside(target) && turn-lastSeen<=8 && misses<3) {
            int d=bearing(target);
            if(lost) {
                if(misses==0) scan=d;
                else {
                    Cell predicted{target.first+(target.first-previousTarget.first),target.second+(target.second-previousTarget.second)};
                    int preferred=inside(previousTarget)&&inside(predicted)?bearing(predicted):rotate(d,1);
                    int side=preferred==rotate(d,-1)?-1:1;
                    scan=rotate(d,misses==1?side:-side);
                }
            } else if(pursuing && turn%3==1 && planned.dir) scan=planned.dir;
            else scan=d;
        } else if(turn%4==0) scan=0;
        else { scan=sweep; sweep=sweep%8+1; }
        direction=scan;
    }
    void process_radar_results(const std::vector<RadarObj>& results) override {
        enemies.clear(); abort=false;
        bool checked=inside(target)&&covered(target);
        for(int r=0;r<m_board_row_max;++r) for(int c=0;c<m_board_col_max;++c) {
            Cell p{r,c}; if(!covered(p)) continue;
            Tile& t=tile(p); t.enemy=0; t.seen=turn;
            if(t.terrain=='?'||t.terrain=='.') t.terrain='.';
        }
        for(const auto& obj:results) {
            Cell p{obj.m_row,obj.m_col}; if(!inside(p)||p==pos) continue;
            Tile& t=tile(p); t.seen=turn;
            if(obj.m_type=='R') { t.enemy=turn; if(std::find(enemies.begin(),enemies.end(),p)==enemies.end()) enemies.push_back(p); }
            else { if(obj.m_type=='X'&&t.terrain!='X') ++wrecks; t.terrain=obj.m_type; t.enemy=0; }
        }
        // A robot may hide a trap; do not infer safe terrain beneath it.
        for(Cell p:enemies) if(tile(p).terrain=='.' && tile(p).visits==0) tile(p).terrain='?';
        if(pursuing) {
            for(Cell e:enemies) if(dist(pos,e)<=5 && dist(e,target)>2) abort=true;
            for(int n=1;n<=planned.length;++n) if(!safe(step(pos,planned.dir,n))) abort=true;
        }
        Cell found{-1,-1};
        for(Cell e:enemies) if(!inside(found) || (inside(target)?dist(e,target)<dist(found,target):dist(e,pos)<dist(found,pos))) found=e;
        if(inside(found) && (!inside(target)||dist(found,target)<=2||!pursuing)) {
            previousTarget=target; target=found; lastSeen=turn; misses=0; lost=false;
        } else if(inside(target) && (checked || lost)) {
            if(scan!=0) ++misses;
            lost=true;
        }
        if(misses>=3 || turn-lastSeen>8) { target={-1,-1}; lost=false; pursuing=false; misses=0; }
        if(enemies.empty()) ++quiet; else quiet=0;
        if(abort) { pursuing=false; cooldown=3; }
    }
    bool get_shot_location(int& shot_row,int& shot_col) override {
        int best=0, nearest=100000;
        for(int r=0;r<m_board_row_max;++r) for(int c=0;c<m_board_col_max;++c) {
            Cell aim{r,c}; int count=0, close=100000;
            for(Cell e:enemies) if(hits(pos,aim,e)) { ++count; close=std::min(close,dist(pos,e)); }
            if(count>best||(count>0&&count==best&&close<nearest)) { best=count; nearest=close; shot_row=r; shot_col=c; }
        }
        if(best) { noShot=0; pursuing=false; planned={}; return true; }
        return false;
    }
    void get_move_direction(int& direction,int& distance) override {
        direction=distance=0; planned={};
        if(!get_move_speed()) return;
        bool retreat=abort||cooldown>0||(pressure>0&&(enemies.empty()||hp<25));
        bool approach=!retreat&&!lost&&inside(target)&&(pressure>0||hunter()||pursuing);
        if(!retreat&&!approach&&(lost||!hunter())) return;
        int limit=(retreat||approach)?get_move_speed():1;
        Move m=choose(retreat,approach,limit);
        if(!m.length && approach) { pursuing=false; cooldown=3; m=choose(true,false,limit); }
        else pursuing=approach&&m.length;
        direction=m.dir; distance=m.length;
        if(m.length) noMove=0;
        // Next turn check the next step in the same direction, not the completed step.
        if(pursuing) planned={m.dir,1};
    }
};
extern "C" RobotBase* create_robot() { return new Toaster(); }
