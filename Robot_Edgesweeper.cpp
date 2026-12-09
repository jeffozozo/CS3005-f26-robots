
#include "RobotBase.h"
#include <vector>
#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <queue>
#include <limits>

class Robot_Edgesweeper:public RobotBase{
private:
    //This bot's idea is to get to the nearest border wall, patrol the outside of the arena, moving around obstacles, and firing at any bot in the path,
    //moving around them if needed, then continuing the patrol. When patrolling: it checks if a bot is within flamethrower range (4 spaces).
    //If yes it fires on that turn, else it moves forward 4 spaces because it's clear. I only need to move a max of 4 spaces at at time,
    //so I can spec the rest into armor. The ultimate edge-camper predator.

    //I had way too many issues with getting reliable pathing around obstacles to work, so I had AI help me figure out a pathing system around obstacles
    //using my old pathing code, go to wall logic, and my firing logic. This took me way too long to get working good, but it's finally over,
    //and it shreds the example robots, and fast too.
    //Basically, instead of going around obstacles like cutting around a picture on paper with scissors,(which kept failing, because the radar doesn't track open spaces) 
    //it keeps track of objects to allow pathing around them. Ironically, this method slimmed down all the checks I was doing to get around things. I might plan
    //on improving the range of the flamethrower by making the bot stay one space from the wall when pathing, but I tried doing it and it somehow made it dumber,
    //I think the wall being out of the range of the radar basically blindfolded the bot, and made it do loops because now it had to think about another direction
    //to path around objects.
    std::vector<RadarObj> m_obstacles;
    std::vector<RadarObj> m_visible_robots;
    int m_last_scan_dir=1;
    int m_target_index=-1;
    bool m_target_found=false;
    int m_to_shoot_row=-1;
    int m_to_shoot_col=-1;

    static void dir_delta(int dir,int& dr,int& dc){
        dr=directions[dir].first;
        dc=directions[dir].second;
    }

    void clear_target(){
        m_target_found=false;
        m_to_shoot_row=-1;
        m_to_shoot_col=-1;
    }

    bool inside_board(int r,int c) const{
        return r>=0&&r<m_board_row_max&&c>=0&&c<m_board_col_max;
    }

    bool is_obstacle(int r,int c) const{
        for(const auto& obj:m_obstacles){
            if(obj.m_row==r&&obj.m_col==c){
                return true;
            }
        }
        for(const auto& obj:m_visible_robots){
            if(obj.m_row==r&&obj.m_col==c){
                return true;
            }
        }
        return false;
    }

    void remember_obstacle(const RadarObj& obj){
        for(auto& known:m_obstacles){
            if(known.m_row==obj.m_row&&known.m_col==obj.m_col){
                known.m_type=obj.m_type;
                return;
            }
        }
        m_obstacles.push_back(obj);
    }

    bool in_flame_range(int r,int c,int target_r,int target_c,int dir) const{
        int dr=0;
        int dc=0;
        dir_delta(dir,dr,dc);
        int tr=target_r-r;
        int tc=target_c-c;
        int forward=tr*dr+tc*dc;
        int sideways=std::abs(tr*dc-tc*dr);
        int distance=std::max(std::abs(tr),std::abs(tc));
        return forward>0&&distance<=4&&sideways<=std::max(1,forward/2);
    }

    std::vector<std::pair<int,int>> make_perimeter() const{
        std::vector<std::pair<int,int>> path;
        int max_r=m_board_row_max-1;
        int max_c=m_board_col_max-1;
        for(int c=max_c;c>=0;c--){
            path.push_back({0,c});
        }
        for(int r=1;r<=max_r;r++){
            path.push_back({r,0});
        }
        for(int c=1;c<=max_c;c++){
            path.push_back({max_r,c});
        }
        for(int r=max_r-1;r>0;r--){
            path.push_back({r,max_c});
        }
        return path;
    }

    int perimeter_index(int r,int c,const std::vector<std::pair<int,int>>& path) const{
        for(int i=0;i<(int)path.size();i++){
            if(path[i].first==r&&path[i].second==c){
                return i;
            }
        }
        return -1;
    }

    bool move_along_perimeter(int r,int c,int& move_dir,int& move_dist){
        std::vector<std::pair<int,int>> perimeter=make_perimeter();
        int size=(int)perimeter.size();
        int index=perimeter_index(r,c,perimeter);
        if(index<0||size==0){
            return false;
        }
        int next_index=(index+1)%size;
        int dr=perimeter[next_index].first-r;
        int dc=perimeter[next_index].second-c;
        int direction=0;
        for(int d=1;d<=8;d++){
            int test_dr=0;
            int test_dc=0;
            dir_delta(d,test_dr,test_dc);
            if(test_dr==dr&&test_dc==dc){
                direction=d;
                break;
            }
        }
        if(direction==0){
            return false;
        }
        int limit=std::min(get_move_speed(),4);
        int distance=0;
        for(int step=1;step<=limit;step++){
            int candidate=(index+step)%size;
            int nr=perimeter[candidate].first;
            int nc=perimeter[candidate].second;
            int previous=(candidate-1+size)%size;
            int step_dr=nr-perimeter[previous].first;
            int step_dc=nc-perimeter[previous].second;
            if(step_dr!=dr||step_dc!=dc||is_obstacle(nr,nc)){
                break;
            }
            distance++;
        }
        if(distance==0){
            return false;
        }
        move_dir=direction;
        move_dist=distance;
        return true;
    }

    bool find_path(int start_r,int start_c,int goal_r,int goal_c,int& move_dir,int& move_dist,int& path_length){
        int rows=m_board_row_max;
        int cols=m_board_col_max;
        int total=rows*cols;
        if(!inside_board(start_r,start_c)||!inside_board(goal_r,goal_c)){
            return false;
        }
        if(is_obstacle(goal_r,goal_c)){
            return false;
        }
        int start=start_r*cols+start_c;
        int goal=goal_r*cols+goal_c;
        if(start==goal){
            path_length=0;
            return true;
        }
        std::vector<int> previous(total,-1);
        std::vector<int> previous_dir(total,0);
        std::queue<int> q;
        previous[start]=start;
        q.push(start);
        while(!q.empty()){
            int current=q.front();
            q.pop();
            int r=current/cols;
            int c=current%cols;
            for(int dir=1;dir<=8;dir++){
                int dr=0;
                int dc=0;
                dir_delta(dir,dr,dc);
                int nr=r+dr;
                int nc=c+dc;
                if(!inside_board(nr,nc)||is_obstacle(nr,nc)){
                    continue;
                }
                int next=nr*cols+nc;
                if(previous[next]!=-1){
                    continue;
                }
                previous[next]=current;
                previous_dir[next]=dir;
                q.push(next);
            }
        }
        if(previous[goal]==-1){
            return false;
        }
        std::vector<int> route;
        int current=goal;
        while(current!=start){
            route.push_back(previous_dir[current]);
            current=previous[current];
        }
        std::reverse(route.begin(),route.end());
        if(route.empty()){
            return false;
        }
        move_dir=route[0];
        move_dist=1;
        int limit=std::min(get_move_speed(),4);
        while(move_dist<(int)route.size()&&move_dist<limit&&route[move_dist]==move_dir){
            move_dist++;
        }
        path_length=(int)route.size();
        return true;
    }

    bool find_nearest_perimeter(int r,int c,int& move_dir,int& move_dist){
        std::vector<std::pair<int,int>> perimeter=make_perimeter();
        int best_distance=std::numeric_limits<int>::max();
        int best_index=-1;
        int best_dir=0;
        int best_dist=0;
        for(int i=0;i<(int)perimeter.size();i++){
            int gr=perimeter[i].first;
            int gc=perimeter[i].second;
            int dir=0;
            int dist=0;
            int length=0;
            if(find_path(r,c,gr,gc,dir,dist,length)&&length>0&&length<best_distance){
                best_distance=length;
                best_index=i;
                best_dir=dir;
                best_dist=dist;
            }
        }
        if(best_index==-1){
            return false;
        }
        m_target_index=best_index;
        move_dir=best_dir;
        move_dist=best_dist;
        return true;
    }

    bool move_to_patrol_target(int r,int c,int& move_dir,int& move_dist){
        std::vector<std::pair<int,int>> perimeter=make_perimeter();
        int size=(int)perimeter.size();
        if(size==0){
            return false;
        }
        int current_index=perimeter_index(r,c,perimeter);
        if(current_index>=0){
            if(m_target_index==current_index){
                m_target_index=-1;
            }
            if(m_target_index<0){
                for(int offset=1;offset<=size;offset++){
                    int candidate=(current_index+offset)%size;
                    int gr=perimeter[candidate].first;
                    int gc=perimeter[candidate].second;
                    if(is_obstacle(gr,gc)){
                        continue;
                    }
                    m_target_index=candidate;
                    break;
                }
            }
        }
        if(m_target_index<0){
            return false;
        }
        int goal_r=perimeter[m_target_index].first;
        int goal_c=perimeter[m_target_index].second;
        if(is_obstacle(goal_r,goal_c)){
            m_target_index=-1;
            return move_to_patrol_target(r,c,move_dir,move_dist);
        }
        int length=0;
        if(find_path(r,c,goal_r,goal_c,move_dir,move_dist,length)){
            if(length==0){
                m_target_index=-1;
                return move_to_patrol_target(r,c,move_dir,move_dist);
            }
            return true;
        }
        m_target_index=-1;
        return move_to_patrol_target(r,c,move_dir,move_dist);
    }

void calculate_move(int& move_direction,int& move_distance){
    int r=0;
    int c=0;
    get_current_location(r,c);
    int step_cap=std::min(get_move_speed(),4);
    if(step_cap<=0){
        move_direction=0;
        move_distance=0;
        return;
    }
    std::vector<std::pair<int,int>> perimeter=make_perimeter();
    int current_index=perimeter_index(r,c,perimeter);
    if(current_index>=0){
        //forget the old destination
        m_target_index=-1;
        if(move_along_perimeter(r,c,move_direction,move_distance)){
            return;
        }
        //if the next perimeter square is blocked.
        if(move_to_patrol_target(r,c,move_direction,move_distance)){
            return;
        }
    }
    if(current_index<0&&m_target_index<0){
        if(!find_nearest_perimeter(r,c,move_direction,move_distance)){
            move_direction=0;
            move_distance=0;
        }
        return;
    }
    if(move_to_patrol_target(r,c,move_direction,move_distance)){
        return;
    }
    if(find_nearest_perimeter(r,c,move_direction,move_distance)){
        return;
    }
    move_direction=0;
    move_distance=0;
}

public:
    Robot_Edgesweeper():RobotBase(4,3,flamethrower){
        m_character='%';
    }

    virtual void get_radar_direction(int& radar_direction) override{
        int planned_distance=0;
        calculate_move(radar_direction,planned_distance);
        if(radar_direction<1||radar_direction>8){
            radar_direction=1;
        }
        m_last_scan_dir=radar_direction;
    }

    virtual void process_radar_results(const std::vector<RadarObj>& radar_results) override{
        clear_target();
        m_visible_robots.clear();
        int r=0;
        int c=0;
        get_current_location(r,c);
        int best_dist=std::numeric_limits<int>::max();
        for(const auto& obj:radar_results){
            if(obj.m_type=='M'||obj.m_type=='P'||obj.m_type=='F'||obj.m_type=='X'){
                remember_obstacle(obj);
            }
            if(obj.m_type=='R'){
                m_visible_robots.push_back(obj);
                int dist=std::max(std::abs(r-obj.m_row),std::abs(c-obj.m_col));
                if(in_flame_range(r,c,obj.m_row,obj.m_col,m_last_scan_dir)&&dist<best_dist){
                    best_dist=dist;
                    m_to_shoot_row=obj.m_row;
                    m_to_shoot_col=obj.m_col;
                    m_target_found=true;
                }
            }
        }
    }

    virtual bool get_shot_location(int& shot_row,int& shot_col) override{
        if(m_target_found){
            shot_row=m_to_shoot_row;
            shot_col=m_to_shoot_col;
            clear_target();
            return true;
        }
        return false;
    }

    virtual void get_move_direction(int& move_direction,int& move_distance) override{
        calculate_move(move_direction,move_distance);
    }
};

extern "C" RobotBase* create_robot(){
    return new Robot_Edgesweeper();
}