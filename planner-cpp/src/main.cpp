#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

// Small JSON reader for the planner's fixed input shape. Keeping the executable
// dependency-free makes the algorithm easy to build and inspect.
struct Point { int x{}, y{}; bool operator==(const Point& p) const { return x==p.x && y==p.y; } };
struct Agent { int id{}; Point start, goal; };
struct Input { int width=12, height=9; std::vector<std::string> grid; std::vector<Agent> agents; std::string algorithm="cbs"; double weight=1.25; };

static std::string readAll(){ std::ostringstream s; s<<std::cin.rdbuf(); return s.str(); }
struct Json {
 enum class Kind { Null, Number, String, Array, Object } kind=Kind::Null;
 double number=0; std::string string; std::vector<Json> array; std::unordered_map<std::string,Json> object;
 const Json& get(const std::string& key) const { static const Json empty; auto it=object.find(key);return it==object.end()?empty:it->second; }
};
class JsonParser {
 const std::string& s; size_t i=0;
 void ws(){while(i<s.size()&&std::isspace(static_cast<unsigned char>(s[i])))++i;}
 std::string str(){std::string out;++i;while(i<s.size()&&s[i]!='"'){if(s[i]=='\\'&&i+1<s.size()){++i;char c=s[i++];out+=c=='n'?'\n':c=='t'?'\t':c;}else out+=s[i++];}if(i<s.size())++i;return out;}
 Json value(){ws();Json v;if(i>=s.size())return v;char c=s[i];if(c=='"'){v.kind=Json::Kind::String;v.string=str();return v;}if(c=='{'){v.kind=Json::Kind::Object;++i;ws();while(i<s.size()&&s[i]!='}'){if(s[i]!=','){ws();if(i>=s.size()||s[i]!='"')break;auto k=str();ws();if(i<s.size()&&s[i]==':')++i;v.object.emplace(k,value());}else ++i;ws();}if(i<s.size())++i;return v;}if(c=='['){v.kind=Json::Kind::Array;++i;ws();while(i<s.size()&&s[i]!=']'){if(s[i]==','){++i;continue;}v.array.push_back(value());ws();}if(i<s.size())++i;return v;}if(c=='-'||std::isdigit(static_cast<unsigned char>(c))){size_t e=i+1;while(e<s.size()&&(std::isdigit(static_cast<unsigned char>(s[e]))||s[e]=='.'))++e;try{v.number=std::stod(s.substr(i,e-i));v.kind=Json::Kind::Number;}catch(...){}i=e;return v;}while(i<s.size()&&std::isalpha(static_cast<unsigned char>(s[i])))++i;return v;}
public: explicit JsonParser(const std::string& text):s(text){} Json parse(){return value();}
};
static int integer(const Json& v,int fallback){return v.kind==Json::Kind::Number?static_cast<int>(v.number):fallback;}
static Point point(const Json& v){if(v.kind!=Json::Kind::Array||v.array.size()<2)return {-1,-1};return {integer(v.array[0],-1),integer(v.array[1],-1)};}
static Input parse(const std::string& s){Input in;Json root=JsonParser(s).parse();in.width=integer(root.get("width"),in.width);in.height=integer(root.get("height"),in.height);if(root.get("algorithm").kind==Json::Kind::String)in.algorithm=root.get("algorithm").string;if(root.get("weight").kind==Json::Kind::Number)in.weight=root.get("weight").number;
 const auto& grid=root.get("grid");if(grid.kind==Json::Kind::Array)for(const auto& row:grid.array)if(row.kind==Json::Kind::String)in.grid.push_back(row.string);
 const auto& agents=root.get("agents");if(agents.kind==Json::Kind::Array)for(const auto& item:agents.array){int id=integer(item.get("id"),-1);Point start=point(item.get("start")),goal=point(item.get("goal"));if(id>=0&&start.x>=0&&start.y>=0&&goal.x>=0&&goal.y>=0)in.agents.push_back({id,start,goal});}
 if(in.grid.empty()){in.grid.assign(in.height,std::string(in.width,'.'));for(int y=0;y<in.height;y++)for(int x=0;x<in.width;x++)if(x==0||y==0||x==in.width-1||y==in.height-1)in.grid[y][x]='#';for(int y=2;y<in.height-2;y++)if(y!=in.height/2)in.grid[y][in.width/2]='#';}return in;}
struct Constraint { int agent,x,y,t; bool edge=false; int px=0,py=0; };
using Path=std::vector<Point>;
static int manhattan(Point a,Point b){return std::abs(a.x-b.x)+std::abs(a.y-b.y);}
static bool blocked(const Input& in,Point p){return p.x<0||p.y<0||p.x>=in.width||p.y>=in.height||in.grid[p.y][p.x]=='#';}
static bool violates(const Constraint& c,int id,Point p,Point prev,int t){if(c.agent!=id||c.t!=t)return false;if(!c.edge)return p.x==c.x&&p.y==c.y;return p.x==c.x&&p.y==c.y&&prev.x==c.px&&prev.y==c.py;}
static Path astar(const Input& in,const Agent& ag,const std::vector<Constraint>& cs,int maxT,int& expanded){
 struct N{Point p;int t,g,f;};struct C{bool operator()(const N&a,const N&b)const{return a.f>b.f;}};std::priority_queue<N,std::vector<N>,C> q;std::unordered_map<std::string,std::string> parent;std::unordered_map<std::string,int> best;
 auto key=[](Point p,int t){return std::to_string(p.x)+","+std::to_string(p.y)+","+std::to_string(t);};q.push({ag.start,0,0,manhattan(ag.start,ag.goal)});best[key(ag.start,0)]=0;const int dx[]={1,-1,0,0,0},dy[]={0,0,1,-1,0};std::string end;
 while(!q.empty()){auto n=q.top();q.pop();auto k=key(n.p,n.t);if(best[k]!=n.g)continue;++expanded;if(n.p==ag.goal){end=k;break;}if(n.t>=maxT)continue;for(int d=0;d<5;d++){Point p{n.p.x+dx[d],n.p.y+dy[d]};int t=n.t+1;if(blocked(in,p))continue;bool bad=false;for(const auto& c:cs)if(violates(c,ag.id,p,n.p,t)){bad=true;break;}if(bad)continue;auto nk=key(p,t);if(best.count(nk)&&best[nk]<=n.g+1)continue;best[nk]=n.g+1;parent[nk]=k;q.push({p,t,n.g+1,n.g+1+manhattan(p,ag.goal)});}}
 if(end.empty())return {};Path path;while(true){auto first=end.find(',');auto second=end.find(',',first+1);path.push_back({std::stoi(end.substr(0,first)),std::stoi(end.substr(first+1,second-first-1))});if(!parent.count(end))break;end=parent[end];}std::reverse(path.begin(),path.end());return path; }
static Point at(const Path&p,int t){return p.empty()?Point{-99,-99}:p[std::min(t,(int)p.size()-1)];}
struct Conflict{int a,b,t;Point p,pa,pb;bool edge;};
static bool conflict(const std::vector<Path>& ps,Conflict& c){int T=0;for(auto&p:ps)T=std::max(T,(int)p.size());for(int t=1;t<T;t++)for(int i=0;i<(int)ps.size();i++)for(int j=i+1;j<(int)ps.size();j++){Point a=at(ps[i],t),b=at(ps[j],t),ap=at(ps[i],t-1),bp=at(ps[j],t-1);if(a==b){c={i,j,t,a,ap,bp,false};return true;}if(a==bp&&b==ap){c={i,j,t,a,ap,bp,true};return true;}}return false;}
static int conflictCount(const std::vector<Path>& ps){int count=0,T=0;for(const auto&p:ps)T=std::max(T,(int)p.size());for(int t=1;t<T;t++)for(int i=0;i<(int)ps.size();i++)for(int j=i+1;j<(int)ps.size();j++){Point a=at(ps[i],t),b=at(ps[j],t),ap=at(ps[i],t-1),bp=at(ps[j],t-1);if(a==b||(a==bp&&b==ap))++count;}return count;}
struct Node{std::vector<Constraint> cs;std::vector<Path> paths;int cost=0;};
int main(){auto started=std::chrono::steady_clock::now();Input in=parse(readAll());if(in.agents.empty()){in.agents={{1,{1,1},{10,7}},{2,{10,1},{1,7}},{3,{2,7},{9,1}}};}
 int expanded=0,iterations=0;std::vector<Path> solution;int limit=1500,maxT=in.width*in.height*2;
 if(in.algorithm=="astar"){for(auto&a:in.agents)solution.push_back(astar(in,a,{},maxT,expanded));}
 else if(in.algorithm=="prioritized"){for(const auto& agent:in.agents){std::vector<Constraint> constraints;for(const auto& prior:solution)for(int t=1;t<=maxT;t++){Point previous=at(prior,t-1),current=at(prior,t);constraints.push_back({agent.id,current.x,current.y,t,false,0,0});if(t<(int)prior.size())constraints.push_back({agent.id,previous.x,previous.y,t,true,current.x,current.y});}solution.push_back(astar(in,agent,constraints,maxT,expanded));}iterations=1;}
 else {Node root;for(auto&a:in.agents){auto p=astar(in,a,{},maxT,expanded);root.cost+=p.empty()?maxT:(int)p.size()-1;root.paths.push_back(p);}std::vector<Node> open{root};while(!open.empty()&&iterations++<limit){auto bestIt=open.begin();if(in.algorithm=="ecbs"){int minCost=std::min_element(open.begin(),open.end(),[](const Node&a,const Node&b){return a.cost<b.cost;})->cost;double bound=std::max(1.0,in.weight)*minCost;int fewest=std::numeric_limits<int>::max();for(auto it=open.begin();it!=open.end();++it)if(it->cost<=bound){int conflicts=conflictCount(it->paths);if(conflicts<fewest){fewest=conflicts;bestIt=it;}}}else bestIt=std::min_element(open.begin(),open.end(),[](const Node&a,const Node&b){return a.cost<b.cost;});Node n=*bestIt;open.erase(bestIt);Conflict c;if(!conflict(n.paths,c)){solution=n.paths;break;}for(int side=0;side<2;side++){Node child=n;int ix=side?c.b:c.a;auto ag=in.agents[ix];Point previous=side?c.pb:c.pa;Point current=at(n.paths[ix],c.t);Constraint con;con.agent=ag.id;con.t=c.t;con.x=current.x;con.y=current.y;con.edge=c.edge;con.px=previous.x;con.py=previous.y;child.cs.push_back(con);auto p=astar(in,ag,child.cs,maxT,expanded);if(p.empty())continue;child.cost=0;child.paths[ix]=p;for(auto&path:child.paths)child.cost+=std::max(0,(int)path.size()-1);open.push_back(std::move(child));}}
 }
 auto ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();int cost=0;bool allPathsFound=solution.size()==in.agents.size();for(auto&p:solution){cost+=std::max(0,(int)p.size()-1);if(p.empty())allPathsFound=false;}
 std::cout<<"{\"algorithm\":\""<<in.algorithm<<"\",\"success\":"<<(allPathsFound?"true":"false")<<",\"paths\":[";for(size_t i=0;i<solution.size();i++){if(i)std::cout<<",";std::cout<<"{\"agentId\":"<<in.agents[i].id<<",\"cells\":[";for(size_t j=0;j<solution[i].size();j++){if(j)std::cout<<",";std::cout<<"["<<solution[i][j].x<<","<<solution[i][j].y<<"]";}std::cout<<"]}";}std::cout<<"],\"metrics\":{\"totalSteps\":"<<cost<<",\"expandedNodes\":"<<expanded<<",\"highLevelIterations\":"<<iterations<<",\"planningMs\":"<<ms<<"}}\n";
}
