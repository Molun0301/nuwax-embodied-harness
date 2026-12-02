// PCT上游搜索的无ROS数据适配；只由有效地面层构建可搜索节点。
#include "a_star/a_star_search.h"
#include <collision_evidence.h>
#include <surface_collision.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <queue>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>

extern "C" {
struct PctConfig {
  double resolution, point_resolution, robot_height, body_to_ground;
  double max_step, max_step_down, max_slope, footprint_radius, body_z_min, body_z_max, search_margin;
  const double* footprint; size_t footprint_len;
  const double* boundary; size_t boundary_len;
};
struct PctCell { int32_t x, y; double ground, ceiling; };
struct PctBand { int32_t x, y; double low, high; };
struct PctMotion {
  double start_yaw, goal_yaw, position_tolerance, yaw_tolerance;
  bool lateral, reverse;
};
struct PctResult { double* points; size_t length; double elapsed_ms; size_t expanded; int32_t kind; };
struct PctCost { double cost, endpoint[3], yaw, elapsed_ms; size_t expanded; };
struct PctSearchStats {
  size_t checks, hits, source_searches;
  size_t source_expanded, exact_queries, exact_searches, exact_expanded;
  double source_elapsed_ms, exact_elapsed_ms;
};
using StartAllowed = bool (*)(const void*, double, double, double);
using CancelFn = bool (*)(const void*);
}

namespace {
using XY = std::pair<int,int>;
struct XYHash {
  size_t operator()(const XY& xy) const {
    return std::hash<uint64_t>{}((uint64_t(uint32_t(xy.first))<<32)|uint32_t(xy.second));
  }
};
using Point = std::array<double, 2>;
using Edge = std::array<double, 6>;
struct EdgeHash {
  size_t operator()(const Edge& edge) const {
    size_t hash=0;
    for(double value:edge)hash^=std::hash<double>{}(value)+0x9e3779b9+(hash<<6)+(hash>>2);
    return hash;
  }
};
// 同一冻结几何内的纯转移判定与沿边软代价。键包含两端真实坐标，保留格内偏移、方向与层高。
struct EdgeInfo { bool allowed; double soft=NAN; };
struct SharedTransitions {
  std::unordered_map<Edge,EdgeInfo,EdgeHash> edges;
  PctSearchStats stats{};
};
struct Column {
  std::vector<PctCell> surfaces;
  std::vector<PctBand> occupied;
  size_t static_surfaces=0,static_bands=0;
};
bool inside(const std::vector<Point>& polygon, double x, double y) {
  if (polygon.empty()) return true;
  bool hit = false;
  for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const auto a = polygon[j], b = polygon[i];
    const double cross = (x-a[0])*(b[1]-a[1])-(y-a[1])*(b[0]-a[0]);
    if (std::abs(cross)<1e-9 && x>=std::min(a[0],b[0])-1e-9 && x<=std::max(a[0],b[0])+1e-9 &&
        y>=std::min(a[1],b[1])-1e-9 && y<=std::max(a[1],b[1])+1e-9) return true;
    if (((a[1]>y)!=(b[1]>y)) && x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]) hit=!hit;
  }
  return hit;
}
// 分离轴检测足迹多边形与占据格方形是否相交，格内偏移不丢失。
bool intersects(const std::vector<Point>& polygon, double x0, double y0, double q) {
  const Point box[] = {{x0,y0},{x0+q,y0},{x0+q,y0+q},{x0,y0+q}};
  auto separated = [&](double ax, double ay) {
    double pmin=INFINITY,pmax=-INFINITY,bmin=INFINITY,bmax=-INFINITY;
    for (auto p: polygon) { double d=p[0]*ax+p[1]*ay; pmin=std::min(pmin,d);pmax=std::max(pmax,d); }
    for (auto p: box) { double d=p[0]*ax+p[1]*ay;bmin=std::min(bmin,d);bmax=std::max(bmax,d); }
    return pmax<=bmin+1e-9 || bmax<=pmin+1e-9;
  };
  if (separated(1,0)||separated(0,1)) return false;
  for (size_t i=0;i<polygon.size();++i) {
    const auto a=polygon[i],b=polygon[(i+1)%polygon.size()];
    if (separated(a[1]-b[1],b[0]-a[0])) return false;
  }
  return true;
}
// 保留地面边缘的连续软势场，影响距离由真实包络和期望余量共同确定。
void add_clearance_cost(Eigen::MatrixXd& cost,const std::vector<unsigned char>& measured,
                        int layers,int nx,int ny,double resolution,double influence) {
  const int width=nx+2,height=ny+2;
  std::vector<double> distances(static_cast<size_t>(width)*height);
  std::vector<int> vertices(width);
  std::vector<double> boundaries(width+1);
  for(int layer=0;layer<layers;++layer) {
    auto valid=[&](int x,int y) {
      return x>0&&x<=nx&&y>0&&y<=ny&&
          measured[(static_cast<size_t>(layer)*ny+y-1)*nx+x-1]&&
          cost(layer*ny+y-1,x-1)<=20.0;
    };
    for(int x=0;x<width;++x) {
      int distance=0;
      for(int y=0;y<height;++y) {
        distance=valid(x,y)?distance+1:0;
        distances[static_cast<size_t>(y)*width+x]=distance;
      }
      distance=0;
      for(int y=height-1;y>=0;--y) {
        distance=valid(x,y)?distance+1:0;
        auto& value=distances[static_cast<size_t>(y)*width+x];
        value=std::min(value,static_cast<double>(distance));value*=value;
      }
    }
    for(int y=1;y<=ny;++y) {
      const double* row=distances.data()+static_cast<size_t>(y)*width;
      int envelope=0;vertices[0]=0;boundaries[0]=-INFINITY;boundaries[1]=INFINITY;
      for(int x=1;x<width;++x) {
        auto crossing=[&] {
          const int old=vertices[envelope];
          return ((row[x]+double(x)*x)-(row[old]+double(old)*old))/(2.0*(x-old));
        };
        double intersection=crossing();
        while(intersection<=boundaries[envelope]){--envelope;intersection=crossing();}
        ++envelope;vertices[envelope]=x;boundaries[envelope]=intersection;
        boundaries[envelope+1]=INFINITY;
      }
      envelope=0;
      for(int x=1;x<=nx;++x) {
        while(boundaries[envelope+1]<x)++envelope;
        if(!valid(x,y))continue;
        const double dx=x-vertices[envelope];
        const double clearance=std::sqrt(dx*dx+row[vertices[envelope]])*resolution;
        const double soft_cost=20.0*std::clamp(1.0-clearance/influence,0.0,1.0);
        // 上游将软代价封顶于原可通行阈值，窄通道保持连通。
        auto& value=cost(layer*ny+y-1,x-1);
        value=std::max(value,std::min(soft_cost,20.0));
      }
    }
  }
}
struct Planner {
  PctConfig cfg;
  std::vector<Point> footprint,boundary;
  double clearance_radius=0.;
  bool rectangular=false;
  Point center{}, half{};
  std::vector<XY> slope_pairs;
  std::unordered_map<XY,Column,XYHash> columns;
  std::unordered_map<XY,std::vector<bool>,XYHash> steep_surfaces;
  std::unordered_set<XY,XYHash> overlay_columns;
  std::unordered_set<XY,XYHash> dirty_buckets;
  // 请求矩阵保留容量，搜索只覆盖本轮所用区域。
  Eigen::MatrixXd heights,cost,elevation;
  std::vector<unsigned char> measured;
  // 粗桶只筛候选，桶内仍保留每个原分辨率占据区间和原足迹判定。
  std::unordered_map<XY,std::vector<PctBand>,XYHash> collision_buckets;
  int bucket_cells=1;
  Astar astar;
  SharedTransitions* shared=nullptr;
  explicit Planner(const PctConfig& c):cfg(c) {
    for(size_t i=0;i<c.footprint_len;++i) footprint.push_back({c.footprint[2*i],c.footprint[2*i+1]});
    for(size_t i=0;i<c.boundary_len;++i) boundary.push_back({c.boundary[2*i],c.boundary[2*i+1]});
    if (footprint.empty()) {
      for (int i=0;i<16;++i) {
        const double a=i*2*3.14159265358979323846/16;
        footprint.push_back({c.footprint_radius*std::cos(a),c.footprint_radius*std::sin(a)});
      }
    }
    if (footprint.size()==4) {
      const auto a=footprint[0], b=footprint[2];
      rectangular=a[0]<b[0] && a[1]<b[1] && footprint[1]==Point{b[0],a[1]} && footprint[3]==Point{a[0],b[1]};
      center={(a[0]+b[0])/2.,(a[1]+b[1])/2.};
      half={(b[0]-a[0])/2.,(b[1]-a[1])/2.};
    }
    for(auto p:footprint)clearance_radius=std::max(clearance_radius,std::hypot(p[0],p[1]));
    const auto by_width=[](Point a,Point b){return a[1]<b[1];};
    const auto [right,left]=std::minmax_element(footprint.begin(),footprint.end(),by_width);
    const double radius=std::max(c.resolution,((*left)[1]-(*right)[1])*0.5);
    const int reach=static_cast<int>(std::floor(radius/c.resolution));
    for(int x=0;x<=reach;++x)for(int y=-reach;y<=reach;++y) {
      if((x>0||y>0)&&std::hypot(x,y)*c.resolution<=radius)slope_pairs.emplace_back(x,y);
    }
  }
  int bucket(int cell) const {
    const int whole=cell/bucket_cells;
    return whole-(cell<0&&cell%bucket_cells!=0);
  }
  void build_collision_index() {
    bucket_cells=std::max(1,static_cast<int>(std::ceil(0.25/cfg.resolution)));
    for(auto& column:columns) {
      column.second.static_surfaces=column.second.surfaces.size();
      column.second.static_bands=column.second.occupied.size();
    }
    for(const auto& column:columns)for(auto band:column.second.occupied)
      collision_buckets[{bucket(band.x),bucket(band.y)}].push_back(band);
    for(auto& block:collision_buckets)std::sort(block.second.begin(),block.second.end(),
        [](const PctBand& a,const PctBand& b){return a.high<b.high;});
  }
  void dirty_column(XY key) {
    dirty_buckets.insert({bucket(key.first),bucket(key.second)});
    if (steep_surfaces.empty()) return;
    steep_surfaces.erase(key);
    // 拟合平面的来源正是本列及 slope_pairs 指定的对称邻列。
    for (auto [dx,dy] : slope_pairs) {
      steep_surfaces.erase({key.first-dx,key.second-dy});
      steep_surfaces.erase({key.first+dx,key.second+dy});
    }
  }
  void refresh_buckets() {
    for(auto key:dirty_buckets) {
      auto& bands=collision_buckets[key];bands.clear();
      for(int x=key.first*bucket_cells;x<(key.first+1)*bucket_cells;++x)
        for(int y=key.second*bucket_cells;y<(key.second+1)*bucket_cells;++y) {
          auto column=columns.find({x,y});
          if(column!=columns.end())bands.insert(bands.end(),column->second.occupied.begin(),column->second.occupied.end());
        }
      std::sort(bands.begin(),bands.end(),[](const PctBand& a,const PctBand& b){return a.high<b.high;});
      if(bands.empty())collision_buckets.erase(key);
    }
    dirty_buckets.clear();
  }
  bool is_support(const PctBand& band, double ground) const {
    if (band.high-band.low > cfg.point_resolution*1.5) return false;
    for (const auto& surface : columns.at({band.x,band.y}).surfaces) {
      if (surface.ground >= band.low-1e-8 && surface.ground <= band.high+1e-8 &&
          std::abs(surface.ground-ground) <= cfg.point_resolution*1.5) return true;
    }
    return false;
  }
  bool collision(double x, double y, double ground, double heading) const {
    const double co=std::cos(heading),si=std::sin(heading),q=cfg.resolution;
    if (!inside(boundary,x,y)) {
      recordForbiddenPoint(x,y,q);
      return true;
    }
    std::vector<Point> shape;
    double minx=INFINITY,miny=INFINITY,maxx=-INFINITY,maxy=-INFINITY;
    const surface_collision::Rectangle body(x,y,heading,center[0],center[1],half[0],half[1]);
    if (rectangular && boundary.empty()) {
      minx=body.x-body.ex; maxx=body.x+body.ex;
      miny=body.y-body.ey; maxy=body.y+body.ey;
    } else for (auto p:footprint) {
      Point v{x+co*p[0]-si*p[1],y+si*p[0]+co*p[1]};
      if(!inside(boundary,v[0],v[1])) {
        recordForbiddenPoint(v[0],v[1],q);
        return true;
      }
      minx=std::min(minx,v[0]);maxx=std::max(maxx,v[0]);
      miny=std::min(miny,v[1]);maxy=std::max(maxy,v[1]);shape.push_back(v);
    }
    // 踏面以下为支撑/可跨台阶；机身垂向界来自同一真实外形。
    const double bottom=ground+cfg.body_to_ground+surface_collision::lowerOffset(cfg.max_step,cfg.body_to_ground,cfg.body_z_min);
    const double top=ground+cfg.body_to_ground+cfg.body_z_max;
    const int ix0=static_cast<int>(std::floor(minx/q)),ix1=static_cast<int>(std::floor(maxx/q));
    const int iy0=static_cast<int>(std::floor(miny/q)),iy1=static_cast<int>(std::floor(maxy/q));
    for(int bx=bucket(ix0);bx<=bucket(ix1);++bx)for(int by=bucket(iy0);by<=bucket(iy1);++by) {
      auto block=collision_buckets.find({bx,by});if(block==collision_buckets.end())continue;
      auto candidate=std::upper_bound(block->second.begin(),block->second.end(),bottom+1e-8,
          [](double low,const PctBand& band){return low<band.high;});
      for(;candidate!=block->second.end();++candidate) {
        const auto& b=*candidate;
        if(b.x<ix0||b.x>ix1||b.y<iy0||b.y>iy1||!surface_collision::overlaps(b.low,b.high,bottom,top))continue;
        // 真实薄地面带允许足端接触，较高实体和其它层仍检查原细列。
        if(!is_support(b,ground) && (rectangular ? body.covers(b.x,b.y,q) : ((maxx==minx&&maxy==miny)||intersects(shape,b.x*q,b.y*q,q)))) {
          // PCT 原生层用无界高度带表达禁止通过的整列。
          const bool forbidden=std::isinf(b.low)&&std::isinf(b.high);
          recordCollision((b.x+.5)*q,(b.y+.5)*q,b.low,b.high,
              forbidden ? BusinessForbidden : SurfaceContact);
          return true;
        }
      }
    }
    return false;
  }
  // 全姿态外包圆生成连续软代价，避免无朝向状态的二维搜索靠瞬时转向降低代价。
  // 已做过转移判定的边复用沿边软代价；几何在一轮多目标评估内不变。
  double clearance_cost(const Edge& edge) const {
    auto found=shared?shared->edges.find(edge):decltype(shared->edges.end()){};
    if(!shared||found==shared->edges.end())return compute_clearance_cost(edge);
    if(std::isnan(found->second.soft))found->second.soft=compute_clearance_cost(edge);
    return found->second.soft;
  }
  double clearance_ratio(double x,double y,double ground) const {
    const double q=cfg.resolution,range=2.*std::max(0.05,q),reach=clearance_radius+range;
    double clearance=range;
    const double bottom=ground+cfg.body_to_ground+surface_collision::lowerOffset(cfg.max_step,cfg.body_to_ground,cfg.body_z_min);
    const double top=ground+cfg.body_to_ground+cfg.body_z_max;
    for(int bx=bucket(int(std::floor((x-reach)/q)));bx<=bucket(int(std::floor((x+reach)/q)));++bx)
      for(int by=bucket(int(std::floor((y-reach)/q)));by<=bucket(int(std::floor((y+reach)/q)));++by) {
        auto block=collision_buckets.find({bx,by});if(block==collision_buckets.end())continue;
        auto band=std::upper_bound(block->second.begin(),block->second.end(),bottom+1e-8,
            [](double low,const PctBand& b){return low<b.high;});
        for(;band!=block->second.end();++band) {
          if(!surface_collision::overlaps(band->low,band->high,bottom,top))continue;
          if (is_support(*band,ground)) continue;
          const double dx=std::max(0.,std::abs((band->x+.5)*q-x)-q/2.);
          const double dy=std::max(0.,std::abs((band->y+.5)*q-y)-q/2.);
          clearance=std::min(clearance,std::hypot(dx,dy)-clearance_radius);
        }
      }
    // 外包圆在窄门可以有负净距，只作路线排序。硬碰撞用真实机身矩形。
    return 1.-clearance/range;
  }
  double compute_clearance_cost(const Edge& edge) const {
    double ratio=0.;
    for(int i=0;i<=2;++i) {
      const double t=i*.5;
      ratio=std::max(ratio,clearance_ratio(edge[0]+t*(edge[3]-edge[0]),edge[1]+t*(edge[4]-edge[1]),
                                          edge[2]+t*(edge[5]-edge[2])));
    }
    return 20.*ratio*std::hypot(edge[3]-edge[0],edge[4]-edge[1])/cfg.resolution;
  }
  // 用机身半宽内的实测高度拟合平面；各高度须能由同一连续面在原测量精度内描述。
  double grade_sq(XY key,double height) const {
    const double q=cfg.resolution,tolerance=cfg.point_resolution*0.5+1e-8;
    const auto nearest=[&](XY neighbor)->const PctCell* {
      auto column=columns.find(neighbor);
      if(column==columns.end()||column->second.surfaces.empty())return nullptr;
      const auto& surfaces=column->second.surfaces;
      return &*std::min_element(surfaces.begin(),surfaces.end(),[&](const PctCell& a,const PctCell& b) {
        return std::abs(a.ground-height)<std::abs(b.ground-height);
      });
    };
    // 对称样本的坐标均值为零，正规方程只需求两个斜率分量与平均高度。
    double xx=0.,xy=0.,yy=0.,xz=0.,yz=0.,sum=0.;
    size_t count=1;
    bool rises_on_both_sides=false;
    for(auto [dx,dy]:slope_pairs) {
      const auto* minus=nearest({key.first-dx,key.second-dy});
      const auto* plus=nearest({key.first+dx,key.second+dy});
      if(!minus||!plus)continue;
      const double before=height-minus->ground,after=plus->ground-height;
      rises_on_both_sides|=before*after>0.;
      const double dz=(before+after)/(2.*q);
      xx+=dx*dx;xy+=dx*dy;yy+=dy*dy;xz+=dx*dz;yz+=dy*dz;
      sum+=after-before;
      count+=2;
    }
    // 两级踏面只有在阶沿跳高，中心地面两侧没有同向变化。
    if(!rises_on_both_sides)return 0.;
    const double determinant=xx*yy-xy*xy,trace=xx+yy;
    double a=0.,b=0.;
    if(determinant>0.) {
      a=(yy*xz-xy*yz)/determinant;
      b=(xx*yz-xy*xz)/determinant;
    } else if(trace>0.) {
      // 窄地面只有一个实测方向时只求该方向的斜率。
      a=xz/trace;b=yz/trace;
    }
    // 阶沿和单格起伏保留其原高差，不转成超坡度格。
    const double offset=sum/count;
    if(std::abs(offset)>tolerance)return 0.;
    for(auto [dx,dy]:slope_pairs) {
      const auto* minus=nearest({key.first-dx,key.second-dy});
      const auto* plus=nearest({key.first+dx,key.second+dy});
      if(!minus||!plus)continue;
      const double rise=(a*dx+b*dy)*q;
      if(std::abs((minus->ground-height)-(offset-rise))>tolerance ||
         std::abs((plus->ground-height)-(offset+rise))>tolerance)return 0.;
    }
    return a*a+b*b;
  }
  bool transition(const Edge& edge) {
    const double ax=edge[0],ay=edge[1],bx=edge[3],by=edge[4];
    if(shared) {
      auto found=shared->edges.find(edge);
      if(found!=shared->edges.end()){++shared->stats.hits;return found->second.allowed;}
    }
    auto check=[&] {
    const double h=std::hypot(bx-ax,by-ay),dh=std::abs(edge[5]-edge[2]);
    const double step=edge[5]>=edge[2]?cfg.max_step:cfg.max_step_down;
    if(dh>std::max(step,std::tan(cfg.max_slope)*h)+1e-8)return false;
    const double yaw=std::atan2(by-ay,bx-ax);
    // 两端与中点检查覆盖对角薄墙，保持真实足迹而非外包圆膨胀。
    for(int i=0;i<=2;++i){double t=i*0.5;
      if(collision(ax+(bx-ax)*t,ay+(by-ay)*t,edge[2]+(edge[5]-edge[2])*t,yaw))return false;}
    return true;
    };
    const bool allowed=check();
    if(shared){++shared->stats.checks;shared->edges.emplace(edge,EdgeInfo{allowed});}
    return allowed;
  }
  void add_points(const double* points,size_t count) {
    std::map<XY,std::vector<double>> heights;
    const double q=cfg.resolution,sq=cfg.point_resolution;
    for(size_t i=0;i<count;++i) heights[{static_cast<int>(std::floor(points[3*i]/q)),
        static_cast<int>(std::floor(points[3*i+1]/q))}].push_back(points[3*i+2]);
    for(auto& entry:heights) {
      auto& zs=entry.second;std::sort(zs.begin(),zs.end());
      auto& column=columns[entry.first];
      size_t first=0;
      for(size_t end=1;end<=zs.size();++end) {
        if(end<zs.size()&&zs[end]-zs[end-1]<=sq*1.5) continue;
        const double low=zs[first],high=zs[end-1];
        // 薄测量带取中位数；连续实体的暴露顶取最高采样带中位数，不取体素上界。
        size_t surface_first=first;
        if(high-low>sq*1.5) surface_first=std::lower_bound(zs.begin()+first,zs.begin()+end,high-sq*0.5)-zs.begin();
        const double ground=zs[surface_first+(end-surface_first)/2];
        column.surfaces.push_back({entry.first.first,entry.first.second,ground,INFINITY});
        column.occupied.push_back({entry.first.first,entry.first.second,low,high});
        first=end;
      }
      for(size_t i=0;i+1<column.surfaces.size();++i) column.surfaces[i].ceiling=column.occupied[i+1].low;
    }
  }
  // 每个地面格以偏航区分状态，展开前按真实机身扫过的距离取样。
  using Pose = std::array<double,4>;

  struct OrientedNode {
    Pose pose;
    double distance=INFINITY;
    size_t parent;
  };
  struct OrientedEntry {
    double estimate, distance;
    size_t id;
    bool operator<(const OrientedEntry& other) const { return estimate>other.estimate; }
  };

  static double angle_difference(double end,double start) {
    return std::remainder(end-start,2.*std::acos(-1.));
  }

  bool sweep(const Pose& from,const Pose& to) const {
    const double turn=angle_difference(to[3],from[3]);
    const double length=std::hypot(to[0]-from[0],to[1]-from[1]);
    const double dz=to[2]-from[2];
    const double step=dz>=0?cfg.max_step:cfg.max_step_down;
    if(std::abs(dz)>std::max(step,std::tan(cfg.max_slope)*length)+1e-8)return false;
    const int count=std::max(1,int(std::ceil(2.*(length+std::abs(dz)+clearance_radius*std::abs(turn))/cfg.resolution)));
    for(int i=0;i<=count;++i) {
      const double t=double(i)/count;
      if(collision(from[0]+t*(to[0]-from[0]),from[1]+t*(to[1]-from[1]),from[2]+t*dz,from[3]+t*turn))return false;
    }
    return true;
  }
  // 只有实际起点已接触时才使用这条首边。到相邻实测格保持真实偏航，
  // 在整个平移区间证明每条原占据带不加深、其它带不新增接触，终点须完全脱离。
  bool exit_translation(const Pose& from, const Pose& to) const {
    const double q=cfg.resolution, vx=to[0]-from[0], vy=to[1]-from[1], dz=to[2]-from[2];
    const double length=std::hypot(vx,vy);
    const double step=dz>=0.?cfg.max_step:cfg.max_step_down;
    if (from[3]!=to[3] || length==0. || std::abs(dz)>std::max(step,std::tan(cfg.max_slope)*length)+1e-8
        || collision(to[0],to[1],to[2],to[3])) return false;
    const surface_collision::Rectangle body(from[0],from[1],from[3],center[0],center[1],half[0],half[1]);
    if (!boundary.empty()) {
      const int samples=std::max(1,int(std::ceil(2.*length/q)));
      for (int i=0;i<=samples;++i) {
        const double t=double(i)/samples, x=from[0]+t*vx, y=from[1]+t*vy;
        if (!inside(boundary,x,y)) return false;
        for (auto corner : footprint) {
          if (!inside(boundary,x+body.c*corner[0]-body.s*corner[1],
                               y+body.s*corner[0]+body.c*corner[1])) return false;
        }
      }
    }
    const double bottom=from[2]+cfg.body_to_ground+surface_collision::lowerOffset(cfg.max_step,cfg.body_to_ground,cfg.body_z_min);
    const double top=from[2]+cfg.body_to_ground+cfg.body_z_max;
    const int x0=int(std::floor((body.x+std::min(0.,vx)-body.ex)/q));
    const int x1=int(std::floor((body.x+std::max(0.,vx)+body.ex)/q));
    const int y0=int(std::floor((body.y+std::min(0.,vy)-body.ey)/q));
    const int y1=int(std::floor((body.y+std::max(0.,vy)+body.ey)/q));
    for (int x=x0;x<=x1;++x) for (int y=y0;y<=y1;++y) {
      const auto col=columns.find({x,y});
      if (col==columns.end()) continue;
      const double initial_depth=body.depth(x,y,q);
      for (const PctBand& band : col->second.occupied) {
        double begin=0.,end=1.;
        const bool initial_height=surface_collision::overlaps(band.low,band.high,bottom,top);
        if (dz==0.) {
          if (!initial_height) continue;
        } else {
          const double ta=(band.low+1e-8-top)/dz, tb=(band.high-1e-8-bottom)/dz;
          begin=std::max(begin,std::min(ta,tb));end=std::min(end,std::max(ta,tb));
          if (begin>=end) continue;
        }
        const bool forbidden=std::isinf(band.low)&&std::isinf(band.high);
        const bool initial=!forbidden && initial_depth>1e-9 && initial_height && !is_support(band,from[2]);
        const double limit=initial?initial_depth+64.*std::numeric_limits<double>::epsilon():1e-9;
        if (!body.deeper_during_translation(x,y,q,vx,vy,limit,begin,end)) continue;
        // 同一薄带的支撑高度区间连续；冲突时段两端都是支撑时整段成立。
        if (!is_support(band,from[2]+begin*dz) || !is_support(band,from[2]+end*dz)) return false;
      }
    }
    return true;
  }
  void write_poses(const std::vector<Pose>& path,PctResult& result,bool found) const {
    result.kind=found?0:1;
    result.length=path.size();
    result.points=new double[4*path.size()];
    for(size_t i=0;i<path.size();++i) {
      std::copy(path[i].begin(),path[i].end(),result.points+4*i);
      result.points[4*i+2]+=cfg.body_to_ground;
    }
  }
  static bool translation_allowed(double bearing, double yaw, const PctMotion& motion) {
    const double angle = angle_difference(bearing, yaw);
    return (motion.lateral || std::abs(std::sin(angle)) < 1e-8)
        && (motion.reverse || std::cos(angle) >= -1e-8);
  }

  bool orient_path(const std::vector<PathPoint>& path, double sx, double sy, double gx, double gy,
                   int minx, int miny, const PctMotion& motion, PctResult& result) const {
    if (path.empty()) return false;
    const double q = cfg.resolution;
    std::vector<Pose> centers;
    centers.reserve(path.size()+1);
    for (const auto& point : path) {
      centers.push_back({(point.x+minx+.5)*q,(point.y+miny+.5)*q,point.height,0.});
    }
    centers.front()[0] = sx;
    centers.front()[1] = sy;
    if (centers.size()==1 && (sx!=gx || sy!=gy)) centers.push_back(centers.front());
    centers.back()[0] = gx;
    centers.back()[1] = gy;
    // 普通跟随已经能执行的前向路线按边切线交付；只在机身转接受限时使用独立朝向。
    std::vector<Pose> forward{{sx,sy,path.front().height,motion.start_yaw}};
    for (size_t i=1; i<centers.size(); ++i) {
      const Pose& previous=forward.back();
      Pose next=centers[i];
      next[3]=std::atan2(next[1]-previous[1],next[0]-previous[0]);
      if (!translation_allowed(next[3],previous[3],motion) || !sweep(previous,next)) break;
      forward.push_back(next);
    }
    if (forward.size()==centers.size()) {
      Pose terminal=forward.back();
      if (std::isfinite(motion.goal_yaw)) terminal[3]=motion.goal_yaw;
      if (sweep(forward.back(),terminal)) {
        if (terminal!=forward.back()) forward.push_back(terminal);
        write_poses(forward,result,true);
        return true;
      }
    }
    const auto planar_distance = [&](size_t a, size_t b) {
      return std::hypot(centers[b][0]-centers[a][0],centers[b][1]-centers[a][1]);
    };
    std::vector<Pose> poses{{sx,sy,path.front().height,motion.start_yaw}};
    for (size_t i=1; i<centers.size(); ++i) {
      const Pose previous = poses.back();
      Pose next = centers[i];
      const double bearing = std::atan2(next[1]-previous[1],next[0]-previous[0]);
      size_t first=i-1, last=i;
      // 全向机身按覆盖长度内的弦向取姿态，连续斜行不会因八邻域折线逐格左右摆。
      if (motion.lateral) {
        for (double d=0.; first>0 && d<clearance_radius; --first) d+=planar_distance(first-1,first);
        for (double d=0.; last+1<centers.size() && d<clearance_radius; ++last) d+=planar_distance(last,last+1);
      }
      next[3] = std::atan2(centers[last][1]-centers[first][1],centers[last][0]-centers[first][0]);
      if (!translation_allowed(bearing,next[3],motion)) next[3]=bearing;
      if (!translation_allowed(bearing,previous[3],motion) || !sweep(previous,next)) {
        const Pose aligned{previous[0],previous[1],previous[2],next[3]};
        if (!sweep(previous,aligned) || !sweep(aligned,next)) return false;
        if (aligned!=previous) poses.push_back(aligned);
      }
      poses.push_back(next);
    }
    Pose stop=poses.back();
    if (std::isfinite(motion.goal_yaw)) stop[3]=motion.goal_yaw;
    if (!sweep(poses.back(),stop)) return false;
    if (stop!=poses.back()) poses.push_back(stop);
    write_poses(poses,result,true);
    return true;
  }

  bool search_oriented(int nx,int ny,int layers,int minx,int miny,int sl,int sx,int sy,int gl,int gx,int gy,
      double start_x,double start_y,double goal_x,double goal_y,double goal_z,double real_start_ground,
      const PctMotion& motion,
      const std::function<bool(const Edge&)>& allowed,CancelFn cancel,const void* user,bool allow_partial,PctResult& result) const {
    const double q=cfg.resolution, pi=std::acos(-1.);
    const int directions=motion.lateral?16:8;
    const double increment=2.*pi/directions;
    const int heading_count=directions+1;
    const auto cell_id=[&](int l,int x,int y,int h) {
      return ((static_cast<size_t>(l)*ny+y)*nx+x)*heading_count+h;
    };
    const size_t start_id=cell_id(sl,sx,sy,directions);
    Pose start{start_x,start_y,heights(sl*ny+sy,sx),motion.start_yaw};
    bool overlap=collision(start[0],start[1],start[2],start[3]);
    if (overlap) {
      if (!rectangular || !std::isfinite(real_start_ground)) return false;
      start[2]=real_start_ground;
      overlap=collision(start[0],start[1],start[2],start[3]);
    }
    std::unordered_map<size_t,OrientedNode> nodes{{start_id,{start,0.,start_id}}};
    std::priority_queue<OrientedEntry> queue;
    const auto heuristic=[&](const Pose& p) {return std::hypot(p[0]-goal_x,p[1]-goal_y);};
    queue.push({heuristic(start),0.,start_id});
    size_t closest=start_id;
    double best=INFINITY, best_yaw=INFINITY;
    bool reached=false;
    Pose end{};
    const bool exact_stance = gl>=0 && (!std::isfinite(motion.goal_yaw)
        || !collision(goal_x,goal_y,heights(gl*ny+gy,gx),motion.goal_yaw));
    size_t alternative=start_id;
    Pose alternative_pose{};
    double alternative_error=INFINITY;
    // 同一实测格的各朝向可复用转身软代价；碰撞仍按每段实际姿态扫掠。
    std::unordered_map<size_t,double> turn_clearance;
    auto relax=[&](const OrientedEntry& current,const Pose& a,int layer,int x,int y,int heading,bool rotate) {
      const bool start_cell=x==sx&&y==sy&&layer==sl;
      const bool goal_cell=x==gx&&y==gy&&layer==gl;
      const Pose b{rotate?a[0]:(goal_cell?goal_x:start_cell?start_x:(x+minx+.5)*q),
        rotate?a[1]:(goal_cell?goal_y:start_cell?start_y:(y+miny+.5)*q),
        heights(layer*ny+y,x),heading==directions?motion.start_yaw:heading*increment};
      const double linear=std::hypot(b[0]-a[0],b[1]-a[1]);
      const double turning=std::abs(angle_difference(b[3],a[3]));
      const double direction = angle_difference(std::atan2(b[1]-a[1], b[0]-a[0]), a[3]);
      const double lateral = std::abs(std::sin(direction)) * linear;
      const double backward = -std::cos(direction) * linear;
      if (!rotate) {
        const double bearing=std::atan2(b[1]-a[1],b[0]-a[0]);
        if (!translation_allowed(bearing,a[3],motion) || !translation_allowed(bearing,b[3],motion)) return;
        if (!allowed({a[0],a[1],a[2],b[0],b[1],b[2]})) return;
      }
      // 同等安全的转接优先沿机身前向行进，侧移量按真实长度计费。
      double turning_cost=clearance_radius*turning;
      if (rotate && turning>0.) {
        const auto cell=current.id/heading_count;
        auto [entry,added]=turn_clearance.try_emplace(cell);
        if(added)entry->second=clearance_ratio(a[0],a[1],a[2]);
        turning_cost*=1.+entry->second;
      }
      const double distance=current.distance+linear*(1.+cost(layer*ny+y,x)/20.)+
          lateral+std::max(0.,backward)+std::abs(b[2]-a[2])+turning_cost;
      const size_t id=cell_id(layer,x,y,heading);
      auto old=nodes.find(id);
      if(old!=nodes.end()&&old->second.distance<=distance)return;
      if (overlap && current.id==start_id) {
        if (rotate || !exit_translation(a,b)) return;
      } else if (!sweep(a,b)) {
        return;
      }
      nodes.insert_or_assign(id,OrientedNode{b,distance,current.id});
      queue.push({distance+heuristic(b),distance,id});
    };
    while(!queue.empty()) {
      if(cancel&&cancel(user))return false;
      const auto current=queue.top(); queue.pop();
      const auto node=nodes.at(current.id);
      if(node.distance!=current.distance)continue;
      ++result.expanded;
      const Pose a=node.pose;
      const double point_error=std::hypot(heuristic(a),a[2]-goal_z);
      const double yaw_error=std::isfinite(motion.goal_yaw)?std::abs(angle_difference(motion.goal_yaw,a[3])):0.;
      if ((!overlap || current.id!=start_id) && (point_error<best || (point_error==best && yaw_error<best_yaw))) {
        best=point_error;best_yaw=yaw_error;closest=current.id;
      }
      const size_t index=current.id/heading_count;
      const int x=index%nx,y=(index/nx)%ny,layer=index/(nx*ny);
      const int heading=current.id%heading_count;
      const bool exact = x==gx && y==gy && layer==gl;
      const bool in_tolerance = heuristic(a)<motion.position_tolerance &&
          std::abs(a[2]-goal_z)<=std::max({cfg.max_step,cfg.max_step_down,motion.position_tolerance});
      if ((exact || in_tolerance) && (!overlap || current.id!=start_id)) {
        // 在业务位置容差内仍须能够停到目标朝向。逐边验证转向，不在近端原地绕圈。
        Pose stop{exact?goal_x:a[0],exact?goal_y:a[1],a[2],
                  std::isfinite(motion.goal_yaw)?motion.goal_yaw:a[3]};
        const double bearing=std::atan2(stop[1]-a[1],stop[0]-a[0]);
        const bool rotates_only=a[0]==stop[0] && a[1]==stop[1];
        bool feasible=(rotates_only || (translation_allowed(bearing,a[3],motion)
            && translation_allowed(bearing,stop[3],motion))) && sweep(a,stop);
        if (!feasible && in_tolerance && yaw_error<motion.yaw_tolerance) {
          stop=a;
          feasible=true;
        }
        if (feasible) {
          if (exact || !exact_stance) {closest=current.id;end=stop;reached=true;break;}
          // 精确目标可容纳机身时继续找它。只有精确路线耗尽才交付已验证的容差内停点。
          if (point_error<alternative_error) {
            alternative_error=point_error;alternative=current.id;alternative_pose=stop;
          }
        }
      }
      if (heading==directions) {
        // 实际起步方向可保持到任意相邻格；转向时接到它两侧的离散朝向。
        const int lower=int(std::floor(motion.start_yaw/increment));
        for (int bin : {lower,lower+1}) relax(current,a,layer,x,y,(bin+directions)%directions,true);
      } else {
        for(int turn:{-1,1}) relax(current,a,layer,x,y,(heading+turn+directions)%directions,true);
      }
      for(int dx=-1;dx<=1;++dx)for(int dy=-1;dy<=1;++dy) {
        if((dx==0&&dy==0)||x+dx<0||x+dx>=nx||y+dy<0||y+dy>=ny)continue;
        for(int next=0;next<layers;++next) {
          if(cost(next*ny+y+dy,x+dx)>20.)continue;
          relax(current,a,next,x+dx,y+dy,heading,false);
        }
      }
    }
    if (!reached && allow_partial && std::isfinite(alternative_error)) {
      reached=true;closest=alternative;end=alternative_pose;
    }
    if(!reached && (!allow_partial || !std::isfinite(best))) return false;
    std::vector<Pose> path;
    for(size_t id=closest;;id=nodes.at(id).parent) {
      path.push_back(nodes.at(id).pose);
      if(id==start_id)break;
    }
    std::reverse(path.begin(),path.end());
    if(reached&&end!=path.back())path.push_back(end);
    write_poses(path,result,reached);
    return true;
  }
  bool plan_region(const double* start,const double* goal,double margin,PctResult& result,
                   CancelFn cancel,const void* user,bool progressive=false,bool allow_partial=false,
                   const double* rejected=nullptr, StartAllowed accept_start=nullptr,
                   const void* start_context=nullptr,const PctMotion* motion=nullptr) {
    astar.Reset();
    const double q=cfg.resolution,sg=start[2]-cfg.body_to_ground,gg=goal[2]-cfg.body_to_ground;
    int minx=static_cast<int>(std::floor((std::min(start[0],goal[0])-margin)/q));
    int maxx=static_cast<int>(std::floor((std::max(start[0],goal[0])+margin)/q));
    int miny=static_cast<int>(std::floor((std::min(start[1],goal[1])-margin)/q));
    int maxy=static_cast<int>(std::floor((std::max(start[1],goal[1])+margin)/q));
    if(!boundary.empty()) {
      double bx0=INFINITY,by0=INFINITY,bx1=-INFINITY,by1=-INFINITY;
      for(auto p:boundary){bx0=std::min(bx0,p[0]);bx1=std::max(bx1,p[0]);by0=std::min(by0,p[1]);by1=std::max(by1,p[1]);}
      minx=std::max(minx,static_cast<int>(std::floor(bx0/q)));maxx=std::min(maxx,static_cast<int>(std::floor(bx1/q)));
      miny=std::max(miny,static_cast<int>(std::floor(by0/q)));maxy=std::min(maxy,static_cast<int>(std::floor(by1/q)));
    }
    // 请求矩形外的空哨兵不可能成为路径；保留实际地面与原端点，避免按远处单点向四周分配整块空地图。
    int known_minx=maxx,known_maxx=minx,known_miny=maxy,known_maxy=miny;
    double low=std::min(sg,gg),high=std::max(sg,gg);
    std::vector<const decltype(columns)::value_type*> window;
    for(const auto& entry:columns) {
      const auto key=entry.first;
      if(entry.second.surfaces.empty()||key.first<minx||key.first>maxx||key.second<miny||key.second>maxy)continue;
      window.push_back(&entry);
      for (const auto& layer : entry.second.surfaces) {
        low=std::min(low,layer.ground); high=std::max(high,layer.ground);
      }
      known_minx=std::min(known_minx,key.first);known_maxx=std::max(known_maxx,key.first);
      known_miny=std::min(known_miny,key.second);known_maxy=std::max(known_maxy,key.second);
    }
    if(window.empty())return false;
    known_minx=std::min({known_minx,static_cast<int>(std::floor(start[0]/q)),static_cast<int>(std::floor(goal[0]/q))});
    known_maxx=std::max({known_maxx,static_cast<int>(std::floor(start[0]/q)),static_cast<int>(std::floor(goal[0]/q))});
    known_miny=std::min({known_miny,static_cast<int>(std::floor(start[1]/q)),static_cast<int>(std::floor(goal[1]/q))});
    known_maxy=std::max({known_maxy,static_cast<int>(std::floor(start[1]/q)),static_cast<int>(std::floor(goal[1]/q))});
    minx=std::max(minx,known_minx);maxx=std::min(maxx,known_maxx);
    miny=std::max(miny,known_miny);maxy=std::min(maxy,known_maxy);
    const int nx=maxx-minx+1,ny=maxy-miny+1;
    int sx=static_cast<int>(std::floor(start[0]/q))-minx,sy=static_cast<int>(std::floor(start[1]/q))-miny;
    int gx=static_cast<int>(std::floor(goal[0]/q))-minx,gy=static_cast<int>(std::floor(goal[1]/q))-miny;
    if(nx<=0||ny<=0||sx<0||sx>=nx||sy<0||sy>=ny||gx<0||gx>=nx||gy<0||gy>=ny)return false;
    // 每层至少容纳一个可站立净空；真正的实测高度仍逐格保存，层号不是高度值。
    const double spacing=std::max({cfg.robot_height,q,std::max(cfg.max_step,cfg.max_step_down)*2+1e-6});
    low=sg+std::floor((low-sg)/spacing)*spacing;
    const int layers=std::max(1,static_cast<int>(std::ceil((high-low)/spacing))+1);
    // 原PCT没有有效地面高度的格子不参与地表连通；不再用起终点补造参考面。
    heights.resize(layers*ny,nx);heights.setConstant(-100.0);
    cost.resize(layers*ny,nx);cost.setConstant(100.0);
    elevation.resize(layers*ny,nx);elevation.setZero();
    measured.assign(static_cast<size_t>(layers)*nx*ny,0);
    auto key_index=[&](int l,int y,int x){return (static_cast<size_t>(l)*ny+y)*nx+x;};
    const double dx=goal[0]-start[0],dy=goal[1]-start[1];
    for(const auto* column:window){
      if(cancel&&cancel(user))return false;
      const auto& entry=*column;
      const int x=entry.first.first-minx,y=entry.first.second-miny;
      if(!inside(boundary,(entry.first.first+0.5)*q,(entry.first.second+0.5)*q))continue;
      const auto& surfaces = entry.second.surfaces;
      auto [slope, inserted] = steep_surfaces.try_emplace(entry.first);
      if (inserted) {
        slope->second.reserve(surfaces.size());
        const double max_grade_sq = std::pow(std::tan(cfg.max_slope),2)+1e-8;
        for (const auto& surface : surfaces) {
          slope->second.push_back(grade_sq(entry.first,surface.ground)>max_grade_sq);
        }
      }
      for(size_t index_in_column=0;index_in_column<surfaces.size();++index_in_column){
        const auto& s=surfaces[index_in_column];
        const int l=std::clamp(static_cast<int>(std::llround((s.ground-low)/spacing)),0,layers-1);
        const auto index=key_index(l,y,x);
        if(measured[index]) {
          // 一个净空层只选择最接近层参考高度的实测面；相距一个可站立空间的地面进入不同层。
          if(std::abs(heights(l*ny+y,x)-(low+l*spacing))<=std::abs(s.ground-(low+l*spacing)))continue;
        }
        measured[index]=1;heights(l*ny+y,x)=s.ground;
        // 完整平面梯度与行进方向无关，不能通过斜向走格绕过连续坡度上限。
        const bool steep=slope->second[index_in_column];
        cost(l*ny+y,x)=s.ceiling-s.ground+1e-8<cfg.robot_height||steep?100:0;
      }
    }
    // 地面边缘距离按格中心测量，额外一格补偿格内偏移；实体带按真实格方形计算。
    add_clearance_cost(cost,measured,layers,nx,ny,q,clearance_radius+std::max(.05,q)+q);
    // 原planner_node的snap_search_radius_cells=10；用三维距离绑定附近有效实测层。
    // 搜索半径只用于端点选择，不会在两个已知岛之间补地面。
    auto snap_endpoint=[&](int& x,int& y,double z,const double* requested, bool supported_start) {
      int layer=-1;
      const int cx=x,cy=y;double best=INFINITY;
      for(int yy=std::max(0,cy-10);yy<=std::min(ny-1,cy+10);++yy)
        for(int xx=std::max(0,cx-10);xx<=std::min(nx-1,cx+10);++xx)
          for(int l=0;l<layers;++l) {
            if(!measured[key_index(l,yy,xx)]||cost(l*ny+yy,xx)>20)continue;
            const double wx=(xx+minx+0.5)*q,wy=(yy+miny+0.5)*q;
            const double height=heights(l*ny+yy,xx);
            double score=std::hypot(std::hypot(wx-requested[0],wy-requested[1]),height-z);
            if (supported_start) {
              // 选脚印内可接入且朝向目标的已测地面，按两段总长计入格内偏移。
              const bool same=xx==cx && yy==cy;
              const double ax=same?start[0]:wx, ay=same?start[1]:wy;
              score=std::hypot(std::hypot(ax-start[0],ay-start[1]),height-sg)
                  +std::hypot(std::hypot(ax-goal[0],ay-goal[1]),height-gg);
              if(score>=best || !accept_start(start_context,ax,ay,height+cfg.body_to_ground))continue;
            }
            if(score<best){best=score;x=xx;y=yy;layer=l;}
          }
      return layer;
    };
    const int original_sx=sx,original_sy=sy,original_gx=gx,original_gy=gy;
    const int sl=snap_endpoint(sx,sy,sg,start,accept_start!=nullptr);
    int gl=snap_endpoint(gx,gy,gg,goal,false);
    if(sl<0 || (gl<0 && !progressive))return false;
    // 完整路线必须绑定原目标所在地面格，端点搜索半径不能把远处缺测目标当成已到达。
    if(progressive && (gl<0 || goal[0]<(gx+minx)*q || goal[0]>(gx+minx+1)*q ||
        goal[1]<(gy+miny)*q || goal[1]>(gy+miny+1)*q)) {
      gx=original_gx;gy=original_gy;gl=-1;
    }
    const bool start_within_cell=(sx==original_sx&&sy==original_sy)||(motion&&!accept_start&&
        start[0]>=(sx+minx)*q&&start[0]<=(sx+minx+1)*q&&start[1]>=(sy+miny)*q&&start[1]<=(sy+miny+1)*q);
    const double start_x=start_within_cell?start[0]:(sx+minx+0.5)*q;
    const double start_y=start_within_cell?start[1]:(sy+miny+0.5)*q;
    const bool goal_within_cell=(gx==original_gx&&gy==original_gy)||(motion&&gl>=0&&
        goal[0]>=(gx+minx)*q&&goal[0]<=(gx+minx+1)*q&&goal[1]>=(gy+miny)*q&&goal[1]<=(gy+miny+1)*q);
    const double goal_x=goal_within_cell?goal[0]:(gx+minx+0.5)*q;
    const double goal_y=goal_within_cell?goal[1]:(gy+miny+0.5)*q;

    if(!motion&&sx==gx&&sy==gy&&sl==gl) {
      const double yaw=std::atan2(dy,dx);
      if(collision(start_x,start_y,heights(sl*ny+sy,sx),yaw)||
         collision(goal_x,goal_y,heights(gl*ny+gy,gx),yaw))return false;
    }
    astar.Init(20,layers,q,1,cost,heights,elevation);
    astar.SetHeightLimit(std::max({cfg.max_step,cfg.max_step_down,std::tan(cfg.max_slope)*q*std::sqrt(2.0)})+1e-8);
    astar.SetCancellation([&]{return cancel&&cancel(user);});
    astar.SetApproachScore(progressive ? std::function<double(const Node*)>([&](const Node* node) -> double {
      const double x=(node->idx[2]+minx+0.5)*q,y=(node->idx[1]+miny+0.5)*q;
      // 非起点节点已通过入边的完整机体检查；起点也必须确实容纳机体。
      if(node->parent==nullptr && collision(start_x,start_y,node->height,std::atan2(dy,dx)))return INFINITY;
      return std::hypot(std::hypot(x-goal[0],y-goal[1]),node->height+cfg.body_to_ground-goal[2]);
    }) : std::function<double(const Node*)>());
    const auto allowed=[&](const Edge& edge) {
      const double ax=edge[0],ay=edge[1],bx=edge[3],by=edge[4];
      if(rejected) {
        const auto cell=[q](double coordinate){return std::floor(coordinate/q);};
        const auto matches=[&](double x,double y,double height,const double* endpoint){
          return cell(x)==cell(endpoint[0]) && cell(y)==cell(endpoint[1])
              && std::abs(height+cfg.body_to_ground-endpoint[2])<=cfg.point_resolution;
        };
        if(matches(ax,ay,edge[2],rejected) && matches(bx,by,edge[5],rejected+3))return false;
      }
      return true;
    };
    astar.SetTransition([&](const Node* a,const Node* b){
      const bool first=a->layer==sl&&a->idx[2]==sx&&a->idx[1]==sy;
      const bool last=b->layer==gl&&b->idx[2]==gx&&b->idx[1]==gy;
      const double ax=first?start_x:(a->idx[2]+minx+0.5)*q,ay=first?start_y:(a->idx[1]+miny+0.5)*q;
      const double bx=last?goal_x:(b->idx[2]+minx+0.5)*q,by=last?goal_y:(b->idx[1]+miny+0.5)*q;
      const Edge edge{ax,ay,a->height,bx,by,b->height};
      return allowed(edge)&&transition(edge);
    });
    astar.SetTraversalCost([&](const Node* a,const Node* b){
      const bool first=a->layer==sl&&a->idx[2]==sx&&a->idx[1]==sy;
      const bool last=b->layer==gl&&b->idx[2]==gx&&b->idx[1]==gy;
      return clearance_cost({first?start_x:(a->idx[2]+minx+.5)*q,
          first?start_y:(a->idx[1]+miny+.5)*q,a->height,
          last?goal_x:(b->idx[2]+minx+.5)*q,last?goal_y:(b->idx[1]+miny+.5)*q,b->height});
    });
    const bool found=astar.Search({sl,sx,sy},{gl,gx,gy});result.expanded+=astar.Expanded();
    if(shared){++shared->stats.exact_searches;shared->stats.exact_expanded+=astar.Expanded();}
    if(motion) {
      if(found&&orient_path(astar.GetPathPoints(),start_x,start_y,goal_x,goal_y,minx,miny,*motion,result))return true;
      if(astar.Cancelled())return false;
      return search_oriented(nx,ny,layers,minx,miny,sl,sx,sy,gl,gx,gy,start_x,start_y,goal_x,goal_y,
          gg,(!accept_start && start_x==start[0] && start_y==start[1])?sg:NAN,
          *motion,allowed,cancel,user,allow_partial,result);
    }
    if(!found && (!allow_partial || astar.Cancelled()))return false;
    const auto path=astar.GetPathPoints();
    if(path.empty())return false;
    result.kind=found?0:1;
    result.length=path.size();result.points=new double[3*path.size()];
    for(size_t i=0;i<path.size();++i){
      result.points[3*i]=(path[i].x+minx+0.5)*q;
      result.points[3*i+1]=(path[i].y+miny+0.5)*q;
      result.points[3*i+2]=path[i].height+cfg.body_to_ground;
    }
    // 已有端点格保留调用方XY；缺测端点使用原规则选择的实测格心。
    result.points[0]=start_x;result.points[1]=start_y;
    if(found){result.points[3*(path.size()-1)]=goal_x;result.points[3*(path.size()-1)+1]=goal_y;}
    return true;
  }
};
void error(char* buffer,size_t cap,const char* message){if(cap){std::strncpy(buffer,message,cap-1);buffer[cap-1]=0;}}
}
extern "C" void* pct_create(const PctConfig* config,const PctCell* cells,size_t ncells,
                             const PctBand* bands,size_t nbands,const double* points,size_t npoints,
                             char* err,size_t cap){
  try {
    auto p=std::make_unique<Planner>(*config);
    for(size_t i=0;i<ncells;++i)p->columns[{cells[i].x,cells[i].y}].surfaces.push_back(cells[i]);
    for(size_t i=0;i<nbands;++i)p->columns[{bands[i].x,bands[i].y}].occupied.push_back(bands[i]);
    if(npoints)p->add_points(points,npoints);
    p->build_collision_index();
    return p.release();
  }catch(const std::exception& e){error(err,cap,e.what());return nullptr;}
}
extern "C" void pct_replace_columns(void* planner,const int32_t* keys,size_t count,
    const PctCell* cells,size_t ncells,const PctBand* bands,size_t nbands) {
  auto& p=*static_cast<Planner*>(planner);
  for(size_t i=0;i<count;++i) {
    XY key{keys[2*i],keys[2*i+1]};auto& column=p.columns[key];
    column.surfaces.clear();column.occupied.clear();column.static_surfaces=0;column.static_bands=0;
    p.dirty_column(key);
  }
  for(size_t i=0;i<ncells;++i)p.columns[{cells[i].x,cells[i].y}].surfaces.push_back(cells[i]);
  for(size_t i=0;i<nbands;++i)p.columns[{bands[i].x,bands[i].y}].occupied.push_back(bands[i]);
  for(size_t i=0;i<count;++i) {
    XY key{keys[2*i],keys[2*i+1]};auto& column=p.columns.at(key);
    column.static_surfaces=column.surfaces.size();column.static_bands=column.occupied.size();
    if(column.surfaces.empty()&&column.occupied.empty())p.columns.erase(key);
  }
}
extern "C" void pct_replace_overlay(void* planner,const PctCell* cells,size_t ncells,
    const PctBand* bands,size_t nbands) {
  auto& p=*static_cast<Planner*>(planner);
  for(auto key:p.overlay_columns) {
    auto found=p.columns.find(key);
    if(found==p.columns.end())continue;
    auto& column=found->second;
    column.surfaces.resize(column.static_surfaces);column.occupied.resize(column.static_bands);
    if(column.surfaces.empty()&&column.occupied.empty())p.columns.erase(found);
    p.dirty_column(key);
  }
  p.overlay_columns.clear();
  for(size_t i=0;i<ncells;++i) {
    XY key{cells[i].x,cells[i].y};p.columns[key].surfaces.push_back(cells[i]);p.overlay_columns.insert(key);p.dirty_column(key);
  }
  for(size_t i=0;i<nbands;++i) {
    XY key{bands[i].x,bands[i].y};p.columns[key].occupied.push_back(bands[i]);p.overlay_columns.insert(key);p.dirty_column(key);
  }
  p.refresh_buckets();
}
extern "C" void pct_destroy(void* planner){delete static_cast<Planner*>(planner);}
extern "C" void pct_result_free(PctResult* result){delete[] result->points;result->points=nullptr;}
extern "C" int pct_plan(void* planner,const double* start,const double* goal,PctResult* result,
                         CancelFn cancel,const void* user,bool progressive,const double* rejected,char* err,size_t cap,
                         CollisionEvidence* evidence,StartAllowed accept_start=nullptr,
                         const void* start_context=nullptr,const PctMotion* motion=nullptr) {
  const CollisionEvidenceScope capture(evidence);
  const auto begin=std::chrono::steady_clock::now();
  try {
    auto& p=*static_cast<Planner*>(planner);
    double margin=std::max(p.cfg.search_margin,p.cfg.resolution*2),full=margin;
    // 先搜索请求附近，失败后按实际已知地图范围扩展；边界约束仍由同一内核检查。
    for(const auto& entry:p.columns){
      const double x=entry.first.first*p.cfg.resolution,y=entry.first.second*p.cfg.resolution;
      full=std::max({full,std::min(std::abs(x-start[0]),std::abs(x-goal[0]))+margin,
                         std::min(std::abs(y-start[1]),std::abs(y-goal[1]))+margin});
    }
    for(auto point:p.boundary) {
      full=std::max({full,std::min(std::abs(point[0]-start[0]),std::abs(point[0]-goal[0]))+margin,
                         std::min(std::abs(point[1]-start[1]),std::abs(point[1]-goal[1]))+margin});
    }
    for(;;){
      if(cancel&&cancel(user)){error(err,cap,"PCT规划已取消");return 2;}
      if(p.plan_region(start,goal,margin,*result,cancel,user,progressive,progressive && margin>=full,
                       rejected,accept_start,start_context,motion)){
        result->elapsed_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();return 0;
      }
      if(p.astar.Cancelled()||(cancel&&cancel(user))){error(err,cap,"PCT规划已取消");return 2;}
      if(margin>=full)break;
      margin=std::min(full,margin*2);
    }
    error(err,cap,"PCT未找到满足已知占据与机体尺寸的路径");return 1;
  }catch(const std::exception& e){error(err,cap,e.what());return 3;}
}
namespace {
// 从一个起点按需展开的单源搜索：只在展开到某格时由原生列计算该格的节点，不建全图矩阵，
// 展开量只取决于到达目标所需的范围。地面层按起点地面高度分组（层参考高度为起点地面加整数倍层距）；
// 节点代价（低净空、连续坡度、地面边缘软代价）、转移判定与入边代价的定义与目标窗口搜索相同。
struct SourceSearch {
  struct Layer { int k; double ground, ceiling; bool valid=false; double soft=-1; };
  struct Key {
    int x,y,k;
    bool operator==(const Key& other) const {return x==other.x&&y==other.y&&k==other.k;}
  };
  struct KeyHash {
    size_t operator()(const Key& key) const {
      return std::hash<uint64_t>{}((uint64_t(uint32_t(key.x))<<32)|uint32_t(key.y))^
          (std::hash<int>{}(key.k)*0x9e3779b97f4a7c15ull);
    }
  };
  // 已定值节点的加权代价、沿父链的几何长度、父节点，以及最后一条入边的起点（供目标端点计长度与朝向）。
  struct State {
    double g=INFINITY,length=0,ground=0;
    double from_x=0,from_y=0,from_ground=0,from_length=0;
    Key parent{};
    bool from_source=true,closed=false;
  };
  struct Entry { double g; uint64_t sequence; Key key; };
  struct Later {
    bool operator()(const Entry& a,const Entry& b) const {return a.g==b.g?a.sequence>b.sequence:a.g>b.g;}
  };
  struct Offset { int dx,dy; double distance; };

  using Columns=std::unordered_map<XY,std::vector<Layer>,XYHash>;
  Planner& p;
  double q,sg,spacing,influence,height_limit;
  std::vector<Offset> offsets;
  // 列节点与软代价只取决于层基准（起点地面高度）与冻结的原生地图，同一基准的单源搜索共用。
  Columns& columns;
  std::unordered_map<Key,State,KeyHash> states;
  std::priority_queue<Entry,std::vector<Entry>,Later> open;
  uint64_t sequence=0;
  Key start{};
  double start_x=0,start_y=0;
  std::unordered_map<Key,std::vector<size_t>,KeyHash> waiting;
  std::vector<std::array<double,2>> targets;
  // 各目标的绑定节点（没有绑定节点的目标不会定值）。
  std::vector<Key> bound;
  std::deque<std::pair<size_t,Key>> ready;
  size_t expanded=0;

  SourceSearch(Planner& planner,double source_ground,Columns& cache)
      :p(planner),q(planner.cfg.resolution),sg(source_ground),columns(cache) {
    spacing=std::max({p.cfg.robot_height,q,std::max(p.cfg.max_step,p.cfg.max_step_down)*2+1e-6});
    influence=p.clearance_radius+std::max(.05,q)+q;
    height_limit=std::max({p.cfg.max_step,p.cfg.max_step_down,std::tan(p.cfg.max_slope)*q*std::sqrt(2.0)})+1e-8;
    const int reach=static_cast<int>(std::ceil(influence/q));
    for(int dy=-reach;dy<=reach;++dy)for(int dx=-reach;dx<=reach;++dx) {
      const double distance=std::hypot(dx,dy);
      if((dx||dy) && distance*q<influence)offsets.push_back({dx,dy,distance});
    }
    std::stable_sort(offsets.begin(),offsets.end(),[](const Offset& a,const Offset& b){return a.distance<b.distance;});
  }
  // 一列的节点：每层取最接近层参考高度的实测面；边界外与缺测列没有节点。
  std::vector<Layer>& column(XY key) {
    auto found=columns.find(key);
    if(found!=columns.end())return found->second;
    std::vector<Layer> layers;
    auto source=p.columns.find(key);
    if(source!=p.columns.end() && inside(p.boundary,(key.first+0.5)*q,(key.second+0.5)*q)) {
      for(const auto& surface:source->second.surfaces) {
        const int k=static_cast<int>(std::llround((surface.ground-sg)/spacing));
        const double reference=sg+k*spacing;
        auto same=std::find_if(layers.begin(),layers.end(),[&](const Layer& layer){return layer.k==k;});
        if(same==layers.end())layers.push_back({k,surface.ground,surface.ceiling});
        else if(std::abs(same->ground-reference)>std::abs(surface.ground-reference)) {
          same->ground=surface.ground;same->ceiling=surface.ceiling;
        }
      }
      std::sort(layers.begin(),layers.end(),[](const Layer& a,const Layer& b){return a.k<b.k;});
      for(auto& layer:layers) {
        const bool steep=p.grade_sq(key,layer.ground)>std::pow(std::tan(p.cfg.max_slope),2)+1e-8;
        layer.valid=!(layer.ceiling-layer.ground+1e-8<p.cfg.robot_height||steep);
      }
    }
    return columns.emplace(key,std::move(layers)).first->second;
  }
  Layer* node(int x,int y,int k) {
    for(auto& layer:column({x,y}))if(layer.k==k)return &layer;
    return nullptr;
  }
  // 地面边缘软代价：到同层最近无效格（缺测、低净空或过陡）的格心距离，取值与全图距离变换相同。
  double soft(int x,int y,Layer& layer) {
    if(layer.soft>=0)return layer.soft;
    double distance=INFINITY;
    for(const auto& offset:offsets) {
      const Layer* other=node(x+offset.dx,y+offset.dy,layer.k);
      if(!other||!other->valid){distance=offset.distance;break;}
    }
    layer.soft=std::isfinite(distance)?20.0*std::clamp(1.0-distance*q/influence,0.0,1.0):0.0;
    return layer.soft;
  }
  double x_of(const Key& key) const {return key==start?start_x:(key.x+0.5)*q;}
  double y_of(const Key& key) const {return key==start?start_y:(key.y+0.5)*q;}
  // 端点绑定与完整查询的snap_endpoint相同：所在格±10格内按三维距离取最近的有效节点，
  // 等距保留先遍历到的（行、列、层号从小到大）。端点平面位置在所在格时保留，绑定到别的格时用格心。
  // 只读取这些列的节点，不展开搜索。
  bool snap(const double* requested,double ground,Key& key,std::array<double,2>& endpoint) {
    const XY origin{static_cast<int>(std::floor(requested[0]/q)),static_cast<int>(std::floor(requested[1]/q))};
    // 其它列的格心至少相隔下列一个轴向距离。严格更近时，所在列的结果就是原窗口的唯一最近列。
    const auto [ox,oy] = origin;
    const double other_lower_bound = std::min({
        std::abs((ox-0.5)*q-requested[0]), std::abs((ox+1.5)*q-requested[0]),
        std::abs((oy-0.5)*q-requested[1]), std::abs((oy+1.5)*q-requested[1])});
    const double planar = std::hypot((ox+0.5)*q-requested[0], (oy+0.5)*q-requested[1]);
    double local_best = other_lower_bound;
    for (const auto& layer : column(origin)) {
      if (!layer.valid) continue;
      const double score = std::hypot(planar, layer.ground-ground);
      if (score < local_best) {
        local_best = score;
        key = {ox,oy,layer.k};
      }
    }
    if (local_best < other_lower_bound) {
      endpoint = {requested[0],requested[1]};
      return true;
    }
    double best=INFINITY;bool found=false;
    for(int y=origin.second-10;y<=origin.second+10;++y)for(int x=origin.first-10;x<=origin.first+10;++x)
      for(const auto& layer:column({x,y})) {
        if(!layer.valid)continue;
        const double score=std::hypot(std::hypot((x+0.5)*q-requested[0],(y+0.5)*q-requested[1]),layer.ground-ground);
        if(score<best){best=score;key={x,y,layer.k};found=true;}
      }
    if(!found)return false;
    const bool same=key.x==origin.first&&key.y==origin.second;
    endpoint={same?requested[0]:(key.x+0.5)*q,same?requested[1]:(key.y+0.5)*q};
    return true;
  }
  // 起点与各目标按端点绑定规则绑定到节点；目标的绑定节点定值时该目标可达，没有绑定节点即不可达。
  bool begin(const double* requested,const double* goals,size_t count,unsigned char* reachable) {
    for(size_t i=0;i<count;++i)reachable[i]=0;
    std::array<double,2> origin{};
    if(!snap(requested,sg,start,origin))return false;
    start_x=origin[0];start_y=origin[1];
    auto& source=states[start];
    source.g=0;source.ground=node(start.x,start.y,start.k)->ground;
    open.push({0,sequence++,start});
    bound.assign(count,Key{});
    for(size_t i=0;i<count;++i) {
      const double* goal=goals+3*i;
      targets.push_back({goal[0],goal[1]});
      Key key{};
      if(!snap(goal,goal[2]-p.cfg.body_to_ground,key,targets.back()))continue;
      reachable[i]=1;
      bound[i]=key;
      waiting[key].push_back(i);
    }
    return true;
  }
  // 两个已定值目标的绑定节点在搜索树上的距离：两条父链长度之和减去两倍最近公共祖先的父链长度。
  // 任一目标尚未定值时返回假。
  bool tree_distance(size_t i,size_t j,double& out) const {
    const auto a=states.find(bound.at(i)),b=states.find(bound.at(j));
    if(a==states.end()||b==states.end()||!a->second.closed||!b->second.closed)return false;
    std::unordered_set<Key,KeyHash> ancestors;
    for(Key key=bound[i];;key=states.at(key).parent) {
      ancestors.insert(key);
      if(key==start)break;
    }
    Key key=bound[j];
    while(!ancestors.count(key))key=states.at(key).parent;
    out=a->second.length+b->second.length-2*states.at(key).length;
    return true;
  }
  void relax(const Key& from,const State& state) {
    // 与上游A*相同的八邻域顺序（行、列偏移），每格先查同层再按层号查其它层。
    static const int neighbors[8][2]={{-1,-1},{-1,0},{-1,1},{0,-1},{0,1},{1,-1},{1,0},{1,1}};
    const double ax=x_of(from),ay=y_of(from);
    for(const auto& offset:neighbors) {
      const int x=from.x+offset[1],y=from.y+offset[0];
      auto& layers=column({x,y});
      auto visit=[&](Layer& layer) {
        if(!layer.valid||std::abs(layer.ground-state.ground)>height_limit)return;
        const Key key{x,y,layer.k};
        const auto existing = states.find(key);
        const double dz=(layer.ground-state.ground)/q;
        const double base = state.g + std::sqrt(dz*dz+offset[0]*offset[0]+offset[1]*offset[1]);
        // 净空与边缘代价非负，单靠几何路程就不能改善的入边也无需再查碰撞。
        if (existing != states.end() && (existing->second.closed || base >= existing->second.g)) return;
        const double bx=(x+0.5)*q,by=(y+0.5)*q;
        if(!p.transition({ax,ay,state.ground,bx,by,layer.ground}))return;
        const double step=soft(x,y,layer)+p.clearance_cost({ax,ay,state.ground,bx,by,layer.ground});
        const double g=base+step;
        auto& next=states[key];
        if(g>=next.g)return;
        next.g=g;next.ground=layer.ground;
        next.length=state.length+std::hypot(std::hypot(bx-ax,by-ay),layer.ground-state.ground);
        next.from_x=ax;next.from_y=ay;next.from_ground=state.ground;next.from_length=state.length;
        next.parent=from;next.from_source=false;
        open.push({g,sequence++,key});
      };
      for(auto& layer:layers)if(layer.k==from.k)visit(layer);
      for(auto& layer:layers)if(layer.k!=from.k)visit(layer);
    }
  }
  // 展开到下一个已登记目标的绑定节点定值。返回0为得到一个目标；1为可达范围已展开完，
  // 或下一个出队代价超过limit（此时不出队，之后可用更大的limit继续）；2为取消。
  // 加权代价取绑定节点的代价；长度与末段朝向按最后一条入边起点到目标端点计（端点为格心时即绑定节点的
  // 父链长度）；绑定到起点节点的目标从起点直接计。
  int next(size_t& index,double& weighted,PctCost& out,double limit,CancelFn cancel,const void* user) {
    while(ready.empty()) {
      if(open.empty()||open.top().g>limit)return 1;
      if(cancel&&cancel(user))return 2;
      const Entry entry=open.top();open.pop();
      auto& state=states.at(entry.key);
      if(state.closed||entry.g!=state.g)continue;
      state.closed=true;++expanded;
      if(auto found=waiting.find(entry.key);found!=waiting.end()) {
        for(size_t i:found->second)ready.push_back({i,entry.key});
        waiting.erase(found);
      }
      relax(entry.key,state);
    }
    const auto [i,key]=ready.front();ready.pop_front();
    const auto& state=states.at(key);
    const auto& target=targets[i];
    const double ax=state.from_source?start_x:state.from_x,ay=state.from_source?start_y:state.from_y;
    const double ground=state.from_source?state.ground:state.from_ground;
    out=PctCost{};
    out.cost=(state.from_source?0.0:state.from_length)+std::hypot(std::hypot(target[0]-ax,target[1]-ay),state.ground-ground);
    out.yaw=std::atan2(target[1]-ay,target[0]-ax);
    out.endpoint[0]=target[0];out.endpoint[1]=target[1];out.endpoint[2]=state.ground+p.cfg.body_to_ground;
    index=i;weighted=state.g;
    return 0;
  }
};
struct MultiGoalSearch {
  Planner& planner;
  SharedTransitions transitions;
  std::unordered_map<uint64_t,SourceSearch::Columns> columns;
  std::unique_ptr<SourceSearch> source;
  explicit MultiGoalSearch(Planner& p):planner(p) {}
};
}
extern "C" void* pct_multi_goal_create(void* planner,char* err,size_t cap) {
  try{return new MultiGoalSearch(*static_cast<Planner*>(planner));}
  catch(const std::exception& e){error(err,cap,e.what());return nullptr;}
}
extern "C" void pct_multi_goal_destroy(void* search){delete static_cast<MultiGoalSearch*>(search);}
extern "C" PctSearchStats pct_multi_goal_stats(const void* search){
  return static_cast<const MultiGoalSearch*>(search)->transitions.stats;
}
extern "C" int pct_multi_goal_cost(void* search,const double* start,const double* goal,PctCost* cost,
                                    CancelFn cancel,const void* user,char* err,size_t cap,CollisionEvidence* evidence) {
  try {
  auto& s=*static_cast<MultiGoalSearch*>(search);
  // 缓存仅在本次同步查询绑定；普通导航与逐步逼近没有共享搜索状态。
  struct Restore {Planner& p;~Restore(){p.shared=nullptr;}} restore{s.planner};
  s.planner.shared=&s.transitions;
  PctResult route{};
  if(cancel&&cancel(user)){error(err,cap,"PCT规划已取消");return 2;}
  ++s.transitions.stats.exact_queries;
  const auto began=std::chrono::steady_clock::now();
  const int status=pct_plan(&s.planner,start,goal,&route,cancel,user,false,nullptr,err,cap,evidence);
  s.transitions.stats.exact_elapsed_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count();
  if(status==0) {
    cost->cost=0;cost->yaw=0;cost->elapsed_ms=route.elapsed_ms;cost->expanded=route.expanded;
    for(size_t i=1;i<route.length;++i) {
      const double* a=route.points+3*(i-1);const double* b=route.points+3*i;
      cost->cost+=std::hypot(std::hypot(b[0]-a[0],b[1]-a[1]),b[2]-a[2]);
      cost->yaw=std::atan2(b[1]-a[1],b[0]-a[0]);
    }
    std::copy(route.points+3*(route.length-1),route.points+3*route.length,cost->endpoint);
  }
  delete[] route.points;
  return status;
  }catch(const std::exception& e){error(err,cap,e.what());return 3;}
}
// 从起点开始一次按需展开的单源搜索并登记目标；reachable[i]为0表示该目标±10格内没有可绑定的有效节点。
extern "C" int pct_source_begin(void* search,const double* start,const double* goals,size_t count,
                                unsigned char* reachable,char* err,size_t cap) {
  try {
    auto& s=*static_cast<MultiGoalSearch*>(search);
    struct Restore {Planner& p;~Restore(){p.shared=nullptr;}} restore{s.planner};s.planner.shared=&s.transitions;
    const auto began=std::chrono::steady_clock::now();
    ++s.transitions.stats.source_searches;
    const double ground=start[2]-s.planner.cfg.body_to_ground;
    uint64_t base;std::memcpy(&base,&ground,sizeof base);
    s.source=std::make_unique<SourceSearch>(s.planner,ground,s.columns[base]);
    const bool ready=s.source->begin(start,goals,count,reachable);
    s.transitions.stats.source_elapsed_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count();
    if(!ready){s.source.reset();error(err,cap,"PCT没有可搜索的实测起点");return 1;}
    return 0;
  }catch(const std::exception& e){error(err,cap,e.what());return 3;}
}
// 原生平面格边长（米）。
extern "C" double pct_multi_goal_resolution(const void* search) {
  return static_cast<const MultiGoalSearch*>(search)->planner.cfg.resolution;
}
// 继续当前单源搜索到下一个已登记目标的绑定节点定值：0为得到目标，1为可达范围已展开完或超过出队代价上限，2为取消。
extern "C" int pct_source_next(void* search,size_t* index,double* weighted,PctCost* out,double limit,
                               CancelFn cancel,const void* user,char* err,size_t cap) {
  try {
    auto& s=*static_cast<MultiGoalSearch*>(search);
    if(!s.source)return 1;
    struct Restore {Planner& p;~Restore(){p.shared=nullptr;}} restore{s.planner};s.planner.shared=&s.transitions;
    const auto began=std::chrono::steady_clock::now();
    const size_t before=s.source->expanded;
    const int status=s.source->next(*index,*weighted,*out,limit,cancel,user);
    s.transitions.stats.source_expanded+=s.source->expanded-before;
    s.transitions.stats.source_elapsed_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count();
    if(status==2)error(err,cap,"PCT规划已取消");
    return status;
  }catch(const std::exception& e){error(err,cap,e.what());return 3;}
}
// 当前单源搜索里两个已定值目标的绑定节点在搜索树上的距离（米）：0为得到距离，1为没有单源搜索或目标未定值。
extern "C" int pct_source_tree_distance(const void* search,size_t i,size_t j,double* out,char* err,size_t cap) {
  try {
    const auto& s=*static_cast<const MultiGoalSearch*>(search);
    return s.source&&s.source->tree_distance(i,j,*out)?0:1;
  }catch(const std::exception& e){error(err,cap,e.what());return 3;}
}
// 平面点所在原生格的实测地面高度个数，并复制至多cap个；缺测列为零个，不补造地面。
extern "C" size_t pct_multi_goal_grounds(const void* search,double x,double y,double* out,size_t cap) {
  const auto& p=static_cast<const MultiGoalSearch*>(search)->planner;
  const double q=p.cfg.resolution;
  const auto column=p.columns.find({static_cast<int>(std::floor(x/q)),static_cast<int>(std::floor(y/q))});
  if(column==p.columns.end())return 0;
  const auto& surfaces=column->second.surfaces;
  for(size_t i=0;i<surfaces.size()&&i<cap;++i)out[i]=surfaces[i].ground;
  return surfaces.size();
}
extern "C" bool pct_single_source_cancellation_regression() {
  Astar a;Eigen::MatrixXd cost=Eigen::MatrixXd::Zero(10,10),height=cost,ele=cost;
  a.Init(20,1,0.1,1,cost,height,ele);
  size_t visited=0,callbacks=0;
  a.SetCancellation([&]{return ++callbacks==8;});
  a.Search({0,0,0},{-1,0,0},[&](const Node*){++visited;});
  if(!a.Cancelled() || visited!=7 || a.Expanded()!=7)return false;
  a.SetCancellation({});
  return a.Search({0,0,0},{0,9,9}) && !a.Cancelled();
}
// 直接复用同一上游对象验证失败残留清理，不通过重建对象掩盖错误。
extern "C" bool pct_retry_regression(){
  Astar a;Eigen::MatrixXd cost=Eigen::MatrixXd::Zero(3,5),height=cost,ele=cost;
  cost.col(2).setConstant(100);a.Init(35,1,0.1,1,cost,height,ele);
  if(a.Search({0,0,1},{0,4,1}))return false;
  return a.Search({0,0,1},{0,1,1})&&a.GetPathPoints().size()==2;
}
// 生产全局与局部适配读取同一份原始点分类，不各自构造不同的地面层。
extern "C" void pct_geometry_sizes(const void* planner,size_t* ncells,size_t* nbands){
  *ncells=0;*nbands=0;
  for(const auto& entry:static_cast<const Planner*>(planner)->columns){
    *ncells+=entry.second.surfaces.size();*nbands+=entry.second.occupied.size();
  }
}
extern "C" void pct_geometry_copy(const void* planner,PctCell* cells,PctBand* bands){
  const auto& columns=static_cast<const Planner*>(planner)->columns;
  std::vector<XY> keys;keys.reserve(columns.size());
  for(const auto& entry:columns)keys.push_back(entry.first);
  std::sort(keys.begin(),keys.end());
  for(auto key:keys){
    const auto& entry=*columns.find(key);
    for(auto s:entry.second.surfaces)*cells++=s;
    for(auto b:entry.second.occupied)*bands++=b;
  }
}
