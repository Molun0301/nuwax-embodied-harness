#pragma once
#include <scan_native.h>
#include <body_collision_cell.h>
#include "../../../../nuwax-core/native/surface_collision.h"
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <set>
#include <memory>
#include <vector>

// 当前完整表面的已知实体，独立于注册雷达概率图；不生成射线、自由格或来源时效。
class SurfaceObstacleLayer {
  struct Band { double low, high; bool measured=false; };
  ScanConfig config_;
  using Columns = std::unordered_map<std::uint64_t,std::vector<Band>>;
  struct Obstacles { Columns columns; };
  std::shared_ptr<const Obstacles> obstacles_;
  std::vector<double> ground_;
  Columns ground_columns_;
  static std::uint64_t key(int x,int y) {
    return (std::uint64_t(std::uint32_t(x))<<32)|std::uint32_t(y);
  }
 public:
  SurfaceObstacleLayer(const ScanConfig& config,const double* obstacles,size_t count,
      const double* ground,size_t ground_count,const double* bands=nullptr,size_t band_count=0):config_(config) {
    auto obstacles_data=std::make_shared<Obstacles>();
    const double r=config.resolution;
    for(size_t i=0;i<count;++i) {
      const auto* p=obstacles+3*i;
      obstacles_data->columns[key(int(std::floor(p[0]/r)),int(std::floor(p[1]/r)))].push_back({p[2]-r/2.,p[2]+r/2.});
    }
    for (size_t i=0; i<band_count; ++i) {
      const double* b=bands+4*i;
      obstacles_data->columns[key(int(std::floor(b[0]/r)),int(std::floor(b[1]/r)))].push_back({b[2],b[3],true});
    }
    obstacles_=std::move(obstacles_data);
    setGround(ground,ground_count);
  }
  // 位姿相关的地面视图只重建地面列，实体点与索引继续共享。
  SurfaceObstacleLayer(const SurfaceObstacleLayer& source,const double* ground,size_t count)
      :config_(source.config_),obstacles_(source.obstacles_) {setGround(ground,count);}
 private:
  void setGround(const double* ground,size_t count) {
    if(count)ground_.assign(ground,ground+3*count);
    for(size_t i=0;i<count;++i) {
      const auto* p=ground+3*i;
      ground_columns_[key(int(std::floor(p[0]/config_.resolution)),int(std::floor(p[1]/config_.resolution)))].push_back({p[2],p[2]});
    }
  }
 public:
  bool intersects(const Eigen::Vector3d& reference,double yaw,double padding=0.)const {
    return contacts(reference,yaw,padding,nullptr,nullptr);
  }
  const std::vector<double>& groundPoints() const { return ground_; }
  // 硬接触和净空场的列分类共用高度带及开闭边界。
  std::pair<double,double> heightBand(double reference_z) const {
    return {reference_z+std::max(config_.max_step_up,config_.resolution)-config_.body_to_ground,
            reference_z+config_.body_z_max};
  }
  bool overlaps(const Band& band,double low,double high,double reference_z) const {
    if (band.measured) {
      const double bottom=reference_z+surface_collision::lowerOffset(config_.max_step_up,
          config_.body_to_ground,config_.body_z_min);
      return surface_collision::overlaps(band.low,band.high,bottom,high);
    }
    return (band.low==band.high ? band.low>=low : band.high>low) && band.low<high;
  }
  bool columnContact(int x,int y,double reference_z) const {
    const auto [low,high]=heightBand(reference_z);
    for(const auto* columns:{&obstacles_->columns,&ground_columns_}) {
      const auto found=columns->find(key(x,y));
      if(found==columns->end())continue;
      for(const auto& band:found->second)
        if(overlaps(band,low,high,reference_z))return true;
    }
    return false;
  }
  bool contacts(const Eigen::Vector3d& reference,double yaw,double padding,
      std::vector<BodyCollisionCell>* output,const std::set<BodyCollisionCell>* initial,bool planar=false)const {
    if(obstacles_->columns.empty()&&ground_columns_.empty())return false;
    bool hit=false;
    const auto& cfg=config_;const double r=cfg.resolution;
    const surface_collision::Rectangle body(reference.x(),reference.y(),yaw,cfg.body_center_x,cfg.body_center_y,
        cfg.body_length/2.+padding,cfg.body_width/2.+padding);
    // 与原作者适配器使用相同的机体碰撞带，保持其地面/台阶语义。
    const auto [low,high]=heightBand(reference.z());
    for(int ix=int(std::floor((body.x-body.ex)/r))-1;ix<=int(std::floor((body.x+body.ex)/r));++ix)
      for(int iy=int(std::floor((body.y-body.ey)/r))-1;iy<=int(std::floor((body.y+body.ey)/r));++iy) {
        if(!body.covers(ix,iy,r,0.))continue;
        const bool measured_overlap=body.covers(ix,iy,r);
        bool column_hit=false;
        for(const auto* columns:{&obstacles_->columns,&ground_columns_}) {
          const auto found=columns->find(key(ix,iy));if(found==columns->end())continue;
          for(const auto& band:found->second) {
          if((band.measured&&!measured_overlap)||!overlaps(band,low,high,reference.z()))continue;
          const BodyCollisionCell cell{ix,iy,0,true,band.low,band.high};
          if(initial&&initial->count(cell))continue;
          recordCollision((ix+.5)*r,(iy+.5)*r,band.low,band.high,SurfaceContact);
          if(!output)return true;
          output->push_back(cell);hit=true;
          // 软净距只依赖平面列；恢复证明仍保留每一个真实高度带。
          if(planar){column_hit=true;break;}
          }
          if(column_hit)break;
        }
      }
    return hit;
  }
};
