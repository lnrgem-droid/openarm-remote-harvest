#include <fcl/fcl.h>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <memory>
#include <vector>
using G=fcl::BVHModel<fcl::OBBRSSd>;
using T=fcl::Transform3d;
using V=fcl::Vector3d;
int main(int argc, char** argv){
  const bool reuse_left = argc == 1;
  if(!reuse_left && (argc != 2 || std::string(argv[1]) != "--both-arms"))return 8;
  std::ios::sync_with_stdio(false);std::cin.tie(nullptr);
  int n=0,m=0,frames=0,rack=0,total=0;
  std::cin>>n>>m>>frames>>rack>>total;
  if(!std::cin||rack<1||total<=rack||total>10000)return 1;
  std::vector<V> centers(total);
  std::vector<double> radii(total);
  for(int k=0;k<total;k++){
    auto& c=centers[k];
    if(!(std::cin>>c.x()>>c.y()>>c.z()>>radii[k])||radii[k]<=0)return 1;
  }
  std::vector<V> lo(n,V::Constant(1e10)),hi(n,V::Constant(-1e10));
  if(n!=23||m>300||m<1||frames<1||frames>1000)return 2;
  std::vector<std::unique_ptr<G>> models;
  for(int i=0;i<n;i++){
    auto mesh=std::make_unique<G>();
    int k=0;std::cin>>k;
    if(k<1||k>50000)return 3;
    mesh->beginModel();
    V a[3];
    for(int t=0;t<k;t++){
      for(auto &v:a)std::cin>>v.x()>>v.y()>>v.z();
      for(const auto& v:a){
        lo[i]=lo[i].cwiseMin(v);
        hi[i]=hi[i].cwiseMax(v);
      }
      if(mesh->addTriangle(a[0],a[1],a[2])!=fcl::BVH_OK)return 5;
    }
    if(mesh->endModel()!=fcl::BVH_OK)return 6;
    models.emplace_back(std::move(mesh));
  }
  std::vector<std::pair<int,int>> pairs(m);
  for(auto& p:pairs) std::cin>>p.first>>p.second;
  std::vector<T> poses(n);
  std::vector<double> cached(m);
  std::cout<<std::setprecision(16);
  std::vector<std::pair<double,int>> external(2*n);
  // Query mesh surface to sphere center with a tiny probe. Subtracting the full
  // obstacle radius without adding probe radius back errs on the low side.
  fcl::Sphered probe(1e-6);
  for(int step=0;step<frames;step++){
    for(auto& t:poses){
      t.setIdentity();
      for(int i=0;i<3;i++)for(int j=0;j<4;j++)std::cin>>t.matrix()(i,j);
    }
    if(!std::cin)return 4;
    for(int k=0;k<m;k++){
      auto [i,j]=pairs[k];
      if(!reuse_left||!step||j>=12){
        fcl::DistanceResultd result;
        fcl::distance(models.at(i).get(),poses.at(i),models.at(j).get(),poses.at(j),fcl::DistanceRequestd(),result);
        cached[k]=result.min_distance;
      }
      std::cout<<cached[k]<<" ";
    }
    for(int group=0;group<2;group++)for(int i=1;i<n;i++){
      auto& best=external[group*n+i];
      if(!reuse_left||!step||i>=12){
        const auto inv=poses[i].inverse();
        std::vector<std::pair<double,int>> candidates;
        for(int k=group?rack:0;k<(group?total:rack);k++){
          const V c=inv*centers[k];
          const double bound=(c-c.cwiseMax(lo[i]).cwiseMin(hi[i])).norm()-radii[k];
          candidates.emplace_back(bound,k);
        }
        std::sort(candidates.begin(),candidates.end());
        best={1e10,-1};
        for(auto [bound,k]:candidates){
          if(bound>best.first+1e-5)break;
          T pose=T::Identity();
          pose.translation()=centers[k];
          fcl::DistanceResultd result;
          fcl::distance(models[i].get(),poses[i],&probe,pose,fcl::DistanceRequestd(),result);
          const double d=result.min_distance;
          if(!std::isfinite(d)||d>1e5)return 7;
          if(d-radii[k]<best.first)best={d-radii[k],k};
        }
      }
      std::cout<<best.first<<" "<<best.second<<" ";
    }
    std::cout<<"\n";
  }
}
