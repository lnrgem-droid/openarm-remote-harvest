// Offline only. Pinned v10 meshes in mm, J6/J7 angles in radians.
#include <fcl/fcl.h>
#include <iostream>
#include <fstream>
#include <iomanip>
using Mesh=fcl::BVHModel<fcl::OBBRSSd>;
using Vec=Eigen::Vector3d;
void load(Mesh &mesh, const char *path, double z) {
    std::ifstream file(path,std::ios::binary);
    file.seekg(80);
    uint32_t count=0;
    file.read(reinterpret_cast<char*>(&count),4);
    if(!file || !count || count>100000) throw std::runtime_error("invalid mesh");
    mesh.beginModel();
    for(unsigned i=0;i<count;i++){
        float row[12];
        file.read(reinterpret_cast<char*>(row),48);
        file.ignore(2);
        if(!file) throw std::runtime_error("incomplete mesh");
        auto vertex=[&](int n) {return Vec(row[n],row[n+1],row[n+2]-z);};
        mesh.addTriangle(vertex(3),vertex(6),vertex(9));
    }
    mesh.endModel();
}
int main(int argc,char **argv) {
    if (argc != 3) return 2;
    Mesh a,b;
    load(a,argv[1],438);
    load(b,argv[2],558.5);
    double q6,q7;
    while(std::cin>>q6>>q7){
        fcl::Transform3d joint=fcl::Transform3d::Identity();
        joint.translate(Vec(37.5,0,120.5));
        joint.rotate(Eigen::AngleAxisd(q6,Vec::UnitX()));
        joint.translate(Vec(-37.5,0,0));
        joint.rotate(Eigen::AngleAxisd(q7,Vec::UnitY()));
        fcl::DistanceResultd result;
        fcl::distance(&a,fcl::Transform3d::Identity(),&b,joint,fcl::DistanceRequestd(),result);
        std::cout<<std::setprecision(13)<<result.min_distance<<"\n";
    }
}
