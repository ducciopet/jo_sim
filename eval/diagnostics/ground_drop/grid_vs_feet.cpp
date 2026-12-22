#include <cstdlib>
#include <cstdio>
#include <fstream>
#include "sins/ground_grid.hpp"
int main(int c,char**v){ std::ifstream f(v[1],std::ios::binary); sins::GroundGrid::Params p; p.radius=25; p.cell=.25;p.tol=.15;p.max_grad_deg=40;p.memory_s=30; p.drop_min_cells=atoi(v[2]); p.drop_min_points=atoi(v[3]); long kept=0,low=0; sins::GroundGrid g(p); double h[17]; int n[2]; double ms=0; int k=0;
 while(f.read((char*)h,sizeof h)){ f.read((char*)n,8); std::vector<float> a(3*n[0]); f.read((char*)a.data(),4*a.size()); std::vector<double> q(5*n[1]); f.read((char*)q.data(),8*q.size());
  std::vector<Eigen::Vector3d> P; P.reserve(n[0]); Eigen::Matrix4d T; for(int i=0;i<16;i++)T(i/4,i%4)=h[1+i]; for(int i=0;i<n[0];i++){Eigen::Vector3d u(a[3*i],a[3*i+1],a[3*i+2]); P.push_back(u);} 
  auto t0=std::chrono::steady_clock::now(); g.update(P,T,h[0]); ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count(); k++;
  for(auto&w:P){ double u=g.heightAbove(w); if(u>.15&&u<3){kept++; low+=u<.4;} }
  for(int i=0;i<n[1];i++) printf("%.3f,%d,%.3f,%d\n",h[0],(int)q[5*i],-g.heightAbove(Eigen::Vector3d(q[5*i+1],q[5*i+2],q[5*i+3])),(int)q[5*i+4]); }
 fprintf(stderr,"%s cells>=%s pts>=%s: update %.1f ms/scan, points kept/scan %ld (0.15-0.4 m above ground: %ld), drops/scan %.1f\n",v[1],v[2],v[3],ms/k,kept/k,low/k,double(g.drops_)/k); }
