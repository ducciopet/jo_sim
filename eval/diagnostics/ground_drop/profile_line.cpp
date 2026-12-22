// along the line robot -> agent: grid height, and lowest / 10th-percentile return per cell
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include "sins/ground_grid.hpp"
int main(int c,char**v){ std::ifstream f(v[1],std::ios::binary); int id=atoi(v[2]); int every=atoi(v[3]); sins::GroundGrid::Params p; p.radius=25; sins::GroundGrid g(p); double h[17]; int n[2]; int seen=0;
 while(f.read((char*)h,sizeof h)){ f.read((char*)n,8); std::vector<float> a(3*n[0]); f.read((char*)a.data(),4*a.size()); std::vector<double> q(5*n[1]); f.read((char*)q.data(),8*q.size());
  std::vector<Eigen::Vector3d> P; Eigen::Matrix4d T; for(int i=0;i<16;i++)T(i/4,i%4)=h[1+i]; for(int i=0;i<n[0];i++)P.emplace_back(a[3*i],a[3*i+1],a[3*i+2]); g.update(P,T,h[0]);
  for(int i=0;i<n[1];i++) if((int)q[5*i]==id && seen++%every==0){ Eigen::Vector3d X(q[5*i+1],q[5*i+2],q[5*i+3]); Eigen::Vector2d r(T(0,3),T(1,3)), d=X.head<2>()-r; double L=d.norm(); d/=L; Eigen::Vector2d s(-d.y(),d.x());
   printf("t %.1f range %.1f, heights relative to the agent's feet\n dist  grid  lowest  p20  n\n",h[0],L);
   for(double u=0.5;u<L+1.5;u+=0.75){ std::vector<double> z; for(auto&w:P){ Eigen::Vector2d e=w.head<2>()-r; if(std::abs(e.dot(d)-u)<.375&&std::abs(e.dot(s))<.4) z.push_back(w.z()-X.z()); } std::sort(z.begin(),z.end()); Eigen::Vector2d o=r+u*d; double gz=-g.heightAbove(Eigen::Vector3d(o.x(),o.y(),0))-X.z();
     if(z.empty()) printf("%5.1f %6.2f    -\n",u,gz); else printf("%5.1f %6.2f %6.2f %6.2f %4zu\n",u,gz,z[0],z[z.size()/5],z.size()); } } } }
