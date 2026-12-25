p='/tmp/claude-1000/s/993982150894/scratchpad/up/'
g=open(p+'inc/sins/ground_grid.hpp').read()
def r(s,a,b,n=1):
    assert s.count(a)==n,(a,s.count(a)); return s.replace(a,b)
g=r(g,'    size_t lastMem() const','''    // test only
    static uint64_t fnv(const void* d, size_t n, uint64_t h = 1469598103934665603ULL) { const unsigned char* c = static_cast<const unsigned char*>(d); for (size_t i = 0; i < n; ++i) { h ^= c[i]; h *= 1099511628211ULL; } return h; }
    std::string dbg(double t) const { std::lock_guard<std::mutex> lk(m_); char b[256]; std::string s;
        for (const auto& kv : cams_) { snprintf(b, sizeof b, "%s:%.4f:%zu:%08x ", kv.first.c_str(), kv.second.first - t, kv.second.second.size(), (unsigned)fnv(kv.second.second.data(), kv.second.second.size() * 24)); s += b; }
        snprintf(b, sizeof b, "grid=%08x mem=%zu", (unsigned)fnv(h_.data(), h_.size() * 8), mem_.size()); return s + b; }
    size_t lastMem() const''')
g=r(g,'#include <array>','#include <array>\n#include <cstdio>')
open(p+'inc/sins/ground_grid.hpp','w').write(g)
s=open(p+'src/pp.cpp').read()
s=r(s,'class PreprocessingNode','''static FILE* TL() { static FILE* f = fopen(getenv("TLOG") ? getenv("TLOG") : "/dev/null", "w"); return f; }
static bool TX(const char* k) { static const std::string e = getenv("TX") ? getenv("TX") : ""; return e.find(k) != std::string::npos; }
static unsigned HH(const void* d, size_t n) { return (unsigned)sins::GroundGrid::fnv(d, n); }
class PreprocessingNode''')
s=r(s,'''            ground_grid_->setCameraPoints(cam.name, std::move(gpts), rclcpp::Time(stamp).seconds());''',
'''            fprintf(TL(), "C %.6f in=%zu:%08x vox=%zu T=%08x last=%.4f\\n", stampSec(stamp), cloud.points.size(), HH(cloud.points.data(), cloud.points.size() * 16), depth_downsampled->size(), HH(T_global_depth.data(), 128), pose_hist_.empty() ? 0.0 : pose_hist_.back().first - stampSec(stamp));
            if (!TX("nogrid")) ground_grid_->setCameraPoints(cam.name, std::move(gpts), rclcpp::Time(stamp).seconds());''')
s=r(s,'''        if (!new_floors.empty()) {''','''        if (TX("nofloor")) new_floors.clear();
        dbg_nw_++; 
        if (!new_floors.empty()) {''')
s=r(s,'        pub_lidar_processed_->publish(out);','''        pub_lidar_processed_->publish(out);
        { std::vector<double> w, f; for (const auto& q : wall_planes_global_) { for (int i = 0; i < 3; ++i) { w.push_back(q.center(i)); w.push_back(q.half_size(i)); } }
          for (const auto& q : floor_planes_global_) { for (int i = 0; i < 3; ++i) f.push_back(q.normal(i)); f.push_back(q.d); }
          fprintf(TL(), "S %.6f walls=%zu:%08x floor=%08x %s above=%zu:%08x out=%zu:%08x\\n", stampSec(lidar_msg->header.stamp), wall_planes_global_.size(), HH(w.data(), w.size() * 8), HH(f.data(), f.size() * 8), ground_grid_ ? ground_grid_->dbg(stampSec(lidar_msg->header.stamp)).c_str() : "", global_cloud.size(), HH(global_cloud.points.data(), global_cloud.size() * 16), final_cloud.size(), HH(final_cloud.points.data(), final_cloud.size() * 16)); fflush(TL()); }''')
s=r(s,'    std::vector<WallModel> wall_planes_global_;','    std::vector<WallModel> wall_planes_global_; long dbg_nw_{0};')
open(p+'src/pp.cpp','w').write(s)
s=open(p+'src/pp.cpp').read()
s=r(s,'        cam.native_ring.push_back(msg);','        { static int na = 0; static const int nd = getenv("DROP") ? atoi(getenv("DROP")) : 0; if (na++ < nd) return; }\n        cam.native_ring.push_back(msg);')
open(p+'src/pp.cpp','w').write(s)
