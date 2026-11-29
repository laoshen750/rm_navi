#ifndef NAV2_JPS_PLANNER_GRAPH_SEARCH_H
#define NAV2_JPS_PLANNER_GRAPH_SEARCH_H

#include <boost/heap/d_ary_heap.hpp>
#include <cstdio>
#include <limits>
#include <memory>
#include <vector>

namespace JPS {
struct State;
using StatePtr = std::shared_ptr<State>;
struct StateCompare {
  bool operator()(const StatePtr& a, const StatePtr& b) const;
};
using StateHeap = boost::heap::d_ary_heap<StatePtr, boost::heap::arity<2>,
    boost::heap::mutable_<true>, boost::heap::compare<StateCompare>>;
struct State {
  State(int id_in, int x_in, int y_in, int dx_in, int dy_in)
      : State(id_in, x_in, y_in, 0, dx_in, dy_in, 0) {}
  State(int id_in, int x_in, int y_in, int z_in, int dx_in, int dy_in, int dz_in)
      : id(id_in), x(x_in), y(y_in), z(z_in), dx(dx_in), dy(dy_in), dz(dz_in) {}
  int id, x, y, z, dx, dy, dz;
  int parentId = -1;
  double g = std::numeric_limits<double>::infinity();
  double h = 0;
  bool opened = false, closed = false;
  StateHeap::handle_type heapkey;
};
inline bool StateCompare::operator()(const StatePtr& a, const StatePtr& b) const {
  const double af = a->g + a->h, bf = b->g + b->h;
  return af == bf ? a->g < b->g : af > bf;
}
struct JPS2DNeib {
  static constexpr int nsz[3][2] = {{8, 0}, {1, 2}, {3, 2}};
  int ns[9][2][8] = {}, f1[9][2][2] = {}, f2[9][2][2] = {};
  JPS2DNeib();
  void print();
  void Neib(int dx, int dy, int norm1, int dev, int& tx, int& ty);
  void FNeib(int dx, int dy, int norm1, int dev, int& fx, int& fy, int& nx, int& ny);
};
struct JPS3DNeib {
  static constexpr int nsz[4][2] = {{26, 0}, {1, 8}, {3, 12}, {7, 12}};
  int ns[27][3][26] = {}, f1[27][3][12] = {}, f2[27][3][12] = {};
  JPS3DNeib();
  void Neib(int dx, int dy, int dz, int norm1, int dev, int& tx, int& ty, int& tz);
  void FNeib(int dx, int dy, int dz, int norm1, int dev,
             int& fx, int& fy, int& fz, int& nx, int& ny, int& nz);
};
class GraphSearch {
public:
  GraphSearch(const char* map, int x, int y, double eps = 1, bool verbose = false);
  GraphSearch(const char* map, int x, int y, int z, double eps = 1, bool verbose = false);
  bool plan(int sx, int sy, int gx, int gy, bool use_jps = true, int max_expand = -1);
  bool plan(int sx, int sy, int sz, int gx, int gy, int gz,
            bool use_jps = true, int max_expand = -1);
  std::vector<StatePtr> getPath() const;
  std::vector<StatePtr> getOpenSet() const;
  std::vector<StatePtr> getCloseSet() const;
  std::vector<StatePtr> getAllSet() const;
private:
  int coordToId(int x, int y) const;
  int coordToId(int x, int y, int z) const;
  bool isFree(int x, int y) const;
  bool isFree(int x, int y, int z) const;
  bool isOccupied(int x, int y) const;
  bool isOccupied(int x, int y, int z) const;
  double getHeur(int x, int y) const;
  double getHeur(int x, int y, int z) const;
  bool plan(StatePtr& node, int max_expand, int start_id, int goal_id);
  std::vector<StatePtr> recoverPath(StatePtr node, int start_id);
  void getSucc(const StatePtr& node, std::vector<int>& ids, std::vector<double>& costs);
  void getJpsSucc(const StatePtr& node, std::vector<int>& ids, std::vector<double>& costs);
  bool jump(int x, int y, int dx, int dy, int& nx, int& ny);
  bool jump(int x, int y, int z, int dx, int dy, int dz, int& nx, int& ny, int& nz);
  bool hasForced(int x, int y, int dx, int dy);
  bool hasForced(int x, int y, int z, int dx, int dy, int dz);
  const char* cMap_;
  int xDim_, yDim_, zDim_ = 1;
  double eps_;
  bool verbose_, use_2d_ = true, use_jps_ = true;
  int xGoal_ = 0, yGoal_ = 0, zGoal_ = 0;
  static constexpr char val_free_ = 0;
  StateHeap pq_;
  std::vector<StatePtr> hm_, path_;
  std::vector<bool> seen_;
  std::vector<std::vector<int>> ns_;
  std::shared_ptr<JPS2DNeib> jn2d_;
  std::shared_ptr<JPS3DNeib> jn3d_;
};
}  // namespace JPS
#endif
