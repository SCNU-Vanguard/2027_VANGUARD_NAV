#pragma once
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace pb_nav2_costmap_2d
{
// CAD annotations in map coordinates. Missing cells never grant clearance.
struct TraversabilityCell
{
  int cost{-1};
  double ground{0}, ceiling_min{0}, ceiling_max{0};
};
class TraversabilityGrid
{
public:
  void load(const std::string & path)
  {
    if (path.empty()) {return;}
    std::ifstream input(path);
    int width, height;
    if (!(input >> resolution_ >> width >> height) || resolution_ <= 0 ||
      width <= 0 || height <= 0 || static_cast<long long>(width) * height > 1000000)
    {throw std::invalid_argument("Invalid traversability grid: " + path);}
    width_ = width; height_ = height;
    cells_.assign(width_ * height_, TraversabilityCell{});
    int x, y, cost;
    double ground, low, high;
    while (input >> x >> y >> cost >> ground >> low >> high) {
      if (x < 0 || y < 0 || x >= width_ || y >= height_ || cost < 0 || cost > 254 ||
        !std::isfinite(ground) || !std::isfinite(low) || !std::isfinite(high))
      {throw std::invalid_argument("Invalid traversability annotation");}
      cells_[y * width_ + x] = {cost, ground, low, high};
    }
    if (!input.eof()) {throw std::invalid_argument("Truncated traversability annotation");}
  }
  const TraversabilityCell * at(double x, double y) const
  {
    if (cells_.empty() || !std::isfinite(x) || !std::isfinite(y)) {return nullptr;}
    const int ix = static_cast<int>(std::floor(x / resolution_));
    const int iy = static_cast<int>(std::floor(y / resolution_));
    if (ix < 0 || iy < 0 || ix >= width_ || iy >= height_) {return nullptr;}
    const auto & cell = cells_[iy * width_ + ix];
    return cell.cost >= 0 ? &cell : nullptr;
  }
  bool empty() const {return cells_.empty();}
  bool knownSurface(double x, double y, double z) const
  {
    const auto * cell = at(x, y);
    if (!cell || cell->cost >= 253) {return false;}
    return std::abs(z - cell->ground) <= .035 ||
           (cell->ceiling_min <= cell->ceiling_max &&
           z >= cell->ceiling_min - .02 && z <= cell->ceiling_max + .02);
  }
private:
  double resolution_{0};
  int width_{0}, height_{0};
  std::vector<TraversabilityCell> cells_;
};
}  // namespace pb_nav2_costmap_2d
