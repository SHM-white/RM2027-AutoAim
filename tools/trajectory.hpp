#ifndef TOOLS__TRAJECTORY_HPP
#define TOOLS__TRAJECTORY_HPP

namespace tools
{
struct Trajectory
{
  bool unsolvable;
  double fly_time;
  double pitch;  // 抬头为正

  // 不考虑空气阻力
  // v0 子弹初速度大小，单位：m/s
  // d 目标水平距离（相对 Pitch 轴心），单位：m
  // h 目标竖直高度（相对 Pitch 轴心），单位：m
  // muzzle_x 枪口相对 Pitch 轴心沿枪管向前的偏移，单位：m
  // muzzle_z 枪口相对 Pitch 轴心垂直枪管向上的偏移，单位：m
  Trajectory(
    const double v0, const double d, const double h,
    const double muzzle_x = 0.0, const double muzzle_z = 0.0);
};

}  // namespace tools

#endif  // TOOLS__TRAJECTORY_HPP