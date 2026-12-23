// 切割力模型：参考数值（与 scr_arm_controller/test/test_cutting_force.py 相同）、
// 力的方向与不均匀性过程的统计性质.
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "scr_description/cutting_force_model.hpp"

using scr_description::BladeParams;
using scr_description::ContactClearance;
using scr_description::Inhomogeneity;
using scr_description::SlotContact;
using scr_description::ToolForces;
using scr_description::Vec3;
using scr_description::feedState;
using scr_description::toolForces;
using scr_description::toolWrench;

namespace
{
void expectForces(
  const ToolForces & f, double ft, double fn, double feed, double wall, double couple,
  double power)
{
  EXPECT_NEAR(f.tangential, ft, 1e-5);
  EXPECT_NEAR(f.normal, fn, 1e-5);
  EXPECT_NEAR(f.feed, feed, 1e-5);
  EXPECT_NEAR(f.wall, wall, 1e-5);
  EXPECT_NEAR(f.couple, couple, 1e-5);
  EXPECT_NEAR(f.power, power, 1e-3);
}
}  // namespace

TEST(CuttingForceModel, MatchesReferenceValues)
{
  const BladeParams b;
  EXPECT_NEAR(b.cuttingSpeed(), 73.042029, 1e-5);
  // 参考工况：切削功率 = u_0·b·a·v_f = 0.4e9 × 0.005 × 0.035 × 0.005 = 350 W
  expectForces(
    toolForces(b, 0.035, 0.005), 4.791762, 19.167047, -14.84215, 13.040216, 0.359382, 350.0);
  expectForces(
    toolForces(b, 0.035, 0.002, 0.0, 1.3), 3.133167, 12.532668, -9.704768, 8.526546,
    0.234988, 228.852884);
  expectForces(
    toolForces(b, 0.020, 0.010, 0.001), 7.214409, 28.857634, -15.029967, 24.894929,
    0.541081, 526.955042);
  // 只下刀：合力沿墙面法向，切向力沿刀片平面
  expectForces(
    toolForces(b, 0.010, 0.0, 0.002), 4.261472, 17.04589, -4.261472, 17.04589, 0.31961,
    311.266595);
  BladeParams down;
  down.up_cut = false;
  expectForces(
    toolForces(down, 0.035, 0.005), 4.791762, 19.167047, -6.959443, 18.490615, -0.359382,
    350.0);
}

TEST(CuttingForceModel, NoEngagementNoForce)
{
  const BladeParams b;
  EXPECT_EQ(toolForces(b, 0.0, 0.005).normal, 0.0);
  EXPECT_EQ(toolForces(b, 0.035, 0.0).normal, 0.0);
  EXPECT_EQ(toolForces(b, 0.035, 0.0, -0.01).normal, 0.0);   // 退刀不产生切削力
}

TEST(CuttingForceModel, ForceGrowsSublinearlyWithFeed)
{
  const BladeParams b;
  const double f1 = toolForces(b, 0.035, 0.004).tangential;
  const double f2 = toolForces(b, 0.035, 0.008).tangential;
  EXPECT_NEAR(f2 / f1, std::pow(2.0, 1.0 - b.size_exponent), 1e-9);
}

TEST(CuttingForceModel, WrenchDirections)
{
  const BladeParams b;
  const ToolForces t = toolForces(b, 0.035, 0.005);
  // 横槽、沿墙向右进给：base_link 系 f = −y，n = −x
  const auto h = toolWrench(t, Vec3{0.0, -1.0, 0.0}, Vec3{-1.0, 0.0, 0.0});
  EXPECT_LT(h.force[0], 0.0);              // 把机器人推离墙面
  EXPECT_GT(h.force[1], 0.0);              // 反力与进给方向相反（向左）
  EXPECT_NEAR(h.torque[2], t.couple, 1e-12);   // 力偶绕竖直轴
  // 竖槽、向上进给：反力向下，力偶绕 y
  const auto v = toolWrench(t, Vec3{0.0, 0.0, 1.0}, Vec3{-1.0, 0.0, 0.0});
  EXPECT_LT(v.force[2], 0.0);
  EXPECT_NEAR(v.force[1], 0.0, 1e-12);
  EXPECT_NEAR(v.torque[1], t.couple, 1e-12);
}

TEST(CuttingForceModel, BladeKeepsItsRotationWhenTheFeedReverses)
{
  BladeParams b;
  const Vec3 n{-1.0, 0.0, 0.0};
  const double depth = 0.030, plunge = 0.0025;
  // 实际进给 feed（带符号）时 base_link 系中的受力；planned = 0 为方向未知
  const auto wrench = [&](double feed, double planned) {
      const bool feeding = std::abs(feed) >= 0.0005;
      const auto state = feedState(b.up_cut, feed, feeding, planned, 1.0);
      BladeParams blade = b;
      blade.up_cut = state.up_cut;
      return toolWrench(
        toolForces(blade, depth, feeding ? std::abs(feed) : 0.0, plunge),
        Vec3{0.0, state.sign, 0.0}, n);
    };
  for (const double planned : {1.0, -1.0}) {
    // 按计划方向进给、停顿与反向进给：力偶方向相同，都由刀片的转向决定
    const auto with = wrench(planned * 0.002, planned);
    const auto rest = wrench(0.0, planned);
    const auto against = wrench(-planned * 0.002, planned);
    EXPECT_GT(rest.torque[2] * -planned, 0.0);
    EXPECT_GT(with.torque[2] * rest.torque[2], 0.0);
    EXPECT_GT(against.torque[2] * rest.torque[2], 0.0);
    // 下刀中的微小摆动不改变切向力的方向：受力连续
    const auto small = wrench(-planned * 0.0006, planned);
    EXPECT_GT(small.force[1] * rest.force[1], 0.0);
  }
  // 方向未知时整体随瞬时进给变号：同样的微小摆动使切向力反向
  const auto ahead = wrench(0.0006, 0.0), back = wrench(-0.0006, 0.0);
  EXPECT_NEAR(ahead.force[1], -back.force[1], 1e-12);
  EXPECT_NEAR(ahead.torque[2], -back.torque[2], 1e-12);
  EXPECT_NEAR(ahead.force[0], back.force[0], 1e-12);
  // 反向进给就是另一种铣削方式
  const auto state = feedState(true, -0.002, true, 1.0, 1.0);
  EXPECT_EQ(state.sign, -1.0);
  EXPECT_FALSE(state.up_cut);
}

TEST(CuttingForceModel, NoMaterialInsideTheCutSlot)
{
  SlotContact slot;
  // 下刀：槽底一直有材料，与底盘的小幅摆动无关
  EXPECT_TRUE(slot.update(0.010, true, 0.000));
  EXPECT_TRUE(slot.update(0.020, true, 0.001));
  EXPECT_TRUE(slot.update(0.035, true, 0.000));
  // 进给：刀片在最前端时切削
  EXPECT_TRUE(slot.update(0.035, false, 0.001));
  EXPECT_TRUE(slot.update(0.035, false, 0.010));
  // 被推回已经切出的一段：没有材料；回到前端之后继续切削
  EXPECT_FALSE(slot.update(0.035, false, 0.009));
  EXPECT_FALSE(slot.update(0.035, false, 0.002));
  EXPECT_FALSE(slot.update(0.035, false, 0.0095));
  EXPECT_TRUE(slot.update(0.035, false, 0.010));
  EXPECT_TRUE(slot.update(0.035, false, 0.011));
  // 退到下刀处以后：切进另一侧的材料
  EXPECT_TRUE(slot.update(0.035, false, -0.001));
  EXPECT_FALSE(slot.update(0.035, false, 0.0));
  // 退刀后重新开始记录
  EXPECT_FALSE(slot.update(0.0, false, 0.005));
  EXPECT_TRUE(slot.update(0.005, true, 0.005));
  EXPECT_TRUE(slot.update(0.005, false, 0.004));
}

TEST(CuttingForceModel, SmallJitterDoesNotBreakTheContact)
{
  // 5.5 mm/s 的进给叠加位置抖动，步长 1 ms；返回 10 s 内没有碰到材料的步数
  const auto idle_steps = [](double sigma, double clearance) {
      SlotContact slot;
      std::mt19937 rng(3);
      std::normal_distribution<double> jitter(0.0, sigma);
      slot.update(0.035, true, 0.0, clearance);
      int idle = 0;
      for (int k = 1; k <= 10000; ++k) {
        idle += slot.update(0.035, false, 5.5e-6 * k + jitter(rng), clearance) ? 0 : 1;
      }
      return idle;
    };
  const ContactClearance clearance;
  const double along = clearance.at(M_PI_2), up = clearance.at(0.0);
  EXPECT_NEAR(along, clearance.along, 1e-12);
  EXPECT_NEAR(up, clearance.up, 1e-12);
  // Gazebo 中的抖动：沿墙标准差约 4 µm，高度方向约 9–18 µm
  EXPECT_LT(idle_steps(4e-6, along), 10);
  EXPECT_LT(idle_steps(18e-6, up), 10);
  EXPECT_GT(idle_steps(4e-6, 0.0), 1000);    // 没有余量：约六分之一的步被误判为没有材料
  // 真正退回槽内时仍然没有力
  SlotContact slot;
  slot.update(0.035, true, 0.0, along);
  slot.update(0.035, false, 0.010, along);
  EXPECT_TRUE(slot.update(0.035, false, 0.00998, along));
  EXPECT_FALSE(slot.update(0.035, false, 0.00995, along));
}

TEST(CuttingForceModel, InhomogeneityIsStationary)
{
  Inhomogeneity g(0.25, 0.015, 7);
  double sum = 0.0, sum2 = 0.0;
  const int n = 200000;
  for (int i = 0; i < n; ++i) {
    const double x = g.advance(0.003);
    sum += x;
    sum2 += x * x;
  }
  const double mean = sum / n;
  EXPECT_NEAR(mean, 1.0, 0.01);
  EXPECT_NEAR(std::sqrt(sum2 / n - mean * mean), 0.25, 0.01);
  Inhomogeneity off(0.0, 0.015, 7);
  EXPECT_EQ(off.advance(0.01), 1.0);
}
