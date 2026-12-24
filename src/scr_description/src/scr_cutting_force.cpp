// 切割力插件：按切割力模型在刀具（或底盘）上施加力旋量
//
// 问题：Gazebo 的墙是刚体，仿真中只能空切（刀尖停在墙前），机器人不受任何切削反力。
// 本插件不让刀具与墙真实接触，而是按 include/scr_description/cutting_force_model.hpp 的
// 模型计算切削力，直接加在刀具连杆上；底盘经机械臂关节感受到这个力。
//
// 默认不启用（<enabled>false</enabled>）：不启用时不订阅话题、不连接物理更新回调，
// 对仿真没有任何影响。
//
// 切削状态的来源：
//   进给方向与速度  刀片只能沿自身平面切削：刀片方向取刀片关节（blade_joint，默认 joint4）
//                   的转角 θ，在墙面内为 (sin θ, cos θ)（θ = 0 沿 z 竖切，90° 沿 y 横切）；
//                   进给速度取刀片中心在世界系中的速度（位置差分 + 低通 velocity_tau）在
//                   该方向上的分量。必须用相对墙面（世界系）的速度：切削力取决于刀片
//                   相对墙体的运动。若用刀具相对底盘的速度，底盘被切削力推得偏航时刀具
//                   因惯性滞后，相对底盘的“进给”反而变大、切削力随之变大，形成正反馈，
//                   Gazebo 中实测切削力在几秒内发散到限幅值；
//   计划的进给方向  话题 cutting_force/feed_direction（std_msgs/Int8，沿刀片方向的 ±1，
//                   0 = 未知）：刀片的转向在一刀之内不变，切向力与力偶的方向由转向决定，
//                   不随底盘摆动引起的瞬时进给反向而变号（见 feedState）。没有收到该话题或
//                   <fixed_rotation>false</fixed_rotation> 时受力整体随瞬时进给方向变号：下刀
//                   时名义进给为零，底盘的小幅摆动会因此被切削力持续激励（11–15 Hz 的抖动）；
//   切深            <engagement>topic</engagement>：话题 cutting_force/engagement
//                   （std_msgs/Float64，米，0 = 未切入；超过 engagement_timeout 没有新消息
//                   则视为 0，timeout = 0 表示一直保持）；
//                   <engagement>gap</engagement>：由刀尖到墙面（wall_point、wall_normal，
//                   世界系）的间隙 g 推算，a = depth·clamp((dry_run_gap + plunge_ramp − g)
//                   / plunge_ramp, 0, 1)，用于空切：刀尖到达墙前 dry_run_gap 处即视为切到
//                   规定深度；
//   接触            <slot_contact>true</slot_contact>（默认，只用于 topic 方式）：仿真中刀具不
//                   伸进墙体，话题给出的是计划切深；实际切深按底盘自这一刀开始接触以来的位移
//                   （刀尖处朝墙的分量）修正，刀片退回已经切出的槽内时不受力（SlotContact）。
//                   离已切出范围的边缘不超过 <contact_clearance>（沿墙，默认 0.03 mm）、
//                   <contact_clearance_up>（高度方向，默认 0.1 mm）时仍视为接触。
//                   关闭时按计划切深一直施力：底盘一旦被推动，力不会随刀片脱离材料而消失；
//   下刀速度        切深由话题给出时取（实际）切深的变化率（差分 + 低通，只取增加的方向）：
//                   空切时刀具的实际行程短于槽深，下刀速度不能由刀具速度得到；切深由间隙
//                   推算时取刀具相对底盘朝墙面方向（+x）的速度。
// 另有话题 cutting_force/test_wrench（geometry_msgs/Wrench，base_link 系，作用在底盘
// 原点）：直接给定外力，用于阶跃 / 斜坡扰动试验，与模型给出的力叠加。
//
// 发布 cutting_force/wrench（geometry_msgs/WrenchStamped，base_link 系，对 base_link 原点
// 取矩）：实际施加的合力旋量，供记录与对照。
//
// 几何约定：刀尖（刀片最深点）= 刀具连杆原点沿底盘 x 轴前移 tip_offset；刀片中心在刀尖
// 后方一个半径处；墙面外法向取 −x（底盘正对墙面）。

#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/wrench.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Vector3.hh>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int8.hpp>

#include "scr_description/cutting_force_model.hpp"

namespace scr_description
{

using ignition::math::Vector3d;

class ScrCuttingForce : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    ros_node_ = gazebo_ros::Node::Get(sdf);
    const auto log = ros_node_->get_logger();
    if (!sdf->Get<bool>("enabled", false).first) {
      RCLCPP_INFO(log, "scr_cutting_force: disabled");
      return;
    }
    base_ = model_->GetLink(sdf->Get<std::string>("base_link", "base_link").first);
    tool_ = model_->GetLink(sdf->Get<std::string>("tool_link", "link4").first);
    if (!base_ || !tool_) {
      RCLCPP_ERROR(log, "scr_cutting_force: base or tool link not found, plugin inactive");
      return;
    }
    blade_joint_ = model_->GetJoint(sdf->Get<std::string>("blade_joint", "joint4").first);
    if (!blade_joint_) {
      RCLCPP_ERROR(log, "scr_cutting_force: blade joint not found, plugin inactive");
      return;
    }
    apply_to_base_ = sdf->Get<std::string>("apply_to", "tool").first == "base";
    gap_mode_ = sdf->Get<std::string>("engagement", "topic").first == "gap";
    tip_offset_ = sdf->Get<double>("tip_offset", 0.1594).first;
    depth_ = sdf->Get<double>("depth", 0.035).first;
    dry_run_gap_ = sdf->Get<double>("dry_run_gap", 0.010).first;
    plunge_ramp_ = std::max(1e-4, sdf->Get<double>("plunge_ramp", 0.008).first);
    wall_point_ = sdf->Get<Vector3d>("wall_point", Vector3d::Zero).first;
    wall_normal_ = sdf->Get<Vector3d>("wall_normal", Vector3d(1, 0, 0)).first.Normalized();
    engagement_timeout_ = sdf->Get<double>("engagement_timeout", 0.0).first;
    velocity_tau_ = std::max(1e-3, sdf->Get<double>("velocity_tau", 0.25).first);
    min_feed_ = sdf->Get<double>("min_feed", 0.0005).first;
    scale_ = sdf->Get<double>("scale", 1.0).first;
    max_force_ = sdf->Get<double>("max_force", 300.0).first;
    const double rate = sdf->Get<double>("publish_rate", 50.0).first;
    publish_period_ = rate > 0.0 ? 1.0 / rate : 0.0;

    blade_.diameter = sdf->Get<double>("blade_diameter", blade_.diameter).first;
    blade_.kerf_width = sdf->Get<double>("kerf_width", blade_.kerf_width).first;
    blade_.spindle_rpm = sdf->Get<double>("spindle_rpm", blade_.spindle_rpm).first;
    blade_.specific_energy = sdf->Get<double>("specific_energy", blade_.specific_energy).first;
    blade_.force_ratio = sdf->Get<double>("force_ratio", blade_.force_ratio).first;
    blade_.resultant_fraction =
      sdf->Get<double>("resultant_fraction", blade_.resultant_fraction).first;
    blade_.size_exponent = sdf->Get<double>("size_exponent", blade_.size_exponent).first;
    blade_.up_cut = sdf->Get<bool>("up_cut", true).first;
    fixed_rotation_ = sdf->Get<bool>("fixed_rotation", true).first;
    slot_contact_ = sdf->Get<bool>("slot_contact", true).first;
    clearance_.along =
      std::max(0.0, sdf->Get<double>("contact_clearance", clearance_.along).first);
    clearance_.up =
      std::max(0.0, sdf->Get<double>("contact_clearance_up", clearance_.up).first);
    noise_ = std::make_unique<Inhomogeneity>(
      sdf->Get<double>("inhomogeneity_cov", 0.25).first,
      sdf->Get<double>("inhomogeneity_length", 0.015).first,
      static_cast<unsigned int>(sdf->Get<int>("seed", 1).first));

    engagement_sub_ = ros_node_->create_subscription<std_msgs::msg::Float64>(
      "cutting_force/engagement", rclcpp::QoS(10),
      [this](std_msgs::msg::Float64::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        commanded_depth_ = std::max(0.0, msg->data);
        engagement_time_ = model_->GetWorld()->SimTime().Double();
      });
    direction_sub_ = ros_node_->create_subscription<std_msgs::msg::Int8>(
      "cutting_force/feed_direction", rclcpp::QoS(10),
      [this](std_msgs::msg::Int8::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        planned_direction_ = msg->data;
      });
    test_sub_ = ros_node_->create_subscription<geometry_msgs::msg::Wrench>(
      "cutting_force/test_wrench", rclcpp::QoS(10),
      [this](geometry_msgs::msg::Wrench::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        test_wrench_ = *msg;
      });
    wrench_pub_ = ros_node_->create_publisher<geometry_msgs::msg::WrenchStamped>(
      "cutting_force/wrench", rclcpp::QoS(10));
    base_frame_ = base_->GetName();
    update_conn_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&ScrCuttingForce::OnUpdate, this, std::placeholders::_1));
    RCLCPP_INFO(
      log, "scr_cutting_force: enabled, engagement by %s, force applied to the %s, "
      "specific energy %.2f J/mm^3, kerf %.1f mm",
      gap_mode_ ? "tip-to-wall gap" : "topic", apply_to_base_ ? "base" : "tool",
      blade_.specific_energy * 1e-9, blade_.kerf_width * 1e3);
  }

private:
  void OnUpdate(const gazebo::common::UpdateInfo & info)
  {
    const double now = info.simTime.Double();
    const double dt = now - prev_time_;
    const auto base_pose = base_->WorldPose();
    const auto tool_pose = tool_->WorldPose();
    // 刀具连杆原点在 base_link 系中的位置
    const Vector3d p = base_pose.Rot().RotateVectorReverse(tool_pose.Pos() - base_pose.Pos());
    const Vector3d tip = p + Vector3d(tip_offset_, 0.0, 0.0);

    double commanded, depth, planned;
    geometry_msgs::msg::Wrench test;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      commanded = commanded_depth_;
      if (engagement_timeout_ > 0.0 && now - engagement_time_ > engagement_timeout_) {
        commanded = 0.0;
      }
      test = test_wrench_;
      planned = fixed_rotation_ ? planned_direction_ : 0.0;
    }
    if (gap_mode_) {
      const Vector3d tip_world = base_pose.Pos() + base_pose.Rot().RotateVector(tip);
      const double gap = (tip_world - wall_point_).Dot(wall_normal_);
      depth = depth_ * std::clamp((dry_run_gap_ + plunge_ramp_ - gap) / plunge_ramp_, 0.0, 1.0);
    } else {
      depth = commanded;
    }

    if (!have_prev_ || dt <= 0.0) {
      have_prev_ = true;
      prev_time_ = now;
      prev_p_ = base_pose.Pos() +
        base_pose.Rot().RotateVector(tip - Vector3d(blade_.radius(), 0.0, 0.0));
      return;
    }
    // 刀片中心在世界系中的速度（位置差分 + 低通），表示到 base_link 系；gap 模式下朝墙面
    // 方向的分量为下刀速度
    const double a = dt / (velocity_tau_ + dt);
    const Vector3d centre_world =
      base_pose.Pos() + base_pose.Rot().RotateVector(tip - Vector3d(blade_.radius(), 0.0, 0.0));
    vel_world_ += a * ((centre_world - prev_p_) / dt - vel_world_);
    const Vector3d vel_ = base_pose.Rot().RotateVectorReverse(vel_world_);
    depth_rate_ += a * ((depth - prev_depth_) / dt - depth_rate_);
    prev_depth_ = depth;
    const double theta = blade_joint_->Position(0);
    const Vec3 blade_dir{0.0, std::sin(theta), std::cos(theta)};
    const double feed_signed = vel_.Y() * blade_dir[1] + vel_.Z() * blade_dir[2];
    const double feed = std::abs(feed_signed);
    prev_time_ = now;
    prev_p_ = centre_world;

    double cut_depth = depth;       // 实际切深
    double plunge = gap_mode_ ? vel_.X() : depth_rate_;
    bool touching = depth > 0.0;
    if (slot_contact_ && !gap_mode_) {
      const bool in_slot = depth > 0.0;
      if (in_slot && !in_slot_) {
        contact_pose_ = base_pose;
        contact_centre_ = centre_world;
        prev_cut_depth_ = cut_rate_ = 0.0;
      }
      in_slot_ = in_slot;
      const auto & rot0 = contact_pose_.Rot();
      const Vector3d along = rot0.RotateVector(Vector3d(0.0, blade_dir[1], blade_dir[2]));
      touching = slot_.update(
        depth, depth_rate_ > kPlunging, (centre_world - contact_centre_).Dot(along),
        clearance_.at(theta));
      if (in_slot) {
        const Vector3d moved = base_pose.Pos() - contact_pose_.Pos() +
          base_pose.Rot().RotateVector(tip) - rot0.RotateVector(tip);
        cut_depth += moved.Dot(rot0.RotateVector(Vector3d::UnitX));
        cut_rate_ += a * ((cut_depth - prev_cut_depth_) / dt - cut_rate_);
        prev_cut_depth_ = cut_depth;
        plunge = cut_rate_;
        touching = touching && cut_depth > 0.0;
      }
    }

    Vector3d force(0, 0, 0), torque(0, 0, 0);      // base_link 系；force 作用在刀片中心
    const Vector3d centre = tip - Vector3d(blade_.radius(), 0.0, 0.0);
    if (depth > 0.0) {
      const bool feeding = feed >= min_feed_;
      const double gain = feeding ? noise_->advance(feed * dt) : last_gain_;
      last_gain_ = gain;
      const FeedState state = feedState(blade_.up_cut, feed_signed, feeding, planned, feed_sign_);
      feed_sign_ = state.sign;
      BladeParams blade = blade_;
      blade.up_cut = state.up_cut;
      const ToolForces t = touching ?
        toolForces(
        blade, cut_depth, feeding ? feed : 0.0, std::max(plunge, 0.0), scale_ * gain) :
        ToolForces{};
      const Vec3 f{0.0, feed_sign_ * blade_dir[1], feed_sign_ * blade_dir[2]};
      const ToolWrench w = toolWrench(t, f, Vec3{-1.0, 0.0, 0.0});
      force.Set(w.force[0], w.force[1], w.force[2]);
      torque.Set(w.torque[0], w.torque[1], w.torque[2]);
      const double norm = force.Length();
      if (norm > max_force_) {
        force *= max_force_ / norm;
        torque *= max_force_ / norm;
      }
    } else {
      feed_sign_ = 1.0;       // 一刀结束：下一刀下刀时的方向符号回到默认值
    }

    const auto & rot = base_pose.Rot();
    auto target = apply_to_base_ ? base_ : tool_;
    if (force.SquaredLength() > 0.0 || torque.SquaredLength() > 0.0) {
      target->AddForceAtWorldPosition(
        rot.RotateVector(force), base_pose.Pos() + rot.RotateVector(centre));
      target->AddTorque(rot.RotateVector(torque));
    }
    const Vector3d test_force(test.force.x, test.force.y, test.force.z);
    const Vector3d test_torque(test.torque.x, test.torque.y, test.torque.z);
    if (test_force.SquaredLength() > 0.0 || test_torque.SquaredLength() > 0.0) {
      base_->AddForceAtWorldPosition(rot.RotateVector(test_force), base_pose.Pos());
      base_->AddTorque(rot.RotateVector(test_torque));
    }

    if (publish_period_ > 0.0 && now - last_publish_ >= publish_period_) {
      last_publish_ = now;
      const Vector3d total_torque = torque + centre.Cross(force) + test_torque;
      geometry_msgs::msg::WrenchStamped msg;
      msg.header.stamp.sec = info.simTime.sec;
      msg.header.stamp.nanosec = info.simTime.nsec;
      msg.header.frame_id = base_frame_;
      msg.wrench.force.x = force.X() + test_force.X();
      msg.wrench.force.y = force.Y() + test_force.Y();
      msg.wrench.force.z = force.Z() + test_force.Z();
      msg.wrench.torque.x = total_torque.X();
      msg.wrench.torque.y = total_torque.Y();
      msg.wrench.torque.z = total_torque.Z();
      wrench_pub_->publish(msg);
    }
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::LinkPtr base_, tool_;
  gazebo::physics::JointPtr blade_joint_;
  gazebo_ros::Node::SharedPtr ros_node_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr engagement_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr direction_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr test_sub_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
  gazebo::event::ConnectionPtr update_conn_;

  BladeParams blade_;
  std::unique_ptr<Inhomogeneity> noise_;
  bool apply_to_base_{false}, gap_mode_{false}, fixed_rotation_{true}, slot_contact_{true};
  double tip_offset_{0.1594}, depth_{0.035}, dry_run_gap_{0.010}, plunge_ramp_{0.008};
  Vector3d wall_point_, wall_normal_{1, 0, 0};
  double engagement_timeout_{0.0}, velocity_tau_{0.25}, min_feed_{0.0005};
  double scale_{1.0}, max_force_{300.0};
  double publish_period_{0.02}, last_publish_{-1e9};
  std::string base_frame_{"base_link"};

  std::mutex mutex_;
  double commanded_depth_{0.0}, engagement_time_{-1e9}, planned_direction_{0.0};
  geometry_msgs::msg::Wrench test_wrench_;

  bool have_prev_{false};
  double prev_time_{0.0};
  Vector3d prev_p_, vel_world_;
  double prev_depth_{0.0}, depth_rate_{0.0};
  double last_gain_{1.0}, feed_sign_{1.0};

  static constexpr double kPlunging{1e-4};      // 低通后的下刀速度超过它（m/s）时视为正在下刀
  SlotContact slot_;
  ContactClearance clearance_;
  bool in_slot_{false};
  double prev_cut_depth_{0.0}, cut_rate_{0.0};  // 实际切深及其变化率（低通）
  ignition::math::Pose3d contact_pose_;         // 这一刀开始接触时的底盘位姿
  Vector3d contact_centre_;                     // 与刀片中心
};

GZ_REGISTER_MODEL_PLUGIN(ScrCuttingForce)

}  // namespace scr_description
