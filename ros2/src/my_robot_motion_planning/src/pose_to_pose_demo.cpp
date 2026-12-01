// Pose-to-pose motion planning demo for the SO101 (5-DOF arm + gripper).
//
// Sequence:
//   1. arm -> "home"            (named state from the SRDF)
//   2. gripper -> "open"
//   3. arm -> pose A            (Cartesian pose goal for the "tcp" link, planned by OMPL)
//   4. gripper -> "closed"      (grab)
//   5. arm -> pose B            (second Cartesian pose goal)
//   6. gripper -> "open"        (release)
//   7. arm -> "home"
//
// Pose goals: the arm has only 5 joints, so an arbitrary 6-D pose (position +
// full orientation) is usually unreachable. By default pose A / pose B are
// derived from known-good joint configurations through forward kinematics, so
// they are always reachable. You can override them with the parameters
// pose_a / pose_b = [x, y, z, roll, pitch, yaw] (metres / radians, in "world").
//
// How a pose goal is planned: MoveIt's built-in pose-goal sampler perturbs the
// goal inside its tolerance and asks for an exact 6-D IK solution, which a
// 5-DOF arm almost never has, so planning to a raw pose target fails. Instead
// we solve IK here (KDL for the exact pose; if that has no solution, a
// damped-least-squares search for the closest reachable pose) and hand OMPL
// the resulting joint-space goal.

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using moveit::planning_interface::MoveGroupInterface;

namespace
{
const rclcpp::Logger LOGGER = rclcpp::get_logger("pose_to_pose_demo");

geometry_msgs::msg::PoseStamped poseFromXyzRpy(const std::vector<double>& v, const std::string& frame)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = frame;
  p.pose.position.x = v[0];
  p.pose.position.y = v[1];
  p.pose.position.z = v[2];
  tf2::Quaternion q;
  q.setRPY(v[3], v[4], v[5]);
  p.pose.orientation = tf2::toMsg(q);
  return p;
}

// Forward kinematics: where is the tcp when the arm is at these joint values?
geometry_msgs::msg::PoseStamped poseFromJoints(MoveGroupInterface& arm, const std::vector<double>& joints)
{
  moveit::core::RobotState state(arm.getRobotModel());
  state.setToDefaultValues();
  state.setJointGroupPositions(arm.getName(), joints);
  state.update();
  const Eigen::Isometry3d& tf = state.getGlobalLinkTransform(arm.getEndEffectorLink());

  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = arm.getPlanningFrame();
  p.pose = tf2::toMsg(tf);
  return p;
}

bool planAndExecute(MoveGroupInterface& group, const std::string& what)
{
  MoveGroupInterface::Plan plan;
  if (group.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
  {
    RCLCPP_WARN(LOGGER, "[%s] planning failed", what.c_str());
    return false;
  }
  RCLCPP_INFO(LOGGER, "[%s] plan found: %zu waypoints, %.2f s planning time", what.c_str(),
              plan.trajectory.joint_trajectory.points.size(), plan.planning_time);
  if (group.execute(plan) != moveit::core::MoveItErrorCode::SUCCESS)
  {
    RCLCPP_ERROR(LOGGER, "[%s] execution failed", what.c_str());
    return false;
  }
  RCLCPP_INFO(LOGGER, "[%s] done", what.c_str());
  return true;
}

bool moveToNamed(MoveGroupInterface& group, const std::string& name)
{
  group.setNamedTarget(name);
  return planAndExecute(group, group.getName() + " -> " + name);
}

// Damped-least-squares IK that tolerates unreachable orientations: the 6-D task
// error is weighted so position dominates and orientation is matched as well
// as the 5 joints allow. Several seeds (current state + random) are tried and
// the best result within joint limits is returned.
void approximateIK(MoveGroupInterface& arm, const Eigen::Isometry3d& goal, std::vector<double>& best_joints,
                   double& best_pos_err, double& best_ang_err)
{
  const auto* jmg = arm.getRobotModel()->getJointModelGroup(arm.getName());
  const auto* tip = arm.getRobotModel()->getLinkModel(arm.getEndEffectorLink());
  constexpr double kOrientationWeight = 0.003;  // metres of position error traded per radian of orientation error
  constexpr double kDamping = 0.01;
  constexpr int kSeeds = 20;
  constexpr int kIterations = 500;

  moveit::core::RobotState state = *arm.getCurrentState(2.0);
  double best_cost = std::numeric_limits<double>::infinity();

  for (int seed = 0; seed < kSeeds; ++seed)
  {
    if (seed > 0)
      state.setToRandomPositions(jmg);
    for (int it = 0; it < kIterations; ++it)
    {
      state.update();
      const Eigen::Isometry3d& cur = state.getGlobalLinkTransform(tip);
      Eigen::Matrix<double, 6, 1> err;
      err.head<3>() = goal.translation() - cur.translation();
      const Eigen::AngleAxisd rot_err(goal.linear() * cur.linear().transpose());
      err.tail<3>() = kOrientationWeight * rot_err.angle() * rot_err.axis();

      Eigen::MatrixXd jac;
      state.getJacobian(jmg, tip, Eigen::Vector3d::Zero(), jac);
      jac.bottomRows<3>() *= kOrientationWeight;

      // dq = J^T (J J^T + lambda^2 I)^-1 e
      const Eigen::Matrix<double, 6, 6> jjt = jac * jac.transpose() + kDamping * kDamping * Eigen::Matrix<double, 6, 6>::Identity();
      const Eigen::VectorXd dq = jac.transpose() * jjt.ldlt().solve(err);
      if (dq.norm() < 1e-7)
        break;

      std::vector<double> q;
      state.copyJointGroupPositions(jmg, q);
      for (size_t i = 0; i < q.size(); ++i)
        q[i] += dq[static_cast<Eigen::Index>(i)];
      state.setJointGroupPositions(jmg, q);
      state.enforceBounds(jmg);
    }

    state.update();
    const Eigen::Isometry3d& cur = state.getGlobalLinkTransform(tip);
    const double pos_err = (goal.translation() - cur.translation()).norm();
    const double ang_err = Eigen::AngleAxisd(goal.linear() * cur.linear().transpose()).angle();
    const double cost = pos_err + kOrientationWeight * ang_err;
    if (cost < best_cost)
    {
      best_cost = cost;
      best_pos_err = pos_err;
      best_ang_err = ang_err;
      state.copyJointGroupPositions(jmg, best_joints);
    }
  }
}

bool moveToPose(MoveGroupInterface& arm, const geometry_msgs::msg::PoseStamped& target, const std::string& label)
{
  const auto& p = target.pose.position;
  RCLCPP_INFO(LOGGER, "[%s] target tcp position (%.3f, %.3f, %.3f) in '%s'", label.c_str(), p.x, p.y, p.z,
              target.header.frame_id.c_str());

  // 1) Exact IK for the full pose (position + orientation).
  if (arm.setJointValueTarget(target, arm.getEndEffectorLink()))
    return planAndExecute(arm, "arm -> " + label + " (exact pose)");

  // 2) Pose not exactly reachable by the 5-DOF arm: find the closest reachable
  //    pose, matching position first and orientation as well as possible.
  RCLCPP_WARN(LOGGER, "[%s] no exact IK solution, searching for the closest reachable pose", label.c_str());
  Eigen::Isometry3d goal_tf;
  tf2::fromMsg(target.pose, goal_tf);
  std::vector<double> joints;
  double pos_err = 0.0, ang_err = 0.0;
  approximateIK(arm, goal_tf, joints, pos_err, ang_err);
  RCLCPP_WARN(LOGGER, "[%s] closest reachable pose: %.1f mm / %.1f deg away from the request", label.c_str(),
              pos_err * 1000.0, ang_err * 180.0 / M_PI);
  if (pos_err > 0.01)
  {
    RCLCPP_ERROR(LOGGER, "[%s] target position is out of reach (> 10 mm), skipping", label.c_str());
    return false;
  }
  arm.setJointValueTarget(joints);
  return planAndExecute(arm, "arm -> " + label + " (closest pose)");
}
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared(
      "pose_to_pose_demo", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  // MoveGroupInterface needs the node to be spinning in the background.
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  auto param = [&](const std::string& name, auto def) {
    using T = decltype(def);
    return node->has_parameter(name) ? node->get_parameter(name).get_value<T>() : def;
  };

  const auto planner_id = param("planner_id", std::string("RRTConnectkConfigDefault"));
  const double planning_time = param("planning_time", 5.0);
  const double vel_scale = param("velocity_scaling", 0.5);
  const double acc_scale = param("acceleration_scaling", 0.5);
  const bool loop = param("loop", false);
  // Known-good joint configurations (joint_1, joint_1_roll, joint_2, joint_3, joint_3_roll)
  const auto joints_a = param("joints_a", std::vector<double>{ 0.4, 0.6, -0.8, 1.2, 0.3 });
  const auto joints_b = param("joints_b", std::vector<double>{ 0.4, -0.7, -0.8, 1.2, -0.3 });
  const auto pose_a_param = param("pose_a", std::vector<double>{});
  const auto pose_b_param = param("pose_b", std::vector<double>{});

  MoveGroupInterface arm(node, "arm");
  MoveGroupInterface gripper(node, "gripper");

  for (auto* g : { &arm, &gripper })
  {
    g->setPlanningPipelineId("ompl");
    g->setPlannerId(planner_id);
    g->setPlanningTime(planning_time);
    g->setNumPlanningAttempts(5);
    g->setMaxVelocityScalingFactor(vel_scale);
    g->setMaxAccelerationScalingFactor(acc_scale);
  }
  arm.setEndEffectorLink("tcp");
  arm.setGoalPositionTolerance(0.002);     // 2 mm
  arm.setGoalOrientationTolerance(0.02);   // ~1 deg

  RCLCPP_INFO(LOGGER, "Planning frame: %s | end effector link: %s | planner: %s", arm.getPlanningFrame().c_str(),
              arm.getEndEffectorLink().c_str(), planner_id.c_str());

  const auto pose_a = pose_a_param.size() == 6 ? poseFromXyzRpy(pose_a_param, arm.getPlanningFrame()) :
                                                 poseFromJoints(arm, joints_a);
  const auto pose_b = pose_b_param.size() == 6 ? poseFromXyzRpy(pose_b_param, arm.getPlanningFrame()) :
                                                 poseFromJoints(arm, joints_b);

  int exit_code = 0;
  do
  {
    const bool ok = moveToNamed(arm, "home") &&       //
                    moveToNamed(gripper, "open") &&   //
                    moveToPose(arm, pose_a, "pose A") &&
                    moveToNamed(gripper, "closed") &&  //
                    moveToPose(arm, pose_b, "pose B") &&
                    moveToNamed(gripper, "open") &&   //
                    moveToNamed(arm, "home");
    if (!ok)
    {
      RCLCPP_ERROR(LOGGER, "Demo sequence aborted");
      exit_code = 1;
      break;
    }
    RCLCPP_INFO(LOGGER, "Demo sequence complete");
  } while (loop && rclcpp::ok());

  rclcpp::shutdown();
  spinner.join();
  return exit_code;
}
