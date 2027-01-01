/***
 * @Author: ning-zelin && zl.ning@qq.com
 * @Date: 2023-12-21 21:31:51
 * @LastEditTime: 2024-03-06 10:28:56
 * @Description:
 * @
 * @Copyright (c) 2023 by ning-zelin, All Rights Reserved.
 */

#pragma once

#include <Eigen/Eigen>
#include <algorithm>
#include <epic_planner/fast_exploration_manager.h>
#include <iostream>
#include <memory>
#include <message_filters/pass_through.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pointcloud_topo/graph_visualizer.hpp>
#include <quadrotor_msgs/msg/takeoff_land.hpp>
#include <epic_ros/epic_ros.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <string>
#include <thread>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

using Eigen::Vector3d;
using std::shared_ptr;
using std::string;
using std::unique_ptr;
using std::vector;

namespace fast_planner {
class FastPlannerManager;
class FastExplorationManager;
struct FSMParam;
struct FSMData;

enum EXPL_STATE { INIT, WAIT_TRIGGER, PLAN_TRAJ, CAUTION, EXEC_TRAJ, FINISH, LAND };

class FastExplorationFSM {
private:
  /* planning utils */
  shared_ptr<FastPlannerManager> planner_manager_;
  shared_ptr<FastExplorationManager> expl_manager_;

  shared_ptr<FSMParam> fp_;
  shared_ptr<FSMData> fd_;
  EXPL_STATE state_;

  bool classic_;

  /* ROS utils */
  rclcpp::Node::SharedPtr node_;
  rclcpp::TimerBase::SharedPtr exec_timer_, global_path_update_timer_;
  rclcpp::SubscriptionBase::SharedPtr trigger_sub_, map_update_sub_, battary_sub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr replan_pub_;
  rclcpp::Publisher<traj_utils::msg::PolyTraj>::SharedPtr poly_traj_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr heartbeat_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr time_cost_pub_;
  rclcpp::Publisher<traj_utils::msg::PolyTraj>::SharedPtr poly_yaw_traj_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr static_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr state_pub_;
  rclcpp::Publisher<quadrotor_msgs::msg::TakeoffLand>::SharedPtr land_pub_;
  double total_time_;

  /*cloud odom callback*/
  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry> SyncPolicyCloudOdom;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyCloudOdom>> SynchronizerCloudOdom;

  SynchronizerCloudOdom sync_cloud_odom_;
  message_filters::PassThrough<sensor_msgs::msg::PointCloud2> cloud_feed_;
  message_filters::PassThrough<nav_msgs::msg::Odometry> odom_feed_;
  rclcpp::SubscriptionBase::SharedPtr cloud_sub_, odom_sub_;
  void CloudOdomCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, const nav_msgs::msg::Odometry::ConstSharedPtr &odom_);

  /* helper functions */
  int callExplorationPlanner();
  void transitState(EXPL_STATE new_state, string pos_call, bool red = false);
  void battaryCallback(const sensor_msgs::msg::BatteryState::ConstSharedPtr &msg);
  /* ROS functions */
  void FSMCallback();
  // void PlannerDebugFSMCallback();
  void safetyCallback();
  void updateTopoAndGlobalPath();
  void globalPathUpdateCallback();
  void triggerCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg);
  void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg);
  void stopTraj();

  // void goal_cb(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg);
  void visualize();
  void pubState();

public:
  FastExplorationFSM(/* args */) {}

  ~FastExplorationFSM() {}

  void init(const rclcpp::Node::SharedPtr &nh, FastExplorationManager::Ptr &explorer);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

} // namespace fast_planner
