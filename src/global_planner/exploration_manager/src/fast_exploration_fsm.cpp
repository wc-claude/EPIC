/***
 * @Author: ning-zelin && zl.ning@qq.com
 * @Date: 2024-02-29 16:54:46
 * @LastEditTime: 2024-03-11 13:22:44
 * @Description:
 * @
 * @Copyright (c) 2024 by ning-zelin, All Rights Reserved.
 */

#include <epic_planner/expl_data.h>
#include <epic_planner/fast_exploration_fsm.h>
#include <epic_planner/fast_exploration_manager.h>
#include <plan_manage/planner_manager.h>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int32.hpp>
using Eigen::Vector3d;
using Eigen::Vector4d;
bool debug_planner;
typedef visualization_msgs::msg::Marker Marker;
typedef visualization_msgs::msg::MarkerArray MarkerArray;

void FastExplorationFSM::FSMCallback() {
  pubState();
  switch (state_) {
  case INIT: {
    if (!fd_->have_odom_) {
      RCLCPP_WARN_THROTTLE(epic_ros::logger(), epic_ros::clock(), 1000, "no odom.");
      return;
    }
    transitState(WAIT_TRIGGER, "FSM");
    break;
  }

  case WAIT_TRIGGER: {
    RCLCPP_WARN_THROTTLE(epic_ros::logger(), epic_ros::clock(), 1000, "wait for trigger.");
    break;
  }

  case FINISH: {
    // stopTraj();
    double collision_time = 0.0;
    bool safe = planner_manager_->checkTrajCollision(collision_time);
    if (!safe) {
      stopTraj();
    }
    RCLCPP_WARN_THROTTLE(epic_ros::logger(), epic_ros::clock(), 1000, "Finished.");
    break;
  }

  case PLAN_TRAJ: {
    if (!fd_->trigger_)
      return;
    if (planner_manager_->topo_graph_->odom_node_->neighbors_.empty())
      return;
    rclcpp::Time start = epic_ros::now();
    // 要报min-step的case
    LocalTrajData *info = &planner_manager_->local_data_;
    double t_cur = (epic_ros::now() - info->start_time_).seconds();
    double time_to_end = info->duration_ - t_cur;
    if (expl_manager_->ed_->global_tour_.size() == 2) {
      Eigen::Vector3f goal = expl_manager_->ed_->global_tour_[1];
      if ((goal - fd_->odom_pos_).norm() < 1e-1) {
        transitState(FINISH, "fsm");
        return;
      }
    }
    rclcpp::Time tplan = epic_ros::now();
    exec_timer_->cancel();
    int res = callExplorationPlanner();
    exec_timer_->reset();
    RCLCPP_INFO(epic_ros::logger(), "\033[31m call planner \033[0m: %.3f",
             (epic_ros::now() - tplan).seconds() * 1000.0);

    if (res == SUCCEED) {
      poly_yaw_traj_pub_->publish(fd_->newest_yaw_traj_);
      poly_traj_pub_->publish(fd_->newest_traj_);
      fd_->static_state_ = false;
      if (fd_->use_bubble_a_star_) {
        transitState(EXEC_TRAJ,
                     "ParallelBubbleAstar plan success: new traj pub");
      } else {
        transitState(EXEC_TRAJ, "plan success: new traj pub");
      }
      fd_->use_bubble_a_star_ = false;
      fd_->half_resolution = false;

    } else if (res == NO_FRONTIER) {
      // if (planner_manager_->topo_graph_->global_view_points_.empty())
      transitState(FINISH, "PLAN_TRAJ: no frontier");
      fd_->static_state_ = true;
    } else if (res == FAIL) {
      // Still in PLAN_TRAJ state, keep replanning
      stopTraj();
      transitState(PLAN_TRAJ, "PLAN_TRAJ: plan failed", true);

    } else if (res == START_FAIL) {
      transitState(CAUTION, "PLAN_TRAJ: start failed", true);
    } else {
      cout << "330?" << endl;
    }
    break;
  }

  case EXEC_TRAJ: {
    // collision check
    double collision_time;
    bool safe = planner_manager_->checkTrajCollision(collision_time);
    if (!safe) {
      transitState(
          PLAN_TRAJ,
          "safetyCallback: not safe, time:" + to_string(collision_time), true);
      if (collision_time < fp_->replan_time_ + 0.2)
        stopTraj();
    } else if (!planner_manager_->checkTrajVelocity()) {
      transitState(PLAN_TRAJ, "velocity too fast", true);
    }

    break;
  }

  case CAUTION: {
    stopTraj();
    exec_timer_->cancel();
    bool success = planner_manager_->flyToSafeRegion(fd_->static_state_);
    if (success) {
      traj_utils::msg::PolyTraj poly_traj_msg;
      auto info = &planner_manager_->local_data_;
      planner_manager_->polyTraj2ROSMsg(poly_traj_msg, info->start_time_);
      fd_->newest_traj_ = poly_traj_msg;
      poly_traj_pub_->publish(fd_->newest_traj_);
      epic_ros::sleep(0.2);
    }
    exec_timer_->reset();
    double dis2occ =
        planner_manager_->lidar_map_interface_->getDisToOcc(fd_->odom_pos_);
    if (dis2occ > planner_manager_->gcopter_config_->dilateRadiusSoft)
      transitState(PLAN_TRAJ, "safe now");
    break;
  }
  case LAND: {
    stopTraj();
    exec_timer_->cancel();
    global_path_update_timer_->cancel();
    // 没电了！！再飞就会炸鸡，降落！！！
    while (1) {
      quadrotor_msgs::msg::TakeoffLand land_msg;
      land_msg.takeoff_land_cmd = land_msg.LAND;
      land_pub_->publish(land_msg);
      epic_ros::sleep(0.2);
      RCLCPP_WARN_THROTTLE(epic_ros::logger(), epic_ros::clock(), 1000, "NO POWER. LAND!!");
    }

    break;
  }
  }
}

void FastExplorationFSM::init(const rclcpp::Node::SharedPtr &nh,
                              FastExplorationManager::Ptr &explorer) {
  fp_.reset(new FSMParam);
  fd_.reset(new FSMData);

  /*  Fsm param  */
  epic_ros::param(nh, "fsm.thresh_replan", fp_->replan_thresh_, -1.0);
  epic_ros::param(nh, "fsm.replan_time", fp_->replan_time_, -1.0);
  epic_ros::param(nh, "bubble_astar.resolution_astar", fp_->bubble_a_star_resolution, 0.1);
  epic_ros::param(nh, "fsm.debug_planner", debug_planner, false);
  epic_ros::param(nh, "fsm.emergency_replan_control_error",
           fp_->emergency_replan_control_error, 0.3);
  epic_ros::param(nh, "fsm.replan_time_after_traj_start",
           fp_->replan_time_after_traj_start_, 0.5);
  epic_ros::param(nh, "fsm.replan_time_before_traj_end", fp_->replan_time_before_traj_end_,
           0.5);
  /* Initialize main modules */
  // expl_manager_.reset(new FastExplorationManager);
  // expl_manager_->initialize(nh);
  expl_manager_ = explorer;
  planner_manager_ = expl_manager_->planner_manager_;

  state_ = EXPL_STATE::INIT;
  fd_->have_odom_ = false;
  fd_->state_str_ = {"INIT",      "WAIT_TRIGGER", "PLAN_TRAJ", "CAUTION",
                     "EXEC_TRAJ", "FINISH",       "LAND"};
  fd_->static_state_ = true;
  fd_->trigger_ = false;
  fd_->use_bubble_a_star_ = false;
  battary_sub_ = nh->create_subscription<sensor_msgs::msg::BatteryState>(
      "/mavros/battery", 10,
      [this](const sensor_msgs::msg::BatteryState::ConstSharedPtr msg) { battaryCallback(msg); });

  /* Ros sub, pub and timer */
  // if (debug_planner) {
  //   exec_timer_ = nh.createTimer(ros::Duration(0.01),
  //   &FastExplorationFSM::PlannerDebugFSMCallback, this);
  // } else {
  exec_timer_ = epic_ros::createTimer(nh, 0.01, [this] { FSMCallback(); });
  // }
  global_path_update_timer_ = epic_ros::createTimer(nh, 0.2, [this] { globalPathUpdateCallback(); });
  trigger_sub_ = nh->create_subscription<nav_msgs::msg::Path>(
      "/waypoint_generator/waypoints", 1,
      [this](const nav_msgs::msg::Path::ConstSharedPtr msg) { triggerCallback(msg); });
  replan_pub_ = nh->create_publisher<std_msgs::msg::Empty>("/planning/replan", 10);

  heartbeat_pub_ = nh->create_publisher<std_msgs::msg::Empty>("/planning/heartbeat", 10);
  land_pub_ =
      nh->create_publisher<quadrotor_msgs::msg::TakeoffLand>("/px4ctrl/takeoff_land", 10);

  poly_traj_pub_ =
      nh->create_publisher<traj_utils::msg::PolyTraj>("/planning/trajectory", 10);
  poly_yaw_traj_pub_ =
      nh->create_publisher<traj_utils::msg::PolyTraj>("/planning/yaw_trajectory", 10);
  time_cost_pub_ = nh->create_publisher<std_msgs::msg::Float32>("/time_cost", 10);
  static_pub_ = nh->create_publisher<std_msgs::msg::Bool>("/planning/static", 10);
  state_pub_ = nh->create_publisher<visualization_msgs::msg::Marker>("/planning/state", 10);

  string odom_topic, cloud_topic;
  epic_ros::getParam(nh, "odometry_topic", odom_topic);
  epic_ros::getParam(nh, "cloud_topic", cloud_topic);
  // A rendered cloud is stamped with the odometry it was rendered from, so it
  // arrives here well after that odometry message: one render takes 100-250 ms
  // on a slow machine and more than a second with a large map on the CPU.
  // Odometry runs at 200 Hz: keep five seconds of it, or the matching message is
  // already gone and the planner only prints "no odom.".
  const int kOdomHistory = 1000;
  sync_cloud_odom_.reset(new message_filters::Synchronizer<SyncPolicyCloudOdom>(
      SyncPolicyCloudOdom(kOdomHistory), cloud_feed_, odom_feed_));
  sync_cloud_odom_->registerCallback(
      std::bind(&FastExplorationFSM::CloudOdomCallback, this, std::placeholders::_1,
                std::placeholders::_2));
  cloud_sub_ = nh->create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic, 1,
      [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { cloud_feed_.add(msg); });
  odom_sub_ = epic_ros::subscribeAll<nav_msgs::msg::Odometry>(
      nh, odom_topic, rclcpp::QoS(kOdomHistory),
      [this](const nav_msgs::msg::Odometry::ConstSharedPtr &msg) { odom_feed_.add(msg); });
}

void FastExplorationFSM::battaryCallback(
    const sensor_msgs::msg::BatteryState::ConstSharedPtr &msg) {
  // if(msg->voltage < 21.0){
  //   transitState(LAND, "battary low");
  // }
}

void FastExplorationFSM::updateTopoAndGlobalPath() {
  if (!(state_ == WAIT_TRIGGER || state_ == PLAN_TRAJ || state_ == EXEC_TRAJ ||
        state_ == FINISH)) {
    global_path_update_timer_->cancel();
    // expl_manager_->frontier_manager_ptr_->viz_pocc();
    expl_manager_->frontier_manager_ptr_->visfrtcluster();
    global_path_update_timer_->reset();
    return;
  }
  static int cnt = 0;
  cnt++;

  global_path_update_timer_->cancel();
  rclcpp::Time t2 = epic_ros::now();
  planner_manager_->topo_graph_->getRegionsToUpdate();
  // cout << "getRegionsToUpdate time cost:" << (epic_ros::now() - t2).seconds()
  // * 1000 << "ms" << endl;
  planner_manager_->topo_graph_->updateSkeleton();

  rclcpp::Time t3 = epic_ros::now();
  planner_manager_->topo_graph_->updateOdomNode(fd_->odom_pos_, fd_->odom_yaw_);
  planner_manager_->topo_graph_->updateHistoricalOdoms();

  if (planner_manager_->topo_graph_->odom_node_->neighbors_.empty()) {
    double time;
    if (planner_manager_->local_data_.traj_id_ > 1) {
      bool safe = planner_manager_->checkTrajCollision(time);
      if (!safe) {
        transitState(CAUTION, "odom_node no nbrs");
      } else {
        global_path_update_timer_->reset();

        return;
      }
    } else {
      transitState(CAUTION, "odom_node no nbrs");
    }
    global_path_update_timer_->reset();
    return;
  }
  if (planner_manager_->local_data_.traj_id_ > 1) {

    double curr_time =
        (epic_ros::now() - planner_manager_->local_data_.start_time_).seconds();
    double time;
    bool safe = planner_manager_->checkTrajCollision(time);
    double total_time = planner_manager_->local_data_.duration_;
    double time2end = total_time - curr_time;

    if (safe && curr_time < fp_->replan_time_after_traj_start_ &&
        time2end > fp_->replan_time_before_traj_end_) {
      global_path_update_timer_->reset();
      return;
    }
  }
  cout << endl << endl;
  cout << "\033[1;33m------------- <" << cnt
       << "> Plan Global Path start---------------" << "\033[0m" << endl;
  planner_manager_->topo_graph_->log << "<" << cnt << ">" << endl;
  rclcpp::Time t4 = epic_ros::now();
  // cout << "updateSkeleton time cost:" << (t3 - t2).seconds() * 1000 << "ms" <<
  // endl; if( (t3 - t1).seconds() * 1000 > 100){
  //   RCLCPP_ERROR(epic_ros::logger(), "time too long");
  //   exit(0);
  // }
  RCLCPP_INFO(epic_ros::logger(), "update topo skeleton cost: %fms, update odom vertex cost:%fms ",
           (t3 - t2).seconds() * 1000, (t4 - t3).seconds() * 1000);
  Eigen::Vector3d vel = fd_->odom_vel_.cast<double>();
  Eigen::Vector3d odom = fd_->odom_pos_.cast<double>();
  int res = expl_manager_->planGlobalPath(odom, vel);
  rclcpp::Time t5 = epic_ros::now();

  cout << "\033[1;33m-------------Plan Global Path end-----------------"
       << "\033[0m" << endl
       << endl;

  planner_manager_->graph_visualizer_->vizBox(planner_manager_->topo_graph_);
  if(expl_manager_->ep_->view_graph_)
    planner_manager_->graph_visualizer_->vizGraph(planner_manager_->topo_graph_);
  std_msgs::msg::Float32 time_cost;
  double time_cost_now = (t5 - t2).seconds() * 1000;
  time_cost.data = time_cost_now;
  time_cost_pub_->publish(time_cost);

  cout << "total time cost: " << time_cost_now << "ms" << endl;
  if (res == NO_FRONTIER && state_ != WAIT_TRIGGER) {
    transitState(FINISH, "planGlobalPath: no frontier");
  } else if (res == SUCCEED && state_ != WAIT_TRIGGER) {
    transitState(PLAN_TRAJ, "planGlobalPath: succeed");
  }

  expl_manager_->frontier_manager_ptr_->viz_pocc();
  expl_manager_->frontier_manager_ptr_->visfrtcluster();
  static rclcpp::Time t_p = epic_ros::now();
  if ((epic_ros::now() - t_p).seconds() > 5.0) {
    expl_manager_->frontier_manager_ptr_->printMemoryCost();
    t_p = epic_ros::now();
  }
  global_path_update_timer_->reset();
  cout << "viz&&print cost:" << (epic_ros::now() - t5).seconds() * 1000 << "ms"
       << endl;
}

void FastExplorationFSM::globalPathUpdateCallback() {
  updateTopoAndGlobalPath();
}
