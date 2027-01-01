#ifndef _PLANNER_MANAGER_H_
#define _PLANNER_MANAGER_H_

#include <path_searching/bubble_astar.h>

#include <plan_manage/plan_container.hpp>
#include <epic_ros/epic_ros.hpp>
#include <traj_utils/msg/poly_traj.hpp>
#include <lidar_map/lidar_map.h>
#include <random>
#include "gcopter/firi.hpp"
#include "gcopter/flatness.hpp"
#include "gcopter/gcopter.hpp"
#include "gcopter/sfc_gen.hpp"
#include "gcopter/trajectory.hpp"
#include "gcopter/voxel_map.hpp"
#include "misc/visualizer.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/int32.hpp>
#include <pointcloud_topo/graph.h>
#include <pointcloud_topo/graph_visualizer.hpp>
#include <pointcloud_topo/parallel_bubble_astar.h>

namespace fast_planner {
// Fast Planner Manager
// Key algorithms of mapping and planning are called
struct GcopterConfig {
  std::string mapTopic;
  std::string targetTopic;
  double dilateRadiusSoft, dilateRadiusHard;
  double timeoutRRT;
  double maxVelMag;
  double maxBdrMag = 10000.0; // as good as unlimited, for configs that do not set it
  double maxTiltAngle;
  double minThrust;
  double maxThrust;
  double vehicleMass;
  double gravAcc;
  double horizDrag;
  double vertDrag;
  double parasDrag;
  double speedEps;
  double weightT;
  double WeightSafeT;
  std::vector<double> chiVec;
  double smoothingEps;
  int integralIntervs;
  double relCostTol;
  double corridor_size;
  double yaw_max_vel;
  double yaw_rho_vis;
  double yaw_time_fwd;

  void init(const rclcpp::Node::SharedPtr &nh_priv) {
    epic_ros::getParam(nh_priv, "DilateRadiusSoft", dilateRadiusSoft);
    epic_ros::getParam(nh_priv, "DilateRadiusHard", dilateRadiusHard);
    epic_ros::getParam(nh_priv, "MaxVelMag", maxVelMag);
    epic_ros::getParam(nh_priv, "maxBdrMag", maxBdrMag);
    epic_ros::getParam(nh_priv, "MaxTiltAngle", maxTiltAngle);
    epic_ros::getParam(nh_priv, "MinThrust", minThrust);
    epic_ros::getParam(nh_priv, "MaxThrust", maxThrust);
    epic_ros::getParam(nh_priv, "VehicleMass", vehicleMass);
    epic_ros::getParam(nh_priv, "GravAcc", gravAcc);
    epic_ros::getParam(nh_priv, "HorizDrag", horizDrag);
    epic_ros::getParam(nh_priv, "VertDrag", vertDrag);
    epic_ros::getParam(nh_priv, "ParasDrag", parasDrag);
    epic_ros::getParam(nh_priv, "SpeedEps", speedEps);
    epic_ros::getParam(nh_priv, "WeightT", weightT);
    epic_ros::getParam(nh_priv, "WeightSafeT", WeightSafeT);
    epic_ros::getParam(nh_priv, "ChiVec", chiVec);
    epic_ros::getParam(nh_priv, "SmoothingEps", smoothingEps);
    epic_ros::getParam(nh_priv, "IntegralIntervs", integralIntervs);
    epic_ros::getParam(nh_priv, "RelCostTol", relCostTol);
    epic_ros::getParam(nh_priv, "MaxCorridorSize", corridor_size);
    epic_ros::getParam(nh_priv, "yaw_rho_vis", yaw_rho_vis);
    epic_ros::getParam(nh_priv, "yaw_max_vel", yaw_max_vel);
    epic_ros::getParam(nh_priv, "yaw_time_fwd", yaw_time_fwd);
  }
};

class FastPlannerManager {
  // SECTION stable
public:
  typedef shared_ptr<FastPlannerManager> Ptr;
  FastPlannerManager();
  ~FastPlannerManager();
  void printTimeCost(double time_threhold, double time_cost, string printInfo);

  bool planExploreTraj(const vector<Eigen::Vector3f> &path, bool is_static);
  bool flyToSafeRegion(bool is_static);
  void polyTraj2ROSMsg(traj_utils::msg::PolyTraj &poly_msg, const rclcpp::Time &start_time);
  void polyYawTraj2ROSMsg(traj_utils::msg::PolyTraj &poly_msg, const rclcpp::Time &start_time);

  void initPlanModules(const rclcpp::Node::SharedPtr &nh, ParallelBubbleAstar::Ptr &parallel_path_finder,
                       TopoGraph::Ptr &graph);

  bool checkTrajCollision(double &collision_time);
  bool checkTrajVelocity();

  bool YawTrajOpt(double &start_yaw, double &end_yaw, bool is_static, bool use_shorten_path);
  bool YawTrajwithoutOpt(double &start_yaw, double &end_yaw, bool is_static, bool use_shorten_path);
  void goalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg);
  void posCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg);
  bool YawInterpolationwithoutOpt(double &start, double &end, vector<double> &newYaw,
                                  vector<double> &newDur, double &CompT);
  void YawLookforward(const Trajectory<5> &pos_traj, double &start, double &end,
                      vector<double> &newYaw, vector<double> &newDur, double &CompT);
  void YawLookforwardwithoutOpt(double &start, double &end, vector<double> &newYaw,
                                vector<double> &newDur, double &CompT, bool use_short_path);
  void angleLimite(double &angle);
  void calculateTimelb(const vector<Eigen::Vector3d> &path2next_goal,
                                 const double &current_yaw, const double &goal_yaw, double &time_lb);

  double start_yaw, end_yaw;
  double is_static_yaw = false;

  rclcpp::SubscriptionBase::SharedPtr goal_sub;
  rclcpp::SubscriptionBase::SharedPtr pos_sub;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr yaw_state_pub;

  minco::MINCO_S3NU yaw_traj_opt_;
  LocalTrajData local_data_;
  double max_traj_len_;
  LIOInterface::Ptr lidar_map_interface_;
  unique_ptr<Visualizer> gcopter_viz_;
  unique_ptr<GcopterConfig> gcopter_config_;
  BubbleAstar::Ptr bubble_path_finder_;
  ParallelBubbleAstar::Ptr parallel_path_finder_;
  TopoGraph::Ptr topo_graph_;
  GraphVisualizer::Ptr graph_visualizer_;
  FastSearcher::Ptr fast_searcher_;
  bool use_mid360;
  double max_ray_length;
  double fov_up, fov_down;
  double lidar_pitch;

private:
  /* main planning algorithms & modules */
  shared_ptr<SDFMap> sdf_map_;

  // topology guided optimization

  void findCollisionRange(vector<Eigen::Vector3d> &colli_start, vector<Eigen::Vector3d> &colli_end,
                          vector<Eigen::Vector3d> &start_pts, vector<Eigen::Vector3d> &end_pts);

  Eigen::MatrixXd paramLocalTraj(double start_t, double &dt, double &duration);
  Eigen::MatrixXd reparamLocalTraj(const double &start_t, const double &duration, const double &dt);

public:
  void planYawActMap(const Eigen::Vector3d &start_yaw);
  void test();
  void searchFrontier(const Eigen::Vector3d &p);

private:
  // Benchmark method, local exploration
public:
  bool localExplore(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel, Eigen::Vector3d start_acc,
                    Eigen::Vector3d end_pt);

  // !SECTION
};
} // namespace fast_planner

#endif