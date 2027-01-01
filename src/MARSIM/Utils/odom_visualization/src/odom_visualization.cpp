#include <iostream>
#include <epic_ros/epic_ros.hpp>
#include <Eigen/Core>
#include <Eigen/Eigen>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include "armadillo"
#include "pose_utils.h"
#include <quadrotor_msgs/msg/position_command.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>

using namespace arma;
using namespace std;

static string mesh_resource;
static double color_r, color_g, color_b, color_a, cov_scale, scale;
std::string quad_name;

bool cross_config = false;
bool tf45 = false;
bool cov_pos = false;
bool cov_vel = false;
bool cov_color = false;
bool origin = false;
bool isOriginSet = false;
colvec poseOrigin(6);
int drone_id;
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr posePub;
rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pathPub;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr velPub;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr covPub;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr covVelPub;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr trajPub;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr sensorPub;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr meshPub;
rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr heightPub;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr Vis_ID_publisher;
std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster;
geometry_msgs::msg::PoseStamped poseROS;
nav_msgs::msg::Path pathROS;
visualization_msgs::msg::Marker velROS;
visualization_msgs::msg::Marker covROS;
visualization_msgs::msg::Marker covVelROS;
visualization_msgs::msg::Marker trajROS;
visualization_msgs::msg::Marker sensorROS;
visualization_msgs::msg::Marker meshROS;
sensor_msgs::msg::Range heightROS;
string _frame_id;
string sub_quadpose_topic;
string relative_pose_topic;
string sub_pointcloud_topic;
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_relative_pose;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_sync_lidar;
double init_x, init_y, init_z;
template<class T>
string set_string(T &param_in) {
    stringstream ss;
    ss << param_in;
    string str = ss.str();
    return str;
}
void sendTransform(const colvec &p, const colvec &q, const builtin_interfaces::msg::Time &stamp,
                   const string &parent, const string &child) {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = stamp;
    t.header.frame_id = parent;
    t.child_frame_id = child;
    t.transform.translation.x = p(0);
    t.transform.translation.y = p(1);
    t.transform.translation.z = p(2);
    t.transform.rotation.w = q(0);
    t.transform.rotation.x = q(1);
    t.transform.rotation.y = q(2);
    t.transform.rotation.z = q(3);
    broadcaster->sendTransform(t);
}
void VisualizeDroneID(const std_msgs::msg::Header &header, const Eigen::Vector3d &posi) {
    visualization_msgs::msg::Marker vis_drone_id;
    vis_drone_id.header = header;
    vis_drone_id.action = visualization_msgs::msg::Marker::ADD;
    vis_drone_id.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    vis_drone_id.id = drone_id;
    vis_drone_id.color.a = 1.0; // Don't forget to set the alpha!
    vis_drone_id.color.r = 1.0;
    vis_drone_id.color.g = 1.0;
    vis_drone_id.color.b = 1.0;
    vis_drone_id.scale.x = 0.4;
    vis_drone_id.scale.y = 0.4;
    vis_drone_id.scale.z = 0.4;

    vis_drone_id.pose.position.x = posi(0);
    vis_drone_id.pose.position.y = posi(1) + 0.5;
    vis_drone_id.pose.position.z = posi(2);
    vis_drone_id.pose.orientation.x = 0.0;
    vis_drone_id.pose.orientation.y = 0.0;
    vis_drone_id.pose.orientation.z = 0.0;
    vis_drone_id.pose.orientation.w = 1.0;

    vis_drone_id.text = "UAV" + to_string(drone_id);
    Vis_ID_publisher->publish(vis_drone_id);
}

void odom_callback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg) {
    if (msg->header.frame_id == string("null")) return;
    colvec pose(6);
    pose(0) = msg->pose.pose.position.x;
    pose(1) = msg->pose.pose.position.y;
    pose(2) = msg->pose.pose.position.z;
    colvec q(4);
    q(0) = msg->pose.pose.orientation.w;
    q(1) = msg->pose.pose.orientation.x;
    q(2) = msg->pose.pose.orientation.y;
    q(3) = msg->pose.pose.orientation.z;
    pose.rows(3, 5) = R_to_ypr(quaternion_to_R(q));
    colvec vel(3);
    vel(0) = msg->twist.twist.linear.x;
    vel(1) = msg->twist.twist.linear.y;
    vel(2) = msg->twist.twist.linear.z;

    if (origin && !isOriginSet) {
        isOriginSet = true;
        poseOrigin = pose;
    }
    if (origin) {
        vel = trans(ypr_to_R(pose.rows(3, 5))) * vel;
        pose = pose_update(pose_inverse(poseOrigin), pose);
        vel = ypr_to_R(pose.rows(3, 5)) * vel;
    }

    // Pose
    poseROS.header = msg->header;
    poseROS.header.stamp = msg->header.stamp;
    poseROS.header.frame_id = string("world");
    poseROS.pose.position.x = pose(0);
    poseROS.pose.position.y = pose(1);
    poseROS.pose.position.z = pose(2);
    q = R_to_quaternion(ypr_to_R(pose.rows(3, 5)));
    poseROS.pose.orientation.w = q(0);
    poseROS.pose.orientation.x = q(1);
    poseROS.pose.orientation.y = q(2);
    poseROS.pose.orientation.z = q(3);
    posePub->publish(poseROS);


    Eigen::Vector3d posi(pose(0), pose(1), pose(2));
    VisualizeDroneID(poseROS.header, posi);

    // Velocity
    colvec yprVel(3);
    yprVel(0) = atan2(vel(1), vel(0));
    yprVel(1) = -atan2(vel(2), norm(vel.rows(0, 1), 2));
    yprVel(2) = 0;
    q = R_to_quaternion(ypr_to_R(yprVel));
    velROS.header.frame_id = string("world");
    velROS.header.stamp = msg->header.stamp;
    velROS.ns = string("velocity");
    velROS.id = 0;
    velROS.type = visualization_msgs::msg::Marker::ARROW;
    velROS.action = visualization_msgs::msg::Marker::ADD;
    velROS.pose.position.x = pose(0);
    velROS.pose.position.y = pose(1);
    velROS.pose.position.z = pose(2);
    velROS.pose.orientation.w = q(0);
    velROS.pose.orientation.x = q(1);
    velROS.pose.orientation.y = q(2);
    velROS.pose.orientation.z = q(3);
    velROS.scale.x = norm(vel, 2);
    velROS.scale.y = 0.05;
    velROS.scale.z = 0.05;
    velROS.color.a = 1.0;
    velROS.color.r = color_r;
    velROS.color.g = color_g;
    velROS.color.b = color_b;
    velPub->publish(velROS);


    // Path
    const rclcpp::Time stamp = msg->header.stamp;
    static rclcpp::Time first_odom_time = stamp;
    static rclcpp::Time prevt = stamp;
    if ((stamp - prevt).seconds() > 0.1 && (stamp - first_odom_time).seconds() > 2.0) {
        prevt = stamp;
        geometry_msgs::msg::PoseStamped pose_lidar;
        pathROS.header = poseROS.header;
        pose_lidar = poseROS;
        pose_lidar.pose.position.x -= init_x;
        pose_lidar.pose.position.y -= init_y;
        pose_lidar.pose.position.z -= init_z;
        pathROS.poses.push_back(pose_lidar);
        pathROS.header.frame_id = quad_name + "world";
        pathPub->publish(pathROS);
    }

    // Covariance color
    double r = 1;
    double g = 1;
    double b = 1;
    bool G = msg->twist.covariance[33];
    bool V = msg->twist.covariance[34];
    bool L = msg->twist.covariance[35];
    if (cov_color) {
        r = G;
        g = V;
        b = L;
    }

    // Covariance Position
    if (cov_pos) {
        mat P(6, 6);
        for (int j = 0; j < 6; j++)
            for (int i = 0; i < 6; i++)
                P(i, j) = msg->pose.covariance[i + j * 6];
        colvec eigVal;
        mat eigVec;
        eig_sym(eigVal, eigVec, P.submat(0, 0, 2, 2));
        if (det(eigVec) < 0) {
            for (int k = 0; k < 3; k++) {
                mat eigVecRev = eigVec;
                eigVecRev.col(k) *= -1;
                if (det(eigVecRev) > 0) {
                    eigVec = eigVecRev;
                    break;
                }
            }
        }
        covROS.header.frame_id = string("world");
        covROS.header.stamp = msg->header.stamp;
        covROS.ns = string("covariance");
        covROS.id = 0;
        covROS.type = visualization_msgs::msg::Marker::SPHERE;
        covROS.action = visualization_msgs::msg::Marker::ADD;
        covROS.pose.position.x = pose(0);
        covROS.pose.position.y = pose(1);
        covROS.pose.position.z = pose(2);
        q = R_to_quaternion(eigVec);
        covROS.pose.orientation.w = q(0);
        covROS.pose.orientation.x = q(1);
        covROS.pose.orientation.y = q(2);
        covROS.pose.orientation.z = q(3);
        covROS.scale.x = sqrt(eigVal(0)) * cov_scale;
        covROS.scale.y = sqrt(eigVal(1)) * cov_scale;
        covROS.scale.z = sqrt(eigVal(2)) * cov_scale;
        covROS.color.a = 0.4;
        covROS.color.r = r * 0.5;
        covROS.color.g = g * 0.5;
        covROS.color.b = b * 0.5;
        covPub->publish(covROS);
    }

    // Covariance Velocity
    if (cov_vel) {
        mat P(3, 3);
        for (int j = 0; j < 3; j++)
            for (int i = 0; i < 3; i++)
                P(i, j) = msg->twist.covariance[i + j * 6];
        mat R = ypr_to_R(pose.rows(3, 5));
        P = R * P * trans(R);
        colvec eigVal;
        mat eigVec;
        eig_sym(eigVal, eigVec, P);
        if (det(eigVec) < 0) {
            for (int k = 0; k < 3; k++) {
                mat eigVecRev = eigVec;
                eigVecRev.col(k) *= -1;
                if (det(eigVecRev) > 0) {
                    eigVec = eigVecRev;
                    break;
                }
            }
        }
        covVelROS.header.frame_id = string("world");
        covVelROS.header.stamp = msg->header.stamp;
        covVelROS.ns = string("covariance_velocity");
        covVelROS.id = 0;
        covVelROS.type = visualization_msgs::msg::Marker::SPHERE;
        covVelROS.action = visualization_msgs::msg::Marker::ADD;
        covVelROS.pose.position.x = pose(0);
        covVelROS.pose.position.y = pose(1);
        covVelROS.pose.position.z = pose(2);
        q = R_to_quaternion(eigVec);
        covVelROS.pose.orientation.w = q(0);
        covVelROS.pose.orientation.x = q(1);
        covVelROS.pose.orientation.y = q(2);
        covVelROS.pose.orientation.z = q(3);
        covVelROS.scale.x = sqrt(eigVal(0)) * cov_scale;
        covVelROS.scale.y = sqrt(eigVal(1)) * cov_scale;
        covVelROS.scale.z = sqrt(eigVal(2)) * cov_scale;
        covVelROS.color.a = 0.4;
        covVelROS.color.r = r;
        covVelROS.color.g = g;
        covVelROS.color.b = b;
        covVelPub->publish(covVelROS);
    }

    // Color Coded Trajectory
    static colvec ppose = pose;
    static rclcpp::Time pt = msg->header.stamp;
    rclcpp::Time t = msg->header.stamp;
    if ((t - pt).seconds() > 0.5) {
        trajROS.header.frame_id = string("world");
        trajROS.header.stamp = epic_ros::now();
        trajROS.ns = string("trajectory");
        trajROS.type = visualization_msgs::msg::Marker::LINE_LIST;
        trajROS.action = visualization_msgs::msg::Marker::ADD;
        trajROS.pose.position.x = 0;
        trajROS.pose.position.y = 0;
        trajROS.pose.position.z = 0;
        trajROS.pose.orientation.w = 1;
        trajROS.pose.orientation.x = 0;
        trajROS.pose.orientation.y = 0;
        trajROS.pose.orientation.z = 0;
        trajROS.scale.x = 0.1;
        trajROS.scale.y = 0;
        trajROS.scale.z = 0;
        trajROS.color.r = 0.0;
        trajROS.color.g = 1.0;
        trajROS.color.b = 0.0;
        trajROS.color.a = 0.8;
        geometry_msgs::msg::Point p;
        p.x = ppose(0);
        p.y = ppose(1);
        p.z = ppose(2);
        trajROS.points.push_back(p);
        p.x = pose(0);
        p.y = pose(1);
        p.z = pose(2);
        trajROS.points.push_back(p);
        std_msgs::msg::ColorRGBA color;
        color.r = r;
        color.g = g;
        color.b = b;
        color.a = 1;
        trajROS.colors.push_back(color);
        trajROS.colors.push_back(color);
        ppose = pose;
        pt = t;
        trajPub->publish(trajROS);
    }

    // Sensor availability
    sensorROS.header.frame_id = string("world");
    sensorROS.header.stamp = msg->header.stamp;
    sensorROS.ns = string("sensor");
    sensorROS.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    sensorROS.action = visualization_msgs::msg::Marker::ADD;
    sensorROS.pose.position.x = pose(0);
    sensorROS.pose.position.y = pose(1);
    sensorROS.pose.position.z = pose(2) + 1.0;
    sensorROS.pose.orientation.w = q(0);
    sensorROS.pose.orientation.x = q(1);
    sensorROS.pose.orientation.y = q(2);
    sensorROS.pose.orientation.z = q(3);
    string strG = G ? string(" GPS ") : string("");
    string strV = V ? string(" Vision ") : string("");
    string strL = L ? string(" Laser ") : string("");
    sensorROS.text = "| " + strG + strV + strL + " |";
    sensorROS.color.a = 1.0;
    sensorROS.color.r = 1.0;
    sensorROS.color.g = 1.0;
    sensorROS.color.b = 1.0;
    sensorROS.scale.z = 0.5;
    sensorPub->publish(sensorROS);

    // Laser height measurement
    double H = msg->twist.covariance[32];
    heightROS.header.frame_id = string("height");
    heightROS.header.stamp = msg->header.stamp;
    heightROS.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
    heightROS.field_of_view = 5.0 * M_PI / 180.0;
    heightROS.min_range = -100;
    heightROS.max_range = 100;
    heightROS.range = H;
    heightPub->publish(heightROS);

    // Mesh model
    meshROS.header.frame_id = _frame_id;
    meshROS.header.stamp = msg->header.stamp;
    meshROS.ns = "mesh";
    meshROS.id = 0;
    meshROS.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
    meshROS.action = visualization_msgs::msg::Marker::ADD;
    meshROS.pose.position.x = msg->pose.pose.position.x;
    meshROS.pose.position.y = msg->pose.pose.position.y;
    meshROS.pose.position.z = msg->pose.pose.position.z;
    q(0) = msg->pose.pose.orientation.w;
    q(1) = msg->pose.pose.orientation.x;
    q(2) = msg->pose.pose.orientation.y;
    q(3) = msg->pose.pose.orientation.z;
    if (cross_config) {
        colvec ypr = R_to_ypr(quaternion_to_R(q));
        ypr(0) += 45.0 * PI / 180.0;
        q = R_to_quaternion(ypr_to_R(ypr));
    }
    meshROS.pose.orientation.w = q(0);
    meshROS.pose.orientation.x = q(1);
    meshROS.pose.orientation.y = q(2);
    meshROS.pose.orientation.z = q(3);
    meshROS.scale.x = scale;
    meshROS.scale.y = scale;
    meshROS.scale.z = scale;
    meshROS.color.a = color_a;
    meshROS.color.r = color_r;
    meshROS.color.g = color_g;
    meshROS.color.b = color_b;
    meshROS.mesh_resource = mesh_resource;
    meshPub->publish(meshROS);

    // TF for raw sensor visualization
    if (tf45) {
        const colvec zero = zeros<colvec>(3);
        colvec y45 = zeros<colvec>(3);
        y45(0) = 45.0 * M_PI / 180;
        const colvec q45 = R_to_quaternion(ypr_to_R(y45));
        colvec p90 = zeros<colvec>(3);
        p90(1) = 90.0 * M_PI / 180;
        const colvec q90 = R_to_quaternion(ypr_to_R(p90));

        sendTransform(pose.rows(0, 2), q, msg->header.stamp, "world", "base");
        sendTransform(zero, q45, msg->header.stamp, "base", "laser");
        sendTransform(zero, q45, msg->header.stamp, "base", "vision");
        sendTransform(zero, q90, msg->header.stamp, "base", "height");
    }
}

void cmd_callback(const quadrotor_msgs::msg::PositionCommand &cmd) {
    if (cmd.header.frame_id == string("null")) return;

    colvec pose(6);
    pose(0) = cmd.position.x;
    pose(1) = cmd.position.y;
    pose(2) = cmd.position.z;
    colvec q(4);
    q(0) = 1.0;
    q(1) = 0.0;
    q(2) = 0.0;
    q(3) = 0.0;
    pose.rows(3, 5) = R_to_ypr(quaternion_to_R(q));

    // Mesh model
    meshROS.header.frame_id = _frame_id;
    meshROS.header.stamp = cmd.header.stamp;
    meshROS.ns = "mesh";
    meshROS.id = 0;
    meshROS.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
    meshROS.action = visualization_msgs::msg::Marker::ADD;
    meshROS.pose.position.x = cmd.position.x;
    meshROS.pose.position.y = cmd.position.y;
    meshROS.pose.position.z = cmd.position.z;

    if (cross_config) {
        colvec ypr = R_to_ypr(quaternion_to_R(q));
        ypr(0) += 45.0 * PI / 180.0;
        q = R_to_quaternion(ypr_to_R(ypr));
    }
    meshROS.pose.orientation.w = q(0);
    meshROS.pose.orientation.x = q(1);
    meshROS.pose.orientation.y = q(2);
    meshROS.pose.orientation.z = q(3);
    meshROS.scale.x = 2.0;
    meshROS.scale.y = 2.0;
    meshROS.scale.z = 2.0;
    meshROS.color.a = color_a;
    meshROS.color.r = color_r;
    meshROS.color.g = color_g;
    meshROS.color.b = color_b;
    meshROS.mesh_resource = mesh_resource;
    meshPub->publish(meshROS);
}

void Syncallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg_me, const nav_msgs::msg::Odometry::ConstSharedPtr &msg_other,
                 const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg_pcl) {
    geometry_msgs::msg::PoseStamped relative_pose;
    relative_pose.header = msg_me->header;

    Eigen::Matrix3d relative_rotation, rot_me, rot_other;
    Eigen::Vector3d relative_posistion, position_me, position_other;
    rot_me = Eigen::Quaterniond(msg_me->pose.pose.orientation.w, msg_me->pose.pose.orientation.x,
                                msg_me->pose.pose.orientation.y, msg_me->pose.pose.orientation.z).matrix();
    rot_other = Eigen::Quaterniond(msg_other->pose.pose.orientation.w, msg_other->pose.pose.orientation.x,
                                   msg_other->pose.pose.orientation.y, msg_other->pose.pose.orientation.z).matrix();

    position_me = Eigen::Vector3d(msg_me->pose.pose.position.x, msg_me->pose.pose.position.y,
                                  msg_me->pose.pose.position.z);
    position_other = Eigen::Vector3d(msg_other->pose.pose.position.x, msg_other->pose.pose.position.y,
                                     msg_other->pose.pose.position.z);
    //Compute relative pose
    relative_rotation = rot_me.transpose() * rot_other;
    relative_posistion = rot_me.transpose() * (position_other - position_me);

    relative_pose.pose.position.x = relative_posistion(0);
    relative_pose.pose.position.y = relative_posistion(1);
    relative_pose.pose.position.z = relative_posistion(2);

    Eigen::Quaterniond relative_quat(relative_rotation);
    relative_pose.pose.orientation.w = relative_quat.w();
    relative_pose.pose.orientation.x = relative_quat.x();
    relative_pose.pose.orientation.y = relative_quat.y();
    relative_pose.pose.orientation.z = relative_quat.z();
    pub_relative_pose->publish(relative_pose);

    sensor_msgs::msg::PointCloud2 pcl_sync;
    pcl_sync = *msg_pcl;
    pub_sync_lidar->publish(pcl_sync);
}




int main(int argc, char **argv) {
    auto n = epic_ros::init(argc, argv, "odom_visualization");

    epic_ros::param(n, "mesh_resource", mesh_resource,
            std::string("package://odom_visualization/meshes/yunque.dae"));
    epic_ros::param(n, "color.r", color_r, 1.0);
    epic_ros::param(n, "color.g", color_g, 0.0);
    epic_ros::param(n, "color.b", color_b, 0.0);
    epic_ros::param(n, "color.a", color_a, 1.0);
    epic_ros::param(n, "origin", origin, false);
    epic_ros::param(n, "robot_scale", scale, 2.0);
    epic_ros::param(n, "frame_id", _frame_id, string("world"));
    epic_ros::param(n, "cross_config", cross_config, false);
    epic_ros::param(n, "tf45", tf45, false);
    epic_ros::param(n, "covariance_scale", cov_scale, 100.0);
    epic_ros::param(n, "covariance_position", cov_pos, false);
    epic_ros::param(n, "covariance_velocity", cov_vel, false);
    epic_ros::param(n, "covariance_color", cov_color, false);
    epic_ros::param(n, "drone_id", drone_id, 0);
    epic_ros::param(n, "quadrotor_name", quad_name, std::string("quadrotor"));
    epic_ros::param(n, "pose_topic_sub", sub_quadpose_topic, string(""));
    epic_ros::param(n, "relative_pose_topic", relative_pose_topic, string(""));
    epic_ros::param(n, "sub_pointcloud_topic", sub_pointcloud_topic, string(""));
    epic_ros::param(n, "init_x", init_x, 0.0);
    epic_ros::param(n, "init_y", init_y, 0.0);
    epic_ros::param(n, "init_z", init_z, 0.0);


    auto sub_odom = n->create_subscription<nav_msgs::msg::Odometry>("~/odom", 1000, odom_callback);
    auto sub_cmd = n->create_subscription<quadrotor_msgs::msg::PositionCommand>("~/cmd", 1000, cmd_callback);

    // Relative pose to another drone. Only set up when a second drone is configured.
    typedef message_filters::sync_policies::ApproximateTime<nav_msgs::msg::Odometry, nav_msgs::msg::Odometry, sensor_msgs::msg::PointCloud2> MySyncPolicy;
    message_filters::Subscriber<nav_msgs::msg::Odometry> sub_quadstate_me, sub_quadstate_other;
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> sub_pointcloud;
    std::unique_ptr<message_filters::Synchronizer<MySyncPolicy>> sync;
    if (!sub_quadpose_topic.empty() && !relative_pose_topic.empty() && !sub_pointcloud_topic.empty()) {
        pub_relative_pose = n->create_publisher<geometry_msgs::msg::PoseStamped>(relative_pose_topic, 1000);
        pub_sync_lidar = n->create_publisher<sensor_msgs::msg::PointCloud2>("~/" + quad_name + "/sensor_cloud_sync", 1000);
        const auto qos = rclcpp::QoS(1000).get_rmw_qos_profile();
        sub_quadstate_me.subscribe(n, "~/odom", qos);
        sub_quadstate_other.subscribe(n, sub_quadpose_topic, qos);
        sub_pointcloud.subscribe(n, sub_pointcloud_topic, qos);
        sync = std::make_unique<message_filters::Synchronizer<MySyncPolicy>>(
                MySyncPolicy(1000), sub_quadstate_me, sub_quadstate_other, sub_pointcloud);
        sync->registerCallback(&Syncallback);
    }

    posePub = n->create_publisher<geometry_msgs::msg::PoseStamped>("~/pose", epic_ros::latched());
    pathPub = n->create_publisher<nav_msgs::msg::Path>("~/path", epic_ros::latched());
    velPub = n->create_publisher<visualization_msgs::msg::Marker>("~/velocity", epic_ros::latched());
    covPub = n->create_publisher<visualization_msgs::msg::Marker>("~/covariance", epic_ros::latched());
    covVelPub = n->create_publisher<visualization_msgs::msg::Marker>("~/covariance_velocity", epic_ros::latched());
    trajPub = n->create_publisher<visualization_msgs::msg::Marker>("~/trajectory", epic_ros::latched());
    sensorPub = n->create_publisher<visualization_msgs::msg::Marker>("~/sensor", epic_ros::latched());
    meshPub = n->create_publisher<visualization_msgs::msg::Marker>("~/robot", epic_ros::latched());
    heightPub = n->create_publisher<sensor_msgs::msg::Range>("~/" + quad_name + "height", epic_ros::latched());
    Vis_ID_publisher = n->create_publisher<visualization_msgs::msg::Marker>("~/drone_id", 1000);
    broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(n);

    epic_ros::spinAndExit(n);
}
