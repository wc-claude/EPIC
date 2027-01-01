
#include <nav_msgs/msg/odometry.hpp>
#include <epic_ros/epic_ros.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <quadrotor_dynamics.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

using namespace std;
using namespace Eigen;

std_msgs::msg::Float32MultiArray RPM_msg;
Vector4d RPM_input = Vector4d::Zero();
void RPMCallbck(const std_msgs::msg::Float32MultiArray& msg)
{
    RPM_msg = msg;
    RPM_input<< RPM_msg.data[0], RPM_msg.data[1],RPM_msg.data[2],RPM_msg.data[3];
}

int main(int argc, char** argv)
{
    auto n = epic_ros::init(argc, argv, "quadrotor_dynamics");


    double init_x, init_y, init_z,mass;
    double simulation_rate;
    std::string quad_name;
    epic_ros::param(n, "mass", mass, 0.9);
    epic_ros::param(n, "init_state_x", init_x, 0.0);
    epic_ros::param(n, "init_state_y", init_y, 0.0);
    epic_ros::param(n, "init_state_z", init_z, 1.0);
    epic_ros::param(n, "simulation_rate", simulation_rate, 200.0);
    epic_ros::param(n, "quadrotor_name", quad_name, std::string("quadrotor"));

    auto odom_pub = n->create_publisher<nav_msgs::msg::Odometry>("~/odom", 100);
    auto imu_pub = n->create_publisher<sensor_msgs::msg::Imu>("~/imu", 10);
    // auto cmd_sub = n.subscribe("cmd", 100, &cmd_callback, ros::TransportHints().tcpNoDelay());
    auto rpm_sub = epic_ros::subscribeAll<std_msgs::msg::Float32MultiArray>(
        n, "~/cmd_RPM", 100, [](const std_msgs::msg::Float32MultiArray::ConstSharedPtr &msg) { RPMCallbck(*msg); });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(n);


    Matrix3d Internal_mat;
    Internal_mat << 2.64e-3,0,0,
                    0,2.64e-3,0,
                    0,0,4.96e-3;
    quadrotor_dynamics quadrotor(mass, Internal_mat);

    Vector3d init_pos;
    Vector4d init_q, actuator;
    init_pos << init_x, init_y, init_z;
    init_q << 1,0,0.0,0.0;
    quadrotor.init(init_pos , init_q);
    actuator << 0.0,0.0,0.0,0.0;
    // quadrotor.setActuatoroutput(actuator);

    rclcpp::Rate rate(simulation_rate);
    rate.sleep();

    rclcpp::Time last_time = epic_ros::now();
    while(rclcpp::ok())
    {
        executor.spin_some();
        RCLCPP_DEBUG(epic_ros::logger(), "RPM_input = %.2f,%.2f,%.2f,%.2f",RPM_input(0),RPM_input(1),RPM_input(2),RPM_input(3));
        quadrotor.setRPM(RPM_input);

        rclcpp::Time now_time = epic_ros::now();
        // RCLCPP_INFO(epic_ros::logger(), "dt = %lf", (now_time-last_time).seconds());
        quadrotor.step_forward((now_time-last_time).seconds());
        last_time = now_time;

        //publish odometry
        nav_msgs::msg::Odometry odom;
        odom.header.frame_id = "world";
        odom.header.stamp = now_time;
        Vector3d pos,vel,acc,angular_vel,angular_vel_world;
        pos = quadrotor.getPos();
        vel = quadrotor.getVel();
        acc = quadrotor.getAcc();
        angular_vel = quadrotor.getAngularVel();
        Vector4d quat;
        quat = quadrotor.getQuat();
        const Matrix3d R_body2world = quadrotor.getR();
        angular_vel_world = R_body2world*angular_vel;
        odom.pose.pose.position.x = pos(0);
        odom.pose.pose.position.y = pos(1);
        odom.pose.pose.position.z = pos(2);
        odom.pose.pose.orientation.w = quat(0);
        odom.pose.pose.orientation.x = quat(1);
        odom.pose.pose.orientation.y = quat(2);
        odom.pose.pose.orientation.z = quat(3);
        odom.twist.twist.linear.x = vel(0);
        odom.twist.twist.linear.y = vel(1);
        odom.twist.twist.linear.z = vel(2);
        odom.twist.twist.angular.x = angular_vel_world(0);
        odom.twist.twist.angular.y = angular_vel_world(1);
        odom.twist.twist.angular.z = angular_vel_world(2);
        odom_pub->publish(odom);

        RCLCPP_DEBUG(epic_ros::logger(), "Odom = %f,%f,%f, %f,%f,%f,%f",pos(0),pos(1),pos(2),quat(0),quat(1),quat(2),quat(3));

        //imu generate
        sensor_msgs::msg::Imu imu_msg;
        imu_msg.header.frame_id = quad_name;
        imu_msg.header.stamp = now_time;
        imu_msg.orientation.w = quat(0);
        imu_msg.orientation.x = quat(1);
        imu_msg.orientation.y = quat(2);
        imu_msg.orientation.z = quat(3);
        imu_msg.angular_velocity.x = angular_vel(0);
        imu_msg.angular_velocity.y = angular_vel(1);
        imu_msg.angular_velocity.z = angular_vel(2);
        acc = R_body2world.inverse() * (acc + Eigen::Vector3d(0,0,-9.8));
        imu_msg.linear_acceleration.x = acc(0);
        imu_msg.linear_acceleration.y = acc(1);
        imu_msg.linear_acceleration.z = acc(2);
        imu_pub->publish(imu_msg);

        rate.sleep();
    }

    return 0;
  
}