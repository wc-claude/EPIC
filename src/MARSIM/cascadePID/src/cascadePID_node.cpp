
#include <nav_msgs/msg/odometry.hpp>
#include <epic_ros/epic_ros.hpp>
#include <cascadePID.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>

using namespace std;
using namespace Eigen;

rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr control_RPM_pub;

Vector3d pos_des,vel_des,acc_des;
double yaw_des = 0.0;
cascadePID quad_PID(20);

rclcpp::Time t_init = epic_ros::zeroTime(), t2 = epic_ros::zeroTime();

nav_msgs::msg::Odometry current_odom, last_odom;
int first_odom_flag = 0;
void Odom_callback(const nav_msgs::msg::Odometry& odom)
{
    if(first_odom_flag == 1)
    {
        last_odom = current_odom;
    }else{
        first_odom_flag = 1;
    }
    current_odom = odom;
    // RCLCPP_INFO(epic_ros::logger(), "current odom received");
}

geometry_msgs::msg::PoseStamped pose_cmd;
int control_flag = 0;
void cmd_callback(const geometry_msgs::msg::PoseStamped& msg)
{
    pose_cmd = msg;
    control_flag = 1;
}

void fuel_position_cmd_callback(const quadrotor_msgs::msg::PositionCommand::ConstSharedPtr& cmd) {
  pos_des = Eigen::Vector3d(cmd->position.x, cmd->position.y, cmd->position.z);
  vel_des = Eigen::Vector3d(cmd->velocity.x, cmd->velocity.y, cmd->velocity.z);
  acc_des = Eigen::Vector3d(cmd->acceleration.x, cmd->acceleration.y, cmd->acceleration.z);

  yaw_des = cmd->yaw;
}

void run_control()
{

    
        if(first_odom_flag == 1) 
        {

        // RCLCPP_INFO(epic_ros::logger(), "start running controller");

        //run controller
        Vector3d current_euler;
        Eigen::Quaterniond quaternion_temp(current_odom.pose.pose.orientation.w, current_odom.pose.pose.orientation.x\
                                        , current_odom.pose.pose.orientation.y, current_odom.pose.pose.orientation.z);
        Vector3d current_pos, current_vel;
        current_pos << current_odom.pose.pose.position.x, current_odom.pose.pose.position.y, current_odom.pose.pose.position.z;
        current_vel << current_odom.twist.twist.linear.x, current_odom.twist.twist.linear.y, current_odom.twist.twist.linear.z; 
        quad_PID.FeedbackInput(current_pos, current_vel, quaternion_temp);
        // RCLCPP_INFO(epic_ros::logger(), "current_pos = %f,%f,%f",current_pos(0),current_pos(1),current_pos(2));
        Eigen::Vector3d eulerAngle_des;
        eulerAngle_des << 0.1,0.1,0.0;
        // quad_PID.setAngledes(eulerAngle_des);

        // RCLCPP_INFO(epic_ros::logger(), "set des angle");

        if(control_flag == 1)
        {
            pos_des << pose_cmd.pose.position.x, pose_cmd.pose.position.y, pose_cmd.pose.position.z;
            
            Eigen::Quaterniond q_des(pose_cmd.pose.orientation.w, pose_cmd.pose.orientation.x\
                                        , pose_cmd.pose.orientation.y, pose_cmd.pose.orientation.z);
            Eigen::Matrix3d R_des;
            R_des = q_des.matrix();
            Eigen::Vector3d x_body;
            x_body << 1,0,0;
            x_body = R_des * x_body;

            yaw_des = atan2(x_body(1),x_body(0));//pose_cmd.pose.orientation.z
            t2 = epic_ros::now();
            // yaw_des = 3.1415926;//20.8 * (t2-t_init).seconds()
        }
        
        quad_PID.setOdomdes(pos_des,vel_des,acc_des, yaw_des);

        // RCLCPP_INFO(epic_ros::logger(), "set des odom");

        quad_PID.RunController();
        Eigen::Vector3d Torque_des;
        Torque_des = quad_PID.getTorquedes();
        // RCLCPP_INFO(epic_ros::logger(), "Torque_des = %f,%f,%f",Torque_des(0),Torque_des(1),Torque_des(2));
        Vector4d RPM_output;
        RPM_output = quad_PID.getRPMoutputs();
        // RCLCPP_INFO(epic_ros::logger(), "RPM_output = %f,%f,%f,%f",RPM_output(0),RPM_output(1),RPM_output(2),RPM_output(3));

        std_msgs::msg::Float32MultiArray rpm_array;
        float rpm_data[4];
        rpm_data[0] = RPM_output(0);
        rpm_data[1] = RPM_output(1);
        rpm_data[2] = RPM_output(2);
        rpm_data[3] = RPM_output(3);
        // rpm_array.data = rpm_data;
        rpm_array.data.clear();
        rpm_array.data.push_back(RPM_output(0));
        rpm_array.data.push_back(RPM_output(1));
        rpm_array.data.push_back(RPM_output(2));
        rpm_array.data.push_back(RPM_output(3));
        control_RPM_pub->publish(rpm_array);

        }
}

int main(int argc, char** argv)
{
    auto n = epic_ros::init(argc, argv, "cascade_PID");


    double init_x, init_y, init_z;
    double init_yaw;
    double controller_rate,angle_stable_time,damping_ratio;
    int drone_id;
    std::string quad_name;
    epic_ros::param(n, "init_state_x", init_x, 0.0);
    epic_ros::param(n, "init_state_y", init_y, 0.0);
    epic_ros::param(n, "init_state_z", init_z, 1.0);
    epic_ros::param(n, "init_state_yaw", init_yaw, 1.0);
    init_yaw = init_yaw / 180.0 * M_PI;
    yaw_des = init_yaw;
    epic_ros::param(n, "controller_rate", controller_rate, 200.0);
    epic_ros::param(n, "quadrotor_name", quad_name, std::string("quadrotor"));
    epic_ros::param(n, "angle_stable_time", angle_stable_time, 0.1);
    epic_ros::param(n, "damping_ratio", damping_ratio, 0.7);
    epic_ros::param(n, "drone_id", drone_id, 0);

    control_RPM_pub = n->create_publisher<std_msgs::msg::Float32MultiArray>("~/cmd_RPM", 100);
    auto odom_sub = epic_ros::subscribeAll<nav_msgs::msg::Odometry>(
        n, "~/odom", 100, [](const nav_msgs::msg::Odometry::ConstSharedPtr &msg) { Odom_callback(*msg); });
    auto cmd_sub = n->create_subscription<geometry_msgs::msg::PoseStamped>("~/cmd_pose", 100, cmd_callback);
    auto position_cmd_sub_ = epic_ros::subscribeAll<quadrotor_msgs::msg::PositionCommand>(
        n, "~/position_cmd", 10, fuel_position_cmd_callback);

    quad_PID.setdroneid(drone_id);

    auto controller_timer = epic_ros::createTimer(n, 1.0/controller_rate, run_control);

    Matrix3d Internal_mat;
    Internal_mat << 2.64e-3,0,0,
                    0,2.64e-3,0,
                    0,0,4.96e-3;
    double arm_length = 0.22;
    double k_F = 8.98132e-9;
    k_F = 3.0*k_F;
    double mass = 1.9;

    // cascadePID quad_PID(controller_rate);
    quad_PID.setrate(controller_rate);
    quad_PID.setInternal(mass, Internal_mat, arm_length, k_F);
    quad_PID.setParam(angle_stable_time,damping_ratio);

    rclcpp::Rate rate(controller_rate);
    rate.sleep();

        pos_des << init_x,init_y,init_z;
        vel_des << 0,0,0;
        acc_des << 0,0,0;

    t_init = epic_ros::now();

    epic_ros::spinAndExit(n);
}