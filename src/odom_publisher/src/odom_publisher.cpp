#include <chrono>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "std_msgs/msg/string.hpp"    
#include <cmath>           
#include <mutex>
#include "sensor_msgs/msg/joint_state.hpp"

using std::placeholders::_1;

class OdomPublisher : public rclcpp::Node
{
public:
    OdomPublisher() : Node("odom_publisher")
    {
        // Declare parameters
        this->declare_parameter("wheel_radius", 0.033);
        this->declare_parameter("wheel_base", 0.160);
        this->declare_parameter("ticks_per_rev", 2048);
        this->declare_parameter("frame_id", "odom");
        this->declare_parameter("child_frame_id", "base_link");
        this->declare_parameter<double>("publish_rate", 50.0);
        this->declare_parameter("encoder_topic", "/wheel_encoder");
        this->declare_parameter("pose_covariance_diagonal", std::vector<double>{0.01, 0.01, 0.0, 0.0, 0.0, 0.03});
        this->declare_parameter("twist_covariance_diagonal", std::vector<double>{0.01, 0.0, 0.0, 0.0, 0.0, 0.03});
        this->declare_parameter("debug_mode", false);
        this->declare_parameter("publish_joint_states", false);

        // Get parameters
        wheel_radius_ = this->get_parameter("wheel_radius").as_double();
        wheel_base_ = this->get_parameter("wheel_base").as_double();
        ticks_per_rev_ = this->get_parameter("ticks_per_rev").as_int();
        frame_id_ = this->get_parameter("frame_id").as_string();
        child_frame_id_ = this->get_parameter("child_frame_id").as_string();
        publish_rate_ = this->get_parameter("publish_rate").as_double();
        publish_joint_states_ = this->get_parameter("publish_joint_states").as_bool();
        encoder_topic_ = this->get_parameter("encoder_topic").as_string();
        pose_covariance_diagonal_ = this->get_parameter("pose_covariance_diagonal").as_double_array();
        twist_covariance_diagonal_ = this->get_parameter("twist_covariance_diagonal").as_double_array();
        debug_mode_ = this->get_parameter("debug_mode").as_bool();

        RCLCPP_INFO(this->get_logger(), "Encoder topic: %s", encoder_topic_.c_str());
        RCLCPP_INFO(this->get_logger(), "Odometry frame: %s -> %s", frame_id_.c_str(), child_frame_id_.c_str());
        RCLCPP_INFO(this->get_logger(), "Wheel radius: %.3f m, Wheel base: %.3f m", wheel_radius_, wheel_base_);
        RCLCPP_INFO(this->get_logger(), "Publish rate: %.1f Hz", publish_rate_);
        RCLCPP_INFO(this->get_logger(), "Publish joint states: %s", publish_joint_states_ ? "YES" : "NO");

        // Subscriber encoder topic (1 topic, giá trị "left_ticks,right_ticks")
        encoder_sub_ = this->create_subscription<std_msgs::msg::String>(
            encoder_topic_, rclcpp::SensorDataQoS(),
            std::bind(&OdomPublisher::encoderCallback, this, _1));

        // Publisher odometry
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);

        // Publisher joint states
        if (publish_joint_states_) {
            joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
        }

        // TF broadcaster
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        

        // Timer
        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0 / publish_rate_),
            std::bind(&OdomPublisher::timerCallback, this));

        last_time_ = this->get_clock()->now();
    }

private:
    void encoderCallback(const std_msgs::msg::String::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        std::stringstream ss(msg->data);
        std::string left_str, right_str;
        if (!std::getline(ss, left_str, ',')) return;
        if (!std::getline(ss, right_str, ',')) return;

        try {
            left_ticks_ = std::stoi(left_str);
            right_ticks_ = std::stoi(right_str);
            encoder_updated_ = true;
            
            // Log encoder nhận được
            if(debug_mode_){
                RCLCPP_INFO(this->get_logger(), "Received encoder: left=%d, right=%d", left_ticks_, right_ticks_);
            }
            

        } catch (...) {
            RCLCPP_WARN(this->get_logger(), "Invalid encoder format: '%s'", msg->data.c_str());
        }
    }

    void timerCallback()
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (!encoder_updated_) return;

        rclcpp::Time current_time = this->get_clock()->now();
        double dt = (current_time - last_time_).seconds();
        if (dt <= 0.0 || dt > 1.0) {
            last_left_ticks_ = left_ticks_;
            last_right_ticks_ = right_ticks_;
            last_time_ = current_time;
            encoder_updated_ = false;
            return;
        }

        // Tính quãng đường bánh xe
        double left_dist = (left_ticks_ - last_left_ticks_) * (2 * M_PI * wheel_radius_ / ticks_per_rev_);
        double right_dist = (right_ticks_ - last_right_ticks_) * (2 * M_PI * wheel_radius_ / ticks_per_rev_);

        // Cập nhật góc bánh xe
        left_wheel_angle_ += left_dist / wheel_radius_;
        right_wheel_angle_ += right_dist / wheel_radius_;
        left_wheel_angle_ = fmod(left_wheel_angle_, 2*M_PI);
        right_wheel_angle_ = fmod(right_wheel_angle_, 2*M_PI);

        // Cập nhật vị trí odometry
        double delta_s = (left_dist + right_dist)/2.0;
        double delta_theta = (right_dist - left_dist)/wheel_base_;
        x_ += delta_s * cos(theta_ + delta_theta/2.0);
        y_ += delta_s * sin(theta_ + delta_theta/2.0);
        theta_ += delta_theta;
        theta_ = std::atan2(sin(theta_), cos(theta_)); // normalize [-pi, pi]

        double vx = delta_s / dt;
        double wz = delta_theta / dt;

        // Publish odometry
        publishOdometry(current_time, vx, wz);

        // Publish joint states
        publishJointStates(current_time, dt);

        // Update last values
        last_left_ticks_ = left_ticks_;
        last_right_ticks_ = right_ticks_;
        last_time_ = current_time;
        encoder_updated_ = false;
    }

    void publishOdometry(const rclcpp::Time& t, double vx, double wz)
    {
        auto odom = nav_msgs::msg::Odometry();
        odom.header.stamp = t;
        odom.header.frame_id = frame_id_;
        odom.child_frame_id = child_frame_id_;

        odom.pose.pose.position.x = x_;
        odom.pose.pose.position.y = y_;
        odom.pose.pose.position.z = 0.0;
        odom.pose.pose.orientation.x = 0.0;
        odom.pose.pose.orientation.y = 0.0;
        odom.pose.pose.orientation.z = sin(theta_/2.0);
        odom.pose.pose.orientation.w = cos(theta_/2.0);

        for (size_t i=0; i<6 && i<pose_covariance_diagonal_.size(); ++i) {
            odom.pose.covariance[i*7] = pose_covariance_diagonal_[i];
            odom.twist.covariance[i*7] = twist_covariance_diagonal_[i];
        }

        odom.twist.twist.linear.x = vx;
        odom.twist.twist.angular.z = wz;

        odom_pub_->publish(odom);

        // Publish TF
        geometry_msgs::msg::TransformStamped tform;
        tform.header.stamp = t;
        tform.header.frame_id = frame_id_;
        tform.child_frame_id = child_frame_id_;
        tform.transform.translation.x = x_;
        tform.transform.translation.y = y_;
        tform.transform.translation.z = 0.0;
        tform.transform.rotation.x = 0.0;
        tform.transform.rotation.y = 0.0;
        tform.transform.rotation.z = sin(theta_/2.0);
        tform.transform.rotation.w = cos(theta_/2.0);
        tf_broadcaster_->sendTransform(tform);
        
    }

    void publishJointStates(const rclcpp::Time& t, double dt)
    {
        if (!publish_joint_states_ || !joint_pub_) return;

        auto joint_msg = sensor_msgs::msg::JointState();
        joint_msg.header.stamp = t;
        joint_msg.name = {"base_left_wheel_joint","base_right_wheel_joint"};
        joint_msg.position = {left_wheel_angle_, right_wheel_angle_};
        double left_vel = (left_ticks_ - last_left_ticks_) * (2*M_PI / ticks_per_rev_) / dt;
        double right_vel = (right_ticks_ - last_right_ticks_) * (2*M_PI / ticks_per_rev_) / dt;
        joint_msg.velocity = {left_vel, right_vel};
        joint_pub_->publish(joint_msg);
    }

    // Subscribers
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr encoder_sub_;
    // Publishers
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    // TF broadcaster
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // Robot params
    double wheel_radius_;
    double wheel_base_;
    int ticks_per_rev_;
    std::string frame_id_, child_frame_id_;
    bool odom_only_;
    bool publish_joint_states_;
    bool debug_mode_;
    double publish_rate_;
    std::vector<double> pose_covariance_diagonal_;
    std::vector<double> twist_covariance_diagonal_;
    std::string encoder_topic_;

    // State
    int left_ticks_=0, right_ticks_=0;
    int last_left_ticks_=0, last_right_ticks_=0;
    bool encoder_updated_ = false;
    double x_=0.0, y_=0.0, theta_=0.0;
    double left_wheel_angle_=0.0, right_wheel_angle_=0.0;
    rclcpp::Time last_time_;
    std::mutex data_mutex_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<OdomPublisher>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
