#include <memory>
#include <thread>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"

class Nav2PosePublisher : public rclcpp::Node
{
public:
  Nav2PosePublisher() : Node("nav2_pose_publisher_cpp")
  {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();

    init_pub_ = this->create_publisher<
      geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", qos);

    goal_pub_ = this->create_publisher<
      geometry_msgs::msg::PoseStamped>(
        "/goal_pose", qos);
  }

  void publish_once()
  {
    // 🔹 subscriber 연결 대기 (중요)
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    publish_initial_pose();
    publish_goal_pose();

    RCLCPP_INFO(this->get_logger(),
      "Initial pose and goal pose published once.");

    // 🔹 실제 송신 보장
    rclcpp::spin_some(this->get_node_base_interface());
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

private:
  rclcpp::Publisher<
    geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pub_;

  rclcpp::Publisher<
    geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;

  void publish_initial_pose()
  {
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.frame_id = "map";
    msg.header.stamp = this->now();

    msg.pose.pose.position.x = 0.0;
    msg.pose.pose.position.y = 0.0;
    msg.pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, 3.14159);

    msg.pose.pose.orientation.x = q.x();
    msg.pose.pose.orientation.y = q.y();
    msg.pose.pose.orientation.z = q.z();
    msg.pose.pose.orientation.w = q.w();

    // for (int i = 0; i < 36; i++) {
    //   msg.pose.covariance[i] = 0.0;
    // }
    
    // 추가
    msg.pose.covariance[0]  = 0.25;  // x
    msg.pose.covariance[7]  = 0.25;  // y
    msg.pose.covariance[35] = 0.068; // yaw


    init_pub_->publish(msg);
  }

  void publish_goal_pose()
  {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.frame_id = "map";
    msg.header.stamp = this->now();

    msg.pose.position.x = 2.0;
    msg.pose.position.y = 1.0;
    msg.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, 1.57);

    msg.pose.orientation.x = q.x();
    msg.pose.orientation.y = q.y();
    msg.pose.orientation.z = q.z();
    msg.pose.orientation.w = q.w();

    goal_pub_->publish(msg);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<Nav2PosePublisher>();
  node->publish_once();

  rclcpp::shutdown();
  return 0;
}
