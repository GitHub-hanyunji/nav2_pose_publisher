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
    // transient_local로 subscriber가 나중에 연결되어도 마지막 메시지를 다시 전달함
    // 필수 qos 설정
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();

    // 초기위치+공분산 publish -> AMCL 초기화
    init_pub_ = this->create_publisher<
      geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", qos);
  }

  void publish_once()
  {
    // subscriber 연결 대기 (중요)
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    publish_initial_pose();    // 초기위치

    RCLCPP_INFO(this->get_logger(),
      "Initial pose and goal pose published once.");

    // 실제 송신 보장
    rclcpp::spin_some(this->get_node_base_interface());
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

private:
  rclcpp::Publisher<
    geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pub_;

  // 초기위치
  void publish_initial_pose()
  {
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.frame_id = "map";    // map 좌표계 기준으로 publish
    msg.header.stamp = this->now();

    // 초기위치 설정
    msg.pose.pose.position.x = 0.0;
    msg.pose.pose.position.y = 0.0;
    msg.pose.pose.position.z = 0.0;

    // 로봇이 뒤쪽을 바라보도록 설정인데 우리 로봇에서는 이게 앞임
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, 3.14159);

    msg.pose.pose.orientation.x = q.x();
    msg.pose.pose.orientation.y = q.y();
    msg.pose.pose.orientation.z = q.z();
    msg.pose.pose.orientation.w = q.w();

    // for (int i = 0; i < 36; i++) {
    //   msg.pose.covariance[i] = 0.0;
    // }
    
    // 공분산->값이 작을수록 위치를 더 확신
    msg.pose.covariance[0]  = 0.25;  // x
    msg.pose.covariance[7]  = 0.25;  // y
    msg.pose.covariance[35] = 0.068; // yaw


    init_pub_->publish(msg);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<Nav2PosePublisher>();
  node->publish_once();    // 한번만 보내기

  rclcpp::shutdown();
  return 0;
}
