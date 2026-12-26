// 禁用 EKF 时，从底盘里程计直接发布 odom → base_footprint，避免重复发布 TF。
#include <rclcpp/rclcpp.hpp>
#include <tf2/utils.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

class OdomTopic2TF : public rclcpp::Node {
public:
  OdomTopic2TF(std::string name) : Node(name) {
    // restamp 使用接收时刻；关闭时沿用消息时间戳。
    restamp_ = this->declare_parameter<bool>("restamp", true);
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
    odom_topic_ = this->declare_parameter<std::string>("odom_topic", "odom");

    odom_subscribe_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::SensorDataQoS(),
        std::bind(&OdomTopic2TF::odom_callback_, this, std::placeholders::_1));
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

    RCLCPP_INFO(this->get_logger(),
                "odom2tf: %s -> TF %s->%s, restamp = %s",
                odom_topic_.c_str(), odom_frame_.c_str(), base_frame_.c_str(),
                restamp_ ? "true" : "false");
  }

private:
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscribe_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  bool restamp_{true};
  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_footprint"};
  std::string odom_topic_{"odom"};
  bool has_last_stamp_{false};
  bool logged_input_stamp_{false};
  // 显式指定 ROS 时钟，避免时间运算混用时钟类型。
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};

  void odom_callback_(const nav_msgs::msg::Odometry::SharedPtr msg) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header = msg->header;
    transform.header.frame_id = odom_frame_;
    transform.child_frame_id = base_frame_;
    transform.transform.translation.x = msg->pose.pose.position.x;
    transform.transform.translation.y = msg->pose.pose.position.y;
    transform.transform.translation.z = 0.0;
    transform.transform.rotation = msg->pose.pose.orientation;

    if (restamp_) {
      const rclcpp::Time now = this->now();

      if (!logged_input_stamp_) {
        logged_input_stamp_ = true;
        const double age =
            (now - rclcpp::Time(msg->header.stamp, RCL_ROS_TIME)).seconds();
        RCLCPP_INFO(this->get_logger(),
                    "收到 /odom，原始时间戳比接收时刻旧 %.0f ms"
                    "（已按接收时刻重打戳）",
                    age * 1000.0);
      }

      rclcpp::Time stamp = now;
      // 即使连续收到相同时间戳，也保持 TF 时间严格递增。
      if (has_last_stamp_ && stamp <= last_stamp_) {
        stamp = last_stamp_ + rclcpp::Duration(0, 1);
      }
      has_last_stamp_ = true;
      last_stamp_ = stamp;
      transform.header.stamp = stamp;
    }

    tf_broadcaster_->sendTransform(transform);
  };
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<OdomTopic2TF>("odom2tf");
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
