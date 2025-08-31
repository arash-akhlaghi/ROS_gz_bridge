#include <rclcpp/rclcpp.hpp>
#include <gz/transport/Node.hh>
#include <gz/msgs/pose_v.pb.h>

#include "my_bridge/msg/pose2_d.hpp"
#include "my_bridge/msg/pose2_darray.hpp"

#include <string>
#include <mutex>
#include <unordered_map>
#include <vector>

class GatesPositionPublisher : public rclcpp::Node
{
public:
  GatesPositionPublisher()
  : Node("gates_position_publisher")
  {
    ros_pub_ = this->create_publisher<my_bridge::msg::Pose2Darray>(
      "gates_positions", rclcpp::QoS(10));

    // Subscribe to gazebo topics
    bool ok1 = gz_node_.Subscribe("/world/default/pose/info",
                                  &GatesPositionPublisher::OnGzPoseMsgGates, this);
    bool ok2 = gz_node_.Subscribe("/world/default/dynamic_pose/info",
                                  &GatesPositionPublisher::OnGzPoseMsgRobots, this);

    if (!ok1)
      RCLCPP_ERROR(this->get_logger(), "Failed to subscribe to /world/default/pose/info");
    if (!ok2)
      RCLCPP_ERROR(this->get_logger(), "Failed to subscribe to /world/default/dynamic_pose/info");
  }

private:
  std::vector<std::string> gate_names_ = {
    "gate1","gate2","gate3","gate4","gate5",
    "gate6","gate7","gate8","gate9","gate10"
  };

  std::vector<std::string> robot_names_ = {
    "burger", "robot_2", "robot_3", "robot_4"
  };

  std::unordered_map<std::string, std::pair<double,double>> latest_gates_;
  std::unordered_map<std::string, std::pair<double,double>> latest_robots_;
  std::mutex data_mutex_;

  rclcpp::Publisher<my_bridge::msg::Pose2Darray>::SharedPtr ros_pub_;
  gz::transport::Node gz_node_;

  void OnGzPoseMsgGates(const gz::msgs::Pose_V &msg)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    for (int i = 0; i < msg.pose_size(); ++i) {
      const auto &p = msg.pose(i);
      const auto &name = p.name();
      if (name.rfind("gate",0) == 0) {
        latest_gates_[name] = {p.position().x(), p.position().y()};
      }
    }
    PublishCombined();
  }

  void OnGzPoseMsgRobots(const gz::msgs::Pose_V &msg)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    for (int i = 0; i < msg.pose_size(); ++i) {
      const auto &p = msg.pose(i);
      const auto &name = p.name();
      for (const auto &target : robot_names_) {
        if (name == target) {
          latest_robots_[name] = {p.position().x(), p.position().y()};
        }
      }
    }
    PublishCombined();
  }

  void PublishCombined()
  {
    my_bridge::msg::Pose2Darray ros_msg;

    // Gates
    for (const auto &gname : gate_names_) {
      my_bridge::msg::Pose2D pd;
      if (latest_gates_.count(gname)) {
        pd.x = latest_gates_[gname].first;
        pd.y = latest_gates_[gname].second;
      } else {
        pd.x = 0.0;
        pd.y = 0.0;
      }
      ros_msg.gates_and_robots.push_back(pd);
    }

    // Robots
    for (const auto &rname : robot_names_) {
      my_bridge::msg::Pose2D pd;
      if (latest_robots_.count(rname)) {
        pd.x = latest_robots_[rname].first;
        pd.y = latest_robots_[rname].second;
      } else {
        pd.x = 0.0;
        pd.y = 0.0;
      }
      ros_msg.gates_and_robots.push_back(pd);
    }

    ros_pub_->publish(ros_msg);
  }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GatesPositionPublisher>());
  rclcpp::shutdown();
  return 0;
}
