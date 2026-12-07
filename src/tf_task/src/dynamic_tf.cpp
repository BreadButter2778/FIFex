// 第 2 题：动态 TF 广播 —— world -> turtle1
// 订阅 /turtle1/pose，把乌龟位姿实时发布成一条动态边。
//
// 结构：on_pose 只负责"记住最新一帧位姿"，on_timer 每 100 ms 负责"发出去"。
// 两件事分开，是因为位姿是 62.5 Hz 推送，而 TF 只需 10 Hz 续期。
#include <chrono>
#include <functional>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <turtlesim/msg/pose.hpp>

using namespace std::chrono_literals;

class DynamicTfBroadcaster : public rclcpp::Node
{
public:
  DynamicTfBroadcaster();

private:
  // ① 订阅回调：收到乌龟位姿，存起来
  void on_pose(const turtlesim::msg::Pose::SharedPtr msg);

  // ② 定时器回调：把最新位姿发成一条 world -> turtle1 的边
  void on_timer();

  std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // 最新一帧位姿，on_pose 写、on_timer 读
  turtlesim::msg::Pose::SharedPtr last_pose_;
};

// ③ 构造函数：建广播器、订阅、定时器
DynamicTfBroadcaster::DynamicTfBroadcaster()
: Node("dynamic_tf_broadcaster")
{
  // 1) 广播器：写 /tf（动态边），与第 1 题的 StaticTransformBroadcaster 区别就在这
  broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

  // 2) 订阅乌龟位姿：话题 /turtle1/pose，队列 10，收到就调 on_pose
  pose_sub_ = this->create_subscription<turtlesim::msg::Pose>(
    "/turtle1/pose", 10,
    std::bind(&DynamicTfBroadcaster::on_pose, this, std::placeholders::_1));

  // 3) 100 ms 定时器：回调里把最新位姿重新发一次
  timer_ = this->create_wall_timer(
    100ms, std::bind(&DynamicTfBroadcaster::on_timer, this));

  RCLCPP_INFO(this->get_logger(),
    "已启动：订阅 /turtle1/pose，每 100 ms 发布 world -> turtle1");
}

// ④ 订阅回调：只做一件事——把最新位姿存起来
void DynamicTfBroadcaster::on_pose(const turtlesim::msg::Pose::SharedPtr msg)
{
  // 存 shared_ptr 而不是拷 x/y/theta：零拷贝，且消息生命周期由引用计数接管
  last_pose_ = msg;
}

// ⑤ 定时器回调：把最新位姿发成一条 world -> turtle1 的动态边
void DynamicTfBroadcaster::on_timer()
{
  // 定时器 100 ms 一响，可能早于第一帧位姿到达 —— 没有数据就什么都不发
  if (!last_pose_) {
    return;
  }

  geometry_msgs::msg::TransformStamped t;

  // 1) 头：谁 -> 谁，什么时候
  t.header.stamp = this->now();
  t.header.frame_id = "world";
  t.child_frame_id = "turtle1";

  // 2) 平移：turtlesim 是 2D 平面，z 恒为 0
  t.transform.translation.x = last_pose_->x;
  t.transform.translation.y = last_pose_->y;
  t.transform.translation.z = 0.0;

  // 3) 旋转：乌龟的 theta 是绕 z 轴的偏航角 —— 只能放进 yaw 位
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, last_pose_->theta);
  t.transform.rotation.x = q.x();
  t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z();
  t.transform.rotation.w = q.w();

  // 4) 发出去（动态边，靠 10 Hz 不断续期）
  broadcaster_->sendTransform(t);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DynamicTfBroadcaster>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
