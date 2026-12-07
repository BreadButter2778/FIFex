// 第 1 题：静态 TF 广播 —— base_link -> laser
// 雷达装在底盘中心正前方 0.35 m、离地(底盘中心) 0.18 m、向下倾斜 10°
//
// 静态边只在启动时发一次，走 /tf_static（transient_local），
// 后启动的监听者也能收到，不会因为 10 s 缓存过期而丢。
#include <cmath>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

class StaticTfBroadcaster : public rclcpp::Node
{
public:
  // 构造函数：建节点 → 建广播器 → 发一次
  StaticTfBroadcaster()
  : Node("static_tf_broadcaster")
  {
    broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    publishOnce();
    RCLCPP_INFO(this->get_logger(),
                "已发布静态 TF：base_link -> laser  (0.35, 0.00, 0.18)  pitch=-10deg");
  }

private:
  // 填一条 TransformStamped 并发出去。一条边 = 一条消息。
  void publishOnce()
  {
    geometry_msgs::msg::TransformStamped t;

    // ① 头：谁在什么时刻
    t.header.stamp = this->now();
    t.header.frame_id = "base_link";   // 父
    t.child_frame_id = "laser";        // 子

    // ② 平移：雷达相对底盘中心的位置，单位 m
    t.transform.translation.x = 0.35;
    t.transform.translation.y = 0.00;
    t.transform.translation.z = 0.18;

    // ③ 旋转：欧拉角 → 四元数。setRPY(roll, pitch, yaw)，单位弧度
    //    +pitch 表示绕 +y 轴右手方向转，把 +x 轴压向 -z，也就是"低头"
    const double kDeg2Rad = M_PI / 180.0;
    tf2::Quaternion q;
    q.setRPY(0.0, 10.0 * kDeg2Rad, 0.0);
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    // ④ 发出去。静态边发一次就够，库会记住并在新订阅者到来时重发
    broadcaster_->sendTransform(t);
  }

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<StaticTfBroadcaster>();
  rclcpp::spin(node);      // 保持节点活着，/tf_static 的"记住"才成立
  rclcpp::shutdown();
  return 0;
}
