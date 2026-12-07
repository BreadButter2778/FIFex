// 第 3 题：监听节点 —— 每 1 s 打印 base_link -> laser 的平移与旋转
// 前提：第 1 题的 static_tf 节点已经在跑。
//
// 结构：Buffer 存缓存，TransformListener 负责把 /tf、/tf_static 灌进来，
// 定时器每秒查一次表；查不到会抛异常，必须 catch 降级成 WARN。
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

using namespace std::chrono_literals;

class TfListener : public rclcpp::Node
{
public:
  TfListener();

private:
  // ① 定时器回调：查一次变换并打印
  void on_timer();

  // 顺序不能颠倒：listener 里持有 buffer 的引用，buffer 必须先构造
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// ② 构造函数：建 buffer → 建 listener → 起 1 s 定时器
TfListener::TfListener()
: Node("tf_listener")
{
  // 1) 容器：缓存最近约 10 s 的 TF 消息
  buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());

  // 2) 监听器：订阅 /tf 与 /tf_static，把消息灌进 buffer_（它自己开线程收数据）
  listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);

  // 3) 每 1 s 查一次并打印
  timer_ = this->create_wall_timer(
    1s, std::bind(&TfListener::on_timer, this));

  RCLCPP_INFO(this->get_logger(), "开始监听：每 1 s 打印 base_link -> laser");
}

// ③ 定时器回调：查一次变换并打印
void TfListener::on_timer()
{
  geometry_msgs::msg::TransformStamped t;
  try {
    // 目标 = base_link（在它眼里看），源 = laser（被描述的对象）
    // tf2::TimePointZero 表示“要最新的那一帧”，不指定具体时间
    t = buffer_->lookupTransform("base_link", "laser", tf2::TimePointZero);
  } catch (const tf2::TransformException & ex) {
    // 静态节点还没起、或两个 frame 不在同一棵树里，都会走到这里
    RCLCPP_WARN(this->get_logger(), "查询失败：%s", ex.what());
    return;
  }

  const auto & tr = t.transform.translation;
  const auto & ro = t.transform.rotation;

  // 四元数 → 欧拉角，方便人看
  tf2::Quaternion q(ro.x, ro.y, ro.z, ro.w);
  double roll = 0.0, pitch = 0.0, yaw = 0.0;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

  RCLCPP_INFO(this->get_logger(),
    "base_link -> laser | 平移 (%.3f, %.3f, %.3f) m | "
    "四元数 (%.3f, %.3f, %.3f, %.3f) | RPY 角度 (%.1f, %.1f, %.1f)°",
    tr.x, tr.y, tr.z,
    ro.x, ro.y, ro.z, ro.w,
    roll * 180.0 / M_PI, pitch * 180.0 / M_PI, yaw * 180.0 / M_PI);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TfListener>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
