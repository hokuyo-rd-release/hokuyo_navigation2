#ifndef HOKUYO_NAVIGATION2__WAYPOINT_START_PANEL_HPP_
#define HOKUYO_NAVIGATION2__WAYPOINT_START_PANEL_HPP_

#include <atomic>

#include <QLabel>
#include <QPushButton>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/int32.hpp>

namespace hokuyo_navigation2
{

// waypoint_manager を操作するパネル。
// - 開始ボタン: wait 属性のウェイポイントで待機中に /start_waypoint (std_msgs/Empty) を送る。
//   /waiting_waypoint (待機中のウェイポイント番号, -1 = 待機していない) を見て、待機中のときだけ押せる。
// - 一時停止ボタン: 走行中に /pause_waypoint (std_msgs/Empty) を送る。waypoint_manager は Nav2 のゴールを
//   キャンセルして止まる。一時停止中・wait 属性で待機中は押せない。
// - 再開ボタン: 一時停止中に /resume_waypoint (std_msgs/Empty) を送る。止める前に目指していた
//   ウェイポイントへのゴールが送り直される。
//   どちらも /paused_waypoint (一時停止中に目指していたウェイポイント番号, -1 = 一時停止していない) を見て切り替える。
class WaypointStartPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit WaypointStartPanel(QWidget * parent = nullptr);
  void onInitialize() override;

private Q_SLOTS:
  void onStartClicked();
  void onPauseClicked();
  void onResumeClicked();
  void refresh();

private:
  static constexpr int kUnknown = -2;  // /waiting_waypoint, /paused_waypoint をまだ受信していない
  static constexpr int kNotShown = kUnknown - 1;  // 画面にまだ出していない (次の refresh で必ず描き直す)

  void refreshWait();
  void refreshPause();
  void sendOnce(
    const rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr & pub,
    QPushButton * button, QLabel * label, const QString & text, int * shown);

  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_start_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_pause_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_resume_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_waiting_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_paused_;
  // ROS のコールバックで書き、Qt のタイマで読む
  std::atomic<int> waiting_index_{kUnknown};
  std::atomic<int> paused_index_{kUnknown};
  // 画面に出している状態
  int shown_index_{kNotShown};
  int shown_paused_{kNotShown};
  int shown_waiting_for_pause_{kNotShown};  // 一時停止ボタンの可否は wait 待機中かどうかにもよる

  QLabel * status_label_;
  QPushButton * start_button_;
  QLabel * pause_label_;
  QPushButton * pause_button_;
  QPushButton * resume_button_;
  QTimer * timer_;
};

}  // namespace hokuyo_navigation2

#endif  // HOKUYO_NAVIGATION2__WAYPOINT_START_PANEL_HPP_
