#include "hokuyo_navigation2/waypoint_start_panel.hpp"

#include <QFrame>
#include <QHBoxLayout>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>

namespace hokuyo_navigation2
{

WaypointStartPanel::WaypointStartPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  // --- wait 属性の開始 ---
  status_label_ = new QLabel;
  status_label_->setWordWrap(true);
  start_button_ = new QPushButton("開始 (wait 解除)");
  start_button_->setMinimumHeight(48);
  start_button_->setEnabled(false);

  // --- 一時停止 / 再開 ---
  QFrame * separator = new QFrame;
  separator->setFrameShape(QFrame::HLine);
  separator->setFrameShadow(QFrame::Sunken);
  pause_label_ = new QLabel;
  pause_label_->setWordWrap(true);
  pause_button_ = new QPushButton("一時停止");
  pause_button_->setMinimumHeight(48);
  pause_button_->setEnabled(false);
  resume_button_ = new QPushButton("再開");
  resume_button_->setMinimumHeight(48);
  resume_button_->setEnabled(false);
  QHBoxLayout * pause_buttons = new QHBoxLayout;
  pause_buttons->addWidget(pause_button_);
  pause_buttons->addWidget(resume_button_);

  QVBoxLayout * layout = new QVBoxLayout;
  layout->addWidget(status_label_);
  layout->addWidget(start_button_);
  layout->addWidget(separator);
  layout->addWidget(pause_label_);
  layout->addLayout(pause_buttons);
  layout->addStretch();
  setLayout(layout);

  timer_ = new QTimer(this);
  connect(start_button_, SIGNAL(clicked()), this, SLOT(onStartClicked()));
  connect(pause_button_, SIGNAL(clicked()), this, SLOT(onPauseClicked()));
  connect(resume_button_, SIGNAL(clicked()), this, SLOT(onResumeClicked()));
  connect(timer_, SIGNAL(timeout()), this, SLOT(refresh()));
}

void WaypointStartPanel::onInitialize()
{
  auto node = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  pub_start_ = node->create_publisher<std_msgs::msg::Empty>("/start_waypoint", rclcpp::QoS(10));
  pub_pause_ = node->create_publisher<std_msgs::msg::Empty>("/pause_waypoint", rclcpp::QoS(10));
  pub_resume_ = node->create_publisher<std_msgs::msg::Empty>("/resume_waypoint", rclcpp::QoS(10));
  // waypoint_manager は TRANSIENT_LOCAL で出すので、後から起動しても現在の状態を受け取れる
  sub_waiting_ = node->create_subscription<std_msgs::msg::Int32>(
    "/waiting_waypoint", rclcpp::QoS(1).transient_local().reliable(),
    [this](std_msgs::msg::Int32::ConstSharedPtr msg) {waiting_index_ = msg->data;});
  sub_paused_ = node->create_subscription<std_msgs::msg::Int32>(
    "/paused_waypoint", rclcpp::QoS(1).transient_local().reliable(),
    [this](std_msgs::msg::Int32::ConstSharedPtr msg) {paused_index_ = msg->data;});
  timer_->start(100);
  refresh();
}

// 指令を 1 回送り、二重押しを防ぐためにボタンを無効にする。
// waypoint_manager が状態を切り替えると /waiting_waypoint, /paused_waypoint が変わって表示が更新される。
// 2 秒たっても状態が変わらなければ (指令が届かなかったなど) 表示を戻してもう一度押せるようにする
void WaypointStartPanel::sendOnce(
  const rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr & pub,
  QPushButton * button, QLabel * label, const QString & text, int * shown)
{
  if (!pub) {
    return;
  }
  pub->publish(std_msgs::msg::Empty());
  button->setEnabled(false);
  label->setText(text);
  QTimer::singleShot(2000, this, [this, shown]() {
      *shown = kNotShown;
      refresh();
    });
}

void WaypointStartPanel::onStartClicked()
{
  sendOnce(pub_start_, start_button_, status_label_, "開始指令を送信しました", &shown_index_);
}

void WaypointStartPanel::onPauseClicked()
{
  sendOnce(pub_pause_, pause_button_, pause_label_, "一時停止指令を送信しました", &shown_paused_);
}

void WaypointStartPanel::onResumeClicked()
{
  sendOnce(pub_resume_, resume_button_, pause_label_, "再開指令を送信しました", &shown_paused_);
}

void WaypointStartPanel::refresh()
{
  refreshWait();
  refreshPause();
}

void WaypointStartPanel::refreshWait()
{
  const int index = waiting_index_;
  if (index == shown_index_) {
    return;
  }
  shown_index_ = index;

  if (index >= 0) {
    status_label_->setText(QString("<b>WP #%1 で待機中</b>").arg(index));
    start_button_->setEnabled(true);
  } else if (index == -1) {
    status_label_->setText("待機していません");
    start_button_->setEnabled(false);
  } else {
    status_label_->setText("waypoint_manager の状態を受信していません");
    start_button_->setEnabled(false);
  }
}

void WaypointStartPanel::refreshPause()
{
  const int paused = paused_index_;
  const int waiting = waiting_index_;
  if (paused == shown_paused_ && waiting == shown_waiting_for_pause_) {
    return;
  }
  shown_paused_ = paused;
  shown_waiting_for_pause_ = waiting;

  if (paused >= 0) {
    pause_label_->setText(QString("<b>一時停止中</b> (再開すると WP #%1 へ向かいます)").arg(paused));
    pause_button_->setEnabled(false);
    resume_button_->setEnabled(true);
  } else if (paused == -1) {
    // wait 属性で待機中はゴールを持っていないので、waypoint_manager は一時停止を受け付けない
    if (waiting >= 0) {
      pause_label_->setText("wait で待機中のため一時停止できません");
      pause_button_->setEnabled(false);
    } else {
      pause_label_->setText("一時停止していません");
      pause_button_->setEnabled(true);
    }
    resume_button_->setEnabled(false);
  } else {
    // 一時停止に対応していない古い waypoint_manager の場合もここになる
    pause_label_->setText("一時停止の状態 (/paused_waypoint) を受信していません");
    pause_button_->setEnabled(false);
    resume_button_->setEnabled(false);
  }
}

}  // namespace hokuyo_navigation2

PLUGINLIB_EXPORT_CLASS(hokuyo_navigation2::WaypointStartPanel, rviz_common::Panel)
