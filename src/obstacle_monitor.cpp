// obstacle_monitor
//
// 3D 点群 (/hokuyo3d/hokuyo_cloud2) をそのまま使い、グローバルプラン上を塞ぐ障害物があれば
// 停止して待つ (渋滞待ち) ノード。2D スキャンへの切り出しは行わない。
//
// 処理の流れ:
//  1. 点群から地面 (base_link 基準の高さ) と自車体を除き、障害物点を得る。
//  2. 障害物点を地図座標のセル (メモリ) に記録する。
//  3. 停止判定の範囲 (プランに沿って 前方 stop_distance・後方 stop_distance_back、
//     中心線から 左 path_clearance_left・右 path_clearance_right) にあるセルが
//     min_blocking_cells 個以上あれば「塞がれている」とし、停止指令を出す。
//     左右はロボットの進行方向から見た向き。後方はプランをさかのぼり、プランが足りなければ
//     最初の区間の向きのまま後ろへ延ばす (Nav2 のプランはロボットの位置から始まるため)。
//     横・斜め後ろから追い抜いてくるものを、車体の横に並んだ時点で止まれるようにするのに使う。
//  4. 塞いでいるものが無くなってから resume_delay [s] 経過したら再開する。
//
// 死角の扱い:
//  YVT-35LX の垂直視野は -5°〜+35° のため、背の低い物 (他のロボットなど) は近づくと
//  視野の下に外れて点が出なくなる。見えなくなっただけで消すと、目の前の障害物を忘れて
//  走り出してしまうため、メモリのセルは
//    - 「その位置 (の最も高い点) が現在の視野内にあるのに observed_clear_time 以上点が出ない」
//      場合のみ消す (= 実際に居なくなったことを確認できた場合)。ただし短い間 (moving_cell_span 未満)
//      しか見えなかったセル (歩いている人の跡など) は moving_clear_time で消す
//    - 視野外 (死角) のセルは memory_timeout [s] で消す
//  こととする。
//
// 停止指令は cmdvel_stopper の /wizurg/obstacle_stop_cmd_vel (std_msgs/Bool) に一定周期で
// 出し続けるレベル方式。
//
// 検出範囲の設定 (ウェイポイントの属性ごと):
//  停止判定の範囲・不感帯・costmap 除外は、ウェイポイントの属性 (normal / slow / stop / wait /
//  pass_through) ごとに zone.<属性>.<項目> のパラメータで持つ。項目は
//    stop_distance, stop_distance_back, path_clearance_left, path_clearance_right : 停止判定の範囲 (検出帯)
//    min_blocking_cells                       : 「塞がれている」とするセル数
//    deadband_left_ratio, deadband_right_ratio : 不感帯 (中心線から 左 path_clearance_left × 割合、
//                                                右 path_clearance_right × 割合)。割合 1.0 の側は停止判定しない
//    costmap_margin                           : 不感帯の外側で local_costmap に入れない幅
//    lookahead, lookbehind                    : 不感帯・costmap 除外の前後の長さ (プランに沿って)
//  waypoint_manager は、いま走っている区間 (最後に到着したウェイポイントから次まで) の属性と、
//  そのウェイポイント個別の上書き値を zone_topic (std_msgs/String) に出し続ける。書式は
//    "<属性>" または "<属性>;<項目>=<値>;<項目>=<値>..."
//  obstacle_monitor は 属性の設定 → 個別の上書き の順に重ねた範囲を使う。zone_timeout 以上指令が
//  途絶えたとき (ウェイポイント走行していないときなど) は normal の設定を使う。
//  不感帯にあるセルはメモリから消す (停止判定にも local_costmap にも入らず、DWB も避けない)。
//  不感帯の中では経路上の人も見えなくなるため、不感帯を付ける区間は最小限にすること。
//
// 迂回 (avoid / avoid_wait、ウェイポイントの個別設定 zone_avoid などで指定):
//  地図にない止まっている障害物 (荷物・止まっているロボットや人) を避けて通る。
//    - 最初に見えてから最後に見えたときまでが avoid_wait [s] 以上のセルを「止まっている」とし、
//      メモリから消えるまで止まっている扱いのままにする (低い荷物は近づくと視野の下に外れて
//      見えなくなるため、見えなくなっただけで迂回をやめないように)。止まっているセルから
//      stationary_merge_radius 以内でつながっているセルも同じ物として扱う。
//      歩いている人は同じセルに居続けないので対象にならず、今までどおり止まって待つ。
//    - avoid が有効な区間では、ロボットから avoid_radius 以内の止まっている障害物のセルを
//      global_costmap (costmap_marking_topic) に書き込む。グローバルプランナが地図の障害物も含めて
//      避けた最短の経路を作り直すため、迂回は必要最小限で、地図の障害物には重ならない。
//      書き込むときは avoid_margin だけ太らせる (DWB が通れる間隔を空けるため)。
//    - 止まっている障害物のセルでは、プランが車体の幅 (footprint_half_width + self_filter_margin)
//      以内を通るときだけ止まる (迂回の経路ができるまでの間と、迂回できないとき)。
//      迂回経路が検出帯の幅の内側を通っても止まらず、DWB が local_costmap を見て避ける。
//  global_costmap は毎周期センサの周り (max_range) を消去 (costmap_clearing_topic) してから書き込むため、
//  障害物が無くなる・迂回の区間が終わるとセルは消え、元の経路に戻る。
//
// 可視化 (RViz):
//  obstacle_monitor/markers (MarkerArray)
//    - cells     : 障害物セル (床から最も高い点までの柱)。
//                  橙 = 最近見えている, 紫 = 記憶のみ (死角など), 赤 = 停止判定の範囲 (検出帯) で検出,
//                  薄い黄 = 不感帯で無視 (今回のフレームで消したセル)
//    - stop_zone : 停止判定の範囲 (前方 stop_distance・後方 stop_distance_back × 左右の幅)。緑 = 空き, 赤 = 停止中
//                  不感帯があるときは不感帯を除いた左右の部分だけを描く
//    - pass_through_deadband : 不感帯 (黄色)
//    - status    : ロボット上の状態表示 (いまの区間の属性も出す)
//  obstacle_monitor/markers_2d (MarkerArray): vizanti 用。stop_zone・pass_through_deadband を LINE_STRIP で表したものと status
//  obstacle_monitor/cells_seen, cells_memory, cells_blocking (GridCells): vizanti 用の障害物セル。
//    markers の cells と同じ分類 (互いに重ならない)。vizanti の PointCloud は compression: none だと
//    data (base64 文字列) を読めないため GridCells で出す
//  vizanti 用のトピックは購読者がいるときだけ出す
//  obstacle_monitor/obstacle_cloud (PointCloud2): 今回のフレームで障害物とした点
//
// costmap について:
//  local_costmap : memory_cloud (記憶している障害物セル) を marking に、全ビーム +inf のスキャン
//                  (costmap_scan_topic) を clearing に使う。毎周期センサ周囲を消去してから
//                  記憶中のセルを書き込むため、DWB は obstacle_monitor と同じ障害物を見て避ける。
//  global_costmap: 障害物は入れない (グローバルプランは静的地図のみで決まり、迂回はしない)。
//                  ただし観測ソースが途絶えると Nav2 が costmap を not current とみなして
//                  プランニングが止まるため、空の点群を出し続ける。

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/grid_cells.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace
{

// 障害物メモリのセル (地図座標)
struct MemCell
{
  double x{0.0};      // セル内で最後に見えた点 (global frame)
  double y{0.0};
  double z_top{0.0};  // セル内で見えた最も高い点の z (global frame)。視野内判定に使う
  rclcpp::Time last_seen{0, 0, RCL_ROS_TIME};
  rclcpp::Time first_seen{0, 0, RCL_ROS_TIME};  // このセルが (メモリから消えずに) 最初に見えた時刻
  bool stationary{false};  // avoid_wait 以上見え続けた (止まっている障害物)。メモリから消えるまで保つ
};

// 検出範囲の設定 (ウェイポイントの属性ごと)
struct ZoneProfile
{
  double stop_distance{2.0};
  double stop_distance_back{0.0};
  double path_clearance_left{0.45};
  double path_clearance_right{0.45};
  int min_blocking_cells{2};
  double deadband_left_ratio{0.0};
  double deadband_right_ratio{0.0};
  double costmap_margin{0.0};
  double lookahead{6.0};
  double lookbehind{1.0};
  int avoid{0};            // 1 なら止まっている障害物を迂回する
  double avoid_wait{1.0};  // この時間以上同じ場所に見え続けたら止まっている障害物とする [s]
};

// 属性の種類 (waypoint_manager の type と同じ)
const std::vector<std::string> kZoneTypes{"normal", "slow", "stop", "wait", "pass_through"};

// 項目名で ZoneProfile の値を読み書きする。不明な名前なら false
bool setZoneField(ZoneProfile & z, const std::string & field, double v)
{
  if (field == "stop_distance") {z.stop_distance = std::max(0.0, v);}
  else if (field == "stop_distance_back") {z.stop_distance_back = std::max(0.0, v);}
  else if (field == "path_clearance_left") {z.path_clearance_left = std::max(0.0, v);}
  else if (field == "path_clearance_right") {z.path_clearance_right = std::max(0.0, v);}
  else if (field == "min_blocking_cells") {z.min_blocking_cells = std::max(1, static_cast<int>(std::lround(v)));}
  else if (field == "deadband_left_ratio") {z.deadband_left_ratio = std::clamp(v, 0.0, 1.0);}
  else if (field == "deadband_right_ratio") {z.deadband_right_ratio = std::clamp(v, 0.0, 1.0);}
  else if (field == "costmap_margin") {z.costmap_margin = std::max(0.0, v);}
  else if (field == "lookahead") {z.lookahead = std::max(0.0, v);}
  else if (field == "lookbehind") {z.lookbehind = std::max(0.0, v);}
  else if (field == "avoid") {z.avoid = v >= 0.5 ? 1 : 0;}
  else if (field == "avoid_wait") {z.avoid_wait = std::max(0.0, v);}
  else {return false;}
  return true;
}

struct Point3
{
  double x;
  double y;
  double z;
};

// 点 p と線分 ab の距離。t には線分上の射影位置 (0〜1) を返す
double distancePointToSegment(
  double px, double py, double ax, double ay, double bx, double by, double & t)
{
  const double dx = bx - ax;
  const double dy = by - ay;
  const double len2 = dx * dx + dy * dy;
  if (len2 < 1e-9) {
    t = 0.0;
    return std::hypot(px - ax, py - ay);
  }
  t = ((px - ax) * dx + (py - ay) * dy) / len2;
  t = std::max(0.0, std::min(1.0, t));
  return std::hypot(px - (ax + t * dx), py - (ay + t * dy));
}

tf2::Transform toTf2(const geometry_msgs::msg::TransformStamped & ts)
{
  const auto & q = ts.transform.rotation;
  const auto & t = ts.transform.translation;
  tf2::Transform tf;
  tf.setRotation(tf2::Quaternion(q.x, q.y, q.z, q.w));
  tf.setOrigin(tf2::Vector3(t.x, t.y, t.z));
  return tf;
}

sensor_msgs::msg::PointCloud2 makeCloud(
  const std_msgs::msg::Header & header, const std::vector<Point3> & points)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header = header;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> it_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> it_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> it_z(cloud, "z");
  for (const auto & p : points) {
    *it_x = static_cast<float>(p.x);
    *it_y = static_cast<float>(p.y);
    *it_z = static_cast<float>(p.z);
    ++it_x;
    ++it_y;
    ++it_z;
  }
  return cloud;
}

}  // namespace

class ObstacleMonitor : public rclcpp::Node
{
public:
  ObstacleMonitor()
  : Node("obstacle_monitor"),
    tf_buffer_(std::make_shared<tf2_ros::Buffer>(this->get_clock())),
    tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_)),
    steady_clock_(RCL_STEADY_TIME)
  {
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    robot_base_frame_ = declare_parameter<std::string>("robot_base_frame", "base_link");

    const auto cloud_topic = declare_parameter<std::string>("cloud_topic", "/hokuyo3d/hokuyo_cloud2");
    const auto plan_topic = declare_parameter<std::string>("plan_topic", "/plan");
    const auto stop_topic =
      declare_parameter<std::string>("stop_topic", "/wizurg/obstacle_stop_cmd_vel");

    // --- 障害物点の抽出 ---
    min_range_ = declare_parameter<double>("min_range", 0.3);
    max_range_ = declare_parameter<double>("max_range", 8.0);
    // 床の高さ (robot_base_frame 基準)。wizurg は base_link が床から 0.068 m 上
    ground_z_ = declare_parameter<double>("ground_z", -0.068);
    min_obstacle_height_ = declare_parameter<double>("min_obstacle_height", 0.30);
    max_obstacle_height_ = declare_parameter<double>("max_obstacle_height", 1.5);
    // 自車体の除外範囲 (robot_base_frame 基準, footprint と同じ)
    footprint_min_x_ = declare_parameter<double>("footprint_min_x", -0.535);
    footprint_max_x_ = declare_parameter<double>("footprint_max_x", 0.195);
    footprint_half_width_ = declare_parameter<double>("footprint_half_width", 0.29);
    self_filter_margin_ = declare_parameter<double>("self_filter_margin", 0.05);

    // --- 障害物メモリ ---
    cell_size_ = declare_parameter<double>("cell_size", 0.1);
    observed_clear_time_ = declare_parameter<double>("observed_clear_time", 1.0);
    // 最初に見えてから最後に見えたときまでが moving_cell_span 未満のセル (歩いている人の跡など) は、
    // 視野内で moving_clear_time 点が出なければ消す [s]
    moving_cell_span_ = declare_parameter<double>("moving_cell_span", 0.5);
    moving_clear_time_ = declare_parameter<double>("moving_clear_time", 0.3);
    // RViz 用マーカー (obstacle_monitor/markers, markers_2d, cells_*) を出す周期 [Hz]。
    // 停止判定・costmap への出力は点群ごと。マーカーは点数が多く、毎フレーム出すと RViz / vizanti が重くなる
    marker_rate_ = declare_parameter<double>("marker_rate", 2.0);
    memory_timeout_ = declare_parameter<double>("memory_timeout", 3.0);
    sensor_min_elevation_deg_ = declare_parameter<double>("sensor_min_elevation_deg", -5.0);
    sensor_horizontal_fov_deg_ = declare_parameter<double>("sensor_horizontal_fov_deg", 210.0);
    // 視野の端ぎりぎりの点は見えたり見えなかったりするため、この角度だけ内側を視野とみなす
    visibility_margin_deg_ = declare_parameter<double>("visibility_margin_deg", 1.0);

    // --- 停止判定 ---
    block_confirm_count_ = declare_parameter<int>("block_confirm_count", 2);
    resume_delay_ = declare_parameter<double>("resume_delay", 2.0);
    sensor_timeout_ = declare_parameter<double>("sensor_timeout", 0.5);

    // --- 検出範囲の設定 (ウェイポイントの属性ごと) ---
    // 既定: pass_through は不感帯 左 1.0・右 0.0、costmap 除外 0.35 m。他の属性は不感帯・costmap 除外なし。
    // 検出帯はどれも 前方 2.0 m・後方 0 m・左右 0.45 m、セル数 2
    const auto zone_topic = declare_parameter<std::string>("zone_topic", "/wizurg/obstacle_zone");
    // 迂回: この距離以内の止まっている障害物を global_costmap に書き込む [m]
    avoid_radius_ = declare_parameter<double>("avoid_radius", 6.0);
    // 点群はまばらなので、この時間以内の途切れは「見え続けている」とみなす [s]
    // 迂回: global_costmap に書き込むときに障害物を太らせる幅 [m] (DWB が迂回経路を通れるように)
    avoid_margin_ = declare_parameter<double>("avoid_margin", 0.1);
    // 迂回: 止まっている障害物のセルからこの距離以内のセルも同じ物として扱う [m]
    stationary_merge_radius_ = declare_parameter<double>("stationary_merge_radius", 0.2);
    stationary_merge_steps_ = static_cast<int>(declare_parameter<int>("stationary_merge_steps", 3));
    zone_timeout_ = declare_parameter<double>("zone_timeout", 1.0);
    for (const auto & type : kZoneTypes) {
      ZoneProfile d;
      if (type == "pass_through") {
        d.deadband_left_ratio = 1.0;
        d.deadband_right_ratio = 0.0;
        d.costmap_margin = 0.35;
      }
      ZoneProfile z;
      const std::string pre = "zone." + type + ".";
      z.stop_distance = declare_parameter<double>(pre + "stop_distance", d.stop_distance);
      z.stop_distance_back = declare_parameter<double>(pre + "stop_distance_back", d.stop_distance_back);
      z.path_clearance_left = declare_parameter<double>(pre + "path_clearance_left", d.path_clearance_left);
      z.path_clearance_right = declare_parameter<double>(pre + "path_clearance_right", d.path_clearance_right);
      z.min_blocking_cells = static_cast<int>(
        declare_parameter<int>(pre + "min_blocking_cells", d.min_blocking_cells));
      z.deadband_left_ratio = declare_parameter<double>(pre + "deadband_left_ratio", d.deadband_left_ratio);
      z.deadband_right_ratio = declare_parameter<double>(pre + "deadband_right_ratio", d.deadband_right_ratio);
      z.costmap_margin = declare_parameter<double>(pre + "costmap_margin", d.costmap_margin);
      z.lookahead = declare_parameter<double>(pre + "lookahead", d.lookahead);
      z.lookbehind = declare_parameter<double>(pre + "lookbehind", d.lookbehind);
      z.avoid = static_cast<int>(declare_parameter<int>(pre + "avoid", d.avoid));
      z.avoid_wait = declare_parameter<double>(pre + "avoid_wait", d.avoid_wait);
      // 範囲外の値を丸める
      ZoneProfile c;
      for (const auto & f : {"stop_distance", "stop_distance_back", "path_clearance_left",
          "path_clearance_right", "deadband_left_ratio", "deadband_right_ratio", "costmap_margin",
          "lookahead", "lookbehind", "avoid", "avoid_wait"})
      {
        setZoneField(c, f, zoneField(z, f));
      }
      c.min_blocking_cells = std::max(1, z.min_blocking_cells);
      profiles_[type] = c;
    }
    applyZone(profiles_["normal"], "normal", 0);

    // --- costmap 用の出力 (現段階は中身なし) ---
    const auto costmap_marking_topic =
      declare_parameter<std::string>("costmap_marking_topic", "obstacle_monitor/static_cloud");
    const auto costmap_clearing_topic =
      declare_parameter<std::string>("costmap_clearing_topic", "obstacle_monitor/clearing_cloud");
    const auto costmap_scan_topic =
      declare_parameter<std::string>("costmap_scan_topic", "obstacle_monitor/filtered_scan");

    // 検出範囲の設定 (zone.*) は実行中にも変更できる (GUI の障害物検出設定から ros2 param で送る)
    param_cb_ = add_on_set_parameters_callback(
      std::bind(&ObstacleMonitor::onSetParameters, this, std::placeholders::_1));

    publish_markers_ = declare_parameter<bool>("publish_markers", true);
    const double publish_rate = declare_parameter<double>("publish_rate", 10.0);

    sub_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic, rclcpp::SensorDataQoS(),
      std::bind(&ObstacleMonitor::cloudCallback, this, std::placeholders::_1));
    sub_zone_ = create_subscription<std_msgs::msg::String>(
      zone_topic, rclcpp::QoS(10),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        zone_request_ = msg->data;
        zone_stamp_ = steady_clock_.now();
        has_zone_request_ = true;
      });
    // 障害物の記憶を消す (waypoint_manager が gnss-lio-switch の初期化を終えたとき. 初期化中の地図座標は
    // 切替の瞬間に飛ぶため、それまでに覚えたセルはずれた位置に残り、車体を囲んで動けなくなることがある)
    sub_clear_memory_ = create_subscription<std_msgs::msg::Empty>(
      "obstacle_monitor/clear_memory", rclcpp::QoS(10),
      [this](const std_msgs::msg::Empty::SharedPtr) {
        RCLCPP_INFO(get_logger(), "障害物の記憶を消しました (%zu セル)", memory_.size());
        memory_.clear();
        block_streak_ = 0;
      });
    sub_plan_ = create_subscription<nav_msgs::msg::Path>(
      plan_topic, rclcpp::QoS(1),
      std::bind(&ObstacleMonitor::planCallback, this, std::placeholders::_1));

    pub_stop_ = create_publisher<std_msgs::msg::Bool>(stop_topic, rclcpp::QoS(10));
    pub_status_ =
      create_publisher<std_msgs::msg::String>("obstacle_monitor/status", rclcpp::QoS(10));
    pub_obstacle_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "obstacle_monitor/obstacle_cloud", rclcpp::SensorDataQoS());
    pub_memory_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "obstacle_monitor/memory_cloud", rclcpp::SensorDataQoS());
    pub_blocking_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "obstacle_monitor/blocking_cloud", rclcpp::SensorDataQoS());
    pub_markers_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "obstacle_monitor/markers", rclcpp::QoS(1));
    pub_markers_2d_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "obstacle_monitor/markers_2d", rclcpp::QoS(1));
    pub_cells_seen_ =
      create_publisher<nav_msgs::msg::GridCells>("obstacle_monitor/cells_seen", rclcpp::QoS(1));
    pub_cells_memory_ =
      create_publisher<nav_msgs::msg::GridCells>("obstacle_monitor/cells_memory", rclcpp::QoS(1));
    pub_cells_blocking_ =
      create_publisher<nav_msgs::msg::GridCells>("obstacle_monitor/cells_blocking", rclcpp::QoS(1));
    pub_costmap_marking_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      costmap_marking_topic, rclcpp::SensorDataQoS());
    pub_costmap_clearing_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      costmap_clearing_topic, rclcpp::SensorDataQoS());
    pub_costmap_scan_ = create_publisher<sensor_msgs::msg::LaserScan>(
      costmap_scan_topic, rclcpp::SensorDataQoS());

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate)),
      std::bind(&ObstacleMonitor::publishState, this));

    RCLCPP_INFO(
      get_logger(), "obstacle_monitor started: cloud=%s plan=%s stop=%s",
      cloud_topic.c_str(), plan_topic.c_str(), stop_topic.c_str());
  }

private:
  // ---------------------------------------------------------------- callbacks

  static double zoneField(const ZoneProfile & z, const std::string & f)
  {
    if (f == "stop_distance") {return z.stop_distance;}
    if (f == "stop_distance_back") {return z.stop_distance_back;}
    if (f == "path_clearance_left") {return z.path_clearance_left;}
    if (f == "path_clearance_right") {return z.path_clearance_right;}
    if (f == "min_blocking_cells") {return z.min_blocking_cells;}
    if (f == "deadband_left_ratio") {return z.deadband_left_ratio;}
    if (f == "deadband_right_ratio") {return z.deadband_right_ratio;}
    if (f == "costmap_margin") {return z.costmap_margin;}
    if (f == "lookahead") {return z.lookahead;}
    if (f == "lookbehind") {return z.lookbehind;}
    if (f == "avoid") {return z.avoid;}
    if (f == "avoid_wait") {return z.avoid_wait;}
    return 0.0;
  }

  // "zone.<属性>.<項目>" を分解する。形式が違えば false
  static bool splitZoneName(const std::string & name, std::string & type, std::string & field)
  {
    if (name.rfind("zone.", 0) != 0) {
      return false;
    }
    const auto dot = name.find('.', 5);
    if (dot == std::string::npos) {
      return false;
    }
    type = name.substr(5, dot - 5);
    field = name.substr(dot + 1);
    return std::find(kZoneTypes.begin(), kZoneTypes.end(), type) != kZoneTypes.end();
  }

  // いまの区間の設定を、停止判定・不感帯の計算に使うメンバへ反映する
  void applyZone(const ZoneProfile & z, const std::string & type, int overrides)
  {
    stop_distance_ = z.stop_distance;
    stop_distance_back_ = z.stop_distance_back;
    path_clearance_left_ = z.path_clearance_left;
    path_clearance_right_ = z.path_clearance_right;
    min_blocking_cells_ = z.min_blocking_cells;
    deadband_left_ = z.path_clearance_left * z.deadband_left_ratio;
    deadband_right_ = z.path_clearance_right * z.deadband_right_ratio;
    costmap_margin_ = z.costmap_margin;
    zone_lookahead_ = z.lookahead;
    zone_lookbehind_ = z.lookbehind;
    avoid_ = z.avoid != 0;
    avoid_wait_ = z.avoid_wait;
    const std::string label = type + (overrides > 0 ? " (+" + std::to_string(overrides) + ")" : "");
    if (label != zone_label_) {
      RCLCPP_INFO(
        get_logger(), "検出範囲を切り替えました: %s (前方 %.2f / 後方 %.2f / 左 %.2f / 右 %.2f m, "
        "不感帯 左 %.2f / 右 %.2f m, costmap 除外 %.2f m, 迂回 %s)", label.c_str(), z.stop_distance,
        z.stop_distance_back, z.path_clearance_left, z.path_clearance_right, deadband_left_,
        deadband_right_, z.costmap_margin, z.avoid ? ("する (" + std::to_string(z.avoid_wait).substr(0, 4) + " s)").c_str() : "しない");
    }
    zone_type_ = type;
    zone_label_ = label;
  }

  // waypoint_manager からの指令 (属性と個別の上書き) を解釈して、いまの区間の設定を決める
  void updateZone()
  {
    if (!has_zone_request_ || (steady_clock_.now() - zone_stamp_).seconds() > zone_timeout_) {
      if (has_zone_request_ && zone_type_ != "normal") {
        RCLCPP_WARN(get_logger(), "検出範囲の指令が途絶えたため normal の設定に戻します");
      }
      applyZone(profiles_["normal"], "normal", 0);
      return;
    }
    std::stringstream ss(zone_request_);
    std::string token;
    std::getline(ss, token, ';');
    std::string type = token;
    auto it = profiles_.find(type);
    if (it == profiles_.end()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "不明な属性 '%s' のため normal の設定を使います", type.c_str());
      type = "normal";
      it = profiles_.find(type);
    }
    ZoneProfile z = it->second;
    int overrides = 0;
    while (std::getline(ss, token, ';')) {
      const auto eq = token.find('=');
      if (eq == std::string::npos) {
        continue;
      }
      try {
        if (setZoneField(z, token.substr(0, eq), std::stod(token.substr(eq + 1)))) {
          ++overrides;
          continue;
        }
      } catch (const std::exception &) {
      }
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "検出範囲の個別設定を読めません: %s", token.c_str());
    }
    applyZone(z, type, overrides);
  }

  // 実行中のパラメータ変更。zone.* 以外は値の保存だけ行い、動作には反映しない (起動時のみ有効)
  rcl_interfaces::msg::SetParametersResult onSetParameters(
    const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    auto as_double = [](const rclcpp::Parameter & p) {
        return p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ?
               static_cast<double>(p.as_int()) : p.as_double();
      };
    // 先に全部検査してから反映する (一部だけ反映されるのを防ぐ)
    for (const auto & p : params) {
      std::string type, field;
      if (!splitZoneName(p.get_name(), type, field)) {
        continue;
      }
      const auto t = p.get_type();
      const bool numeric = t == rclcpp::ParameterType::PARAMETER_DOUBLE ||
        t == rclcpp::ParameterType::PARAMETER_INTEGER;
      ZoneProfile probe;
      if (!numeric || as_double(p) < 0.0 || !setZoneField(probe, field, as_double(p))) {
        result.successful = false;
        result.reason = p.get_name() + " は 0 以上の数値にしてください";
        return result;
      }
      if ((field == "min_blocking_cells" || field == "avoid") &&
        (t != rclcpp::ParameterType::PARAMETER_INTEGER ||
        (field == "avoid" ? (p.as_int() != 0 && p.as_int() != 1) : p.as_int() < 1)))
      {
        result.successful = false;
        result.reason = p.get_name() + (field == "avoid" ? " は 0 か 1 の整数にしてください" :
          " は 1 以上の整数にしてください");
        return result;
      }
    }
    for (const auto & p : params) {
      std::string type, field;
      if (splitZoneName(p.get_name(), type, field)) {
        setZoneField(profiles_[type], field, as_double(p));
        zone_label_.clear();  // 次の点群で設定を反映し直してログに出す
        RCLCPP_INFO(get_logger(), "パラメータを変更しました: %s = %s",
          p.get_name().c_str(), p.value_to_string().c_str());
      } else if (p.get_name() == "zone_timeout") {
        zone_timeout_ = as_double(p);
      }
    }
    return result;
  }

  void planCallback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    std::vector<std::pair<double, double>> path;
    path.reserve(msg->poses.size());
    if (msg->header.frame_id == global_frame_ || msg->header.frame_id.empty()) {
      for (const auto & p : msg->poses) {
        path.emplace_back(p.pose.position.x, p.pose.position.y);
      }
    } else {
      geometry_msgs::msg::TransformStamped ts;
      try {
        ts = tf_buffer_->lookupTransform(
          global_frame_, msg->header.frame_id, tf2::TimePointZero, tf2::durationFromSec(0.1));
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "プランの座標変換に失敗: %s", ex.what());
        return;
      }
      const tf2::Transform tf = toTf2(ts);
      for (const auto & p : msg->poses) {
        const tf2::Vector3 v = tf * tf2::Vector3(p.pose.position.x, p.pose.position.y, 0.0);
        path.emplace_back(v.x(), v.y());
      }
    }
    path_ = std::move(path);
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr cloud)
  {
    tf2::Transform sensor_to_base;
    tf2::Transform sensor_to_global;
    try {
      sensor_to_base = toTf2(tf_buffer_->lookupTransform(
          robot_base_frame_, cloud->header.frame_id, cloud->header.stamp,
          tf2::durationFromSec(0.1)));
      sensor_to_global = toTf2(tf_buffer_->lookupTransform(
          global_frame_, cloud->header.frame_id, cloud->header.stamp,
          tf2::durationFromSec(0.1)));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "点群の座標変換に失敗: %s", ex.what());
      return;
    }
    const rclcpp::Time stamp(cloud->header.stamp, RCL_ROS_TIME);
    last_cloud_steady_ = steady_clock_.now();
    has_cloud_ = true;

    const std::vector<Point3> obstacles = extractObstacles(*cloud, sensor_to_base, sensor_to_global);
    updateMemory(obstacles, sensor_to_global, stamp);

    const tf2::Transform base_to_global = sensor_to_global * sensor_to_base.inverse();
    const tf2::Vector3 robot = base_to_global.getOrigin();
    std::vector<int64_t> blocking_keys;
    std::vector<std::pair<double, double>> deadband_zone;
    std::vector<Point3> ignored_cells;  // 不感帯で消したセル (可視化用)
    updateZone();  // いまの区間の属性に合わせて検出範囲を決める
    deadband_active_ = deadband_left_ > 0.0 || deadband_right_ > 0.0;
    const bool exclusion_active = deadband_active_ || costmap_margin_ > 0.0;
    if (exclusion_active) {
      deadband_zone = pathAround(robot.x(), robot.y(), zone_lookbehind_, zone_lookahead_);
    }
    if (deadband_active_) {
      // 不感帯のセルを消す。残ったセルで停止判定する
      ignored_cells = eraseCellsNearPath(deadband_zone, deadband_left_, deadband_right_);
    }
    // 迂回: ロボットの近くの止まっている障害物のセル (global_costmap に書き込んで避ける)
    std::set<int64_t> avoid_keys;
    std::vector<Point3> avoid_points;
    if (avoid_) {
      // 止まっている障害物のセルと、そこから stationary_merge_radius 以内でつながっているセルを
      // (つながりをたどって) 同じ物として扱う。YVT は 1 フレームに視野の一部しか測らないため、
      // 止まっている物の縁や、回り込んで新しく見えた面のセルは、まだ avoid_wait 見えていない。
      // それを通常の幅で停止判定すると、迂回の途中で止まってしまう
      const int reach = std::max(0, static_cast<int>(std::ceil(stationary_merge_radius_ / cell_size_ - 1e-9)));
      // たどるのは stationary_merge_steps 段まで (壁沿いを歩く人まで壁とつながって
      // 「止まっている物」にならないように)
      std::vector<std::pair<int64_t, int>> queue;  // {セル, 止まっているセルからの段数}
      for (const auto & kv : memory_) {
        const MemCell & c = kv.second;
        if (c.stationary && std::hypot(c.x - robot.x(), c.y - robot.y()) <= avoid_radius_) {
          avoid_keys.insert(kv.first);
          queue.emplace_back(kv.first, 0);
        }
      }
      for (size_t qi = 0; qi < queue.size(); ++qi) {
        const auto [key, depth] = queue[qi];
        if (depth >= stationary_merge_steps_) {
          continue;
        }
        const MemCell & c = memory_.at(key);
        const int ix = cellIndex(c.x);
        const int iy = cellIndex(c.y);
        for (int dx = -reach; dx <= reach; ++dx) {
          for (int dy = -reach; dy <= reach; ++dy) {
            if (dx * dx + dy * dy > reach * reach) {
              continue;
            }
            const int64_t k = cellKey(ix + dx, iy + dy);
            const auto it = memory_.find(k);
            if (it == memory_.end() || avoid_keys.count(k) ||
              std::hypot(it->second.x - robot.x(), it->second.y - robot.y()) > avoid_radius_)
            {
              continue;
            }
            avoid_keys.insert(k);
            queue.emplace_back(k, depth + 1);
          }
        }
      }
      // global_costmap には avoid_margin だけ太らせて書き込む。プランナは車体の幅ぎりぎりの経路を
      // 引くことがあり、そのままだと DWB が通れずに止まる (No valid trajectories) ため
      const int rings = std::max(0, static_cast<int>(std::lround(avoid_margin_ / cell_size_)));
      std::set<int64_t> marked;
      for (const int64_t k : avoid_keys) {
        const MemCell & c = memory_.at(k);
        const int ix = cellIndex(c.x);
        const int iy = cellIndex(c.y);
        for (int dx = -rings; dx <= rings; ++dx) {
          for (int dy = -rings; dy <= rings; ++dy) {
            if (dx * dx + dy * dy > rings * rings || !marked.insert(cellKey(ix + dx, iy + dy)).second) {
              continue;
            }
            avoid_points.push_back(Point3{
                (ix + dx + 0.5) * cell_size_, (iy + dy + 0.5) * cell_size_, c.z_top});
          }
        }
      }
    }
    std::vector<std::pair<double, double>> zone;
    const bool blocked = findBlockingCells(
      robot.x(), robot.y(), min_blocking_cells_, avoid_keys, blocking_keys, avoiding_cells_, zone);
    updateStopState(blocked, stamp);

    std_msgs::msg::Header global_header;
    global_header.stamp = cloud->header.stamp;
    global_header.frame_id = global_frame_;
    pub_obstacle_cloud_->publish(makeCloud(global_header, obstacles));
    std::vector<Point3> blocking_cells;
    for (const int64_t key : blocking_keys) {
      const MemCell & c = memory_.at(key);
      blocking_cells.push_back(Point3{c.x, c.y, c.z_top});
    }
    pub_blocking_cloud_->publish(makeCloud(global_header, blocking_cells));
    std::vector<Point3> memory_points;
    memory_points.reserve(memory_.size());
    for (const auto & kv : memory_) {
      // 不感帯の外側 costmap_margin までのセルも local_costmap に入れない
      // (経路のすぐ脇に残ったセルで DWB の軌道がすべて弾かれて動けなくなるのを防ぐ)
      if (exclusion_active && inPathBand(
          kv.second.x, kv.second.y, deadband_zone,
          deadband_left_ + costmap_margin_, deadband_right_ + costmap_margin_))
      {
        continue;
      }
      memory_points.push_back(Point3{kv.second.x, kv.second.y, kv.second.z_top});
    }
    pub_memory_cloud_->publish(makeCloud(global_header, memory_points));

    if (publish_markers_ && (marker_rate_ <= 0.0 || last_marker_steady_.nanoseconds() == 0 ||
      (steady_clock_.now() - last_marker_steady_).seconds() >= 1.0 / marker_rate_))
    {
      last_marker_steady_ = steady_clock_.now();
      publishMarkers(
        global_header, stamp, robot, blocking_keys, avoid_keys, zone, deadband_zone, ignored_cells);
      publishGridCells(global_header, stamp, blocking_keys);
    }
    publishCostmapOutputs(cloud->header, global_header, avoid_points);
  }

  // ------------------------------------------------------------------ helpers

  // 地面・自車体・範囲外を除いた障害物点 (global frame) を返す
  std::vector<Point3> extractObstacles(
    const sensor_msgs::msg::PointCloud2 & cloud, const tf2::Transform & sensor_to_base,
    const tf2::Transform & sensor_to_global) const
  {
    std::vector<Point3> out;
    const double self_min_x = footprint_min_x_ - self_filter_margin_;
    const double self_max_x = footprint_max_x_ + self_filter_margin_;
    const double self_half_w = footprint_half_width_ + self_filter_margin_;

    sensor_msgs::PointCloud2ConstIterator<float> it_x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(cloud, "z");
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
      if (!std::isfinite(*it_x) || !std::isfinite(*it_y) || !std::isfinite(*it_z)) {
        continue;
      }
      const tf2::Vector3 ps(*it_x, *it_y, *it_z);
      const double r = std::hypot(ps.x(), ps.y());
      if (r < min_range_ || r > max_range_) {
        continue;
      }
      const tf2::Vector3 pb = sensor_to_base * ps;
      const double height = pb.z() - ground_z_;
      if (height < min_obstacle_height_ || height > max_obstacle_height_) {
        continue;
      }
      if (pb.x() >= self_min_x && pb.x() <= self_max_x && std::abs(pb.y()) <= self_half_w) {
        continue;
      }
      const tf2::Vector3 pg = sensor_to_global * ps;
      out.push_back(Point3{pg.x(), pg.y(), pg.z()});
    }
    return out;
  }

  static int64_t cellKey(int ix, int iy)
  {
    return (static_cast<int64_t>(ix) << 32) ^ static_cast<int64_t>(static_cast<uint32_t>(iy));
  }

  int cellIndex(double v) const
  {
    return static_cast<int>(std::floor(v / cell_size_));
  }

  // セルの最も高い点が、いまセンサの視野内にあるか (= 居なくなったことを確認できる位置か)
  bool isObservable(const MemCell & c, const tf2::Transform & global_to_sensor) const
  {
    const tf2::Vector3 q = global_to_sensor * tf2::Vector3(c.x, c.y, c.z_top);
    const double d = std::hypot(q.x(), q.y());
    if (d < min_range_ || d > max_range_) {
      return false;
    }
    const double margin = visibility_margin_deg_ * M_PI / 180.0;
    const double elevation = std::atan2(q.z(), d);
    if (elevation < sensor_min_elevation_deg_ * M_PI / 180.0 + margin) {
      return false;
    }
    const double azimuth = std::atan2(q.y(), q.x());
    return std::abs(azimuth) <= 0.5 * sensor_horizontal_fov_deg_ * M_PI / 180.0 - margin;
  }

  void updateMemory(
    const std::vector<Point3> & obstacles, const tf2::Transform & sensor_to_global,
    const rclcpp::Time & stamp)
  {
    for (const auto & p : obstacles) {
      MemCell & c = memory_[cellKey(cellIndex(p.x), cellIndex(p.y))];
      // 久しぶりに見えたセルは高さを測り直す (別の物が来た可能性があるため)
      const bool fresh = c.last_seen.nanoseconds() > 0 &&
        (stamp - c.last_seen).seconds() < observed_clear_time_;
      c.z_top = fresh ? std::max(c.z_top, p.z) : p.z;
      c.x = p.x;
      c.y = p.y;
      // 最初に見えてから最後に見えたときまでが avoid_wait 以上なら止まっている障害物とする。
      // 途中の途切れは、メモリから消えない限り (= 居なくなったことを確認するまで) 許す。
      // YVT は 1 フレームに視野の一部しか測らず、同じセルに点が来る間隔はまちまちなため。
      // 歩いている人は同じセルに居る時間が短い (1 m/s で 0.5 秒程度) ので対象にならない
      if (c.first_seen.nanoseconds() == 0) {
        c.first_seen = stamp;
      }
      c.last_seen = stamp;
      if ((c.last_seen - c.first_seen).seconds() >= avoid_wait_) {
        c.stationary = true;
      }
    }

    const tf2::Transform global_to_sensor = sensor_to_global.inverse();
    for (auto it = memory_.begin(); it != memory_.end(); ) {
      const double age = (stamp - it->second.last_seen).seconds();
      const bool expired = age > memory_timeout_;
      // 短い間しか見えなかったセル (歩いている人の跡など) は早めに消す。
      // 長く見えているセル (壁・荷物) は、点群がまばらでもちらつかないよう observed_clear_time 待つ
      const bool short_lived =
        (it->second.last_seen - it->second.first_seen).seconds() < moving_cell_span_;
      const double clear_time = short_lived ? moving_clear_time_ : observed_clear_time_;
      const bool confirmed_gone =
        age > clear_time && isObservable(it->second, global_to_sensor);
      if (expired || confirmed_gone) {
        it = memory_.erase(it);
      } else {
        ++it;
      }
    }
  }

  // ロボットに最も近いプラン上の点から、後方 back [m]・前方 ahead [m] の区間を切り出す。
  // 後方はプランをさかのぼり、足りなければ最初の区間の向きのまま後ろへ延ばす
  // (Nav2 のプランはロボットの位置から始まるため、さかのぼれる分はほとんど無い)
  std::vector<std::pair<double, double>> pathAround(
    double rx, double ry, double back, double ahead) const
  {
    std::vector<std::pair<double, double>> segs;
    if (path_.size() < 2) {
      return segs;
    }
    size_t start = 0;
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < path_.size(); ++i) {
      const double d = std::hypot(path_[i].first - rx, path_[i].second - ry);
      if (d < best) {
        best = d;
        start = i;
      }
    }
    size_t first = start;
    double walked = 0.0;
    while (first > 0 && walked < back) {
      walked += std::hypot(
        path_[first].first - path_[first - 1].first, path_[first].second - path_[first - 1].second);
      --first;
    }
    if (walked < back) {
      const size_t a = std::min(first, path_.size() - 2);
      const double dx = path_[a + 1].first - path_[a].first;
      const double dy = path_[a + 1].second - path_[a].second;
      const double len = std::hypot(dx, dy);
      if (len > 1e-6) {
        const double rest = back - walked;
        segs.emplace_back(path_[first].first - dx / len * rest, path_[first].second - dy / len * rest);
      }
    }
    for (size_t i = first; i <= start; ++i) {
      segs.push_back(path_[i]);
    }
    double arc = 0.0;
    for (size_t i = start + 1; i < path_.size() && arc <= ahead; ++i) {
      arc += std::hypot(path_[i].first - path_[i - 1].first, path_[i].second - path_[i - 1].second);
      segs.push_back(path_[i]);
    }
    return segs;
  }

  // 点 (px, py) が、プラン区間 segs の中心線から進行方向に向かって左 left_width・右 right_width
  // 以内にあるか。左右は最も近い区間の向きで決める
  static bool inPathBand(
    double px, double py, const std::vector<std::pair<double, double>> & segs,
    double left_width, double right_width)
  {
    if (segs.size() < 2) {
      return false;
    }
    double best = std::numeric_limits<double>::max();
    double cross = 0.0;  // > 0 なら進行方向の左
    bool beyond_end = false;  // 区間の両端より外 (端の区間の延長上)
    for (size_t i = 0; i + 1 < segs.size(); ++i) {
      const auto & a = segs[i];
      const auto & b = segs[i + 1];
      double t = 0.0;
      const double d = distancePointToSegment(px, py, a.first, a.second, b.first, b.second, t);
      if (d < best) {
        best = d;
        const double sx = b.first - a.first;
        const double sy = b.second - a.second;
        cross = sx * (py - a.second) - sy * (px - a.first);
        // 端の区間で射影が区間の外に出る点は、帯の端の先 (半円状のはみ出し) なので含めない
        const double len2 = sx * sx + sy * sy;
        const double raw_t = len2 > 1e-12 ? ((px - a.first) * sx + (py - a.second) * sy) / len2 : 0.0;
        beyond_end = (i == 0 && raw_t < 0.0) || (i + 2 == segs.size() && raw_t > 1.0);
      }
    }
    return !beyond_end && best <= (cross >= 0.0 ? left_width : right_width);
  }

  // プラン区間 segs の中心線から、進行方向に向かって左 left_width・右 right_width 以内にある
  // メモリのセルを消し、消したセルを返す (可視化用)
  std::vector<Point3> eraseCellsNearPath(
    const std::vector<std::pair<double, double>> & segs, double left_width, double right_width)
  {
    std::vector<Point3> erased;
    for (auto it = memory_.begin(); it != memory_.end(); ) {
      if (inPathBand(it->second.x, it->second.y, segs, left_width, right_width)) {
        erased.push_back(Point3{it->second.x, it->second.y, it->second.z_top});
        it = memory_.erase(it);
      } else {
        ++it;
      }
    }
    return erased;
  }

  // 停止判定の範囲 (プランに沿って後方 stop_distance_back 〜 前方 stop_distance、
  // 中心線から左 path_clearance_left・右 path_clearance_right) にあるメモリのセルを集め、
  // min_cells 個以上あれば true を返す。zone には判定に使ったプランの区間を返す (可視化用)
  // avoid_keys (迂回する止まっている障害物) のセルは、プランが車体の幅以内を通るときだけ数える。
  // avoided には、検出帯にはかかるが迂回するため数えなかったセルの数を返す
  bool findBlockingCells(
    double rx, double ry, int min_cells, const std::set<int64_t> & avoid_keys,
    std::vector<int64_t> & blocking, int & avoided, std::vector<std::pair<double, double>> & zone) const
  {
    blocking.clear();
    avoided = 0;
    zone.clear();
    if (path_.size() < 2) {
      return false;
    }

    // ロボットに最も近いプラン上の点
    size_t start = 0;
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < path_.size(); ++i) {
      const double d = std::hypot(path_[i].first - rx, path_[i].second - ry);
      if (d < best) {
        best = d;
        start = i;
      }
    }

    // 後方: プランをさかのぼる。足りなければ最初の区間の向きのまま後ろへ延ばす
    std::vector<std::pair<double, double>> back_pts;  // start から後ろ向きの順
    double back = 0.0;
    size_t i = start;
    while (i > 0 && back < stop_distance_back_) {
      back += std::hypot(path_[i].first - path_[i - 1].first, path_[i].second - path_[i - 1].second);
      --i;
      back_pts.push_back(path_[i]);
    }
    if (back < stop_distance_back_) {
      const size_t a = std::min(i, path_.size() - 2);
      const double dx = path_[a + 1].first - path_[a].first;
      const double dy = path_[a + 1].second - path_[a].second;
      const double len = std::hypot(dx, dy);
      if (len > 1e-6) {
        const double rest = stop_distance_back_ - back;
        back_pts.emplace_back(path_[i].first - dx / len * rest, path_[i].second - dy / len * rest);
        back = stop_distance_back_;
      }
    }

    std::vector<std::pair<double, double>> segs(back_pts.rbegin(), back_pts.rend());
    segs.push_back(path_[start]);
    std::vector<double> seg_arc;  // 各点の経路長 (ロボットに最も近い点が 0、後方が負)
    for (size_t k = 0; k < segs.size(); ++k) {
      seg_arc.push_back(k == 0 ? -back : seg_arc.back() + std::hypot(
          segs[k].first - segs[k - 1].first, segs[k].second - segs[k - 1].second));
    }
    for (size_t k = start + 1; k < path_.size() && seg_arc.back() <= stop_distance_; ++k) {
      seg_arc.push_back(
        seg_arc.back() +
        std::hypot(path_[k].first - path_[k - 1].first, path_[k].second - path_[k - 1].second));
      segs.push_back(path_[k]);
    }
    if (segs.size() < 2) {
      return false;
    }
    zone = segs;

    const double reach =
      seg_arc.back() - seg_arc.front() + std::max(path_clearance_left_, path_clearance_right_);
    for (const auto & kv : memory_) {
      const MemCell & c = kv.second;
      if (std::hypot(c.x - segs.front().first, c.y - segs.front().second) > reach) {
        continue;
      }
      // 最も近い区間で、経路長と左右を決める
      double best_d = std::numeric_limits<double>::max();
      double arc = 0.0;
      double cross = 0.0;  // > 0 なら進行方向の左
      bool beyond_end = false;  // 範囲の両端より外 (端の区間の延長上)
      for (size_t k = 0; k + 1 < segs.size(); ++k) {
        double t = 0.0;
        const double d = distancePointToSegment(
          c.x, c.y, segs[k].first, segs[k].second, segs[k + 1].first, segs[k + 1].second, t);
        if (d < best_d) {
          best_d = d;
          arc = seg_arc[k] + t * (seg_arc[k + 1] - seg_arc[k]);
          const double sx = segs[k + 1].first - segs[k].first;
          const double sy = segs[k + 1].second - segs[k].second;
          cross = sx * (c.y - segs[k].second) - sy * (c.x - segs[k].first);
          // 端の区間で射影が区間の外に出る点は、範囲の端の先 (半円状のはみ出し) なので数えない
          const double len2 = sx * sx + sy * sy;
          const double raw_t = len2 > 1e-12 ?
            ((c.x - segs[k].first) * sx + (c.y - segs[k].second) * sy) / len2 : 0.0;
          beyond_end = (k == 0 && raw_t < 0.0) || (k + 2 == segs.size() && raw_t > 1.0);
        }
      }
      const double width = cross >= 0.0 ? path_clearance_left_ : path_clearance_right_;
      const bool in_zone = !beyond_end && best_d <= width && arc >= -stop_distance_back_ - 1e-6 &&
        arc <= stop_distance_;
      if (in_zone && avoid_keys.count(kv.first) &&
        best_d > footprint_half_width_ + self_filter_margin_)
      {
        ++avoided;  // 迂回経路が脇を通る止まっている障害物。止まらずに DWB に避けさせる
        continue;
      }
      if (in_zone) {
        blocking.push_back(kv.first);
      }
    }
    return static_cast<int>(blocking.size()) >= min_cells;
  }

  void updateStopState(bool blocked, const rclcpp::Time & stamp)
  {
    if (blocked) {
      block_streak_++;
      if (block_streak_ >= block_confirm_count_) {
        last_block_time_ = stamp;
        if (!stop_) {
          RCLCPP_INFO(get_logger(), "経路上に障害物: 停止して待ちます");
        }
        stop_ = true;
      }
      return;
    }
    block_streak_ = 0;
    if (stop_ && (stamp - last_block_time_).seconds() >= resume_delay_) {
      RCLCPP_INFO(get_logger(), "経路が空きました: 走行を再開します");
      stop_ = false;
    }
  }

  // 床から高さ z_top までの柱を 0.05 m 刻みで積む (高さが分かるように)
  static constexpr double kColumnStep = 0.15;  // 障害物セルの柱の 1 段の高さ [m]

  void addColumn(
    visualization_msgs::msg::Marker & cells, double x, double y, double z_top, double floor_z,
    const std_msgs::msg::ColorRGBA & col) const
  {
    // 点数を抑えるため 0.15 m 刻み・最大 10 段 (1.5 m)
    const int layers = std::max(1, static_cast<int>(std::ceil((z_top - floor_z) / kColumnStep)));
    for (int k = 0; k < std::min(layers, 10); ++k) {
      geometry_msgs::msg::Point p;
      p.x = cellIndex(x) * cell_size_ + 0.5 * cell_size_;
      p.y = cellIndex(y) * cell_size_ + 0.5 * cell_size_;
      p.z = floor_z + 0.5 * kColumnStep + kColumnStep * k;
      cells.points.push_back(p);
      cells.colors.push_back(col);
    }
  }

  void publishMarkers(
    const std_msgs::msg::Header & header, const rclcpp::Time & stamp, const tf2::Vector3 & robot,
    const std::vector<int64_t> & blocking_keys, const std::set<int64_t> & avoid_keys,
    const std::vector<std::pair<double, double>> & zone,
    const std::vector<std::pair<double, double>> & deadband_zone,
    const std::vector<Point3> & ignored_cells)
  {
    // 次のマーカーが出るまで消えないように (marker_rate に合わせる)
    const auto lifetime = rclcpp::Duration::from_seconds(
      marker_rate_ > 0.0 ? std::max(0.5, 1.5 / marker_rate_) : 0.5);
    const std::set<int64_t> blocking(blocking_keys.begin(), blocking_keys.end());
    // 床面 (global frame)。ロボットの床面の高さで描く
    const double floor_z = robot.z() + ground_z_;
    visualization_msgs::msg::MarkerArray arr;

    auto color = [](float r, float g, float b, float a) {
        std_msgs::msg::ColorRGBA c;
        c.r = r; c.g = g; c.b = b; c.a = a;
        return c;
      };

    // 障害物セル: 床から最も高い点までの柱
    visualization_msgs::msg::Marker cells;
    cells.header = header;
    cells.ns = "cells";
    cells.id = 0;
    cells.type = visualization_msgs::msg::Marker::CUBE_LIST;
    cells.action = visualization_msgs::msg::Marker::ADD;
    cells.pose.orientation.w = 1.0;
    cells.scale.x = cell_size_;
    cells.scale.y = cell_size_;
    cells.scale.z = kColumnStep;
    cells.lifetime = lifetime;
    for (const auto & kv : memory_) {
      const MemCell & c = kv.second;
      std_msgs::msg::ColorRGBA col;
      if (blocking.count(kv.first)) {
        col = color(1.0f, 0.1f, 0.1f, 0.9f);  // 経路を塞いでいる
      } else if (avoid_keys.count(kv.first)) {
        col = color(0.1f, 0.85f, 1.0f, 0.85f);  // 迂回する止まっている障害物 (global_costmap に書き込み中)
      } else if ((stamp - c.last_seen).seconds() <= observed_clear_time_) {
        // 今見えている (点群はまばらなので observed_clear_time 以内に見えたものを含める)
        col = color(1.0f, 0.6f, 0.0f, 0.8f);
      } else {
        col = color(0.7f, 0.3f, 1.0f, 0.8f);  // 記憶のみ (死角など)
      }
      addColumn(cells, c.x, c.y, c.z_top, floor_z, col);
    }
    for (const auto & c : ignored_cells) {
      addColumn(cells, c.x, c.y, c.z, floor_z, color(1.0f, 0.95f, 0.3f, 0.5f));  // 不感帯で無視
    }
    if (cells.points.empty()) {
      cells.action = visualization_msgs::msg::Marker::DELETE;
    }
    arr.markers.push_back(cells);

    // プラン区間 segs の中心線から、進行方向の左を正とした横方向の距離 lo〜hi の帯
    auto make_band = [&](
      const std::vector<std::pair<double, double>> & segs, double lo, double hi,
      const std::string & ns, int id, const std_msgs::msg::ColorRGBA & col) {
        visualization_msgs::msg::Marker band;
        band.header = header;
        band.ns = ns;
        band.id = id;
        band.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
        band.action = visualization_msgs::msg::Marker::ADD;
        band.pose.orientation.w = 1.0;
        band.scale.x = band.scale.y = band.scale.z = 1.0;
        band.color = col;
        band.lifetime = lifetime;
        for (size_t i = 0; hi > lo && i + 1 < segs.size(); ++i) {
          const double dx = segs[i + 1].first - segs[i].first;
          const double dy = segs[i + 1].second - segs[i].second;
          const double len = std::hypot(dx, dy);
          if (len < 1e-6) {
            continue;
          }
          const double nx = -dy / len;  // 進行方向の左向きの単位ベクトル
          const double ny = dx / len;
          auto pt = [&](size_t k, double w) {
              geometry_msgs::msg::Point p;
              p.x = segs[k].first + nx * w;
              p.y = segs[k].second + ny * w;
              p.z = floor_z + 0.02;
              return p;
            };
          const auto al = pt(i, hi);
          const auto ar = pt(i, lo);
          const auto bl = pt(i + 1, hi);
          const auto br = pt(i + 1, lo);
          band.points.insert(band.points.end(), {al, ar, bl, ar, br, bl});
        }
        if (band.points.empty()) {
          band.action = visualization_msgs::msg::Marker::DELETE;
        }
        return band;
      };

    // 停止判定の範囲 (検出帯): プラン区間を左右に path_clearance だけ広げた帯。
    // 不感帯があるときは不感帯を除いた左右の部分だけを描く
    const auto zone_color =
      stop_ ? color(1.0f, 0.1f, 0.1f, 0.35f) : color(0.1f, 0.9f, 0.3f, 0.25f);
    const double pl = path_clearance_left_;
    const double pr = path_clearance_right_;
    std::vector<std::array<double, 2>> detect_ranges;  // 検出帯の横方向の範囲 {lo, hi}
    if (deadband_active_) {
      detect_ranges.push_back({std::min(deadband_left_, pl), pl});
      detect_ranges.push_back({-pr, -std::min(deadband_right_, pr)});
    } else {
      detect_ranges.push_back({-pr, pl});
      detect_ranges.push_back({0.0, 0.0});  // 不感帯があるときに使う id 1 を消す
    }
    std::vector<visualization_msgs::msg::Marker> zone_bands;
    for (size_t k = 0; k < detect_ranges.size(); ++k) {
      zone_bands.push_back(make_band(
          zone, detect_ranges[k][0], detect_ranges[k][1], "stop_zone", static_cast<int>(k),
          zone_color));
      arr.markers.push_back(zone_bands.back());
    }
    // 不感帯
    const auto deadband = make_band(
      deadband_active_ ? deadband_zone : std::vector<std::pair<double, double>>{},
      -deadband_right_, deadband_left_, "pass_through_deadband", 0,
      color(1.0f, 0.85f, 0.0f, 0.3f));
    arr.markers.push_back(deadband);

    // 状態表示 (RViz は日本語を描けないため英語)
    visualization_msgs::msg::Marker text;
    text.header = header;
    text.ns = "status";
    text.id = 0;
    text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::msg::Marker::ADD;
    text.pose.position.x = robot.x();
    text.pose.position.y = robot.y();
    text.pose.position.z = floor_z + 1.6;
    text.pose.orientation.w = 1.0;
    text.scale.z = 0.3;
    text.color = stop_ ? color(1.0f, 0.2f, 0.2f, 1.0f) :
      (deadband_active_ ? color(1.0f, 0.85f, 0.0f, 1.0f) : color(0.3f, 1.0f, 0.4f, 1.0f));
    text.text = "[" + zone_label_ + "] " + (stop_ ?
      "WAIT_BLOCKED (" + std::to_string(blocking_keys.size()) + " cells)" :
      (avoiding_cells_ > 0 ? "AVOIDING (" + std::to_string(avoiding_cells_) + " cells)" : "CLEAR"));
    text.lifetime = lifetime;
    arr.markers.push_back(text);

    pub_markers_->publish(arr);

    // vizanti 用 (2D)。vizanti は TRIANGLE_LIST を描けず CUBE_LIST も位置がずれるため、
    // 停止判定の範囲は線幅 (scale.x) つきの LINE_STRIP で表し、状態表示と合わせて送る。
    // 障害物セルは obstacle_monitor/memory_cloud, blocking_cloud を vizanti の PointCloud で表示する。
    // 購読者がいないときは送らない。
    if (pub_markers_2d_->get_subscription_count() > 0) {
      visualization_msgs::msg::MarkerArray arr2d;
      // 帯 (横方向 lo〜hi) を、中心線を左へ (lo + hi) / 2 ずらした線幅 hi - lo の線で表す
      auto make_line = [&](
        const visualization_msgs::msg::Marker & band_marker,
        const std::vector<std::pair<double, double>> & segs, double lo, double hi) {
          visualization_msgs::msg::Marker line = band_marker;  // header, ns, id, 色, lifetime を引き継ぐ
          line.type = visualization_msgs::msg::Marker::LINE_STRIP;
          line.scale.x = hi - lo;
          line.points.clear();
          const double offset = 0.5 * (lo + hi);
          for (size_t k = 0; k < segs.size() && segs.size() >= 2; ++k) {
            const size_t a = k + 1 < segs.size() ? k : k - 1;
            const double dx = segs[a + 1].first - segs[a].first;
            const double dy = segs[a + 1].second - segs[a].second;
            const double len = std::max(1e-6, std::hypot(dx, dy));
            geometry_msgs::msg::Point p;
            p.x = segs[k].first - dy / len * offset;
            p.y = segs[k].second + dx / len * offset;
            p.z = floor_z + 0.02;
            line.points.push_back(p);
          }
          if (line.points.size() < 2 || band_marker.action == visualization_msgs::msg::Marker::DELETE) {
            line.action = visualization_msgs::msg::Marker::DELETE;
          }
          return line;
        };
      for (size_t k = 0; k < zone_bands.size(); ++k) {
        arr2d.markers.push_back(
          make_line(zone_bands[k], zone, detect_ranges[k][0], detect_ranges[k][1]));
      }
      arr2d.markers.push_back(make_line(
          deadband, deadband_active_ ? deadband_zone : std::vector<std::pair<double, double>>{},
          -deadband_right_, deadband_left_));
      arr2d.markers.push_back(text);
      pub_markers_2d_->publish(arr2d);
    }
  }

  // vizanti 用の障害物セル (markers の cells と同じ色分けを 3 トピックに分ける)
  void publishGridCells(
    const std_msgs::msg::Header & header, const rclcpp::Time & stamp,
    const std::vector<int64_t> & blocking_keys)
  {
    const bool want_seen = pub_cells_seen_->get_subscription_count() > 0;
    const bool want_memory = pub_cells_memory_->get_subscription_count() > 0;
    const bool want_blocking = pub_cells_blocking_->get_subscription_count() > 0;
    if (!want_seen && !want_memory && !want_blocking) {
      return;
    }
    const std::set<int64_t> blocking(blocking_keys.begin(), blocking_keys.end());
    nav_msgs::msg::GridCells seen, memory, blocked;
    for (auto * g : {&seen, &memory, &blocked}) {
      g->header = header;
      g->cell_width = cell_size_;
      g->cell_height = cell_size_;
    }
    for (const auto & kv : memory_) {
      const MemCell & c = kv.second;
      geometry_msgs::msg::Point p;
      p.x = cellIndex(c.x) * cell_size_ + 0.5 * cell_size_;
      p.y = cellIndex(c.y) * cell_size_ + 0.5 * cell_size_;
      if (blocking.count(kv.first)) {
        blocked.cells.push_back(p);
      } else if ((stamp - c.last_seen).seconds() <= observed_clear_time_) {
        seen.cells.push_back(p);
      } else {
        memory.cells.push_back(p);
      }
    }
    if (want_seen) {pub_cells_seen_->publish(seen);}
    if (want_memory) {pub_cells_memory_->publish(memory);}
    if (want_blocking) {pub_cells_blocking_->publish(blocked);}
  }

  // costmap 用の出力
  //  - global_costmap: 消去用にセンサの周り (水平 max_range) の円周上の点 (sensor frame) を出し、
  //    書き込み用に迂回する止まっている障害物のセル (global frame) を出す (迂回しないときは空)。
  //    消去 → 書き込みの順に処理されるため、セルが無くなると次の更新で消える。
  //  - local_costmap: 消去用の全ビーム +inf スキャン
  void publishCostmapOutputs(
    const std_msgs::msg::Header & sensor_header, const std_msgs::msg::Header & global_header,
    const std::vector<Point3> & avoid_points)
  {
    pub_costmap_marking_->publish(makeCloud(global_header, avoid_points));

    std::vector<Point3> ring;
    ring.reserve(720);
    for (int i = 0; i < 720; ++i) {
      const double a = -M_PI + i * M_PI / 360.0;
      ring.push_back(Point3{max_range_ * std::cos(a), max_range_ * std::sin(a), 0.0});
    }
    pub_costmap_clearing_->publish(makeCloud(sensor_header, ring));

    sensor_msgs::msg::LaserScan scan;
    scan.header = sensor_header;
    scan.angle_min = -M_PI;
    scan.angle_max = M_PI;
    // 遠方でも消去レイの間に隙間ができないよう 0.5 度刻み (8 m 先で約 7 cm 間隔)
    scan.angle_increment = M_PI / 360.0;
    scan.range_min = static_cast<float>(min_range_);
    scan.range_max = static_cast<float>(max_range_);
    scan.ranges.assign(720, std::numeric_limits<float>::infinity());
    pub_costmap_scan_->publish(scan);
  }

  // 停止指令と状態を一定周期で出力する
  void publishState()
  {
    const bool sensor_lost = !path_.empty() &&
      (!has_cloud_ || (steady_clock_.now() - last_cloud_steady_).seconds() > sensor_timeout_);
    if (sensor_lost) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "点群が届いていないため停止します");
    }

    std_msgs::msg::Bool stop_msg;
    stop_msg.data = stop_ || sensor_lost;
    pub_stop_->publish(stop_msg);

    std_msgs::msg::String status;
    status.data = sensor_lost ? "NO_SENSOR" :
      (stop_ ? "WAIT_BLOCKED" : (avoiding_cells_ > 0 ? "AVOIDING" :
      (zone_type_ == "pass_through" ? "PASS_THROUGH" : "CLEAR")));
    pub_status_->publish(status);
  }

  // ---------------------------------------------------------------- members

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Clock steady_clock_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_plan_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_zone_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_clear_memory_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_stop_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_obstacle_cloud_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_memory_cloud_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_blocking_cloud_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_2d_;
  rclcpp::Publisher<nav_msgs::msg::GridCells>::SharedPtr pub_cells_seen_;
  rclcpp::Publisher<nav_msgs::msg::GridCells>::SharedPtr pub_cells_memory_;
  rclcpp::Publisher<nav_msgs::msg::GridCells>::SharedPtr pub_cells_blocking_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_costmap_marking_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_costmap_clearing_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_costmap_scan_;
  rclcpp::TimerBase::SharedPtr timer_;
  OnSetParametersCallbackHandle::SharedPtr param_cb_;

  std::string global_frame_;
  std::string robot_base_frame_;

  double min_range_;
  double max_range_;
  double ground_z_;
  double min_obstacle_height_;
  double max_obstacle_height_;
  double footprint_min_x_;
  double footprint_max_x_;
  double footprint_half_width_;
  double self_filter_margin_;
  double cell_size_;
  double observed_clear_time_;
  double moving_cell_span_;
  double moving_clear_time_;
  double marker_rate_;
  rclcpp::Time last_marker_steady_{0, 0, RCL_STEADY_TIME};
  double memory_timeout_;
  double sensor_min_elevation_deg_;
  double sensor_horizontal_fov_deg_;
  double visibility_margin_deg_;
  int block_confirm_count_;
  double resume_delay_;
  double sensor_timeout_;

  // 検出範囲の設定 (属性ごと) と、waypoint_manager からの指令
  std::map<std::string, ZoneProfile> profiles_;
  double zone_timeout_;
  std::string zone_request_;
  bool has_zone_request_{false};
  rclcpp::Time zone_stamp_{0, 0, RCL_STEADY_TIME};
  std::string zone_type_{"normal"};  // いまの区間の属性
  std::string zone_label_;            // ログ・表示用 (個別設定の件数つき)

  // いまの区間の設定 (applyZone で決まる)
  double stop_distance_{2.0};
  double stop_distance_back_{0.0};     // 停止判定の範囲の後方 [m]
  double path_clearance_left_{0.45};   // 停止判定の範囲の左の幅 [m] (進行方向から見て)
  double path_clearance_right_{0.45};  // 停止判定の範囲の右の幅 [m]
  int min_blocking_cells_{2};
  double deadband_left_{0.0};          // 不感帯の幅 (進行方向の左) [m]
  double deadband_right_{0.0};         // 不感帯の幅 (進行方向の右) [m]
  double costmap_margin_{0.0};         // 不感帯の外側で local_costmap に入れない幅 [m]
  double zone_lookahead_{6.0};         // 不感帯・costmap 除外の前方の長さ [m]
  double zone_lookbehind_{1.0};        // 不感帯・costmap 除外の後方の長さ [m]
  bool deadband_active_{false};        // 直近の点群処理時に不感帯があったか (可視化用)
  bool avoid_{false};                  // 止まっている障害物を迂回するか
  double avoid_wait_{1.0};             // 止まっている障害物とするまでの時間 [s]
  double avoid_radius_{6.0};
  double avoid_margin_{0.1};
  double stationary_merge_radius_{0.2};
  int stationary_merge_steps_{3};
  int avoiding_cells_{0};              // 直近の判定で迂回のため数えなかったセル数 (状態表示用)
  bool publish_markers_;

  std::vector<std::pair<double, double>> path_;
  std::unordered_map<int64_t, MemCell> memory_;

  bool stop_{false};
  int block_streak_{0};
  rclcpp::Time last_block_time_{0, 0, RCL_ROS_TIME};
  bool has_cloud_{false};
  rclcpp::Time last_cloud_steady_{0, 0, RCL_STEADY_TIME};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleMonitor>());
  rclcpp::shutdown();
  return 0;
}
