// ROS 2 激光定位，移植自 Zhang Wanjie 的 jie_ware/lidar_loc。
// pose_* 表示车体在 map 中的位姿，里程计提供两次匹配之间的运动增量。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav2_msgs/srv/clear_entire_costmap.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace
{
constexpr double kDeg2Rad = M_PI / 180.0;

double normalizeAngle(double a)
{
  while (a > M_PI) {
    a -= 2.0 * M_PI;
  }
  while (a < -M_PI) {
    a += 2.0 * M_PI;
  }
  return a;
}

struct PoseCandidate
{
  double score;
  double x;
  double y;
  double yaw;
};
}  // namespace

class LidarLoc : public rclcpp::Node
{
public:
  LidarLoc()
  : rclcpp::Node("lidar_loc")
  {
    declareParameters();
    setupTf();
    setupCommunication();

    const std::string & match_topic =
      use_deskewed_scan_ ? scan_cloud_topic_ : scan_topic_;
    RCLCPP_INFO(
      get_logger(),
      "lidar_loc 启动：%s → %s（base=%s, odom=%s, 匹配话题=%s, TF=%s）",
      match_topic.c_str(), global_frame_.c_str(), base_frame_.c_str(),
      odom_frame_.c_str(), match_topic.c_str(), publish_tf_ ? "开启" : "关闭");
    if (!laser_frame_.empty()) {
      RCLCPP_INFO(get_logger(), "激光坐标系强制指定为 %s（忽略 scan.header.frame_id）",
        laser_frame_.c_str());
    }
  }

private:
  void declareParameters()
  {
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    laser_frame_ = declare_parameter<std::string>("laser_frame", "");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "scan_ts");
    scan_cloud_topic_ = declare_parameter<std::string>("scan_cloud_topic", "scan_cloud");
    use_deskewed_scan_ = declare_parameter<bool>("use_deskewed_scan", true);
    map_topic_ = declare_parameter<std::string>("map_topic", "map");
    pose_topic_ = declare_parameter<std::string>("pose_topic", "amcl_pose");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    tf_rate_ = declare_parameter<double>("tf_rate", 30.0);

    set_initial_pose_ = declare_parameter<bool>("set_initial_pose", true);
    init_x_ = declare_parameter<double>("initial_pose.x", 0.0);
    init_y_ = declare_parameter<double>("initial_pose.y", 0.0);
    init_yaw_ = declare_parameter<double>("initial_pose.yaw", 0.0);

    // 无初始位姿时才尝试全局搜索。
    global_relocalize_ = declare_parameter<bool>("global_relocalize", true);
    global_search_step_ = declare_parameter<double>("global_search_step", 0.30);
    global_yaw_step_ = declare_parameter<double>("global_yaw_step", 0.2618);  // 约 15°
    global_max_points_ = declare_parameter<int>("global_max_points", 120);
    global_candidates_ = declare_parameter<int>("global_candidates", 5);
    ambiguity_tolerance_ = declare_parameter<double>("ambiguity_tolerance", 0.01);

    field_sigma_ = declare_parameter<double>("field_sigma", 0.30);
    gradient_radius_ = declare_parameter<double>("gradient_radius", 1.0);
    search_step_ratio_ = declare_parameter<double>("search_step_ratio", 1.0);
    yaw_step_deg_ = declare_parameter<double>("yaw_step_deg", 1.0);
    refine_ratio_ = declare_parameter<double>("refine_ratio", 0.2);
    refine_iterations_ = declare_parameter<int>("refine_iterations", 40);
    max_iterations_ = declare_parameter<int>("max_iterations", 400);
    min_quality_ = declare_parameter<double>("min_quality", 0.15);
    min_points_ = declare_parameter<int>("min_points", 40);
    max_correction_trans_ = declare_parameter<double>("max_correction_trans", 0.5);
    max_correction_rot_ = declare_parameter<double>("max_correction_rot", 0.4);
    smoothing_alpha_ = declare_parameter<double>("smoothing_alpha", 0.5);
    deadband_trans_ = declare_parameter<double>("deadband_trans", 0.02);
    deadband_yaw_ = declare_parameter<double>("deadband_yaw_deg", 0.5) * kDeg2Rad;
    max_scan_points_ = declare_parameter<int>("max_scan_points", 360);
    log_period_ = declare_parameter<double>("log_period", 5.0);

    // 重定位后，旧位姿下的障碍标记可能已被遮挡，无法靠射线清除。
    clear_costmaps_ = declare_parameter<bool>("clear_costmaps_on_relocalize", true);
    global_clear_service_ = declare_parameter<std::string>(
      "global_clear_service", "global_costmap/clear_entirely_global_costmap");
    local_clear_service_ = declare_parameter<std::string>(
      "local_clear_service", "local_costmap/clear_entirely_local_costmap");
    clear_when_still_sec_ = declare_parameter<double>("clear_costmaps_when_still_sec", 0.0);

    // 静止保持：里程计在一段时间内几乎不动时冻结匹配位姿，避免长时间静止
    // 被雷达噪声或走廊等弱可观测方向带着缓慢漂移。0 表示关闭。
    stationary_hold_sec_ = declare_parameter<double>("stationary_hold_sec", 0.0);
    stationary_move_trans_ = declare_parameter<double>("stationary_move_trans", 0.01);
    stationary_move_yaw_ = declare_parameter<double>("stationary_move_yaw", 0.02);
    stationary_wake_trans_ = declare_parameter<double>("stationary_wake_trans", 0.10);
    stationary_wake_yaw_ = declare_parameter<double>("stationary_wake_yaw", 0.0873);
  }

  void setupTf()
  {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }

  void setupCommunication()
  {
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(pose_topic_, 10);

    // 使用 transient_local 接收订阅前已发布的地图。
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&LidarLoc::mapCallback, this, std::placeholders::_1));

    if (use_deskewed_scan_) {
      scan_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        scan_cloud_topic_, rclcpp::SensorDataQoS(),
        std::bind(&LidarLoc::scanCloudCallback, this, std::placeholders::_1));
    } else {
      scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic_, rclcpp::SensorDataQoS(),
        std::bind(&LidarLoc::scanCallback, this, std::placeholders::_1));
    }

    initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "initialpose", 10,
      std::bind(&LidarLoc::initialPoseCallback, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, tf_rate_));
    tf_timer_ = create_wall_timer(period, std::bind(&LidarLoc::publishTf, this));

    if (clear_costmaps_) {
      global_clear_client_ = create_client<nav2_msgs::srv::ClearEntireCostmap>(global_clear_service_);
      local_clear_client_ = create_client<nav2_msgs::srv::ClearEntireCostmap>(local_clear_service_);
    }
  }

  // Nav2 可能尚未启动，只向已就绪的服务发送清图请求。
  void clearCostmaps(const char * reason)
  {
    if (!clear_costmaps_) {
      return;
    }
    auto req = std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();
    for (auto * client : {global_clear_client_.get(), local_clear_client_.get()}) {
      if (client && client->service_is_ready()) {
        client->async_send_request(req);
      }
    }
    RCLCPP_INFO(get_logger(), "已请求清空代价地图（%s）", reason);
  }

  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    map_msg_ = *msg;
    if (map_msg_.info.resolution <= 0.0f || map_msg_.info.width == 0 || map_msg_.info.height == 0) {
      RCLCPP_ERROR(get_logger(), "地图无效（resolution=%f, %ux%u），忽略",
        map_msg_.info.resolution, map_msg_.info.width, map_msg_.info.height);
      return;
    }

    resolution_ = map_msg_.info.resolution;
    origin_x_ = map_msg_.info.origin.position.x;
    origin_y_ = map_msg_.info.origin.position.y;

    if (!buildSearchField()) {
      return;
    }
    map_ready_ = true;
    RCLCPP_INFO(
      get_logger(),
      "地图就绪：%ux%u @ %.3f m/格，origin=(%.2f, %.2f)；匹配场 %dx%d，"
      "梯度半径 %.2f m，场均值 %.1f/255",
      map_msg_.info.width, map_msg_.info.height, resolution_, origin_x_, origin_y_,
      map_field_.cols, map_field_.rows, gradient_radius_, cv::mean(map_field_)[0]);

    if (set_initial_pose_ && !pose_initialized_) {
      setPose(init_x_, init_y_, init_yaw_, "参数 initial_pose");
    }
  }

  // 将障碍物包围盒按 gradient_radius 外扩，再构建似然场。
  bool buildSearchField()
  {
    const int w = static_cast<int>(map_msg_.info.width);
    const int h = static_cast<int>(map_msg_.info.height);
    if (map_msg_.data.size() != static_cast<size_t>(w) * static_cast<size_t>(h)) {
      RCLCPP_ERROR(get_logger(), "地图数据长度 %zu 与 %dx%d 不符", map_msg_.data.size(), w, h);
      return false;
    }

    // 仅将完全占据的栅格作为匹配目标。
    cv::Mat occupied = cv::Mat::zeros(h, w, CV_8UC1);
    int xmin = w, xmax = -1, ymin = h, ymax = -1;
    for (int row = 0; row < h; ++row) {
      const int8_t * src = &map_msg_.data[static_cast<size_t>(row) * static_cast<size_t>(w)];
      uint8_t * dst = occupied.ptr<uint8_t>(row);
      for (int col = 0; col < w; ++col) {
        if (src[col] >= 100) {
          dst[col] = 255;
          xmin = std::min(xmin, col);
          xmax = std::max(xmax, col);
          ymin = std::min(ymin, row);
          ymax = std::max(ymax, row);
        }
      }
    }
    if (xmax < 0) {
      RCLCPP_ERROR(get_logger(), "地图里没有任何占据格子，无法定位");
      return false;
    }

    const int margin = std::max(1, static_cast<int>(std::lround(gradient_radius_ / resolution_)));
    const int x0 = std::max(0, xmin - margin);
    const int y0 = std::max(0, ymin - margin);
    const int x1 = std::min(w - 1, xmax + margin);
    const int y1 = std::min(h - 1, ymax + margin);
    const int cw = x1 - x0 + 1;
    const int ch = y1 - y0 + 1;

    roi_x_ = x0;  // 裁剪窗口在原地图中的栅格偏移
    roi_y_ = y0;

    cv::Mat occ_crop = occupied(cv::Rect(x0, y0, cw, ch)).clone();

    // 距离变换以零像素为目标，先将障碍掩码取反。
    cv::Mat free_space;
    cv::bitwise_not(occ_crop, free_space);
    cv::Mat dist;
    cv::distanceTransform(free_space, dist, cv::DIST_L2, 3);

    // 距离和标准差统一换算成像素，截断半径不小于一个标准差。
    const double sigma_px = std::max(1e-3, field_sigma_ / resolution_);
    const double radius_px = std::max(sigma_px, gradient_radius_ / resolution_);
    cv::Mat field(ch, cw, CV_8UC1);
    field.setTo(0);
    for (int row = 0; row < ch; ++row) {
      const float * d = dist.ptr<float>(row);
      uint8_t * f = field.ptr<uint8_t>(row);
      for (int col = 0; col < cw; ++col) {
        const double dp = static_cast<double>(d[col]);
        if (dp > radius_px) {
          continue;
        }
        const double g = std::exp(-0.5 * dp * dp / (sigma_px * sigma_px));
        f[col] = static_cast<uint8_t>(cv::saturate_cast<uchar>(255.0 * g));
      }
    }

    map_field_ = field;
    return true;
  }

  void setPose(double x, double y, double yaw, const char * reason)
  {
    pose_x_ = x;
    pose_y_ = y;
    pose_yaw_ = normalizeAngle(yaw);
    pose_initialized_ = true;
    matched_scans_ = 0;
    // 重设位姿后丢弃旧里程计参考，避免重复累计运动。
    have_odom_ref_ = false;
    // 重置静止保持和静止清图计时，避免沿用重定位前的状态。
    still_odom_time_ = 0.0;
    have_still_anchor_ = false;
    have_last_scan_sec_ = false;
    still_x_ = pose_x_;
    still_y_ = pose_y_;
    still_yaw_ = pose_yaw_;
    still_since_ = now();
    cleared_while_still_ = false;
    RCLCPP_INFO(
      get_logger(), "初始化位姿（%s）：x=%.3f y=%.3f yaw=%.1f°",
      reason, pose_x_, pose_y_, pose_yaw_ / kDeg2Rad);
  }

  void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    if (!map_ready_) {
      RCLCPP_WARN(get_logger(), "还没收到地图，忽略 initialpose");
      return;
    }
    tf2::Quaternion q;
    tf2::fromMsg(msg->pose.pose.orientation, q);
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    (void)roll;
    (void)pitch;
    setPose(
      msg->pose.pose.position.x, msg->pose.pose.position.y, yaw,
      "RViz 2D Pose Estimate / initialpose");
    clearCostmaps("手工重定位");
  }

  // 雷达到车体的外参固定，两种输入共用倒装判定。
  bool lookupLaserToBase(const std::string & frame, tf2::Transform & laser_to_base, bool & inverted)
  {
    if (frame.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "激光消息没有 frame_id，且未设置 laser_frame 参数");
      return false;
    }

    geometry_msgs::msg::TransformStamped tf_msg;
    try {
      tf_msg = tf_buffer_->lookupTransform(
        base_frame_, frame, tf2::TimePointZero, tf2::durationFromSec(0.1));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "查不到 %s -> %s：%s",
        frame.c_str(), base_frame_.c_str(), ex.what());
      return false;
    }

    // 倒装时，两条输入路径都在车体系中反转 x、y。
    tf2::Quaternion q_lidar;
    tf2::fromMsg(tf_msg.transform.rotation, q_lidar);
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(q_lidar).getRPY(roll, pitch, yaw);
    (void)yaw;
    const double tol = 0.1;
    inverted =
      std::abs(std::abs(roll) - M_PI) < tol && !(std::abs(std::abs(pitch) - M_PI) < tol);

    tf2::fromMsg(tf_msg.transform, laser_to_base);
    return true;
  }

  bool scanToBase(
    const sensor_msgs::msg::LaserScan::SharedPtr & msg,
    std::vector<cv::Point2f> & pts)
  {
    const std::string frame = laser_frame_.empty() ? msg->header.frame_id : laser_frame_;
    tf2::Transform laser_to_base;
    bool inverted = false;
    if (!lookupLaserToBase(frame, laser_to_base, inverted)) {
      return false;
    }

    const size_t n = msg->ranges.size();
    pts.clear();
    pts.reserve(n);
    double angle = msg->angle_min;
    for (size_t i = 0; i < n; ++i, angle += msg->angle_increment) {
      const float r = msg->ranges[i];
      if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max) {
        continue;
      }
      const tf2::Vector3 p_laser(r * std::cos(angle), r * std::sin(angle), 0.0);
      const tf2::Vector3 p_base = laser_to_base * p_laser;
      double px = p_base.x();
      double py = p_base.y();
      if (inverted) {
        px = -px;
        py = -py;
      }
      pts.emplace_back(static_cast<float>(px), static_cast<float>(py));
    }
    return !pts.empty();
  }

  // 点云已补偿到扫描中点，只需应用静态外参。
  bool cloudToBase(
    const sensor_msgs::msg::PointCloud2::SharedPtr & msg,
    std::vector<cv::Point2f> & pts)
  {
    const std::string frame = laser_frame_.empty() ? msg->header.frame_id : laser_frame_;
    tf2::Transform laser_to_base;
    bool inverted = false;
    if (!lookupLaserToBase(frame, laser_to_base, inverted)) {
      return false;
    }

    pts.clear();
    pts.reserve(msg->width * msg->height);
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y) {
      const float lx = *iter_x;
      const float ly = *iter_y;
      if (!std::isfinite(lx) || !std::isfinite(ly)) {
        continue;
      }
      const tf2::Vector3 p_laser(lx, ly, 0.0);
      const tf2::Vector3 p_base = laser_to_base * p_laser;
      double px = p_base.x();
      double py = p_base.y();
      if (inverted) {
        px = -px;
        py = -py;
      }
      pts.emplace_back(static_cast<float>(px), static_cast<float>(py));
    }
    return !pts.empty();
  }

  // 累加各点在似然场中的得分。双线性插值让小于一格的位姿变化也能改变得分。
  double scorePose(const std::vector<cv::Point2f> & pts, double x, double y, double yaw) const
  {
    if (map_field_.empty() || pts.empty()) {
      return 0.0;
    }
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double inv_res = 1.0 / resolution_;
    const int cols = map_field_.cols;
    const int rows = map_field_.rows;

    double sum = 0.0;
    for (const auto & p : pts) {
      const double xm = c * static_cast<double>(p.x) - s * static_cast<double>(p.y) + x;
      const double ym = s * static_cast<double>(p.x) + c * static_cast<double>(p.y) + y;
      const double fc = (xm - origin_x_) * inv_res - static_cast<double>(roi_x_);
      const double fr = (ym - origin_y_) * inv_res - static_cast<double>(roi_y_);
      if (fc < 0.0 || fr < 0.0 || fc >= cols - 1 || fr >= rows - 1) {
        continue;
      }
      const int c0 = static_cast<int>(fc);
      const int r0 = static_cast<int>(fr);
      const double tc = fc - static_cast<double>(c0);
      const double tr = fr - static_cast<double>(r0);
      const double v00 = map_field_.at<uint8_t>(r0, c0);
      const double v01 = map_field_.at<uint8_t>(r0, c0 + 1);
      const double v10 = map_field_.at<uint8_t>(r0 + 1, c0);
      const double v11 = map_field_.at<uint8_t>(r0 + 1, c0 + 1);
      sum += (1.0 - tc) * (1.0 - tr) * v00 + tc * (1.0 - tr) * v01 +
        (1.0 - tc) * tr * v10 + tc * tr * v11;
    }
    return sum;
  }

  // 每轮组合 5 个平移和 3 个朝向，得分不再提高时停止。
  double hillClimb(
    const std::vector<cv::Point2f> & pts, double & x, double & y, double & yaw,
    double step, double yaw_step, int max_iters) const
  {
    const std::vector<std::pair<double, double>> offsets = {
      {0.0, 0.0}, {step, 0.0}, {-step, 0.0}, {0.0, step}, {0.0, -step}};

    double best = scorePose(pts, x, y, yaw);
    for (int iter = 0; iter < max_iters; ++iter) {
      double best_cand = best;
      double best_dx = 0.0;
      double best_dy = 0.0;
      double best_dyaw = 0.0;
      for (const auto & off : offsets) {
        for (int j = 0; j < 3; ++j) {
          const double dyaw = (j == 0) ? 0.0 : ((j == 1) ? yaw_step : -yaw_step);
          const double s = scorePose(pts, x + off.first, y + off.second, yaw + dyaw);
          if (s > best_cand) {
            best_cand = s;
            best_dx = off.first;
            best_dy = off.second;
            best_dyaw = dyaw;
          }
        }
      }
      if (best_dx == 0.0 && best_dy == 0.0 && best_dyaw == 0.0) {
        break;
      }
      x += best_dx;
      y += best_dy;
      yaw += best_dyaw;
      best = best_cand;
    }
    return best;
  }

  // 先用粗步长收敛，再同时缩小平移和旋转步长以减小量化误差。
  void matchScan(
    const std::vector<cv::Point2f> & pts,
    double & x, double & y, double & yaw, double & quality) const
  {
    const double coarse_step = std::max(1e-3, search_step_ratio_ * resolution_);
    const double coarse_yaw = std::max(1e-4, yaw_step_deg_ * kDeg2Rad);
    hillClimb(pts, x, y, yaw, coarse_step, coarse_yaw, max_iterations_);

    const double ratio = std::clamp(refine_ratio_, 0.01, 1.0);
    hillClimb(
      pts, x, y, yaw, std::max(1e-4, ratio * coarse_step),
      std::max(1e-5, ratio * coarse_yaw), std::max(1, refine_iterations_));

    const double best = scorePose(pts, x, y, yaw);
    quality = pts.empty() ? 0.0 : best / (255.0 * static_cast<double>(pts.size()));
  }

  // 对称场景中不同位姿的得分可能接近，粗搜后用完整输入复核多个候选。
  bool globalRelocalize(const std::vector<cv::Point2f> & pts)
  {
    if (map_field_.empty() || pts.empty()) {
      return false;
    }
    const std::vector<cv::Point2f> sub = subsample(pts, global_max_points_);
    if (sub.empty()) {
      return false;
    }

    const int step_px = std::max(1, static_cast<int>(std::lround(global_search_step_ / resolution_)));
    const double yaw_step = std::max(1e-3, global_yaw_step_);
    const int yaw_bins = std::max(1, static_cast<int>(std::lround(2.0 * M_PI / yaw_step)));

    std::vector<PoseCandidate> candidates;
    for (int row = 0; row < map_field_.rows; row += step_px) {
      for (int col = 0; col < map_field_.cols; col += step_px) {
        const double wx = origin_x_ + (static_cast<double>(col + roi_x_) + 0.5) * resolution_;
        const double wy = origin_y_ + (static_cast<double>(row + roi_y_) + 0.5) * resolution_;
        for (int k = 0; k < yaw_bins; ++k) {
          const double yaw = -M_PI + static_cast<double>(k) * yaw_step;
          const double s = scorePose(sub, wx, wy, yaw);
          if (s > 0.0) {
            candidates.push_back(PoseCandidate{s, wx, wy, yaw});
          }
        }
      }
    }
    if (candidates.empty()) {
      return false;
    }
    std::sort(
      candidates.begin(), candidates.end(),
      [](const PoseCandidate & a, const PoseCandidate & b) {return a.score > b.score;});

    // 排除位置和朝向都接近的重复候选，避免集中在同一个局部最优解。
    std::vector<PoseCandidate> picked;
    for (const auto & c : candidates) {
      bool distinct = true;
      for (const auto & p : picked) {
        if (std::hypot(c.x - p.x, c.y - p.y) < 0.5 &&
          std::abs(normalizeAngle(c.yaw - p.yaw)) < 30.0 * kDeg2Rad)
        {
          distinct = false;
          break;
        }
      }
      if (distinct) {
        picked.push_back(c);
      }
      if (static_cast<int>(picked.size()) >= std::max(1, global_candidates_)) {
        break;
      }
    }

    std::vector<PoseCandidate> refined;
    refined.reserve(picked.size());
    for (const auto & c : picked) {
      double x = c.x;
      double y = c.y;
      double yaw = c.yaw;
      double q = 0.0;
      matchScan(pts, x, y, yaw, q);
      refined.push_back(PoseCandidate{q, x, y, yaw});
    }
    std::sort(
      refined.begin(), refined.end(),
      [](const PoseCandidate & a, const PoseCandidate & b) {return a.score > b.score;});

    const PoseCandidate & best = refined.front();
    if (best.score <= 0.0) {
      return false;
    }

    // 相距较远的候选得分接近时告警，仍采用第一名。
    for (size_t i = 1; i < refined.size(); ++i) {
      const PoseCandidate & other = refined[i];
      const double dist = std::hypot(best.x - other.x, best.y - other.y);
      const double dth = std::abs(normalizeAngle(best.yaw - other.yaw)) / kDeg2Rad;
      if (best.score - other.score < ambiguity_tolerance_ && (dist > 0.5 || dth > 30.0)) {
        RCLCPP_WARN(
          get_logger(),
          "全局重定位存在歧义：最优 (%.2f, %.2f, %.0f°) 与次优 (%.2f, %.2f, %.0f°) "
          "得分几乎相同（%.3f / %.3f）。房间可能近似对称，请在 RViz 里点 "
          "“2D Pose Estimate”确认，或把 set_initial_pose 打开改用手工初值。",
          best.x, best.y, best.yaw / kDeg2Rad, other.x, other.y, other.yaw / kDeg2Rad,
          best.score, other.score);
        break;
      }
    }

    setPose(best.x, best.y, best.yaw, "粗搜索全局重定位");
    clearCostmaps("粗搜索重定位");
    RCLCPP_INFO(
      get_logger(), "粗搜索复核了 %zu 个候选，最优质量 %.3f（次优 %.3f）",
      refined.size(), best.score, refined.size() > 1 ? refined[1].score : 0.0);
    return true;
  }

  static std::vector<cv::Point2f> subsample(
    const std::vector<cv::Point2f> & pts, int max_points)
  {
    if (max_points <= 0 || pts.size() <= static_cast<size_t>(max_points)) {
      return pts;
    }
    const size_t stride =
      (pts.size() + static_cast<size_t>(max_points) - 1) / static_cast<size_t>(max_points);
    std::vector<cv::Point2f> out;
    out.reserve(static_cast<size_t>(max_points) + 1);
    for (size_t i = 0; i < pts.size(); i += stride) {
      out.push_back(pts[i]);
    }
    return out;
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    std::vector<cv::Point2f> pts;
    if (!scanToBase(msg, pts)) {
      return;
    }
    processPoints(pts, msg->header.stamp);
  }

  void scanCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    std::vector<cv::Point2f> pts;
    if (!cloudToBase(msg, pts)) {
      return;
    }
    processPoints(pts, msg->header.stamp);
  }

  // LaserScan 和 PointCloud2 都先转为车体系下的二维点，再进入匹配。
  void processPoints(std::vector<cv::Point2f> pts, const rclcpp::Time & stamp)
  {
    if (!map_ready_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000, "还没收到地图（%s），先不做定位", map_topic_.c_str());
      return;
    }
    if (max_scan_points_ > 0 && pts.size() > static_cast<size_t>(max_scan_points_)) {
      pts = subsample(pts, max_scan_points_);
    }
    // 少量点也可能得到很高的归一化分数，因此单独检查采样后的点数。
    if (pts.size() < static_cast<size_t>(std::max(1, min_points_))) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "本帧只有 %zu 个有效激光点（< %d），忽略", pts.size(), min_points_);
      return;
    }

    if (!pose_initialized_) {
      if (!global_relocalize_ || global_relocalize_tried_) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "等待初始位姿：请在 RViz 里点 “2D Pose Estimate”（或打开 global_relocalize）");
        return;
      }
      global_relocalize_tried_ = true;
      if (!globalRelocalize(pts)) {
        // 搜索失败时允许下一帧重试。
        global_relocalize_tried_ = false;
        return;
      }
    }

    // T_map_base(new) = T_map_base(old) × T_odom_base(old)⁻¹ × T_odom_base(new)
    tf2::Transform odom_base;
    // 按扫描时刻查询里程计，避免把传输期间的运动计入预测。
    const bool have_odom = lookupOdomBase(odom_base, stamp);
    double pred_x = pose_x_;
    double pred_y = pose_y_;
    double pred_yaw = pose_yaw_;
    if (have_odom && have_odom_ref_) {
      const tf2::Transform delta = odom_base_ref_.inverse() * odom_base;
      const tf2::Transform pred = mapBaseTransform(pose_x_, pose_y_, pose_yaw_) * delta;
      pred_x = pred.getOrigin().x();
      pred_y = pred.getOrigin().y();
      pred_yaw = yawOf(pred.getRotation());
    }

    // 以锚点位姿判断累计位移，避免极慢速度逐帧小于阈值时被误判为静止。
    const double stamp_sec = stamp.seconds();
    double scan_dt = 0.0;
    if (have_last_scan_sec_ && stamp_sec > last_scan_sec_) {
      scan_dt = std::clamp(stamp_sec - last_scan_sec_, 0.0, 1.0);
    }
    last_scan_sec_ = stamp_sec;
    have_last_scan_sec_ = true;

    bool odom_still = false;
    if (have_odom && have_odom_ref_) {
      if (!have_still_anchor_) {
        still_odom_anchor_ = odom_base;
        have_still_anchor_ = true;
        still_odom_time_ = 0.0;
      } else {
        const tf2::Transform anchor_delta = still_odom_anchor_.inverse() * odom_base;
        const auto anchor_origin = anchor_delta.getOrigin();
        const double anchor_trans = std::hypot(anchor_origin.x(), anchor_origin.y());
        const double anchor_yaw =
          std::abs(normalizeAngle(yawOf(anchor_delta.getRotation())));
        if (anchor_trans > stationary_move_trans_ || anchor_yaw > stationary_move_yaw_) {
          still_odom_anchor_ = odom_base;
          still_odom_time_ = 0.0;
        } else {
          still_odom_time_ += scan_dt;
          odom_still = true;
        }
      }
    } else {
      have_still_anchor_ = false;
      still_odom_time_ = 0.0;
    }

    const bool hold_pose =
      stationary_hold_sec_ > 0.0 && odom_still &&
      still_odom_time_ >= stationary_hold_sec_;

    if (hold_pose) {
      // 静止保持期间仍抽查一次匹配：只有质量达标且偏移明显大于唤醒阈值
      // 才解除保持（例如车被搬动、轮子未转的情况），避免被静态扫描噪声推动。
      double wake_x = pose_x_;
      double wake_y = pose_y_;
      double wake_yaw = pose_yaw_;
      double wake_quality = 0.0;
      matchScan(pts, wake_x, wake_y, wake_yaw, wake_quality);
      const double wake_trans = std::hypot(wake_x - pose_x_, wake_y - pose_y_);
      const double wake_rot =
        std::abs(normalizeAngle(wake_yaw - pose_yaw_));
      const bool should_wake = wake_quality >= min_quality_ &&
        (wake_trans > stationary_wake_trans_ || wake_rot > stationary_wake_yaw_);
      if (should_wake &&
        wake_trans <= max_correction_trans_ && wake_rot <= max_correction_rot_)
      {
        pose_x_ = wake_x;
        pose_y_ = wake_y;
        pose_yaw_ = normalizeAngle(wake_yaw);
        still_odom_time_ = 0.0;
        still_odom_anchor_ = odom_base;
        have_still_anchor_ = true;
        RCLCPP_INFO(
          get_logger(),
          "静止保持被匹配唤醒（修正 %.1f cm / %.1f°，质量 %.3f）",
          wake_trans * 100.0, wake_rot / kDeg2Rad, wake_quality);
      } else {
        // 位姿沿用上次匹配结果，不让静态扫描噪声累积成漂移；刷新里程计参考，
        // 使发布 map->odom 时能抵消 EKF 的微小残余漂移，map->base 保持不动。
        odom_base_ref_ = odom_base;
        have_odom_ref_ = true;
        ++matched_scans_;
        publishPose(stamp);
        publishTf();
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), static_cast<int64_t>(std::max(0.1, log_period_) * 1000),
          "静止保持位姿 x=%.3f y=%.3f yaw=%.1f°（忽略匹配修正）",
          pose_x_, pose_y_, pose_yaw_ / kDeg2Rad);
        maybeClearCostmapsWhenStill(now());
        return;
      }
    }

    double x = pred_x;
    double y = pred_y;
    double yaw = pred_yaw;
    double quality = 0.0;
    matchScan(pts, x, y, yaw, quality);

    // 限制相对预测值的修正量，而非车辆两帧之间的行驶距离。
    const double corr = std::hypot(x - pred_x, y - pred_y);
    const double corr_yaw = std::abs(normalizeAngle(yaw - pred_yaw));
    if (corr > max_correction_trans_ || corr_yaw > max_correction_rot_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "匹配修正量过大（%.2f m / %.1f°），已丢弃本帧", corr, corr_yaw / kDeg2Rad);
      return;
    }

    // 初始化后首帧跳过质量门限，仍受修正量限制。
    if (matched_scans_ > 0 && quality < min_quality_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "匹配质量过低（%.3f < %.3f），本帧不更新位姿", quality, min_quality_);
      return;
    }

    // 死区内沿用预测值，死区外只平滑匹配残差，不削弱里程计运动。
    if (corr < deadband_trans_ && corr_yaw < deadband_yaw_) {
      pose_x_ = pred_x;
      pose_y_ = pred_y;
      pose_yaw_ = pred_yaw;
    } else {
      const double alpha = std::clamp(smoothing_alpha_, 0.05, 1.0);
      pose_x_ = pred_x + alpha * (x - pred_x);
      pose_y_ = pred_y + alpha * (y - pred_y);
      pose_yaw_ = normalizeAngle(pred_yaw + alpha * normalizeAngle(yaw - pred_yaw));
    }

    if (have_odom) {
      odom_base_ref_ = odom_base;
      have_odom_ref_ = true;
    }
    ++matched_scans_;
    publishPose(stamp);
    publishTf();

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), static_cast<int64_t>(std::max(0.1, log_period_) * 1000),
      "位姿 x=%.3f y=%.3f yaw=%.1f° | 质量 %.3f | 本帧修正 %.1f cm / %.2f° | %zu 点",
      pose_x_, pose_y_, pose_yaw_ / kDeg2Rad, quality, corr * 100.0, corr_yaw / kDeg2Rad,
      pts.size());

    // 每段静止期只请求一次清图，位姿变化超过阈值后重新计时。
    maybeClearCostmapsWhenStill(now());
  }

  void maybeClearCostmapsWhenStill(const rclcpp::Time & now_t)
  {
    if (clear_when_still_sec_ <= 0.0) {
      return;
    }
    const bool moved =
      std::hypot(pose_x_ - still_x_, pose_y_ - still_y_) > 0.05 ||
      std::abs(normalizeAngle(pose_yaw_ - still_yaw_)) > 5.0 * kDeg2Rad;
    if (moved) {
      still_x_ = pose_x_;
      still_y_ = pose_y_;
      still_yaw_ = pose_yaw_;
      still_since_ = now_t;
      cleared_while_still_ = false;
    } else if (!cleared_while_still_ &&
      (now_t - still_since_).seconds() > clear_when_still_sec_)
    {
      clearCostmaps("静止自动清理");
      cleared_while_still_ = true;
    }
  }

  // 没有匹配时刻的里程计参考时，才用最新 TF 发布定位变换。
  bool lookupOdomBase(tf2::Transform & out, double timeout_sec = 0.05)
  {
    try {
      const auto ts = tf_buffer_->lookupTransform(
        odom_frame_, base_frame_, tf2::TimePointZero, tf2::durationFromSec(timeout_sec));
      tf2::fromMsg(ts.transform, out);
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  bool lookupOdomBase(
    tf2::Transform & out, const rclcpp::Time & stamp, double timeout_sec = 0.05)
  {
    try {
      const auto ts = tf_buffer_->lookupTransform(
        odom_frame_, base_frame_, tf2_ros::fromRclcpp(stamp),
        tf2::durationFromSec(timeout_sec));
      tf2::fromMsg(ts.transform, out);
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  static tf2::Transform mapBaseTransform(double x, double y, double yaw)
  {
    tf2::Transform t;
    t.setOrigin(tf2::Vector3(x, y, 0.0));
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    t.setRotation(q);
    return t;
  }

  static double yawOf(const tf2::Quaternion & q)
  {
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    return yaw;
  }

  void publishPose(const rclcpp::Time & stamp)
  {
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = global_frame_;
    msg.pose.pose.position.x = pose_x_;
    msg.pose.pose.position.y = pose_y_;
    msg.pose.pose.position.z = 0.0;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, pose_yaw_);
    msg.pose.pose.orientation = tf2::toMsg(q);

    // 固定协方差仅为占位值，并非匹配器估计的不确定度。
    auto & cov = msg.pose.covariance;
    cov.fill(0.0);
    cov[0] = 0.02;
    cov[7] = 0.02;
    cov[35] = 0.1;
    pose_pub_->publish(msg);
  }

  void publishTf()
  {
    if (!publish_tf_ || !pose_initialized_ || !map_ready_) {
      return;
    }

    // 使用匹配时刻的 odom → base；改用最新值会抵消两次扫描之间的运动。
    tf2::Transform odom_to_base_tf;
    if (have_odom_ref_) {
      odom_to_base_tf = odom_base_ref_;
    } else if (lookupOdomBase(odom_to_base_tf, 0.1)) {
      last_odom_base_ = odom_to_base_tf;
      have_last_odom_base_ = true;
    } else if (have_last_odom_base_) {
      odom_to_base_tf = last_odom_base_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "查不到 %s -> %s，暂用上一次的变换继续发布 map->odom",
        odom_frame_.c_str(), base_frame_.c_str());
    } else {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000, "查不到 %s -> %s，且无缓存，本周期不发布 map->odom",
        odom_frame_.c_str(), base_frame_.c_str());
      return;
    }

    // T_map_odom = T_map_base × T_odom_base⁻¹
    tf2::Transform map_to_base;
    map_to_base.setOrigin(tf2::Vector3(pose_x_, pose_y_, 0.0));
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, pose_yaw_);
    map_to_base.setRotation(q);

    const tf2::Transform map_to_odom = map_to_base * odom_to_base_tf.inverse();

    geometry_msgs::msg::TransformStamped out;
    out.header.stamp = now();
    out.header.frame_id = global_frame_;
    out.child_frame_id = odom_frame_;
    tf2::toMsg(map_to_odom, out.transform);
    tf_broadcaster_->sendTransform(out);
  }

  // 参数
  std::string base_frame_;
  std::string odom_frame_;
  std::string global_frame_;
  std::string laser_frame_;
  std::string scan_topic_;
  std::string scan_cloud_topic_;
  bool use_deskewed_scan_{true};
  std::string map_topic_;
  std::string pose_topic_;
  bool publish_tf_{true};
  double tf_rate_{30.0};

  bool set_initial_pose_{true};
  double init_x_{0.0};
  double init_y_{0.0};
  double init_yaw_{0.0};

  bool global_relocalize_{true};
  double global_search_step_{0.30};
  double global_yaw_step_{0.2618};
  int global_max_points_{120};
  int global_candidates_{5};
  double ambiguity_tolerance_{0.01};

  double field_sigma_{0.30};
  double gradient_radius_{1.0};
  double search_step_ratio_{1.0};
  double yaw_step_deg_{1.0};
  double refine_ratio_{0.2};
  int refine_iterations_{40};
  int max_iterations_{400};
  double min_quality_{0.15};
  int min_points_{40};
  double max_correction_trans_{0.5};
  double max_correction_rot_{0.4};
  double smoothing_alpha_{0.5};
  double deadband_trans_{0.02};
  double deadband_yaw_{0.5 * M_PI / 180.0};
  int max_scan_points_{360};
  double log_period_{5.0};

  bool clear_costmaps_{true};
  std::string global_clear_service_;
  std::string local_clear_service_;
  double clear_when_still_sec_{0.0};
  double still_x_{0.0};
  double still_y_{0.0};
  double still_yaw_{0.0};
  rclcpp::Time still_since_{0, 0, RCL_ROS_TIME};
  bool cleared_while_still_{false};

  double stationary_hold_sec_{0.0};
  double stationary_move_trans_{0.01};
  double stationary_move_yaw_{0.02};
  double stationary_wake_trans_{0.10};
  double stationary_wake_yaw_{0.0873};
  tf2::Transform still_odom_anchor_;
  bool have_still_anchor_{false};
  double still_odom_time_{0.0};
  double last_scan_sec_{0.0};
  bool have_last_scan_sec_{false};

  // 地图与匹配场
  nav_msgs::msg::OccupancyGrid map_msg_;
  cv::Mat map_field_;
  int roi_x_{0};
  int roi_y_{0};
  double resolution_{0.05};
  double origin_x_{0.0};
  double origin_y_{0.0};
  bool map_ready_{false};

  // 地图系位姿与匹配状态
  double pose_x_{0.0};
  double pose_y_{0.0};
  double pose_yaw_{0.0};
  bool pose_initialized_{false};
  bool global_relocalize_tried_{false};
  int matched_scans_{0};

  // 匹配时刻的里程计参考，同时用于下一帧预测和 TF 发布。
  tf2::Transform odom_base_ref_;
  bool have_odom_ref_{false};

  // 启动阶段的 TF 缓存，不参与位姿预测。
  tf2::Transform last_odom_base_;
  bool have_last_odom_base_{false};

  // ROS 接口
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_cloud_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr global_clear_client_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr local_clear_client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LidarLoc>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
