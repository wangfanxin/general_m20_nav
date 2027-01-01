/**
 * @file base_link_cloud_filter_node.cpp
 * @brief 山猫 M20 Pro base_link 点云自遮挡裁剪与帧名规范化节点（零外参/零 TF 变换）。
 *
 * M20 Pro base_link self-occlusion crop filter & frame normalizer.
 *
 * 设计依据 (对应 §3.1 & A0-1 / A0-4 / E-31):
 *   1. 山猫 M20 Pro 出厂默认 send_separately=false 时，/LIDAR/POINTS (10 Hz) 已由原厂
 *      rsdriver 在驱动层完成前后双 96 线雷达拼接并变换至 base_link 坐标系，仅 header 的
 *      frame_id 仍写为 lidar_link。
 *   2. BIEVR 模式按逐点时间同步并校正两颗雷达的残余倾角，无需 TF 查询：
 *      - 过滤非有限点 (NaN/Inf) 与超出 [min_range, max_range] 的点；
 *      - 剔除 M20 机身/轮腿自遮挡包围盒内的点（定义在 base_link，默认不误裁台阶立面）；
 *      - 原样拷贝保留每个点的完整二进制记录（point_step 字节），100% 无损保留
 *        intensity / ring / timestamp 等全部字段（同时兼容 XYZIRT 与 XYZI）；
 *      - 将输出 header.frame_id 规范化为 target_frame ("base_link")，供 SCAN-Planner
 *        (cloud_is_world=false, need_extrinsic=false) 与 RViz2 (通过 world->base_link TF)
 *        直接使用，避免为 lidar_link 伪造 TF。
 */

#include "m20_scan_windows.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <unordered_set>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace scan_planner
{

class BaseLinkCloudFilterNode : public rclcpp::Node
{
public:
  BaseLinkCloudFilterNode() : Node("base_link_cloud_filter")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/LIDAR/POINTS");
    output_topic_ = declare_parameter<std::string>("output_topic", "/m20/lidar/points_filtered");
    target_frame_ = declare_parameter<std::string>("target_frame", "base_link");

    input_qos_best_effort_ = declare_parameter<bool>("input_qos_best_effort", true);
    output_qos_reliable_ = declare_parameter<bool>("output_qos_reliable", true);
    restamp_to_now_ = declare_parameter<bool>("restamp_to_now", false);

    sync_heads_ = declare_parameter<bool>("sync_dual_heads", false);
    if (sync_heads_) {
      if (restamp_to_now_) throw std::invalid_argument("M20 sync requires acquisition timestamps");
      windows_.configure(declare_parameter<double>("lidar_to_imu_ms", 0.),
                         declare_parameter<std::vector<double>>("head_tilt_deg", {0.,0.,0.,0.}));
    }

    min_range_ = declare_parameter<double>("min_range", 0.22);
    max_range_ = declare_parameter<double>("max_range", 30.0);
    z_min_ = declare_parameter<double>("z_min", -1.6);
    z_max_ = declare_parameter<double>("z_max", 1.6);
    voxel_leaf_size_ = declare_parameter<double>("voxel_leaf_size", 0.05);
    far_ray_clamp_range_ = declare_parameter<double>("far_ray_clamp_range", 5.3);
    far_voxel_leaf_size_ = declare_parameter<double>("far_voxel_leaf_size", 0.15);
    pub_queue_depth_ = std::max(1, static_cast<int>(declare_parameter<int>("pub_queue_depth", 2)));
    enable_self_filter_ = declare_parameter<bool>("enable_self_filter", true);
    self_filter_min_ = declare_parameter<std::vector<double>>(
        "self_filter_min", {-0.46, -0.30, -0.38});
    self_filter_max_ = declare_parameter<std::vector<double>>(
        "self_filter_max", {0.46, 0.30, 0.25});

    seen_voxels_.reserve(16384);

    rclcpp::QoS pub_qos(static_cast<std::size_t>(pub_queue_depth_));
    if (output_qos_reliable_)
    {
      pub_qos.reliable();
    }
    else
    {
      pub_qos.best_effort();
    }
    pub_qos.durability_volatile();
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, pub_qos);

    rclcpp::QoS sub_qos = input_qos_best_effort_
                              ? rclcpp::SensorDataQoS()
                              : rclcpp::QoS(static_cast<std::size_t>(pub_queue_depth_)).reliable();
    sub_qos.keep_last(sync_heads_ ? 4 : 1);
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, sub_qos,
        std::bind(&BaseLinkCloudFilterNode::cloudCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
        get_logger(),
        "BaseLinkCloudFilter ready (NO TF/extrinsic applied): '%s' -> '%s' (frame='%s', "
        "self_filter=%s, range=[%.2f, %.1f]m, z=[%.2f, %.2f]m, voxel=%.3fm, far_clamp=%.2fm/%.2fm, q=%d, restamp=%s)",
        input_topic_.c_str(), output_topic_.c_str(), target_frame_.c_str(),
        enable_self_filter_ ? "true" : "false", min_range_, max_range_,
        z_min_, z_max_, voxel_leaf_size_, far_ray_clamp_range_, far_voxel_leaf_size_,
        pub_queue_depth_, restamp_to_now_ ? "true" : "false");
  }

private:
  static const sensor_msgs::msg::PointField *findField(
      const sensor_msgs::msg::PointCloud2 &msg, const std::string &name)
  {
    for (const auto &f : msg.fields)
    {
      if (f.name == name)
      {
        return &f;
      }
    }
    return nullptr;
  }

  static double readFloatField(
      const std::uint8_t *base_ptr, const sensor_msgs::msg::PointField &field,
      std::uint32_t point_step)
  {
    const std::uint8_t *ptr = base_ptr + field.offset;
    if (field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
        field.offset + sizeof(float) <= point_step)
    {
      float v = 0.0f;
      std::memcpy(&v, ptr, sizeof(float));
      return static_cast<double>(v);
    }
    if (field.datatype == sensor_msgs::msg::PointField::FLOAT64 &&
        field.offset + sizeof(double) <= point_step)
    {
      double v = 0.0;
      std::memcpy(&v, ptr, sizeof(double));
      return v;
    }
    return std::numeric_limits<double>::quiet_NaN();
  }

  static void writeFloatField(
      std::uint8_t *base_ptr, const sensor_msgs::msg::PointField &field,
      std::uint32_t point_step, double value)
  {
    std::uint8_t *ptr = base_ptr + field.offset;
    if (field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
        field.offset + sizeof(float) <= point_step)
    {
      const float v = static_cast<float>(value);
      std::memcpy(ptr, &v, sizeof(float));
    }
    else if (field.datatype == sensor_msgs::msg::PointField::FLOAT64 &&
             field.offset + sizeof(double) <= point_step)
    {
      std::memcpy(ptr, &value, sizeof(double));
    }
  }

  static std::uint64_t packVoxelKey(double x, double y, double z, double inv_leaf, bool is_far)
  {
    constexpr std::int64_t kBias = 1LL << 20;
    constexpr std::uint64_t kMask = (1ULL << 21) - 1ULL;
    const auto ix = static_cast<std::uint64_t>(
                        static_cast<std::int64_t>(std::floor(x * inv_leaf)) + kBias) &
                    kMask;
    const auto iy = static_cast<std::uint64_t>(
                        static_cast<std::int64_t>(std::floor(y * inv_leaf)) + kBias) &
                    kMask;
    const auto iz = static_cast<std::uint64_t>(
                        static_cast<std::int64_t>(std::floor(z * inv_leaf)) + kBias) &
                    kMask;
    return (is_far ? (1ULL << 63) : 0ULL) | (ix << 42) | (iy << 21) | iz;
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    if (!msg || msg->point_step == 0 || msg->data.empty())
    {
      return;
    }

    if (!sync_heads_) {
      filter(msg, msg->data, msg->header.stamp);
      return;
    }
    using Field = sensor_msgs::msg::PointField;
    auto field = [&](const char* name, unsigned offset, unsigned type) {
      const auto* f=findField(*msg,name);
      return f && f->offset==offset && f->datatype==type && f->count==1;
    };
    if (msg->is_bigendian || msg->point_step!=M20ScanWindows::step ||
        msg->data.size()!=std::size_t(msg->width)*msg->height*M20ScanWindows::step ||
        !field("x",0,Field::FLOAT32) || !field("y",4,Field::FLOAT32) ||
        !field("z",8,Field::FLOAT32) || !field("intensity",12,Field::FLOAT32) ||
        !field("ring",16,Field::UINT16) || !field("timestamp",18,Field::FLOAT64)) {
      windows_.reset();
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid M20 XYZIRT scan layout");
      return;
    }
    if (!windows_.push(msg->data.data(), msg->data.size(), now().nanoseconds(),
                       [&](const M20ScanWindows::Window& w) {
                         filter(msg, w.bytes, rclcpp::Time(w.last));
                       })) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Dropped incomplete or invalid M20 dual-head scan");
    }
  }

  void filter(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg,
              const std::vector<std::uint8_t>& bytes, const builtin_interfaces::msg::Time& stamp)
  {
    const auto *fx = findField(*msg, "x");
    const auto *fy = findField(*msg, "y");
    const auto *fz = findField(*msg, "z");
    if (!fx || !fy || !fz)
    {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Input cloud on '%s' is missing x/y/z fields; ignoring.", input_topic_.c_str());
      return;
    }

    const std::size_t declared_pts =
        static_cast<std::size_t>(msg->width) * static_cast<std::size_t>(msg->height);
    const std::size_t safe_pts = bytes.size() / msg->point_step;
    const std::size_t total_pts = sync_heads_ ? safe_pts : std::min(declared_pts, safe_pts);

    const double min_r2 = min_range_ * min_range_;
    const double max_r2 = max_range_ * max_range_;
    const bool use_z_crop = z_max_ > z_min_;
    const bool use_voxel = voxel_leaf_size_ > 1e-4;
    const double inv_near_leaf = use_voxel ? (1.0 / voxel_leaf_size_) : 0.0;
    const bool use_far_clamp = far_ray_clamp_range_ > min_range_;
    const double far_r2 = use_far_clamp ? (far_ray_clamp_range_ * far_ray_clamp_range_) : max_r2;
    const double eff_far_leaf = (far_voxel_leaf_size_ > 1e-4) ? far_voxel_leaf_size_ : voxel_leaf_size_;
    const bool use_far_voxel = eff_far_leaf > 1e-4;
    const double inv_far_leaf = use_far_voxel ? (1.0 / eff_far_leaf) : 0.0;
    const bool valid_box = enable_self_filter_ &&
                           self_filter_min_.size() == 3 &&
                           self_filter_max_.size() == 3;

    if (use_voxel || use_far_voxel)
    {
      seen_voxels_.clear();
    }

    sensor_msgs::msg::PointCloud2 out;
    out.header.frame_id = target_frame_;
    if (restamp_to_now_)
    {
      out.header.stamp = now();
    }
    else
    {
      out.header.stamp = stamp;
    }
    out.height = 1;
    out.fields = msg->fields;
    out.is_bigendian = msg->is_bigendian;
    out.point_step = msg->point_step;
    out.is_dense = true;
    out.data.reserve(std::min<std::size_t>(total_pts, 12000) * msg->point_step);

    std::size_t kept = 0;
    std::size_t cropped_self = 0;
    std::size_t dedup_dropped = 0;

    for (std::size_t i = 0; i < total_pts; ++i)
    {
      const std::uint8_t *src = bytes.data() + i * msg->point_step;
      const double x = readFloatField(src, *fx, msg->point_step);
      const double y = readFloatField(src, *fy, msg->point_step);
      const double z = readFloatField(src, *fz, msg->point_step);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
      {
        continue;
      }

      const double r2 = x * x + y * y + z * z;
      if (r2 < min_r2 || r2 > max_r2)
      {
        continue;
      }

      if (valid_box &&
          x >= self_filter_min_[0] && x <= self_filter_max_[0] &&
          y >= self_filter_min_[1] && y <= self_filter_max_[1] &&
          z >= self_filter_min_[2] && z <= self_filter_max_[2])
      {
        ++cropped_self;
        continue;
      }

      double ox = x;
      double oy = y;
      double oz = z;
      bool is_far = false;
      if (use_far_clamp && r2 > far_r2)
      {
        const double scale = far_ray_clamp_range_ / std::sqrt(r2);
        ox = x * scale;
        oy = y * scale;
        oz = z * scale;
        is_far = true;
      }

      if (use_z_crop && (oz < z_min_ || oz > z_max_))
      {
        continue;
      }

      if (!is_far && use_voxel)
      {
        const auto key = packVoxelKey(ox, oy, oz, inv_near_leaf, false);
        if (!seen_voxels_.insert(key).second)
        {
          ++dedup_dropped;
          continue;
        }
      }
      else if (is_far && use_far_voxel)
      {
        const auto key = packVoxelKey(ox, oy, oz, inv_far_leaf, true);
        if (!seen_voxels_.insert(key).second)
        {
          ++dedup_dropped;
          continue;
        }
      }

      const std::size_t write_offset = out.data.size();
      out.data.insert(out.data.end(), src, src + msg->point_step);
      if (is_far)
      {
        std::uint8_t *dst = out.data.data() + write_offset;
        writeFloatField(dst, *fx, msg->point_step, ox);
        writeFloatField(dst, *fy, msg->point_step, oy);
        writeFloatField(dst, *fz, msg->point_step, oz);
      }
      ++kept;
    }

    out.width = static_cast<std::uint32_t>(kept);
    out.row_step = out.width * out.point_step;
    pub_->publish(out);

    ++frame_count_;
    if (frame_count_ == 1 || frame_count_ % 200 == 0)
    {
      RCLCPP_INFO(
          get_logger(),
          "Filtered base_link cloud #%zu (input frame_id='%s' ignored): %zu -> %zu pts "
          "(self-cropped=%zu, voxel-dedup=%zu)",
          frame_count_, msg->header.frame_id.c_str(), total_pts, kept, cropped_self, dedup_dropped);
    }
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string target_frame_;
  bool input_qos_best_effort_{true};
  bool output_qos_reliable_{true};
  bool restamp_to_now_{false};
  bool sync_heads_{false};
  M20ScanWindows windows_;
  double min_range_{0.22};
  double max_range_{30.0};
  double z_min_{-1.6};
  double z_max_{1.6};
  double voxel_leaf_size_{0.05};
  double far_ray_clamp_range_{5.3};
  double far_voxel_leaf_size_{0.15};
  int pub_queue_depth_{2};
  bool enable_self_filter_{true};
  std::vector<double> self_filter_min_;
  std::vector<double> self_filter_max_;
  std::unordered_set<std::uint64_t> seen_voxels_;
  std::size_t frame_count_{0};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

}  // namespace scan_planner

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scan_planner::BaseLinkCloudFilterNode>());
  rclcpp::shutdown();
  return 0;
}
