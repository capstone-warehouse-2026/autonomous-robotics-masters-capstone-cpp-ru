#include "capstone_localization/localization_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <cmath>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <stdexcept>

#include "capstone_localization/localization.hpp"
#include "capstone_localization/runtime_telemetry.hpp"
namespace capstone_localization {
namespace {
std::string model_path(LocalizationNode &node) {
    auto path = node.declare_parameter<std::string>("model_path", "");
    if (path.empty()) {
        path = ament_index_cpp::get_package_share_directory("capstone_localization") +
               "/models/covariance_mlp.txt";
        node.set_parameter(rclcpp::Parameter("model_path", path));
    }
    return path;
}
double yaw(const geometry_msgs::msg::Quaternion &q) {
    return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}
geometry_msgs::msg::Quaternion quaternion(double a) {
    geometry_msgs::msg::Quaternion q;
    q.z = std::sin(a / 2);
    q.w = std::cos(a / 2);
    return q;
}
void pose_msg(const Filter &f, geometry_msgs::msg::PoseWithCovariance &p) {
    p.pose.position.x = f.pose.x();
    p.pose.position.y = f.pose.y();
    p.pose.orientation = quaternion(f.pose.z());
    p.covariance.fill(0);
    p.covariance[14] = p.covariance[21] = p.covariance[28] = 1e6;
    const int idx[3] = {0, 1, 5};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            p.covariance[idx[i] * 6 + idx[j]] = f.covariance(i, j);
}
}  // пространство имён
struct LocalizationNode::Impl {
    LocalizationNode &node;
    Localization filter;
    tf2_ros::Buffer buffer;
    tf2_ros::TransformListener listener;
    tf2_ros::TransformBroadcaster broadcaster;
    double imu_stamp = -1, imu_rate = 0, imu_timeout;
    bool imu_valid = false;
    bool publish_map_tf;
    RuntimeTelemetry telemetry;
    std::optional<std::int64_t> last_pose_stamp;
    std::optional<double> last_wheel_stamp, last_scan_stamp;
    std::string last_update = "startup";
    bool last_update_ok = false;
    std::uint64_t clock_resets = 0, accepted_scans = 0, fallback_scans = 0;
    std::atomic<bool> clock_reset_pending{false};
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics;
    rclcpp::TimerBase::SharedPtr diagnostic_timer;
    rclcpp::JumpHandler::SharedPtr clock_jump;
    static LocalizationConfig config(LocalizationNode &n) {
        LocalizationConfig c;
        c.initial =
            Pose(n.declare_parameter("initial_x", 0.0), n.declare_parameter("initial_y", 0.0),
                 n.declare_parameter("initial_yaw", 0.0));
        c.wheel_timeout = n.declare_parameter("wheel_timeout", 0.3);
        const double covariance_scale = n.declare_parameter("covariance_scale", 1.0);
        if (!std::isfinite(covariance_scale) || covariance_scale <= 0)
            throw std::invalid_argument("covariance_scale must be finite and positive");
        c.fixed_variance *= covariance_scale;
        return c;
    }
    explicit Impl(LocalizationNode &n)
        : node(n),
          filter(config(n), n.method() == "learned", model_path(n)),
          buffer(n.get_clock()),
          listener(buffer),
          broadcaster(n),
          imu_timeout(n.declare_parameter("imu_timeout", 0.1)),
          telemetry(n.declare_parameter<std::string>("performance_output", "")) {
        publish_map_tf = n.declare_parameter("publish_map_tf", true);
        if (!std::isfinite(imu_timeout) || imu_timeout <= 0)
            throw std::invalid_argument("imu_timeout must be positive");
        if (n.method() == "learned" && filter.model_error().empty())
            RCLCPP_INFO(n.get_logger(), "learned covariance model: %s",
                        n.get_parameter("model_path").as_string().c_str());
        odom = n.create_publisher<nav_msgs::msg::Odometry>("/state/odom", rclcpp::QoS(5).reliable());
        pose = n.create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/localization/pose", rclcpp::QoS(5).reliable());
        diagnostics = n.create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
        rcl_jump_threshold_t threshold{};
        threshold.on_clock_change = true;
        threshold.min_backward.nanoseconds = -1;
        // Обновления часов могут приходить из потока TimeSource. Изменяемое состояние фильтра
        // сбрасывается в исполнителе узла, вне блокировки обработчика скачка часов.
        clock_jump = n.get_clock()->create_jump_callback(nullptr,
            [this](const rcl_time_jump_t &) { clock_reset_pending.store(true); }, threshold);
        diagnostic_timer = n.create_wall_timer(std::chrono::seconds(1), [this]() {
            apply_clock_reset();
            report(last_update, last_update_ok);
        });
        // При сбросе опустошаются входные очереди промежуточного слоя ROS (RMW). Подписки датчиков
        // не должны попадать в отдельный внутрипроцессный кольцевой буфер, даже если составной узел
        // включает внутрипроцессный обмен для выходных топиков.
        rclcpp::SubscriptionOptions sensor_options;
        sensor_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
        imu = n.create_subscription<sensor_msgs::msg::Imu>(
            "/sensors/imu", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
                if (apply_clock_reset()) return;
                if (m->header.frame_id != "imu_link" && m->header.frame_id != "base_link") {
                    imu_valid = false;
                    return;
                }
                imu_stamp = rclcpp::Time(m->header.stamp).seconds();
                imu_rate = m->angular_velocity.z;
                imu_valid = std::isfinite(imu_rate) && m->angular_velocity_covariance[0] >= 0;
            }, sensor_options);
        wheel = n.create_subscription<nav_msgs::msg::Odometry>(
            "/sensors/wheel_odom", rclcpp::SensorDataQoS(),
            [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
                RuntimeTelemetry::Callback timing(telemetry, "wheel_callback",
                    rclcpp::Time(m->header.stamp).nanoseconds(), node.now().nanoseconds(), 20000.);
                if (apply_clock_reset()) {
                    timing.result("clock_reset_discarded_input");
                    return;
                }
                if (m->child_frame_id != "base_link") {
                    timing.result("invalid_child_frame");
                    return;
                }
                double t = rclcpp::Time(m->header.stamp).seconds();
                if (filter.estimate() && t < filter.estimate()->stamp - 0.5) {
                    imu_valid = false;
                    last_pose_stamp.reset();
                }
                std::optional<double> rate;
                if (imu_valid && t >= imu_stamp && t - imu_stamp <= imu_timeout)
                    rate = imu_rate;
                if (filter.wheel(t, m->twist.twist.linear.x, m->twist.twist.angular.z, rate)) {
                    last_wheel_stamp = t;
                    publish(m->header.stamp);
                    timing.result("published", true);
                } else {
                    timing.result("invalid_or_duplicate_wheel");
                }
            }, sensor_options);
        map = n.create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map", rclcpp::QoS(1).transient_local().reliable(),
            [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {
                apply_clock_reset();
                if (m->header.frame_id != "map") {
                    report("map_frame_must_be_map", false);
                    return;
                }
                try {
                    filter.set_map(m->info.width, m->info.height, m->info.resolution,
                                   Pose(m->info.origin.position.x, m->info.origin.position.y,
                                        yaw(m->info.origin.orientation)),
                                   m->data);
                } catch (const std::exception &e) {
                    report(e.what(), false);
                }
            });
        scan = n.create_subscription<sensor_msgs::msg::LaserScan>(
            "/sensors/scan", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
                RuntimeTelemetry::Callback timing(telemetry, "scan_callback",
                    rclcpp::Time(m->header.stamp).nanoseconds(), node.now().nanoseconds(), 100000.);
                if (apply_clock_reset()) {
                    timing.result("clock_reset_discarded_input");
                    return;
                }
                last_scan_stamp = rclcpp::Time(m->header.stamp).seconds();
                if (!std::isfinite(m->angle_increment) || !std::isfinite(m->angle_min) ||
                    m->angle_increment == 0) {
                    timing.result("invalid_scan");
                    report("invalid_scan", false);
                    return;
                }
                Pose extrinsic = Pose::Zero();
                if (m->header.frame_id != "base_link")
                    try {
                        auto tf = buffer.lookupTransform("base_link", m->header.frame_id,
                                                         rclcpp::Time(m->header.stamp));
                        extrinsic = Pose(tf.transform.translation.x, tf.transform.translation.y,
                                         yaw(tf.transform.rotation));
                    } catch (const tf2::TransformException &) {
                        timing.result("missing_scan_transform");
                        report("missing_scan_transform", false);
                        return;
                    }
                Points points;
                points.reserve(m->ranges.size());
                for (size_t i = 0; i < m->ranges.size(); ++i) {
                    double r = m->ranges[i], a = m->angle_min + i * m->angle_increment;
                    if (std::isfinite(r) && r >= m->range_min && r <= m->range_max)
                        points.push_back(
                            compose(extrinsic, Pose(r * std::cos(a), r * std::sin(a), 0))
                                .head<2>());
                }
                auto update = filter.scan(rclcpp::Time(m->header.stamp).seconds(), points);
                if (update.inference_us)
                    telemetry.record("model_inference", rclcpp::Time(m->header.stamp).nanoseconds(),
                        node.now().nanoseconds(), RuntimeTelemetry::steady_ns(), *update.inference_us,
                        // Вычисление нейросети входит в общий бюджет обработчика скана — 100 мс;
                        // отдельного дополнительного времени для MLP не выделяется.
                        100000., update.reason, update.accepted, update.fallback);
                accepted_scans += update.accepted;
                fallback_scans += update.fallback;
                timing.result(update.reason, update.accepted, update.fallback);
                report(update.reason, update.accepted && !update.fallback);
                // Преобразования TF выходят только с метками колёсных данных; следующее обновление
                // колёс публикует накопленные поправки.
            }, sensor_options);
        if (!filter.model_error().empty())
            RCLCPP_WARN(n.get_logger(), "Learned model unavailable: %s; fixed covariance fallback",
                        filter.model_error().c_str());
    }
    bool apply_clock_reset() {
        if (!clock_reset_pending.exchange(false)) return false;
        // Удаляем из очередей измерения прошлого эпизода. Измерение в обработчике,
        // обнаружившем скачок, также отбрасывается; фильтр инициализируют следующие
        // свежие данные. Зафиксированная карта сохраняет силу после сброса эпизода.
        auto drain = [](const auto &subscription, auto message) {
            if (!subscription) return;
            rclcpp::MessageInfo information;
            while (subscription->take(message, information)) {}
        };
        drain(wheel, nav_msgs::msg::Odometry{});
        drain(imu, sensor_msgs::msg::Imu{});
        drain(scan, sensor_msgs::msg::LaserScan{});
        filter.reset();
        imu_valid = false;
        imu_stamp = -1;
        imu_rate = 0;
        last_pose_stamp.reset();
        last_wheel_stamp.reset();
        last_scan_stamp.reset();
        last_update = "clock_reset";
        last_update_ok = false;
        accepted_scans = fallback_scans = 0;
        ++clock_resets;
        return true;
    }
    void report(const std::string &reason, bool ok) {
        last_update = reason;
        last_update_ok = ok;
        diagnostic_msgs::msg::DiagnosticArray a;
        a.header.stamp = node.now();
        diagnostic_msgs::msg::DiagnosticStatus s;
        s.name = "g1_localization";
        s.hardware_id = "simulation";
        s.level = ok ? 0 : 1;
        s.message = reason;
        const double now = rclcpp::Time(a.header.stamp).seconds();
        const double wheel_age = last_wheel_stamp ? now - *last_wheel_stamp : -1;
        const double scan_age = last_scan_stamp ? now - *last_scan_stamp : -1;
        if (!filter.estimate()) s.message = "waiting_for_wheel";
        else if (wheel_age > node.get_parameter("wheel_timeout").as_double())
            s.message = "stale_wheel";
        else if (!filter.has_map()) s.message = "waiting_for_map";
        else if (!last_scan_stamp || scan_age > 0.3) s.message = "stale_scan";
        else if (!filter.model_error().empty()) s.message = "fixed_model_fallback";
        if (s.message != reason) s.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        auto value = [&](const std::string &key, const std::string &v) {
            diagnostic_msgs::msg::KeyValue entry;
            entry.key = key;
            entry.value = v;
            s.values.push_back(entry);
        };
        value("initialized", filter.estimate() ? "true" : "false");
        value("map_received", filter.has_map() ? "true" : "false");
        value("last_update", last_update);
        value("wheel_age_s", std::to_string(wheel_age));
        value("scan_age_s", std::to_string(scan_age));
        value("clock_resets", std::to_string(clock_resets));
        value("accepted_scans", std::to_string(accepted_scans));
        value("fallback_scans", std::to_string(fallback_scans));
        diagnostic_msgs::msg::KeyValue method;
        method.key = "method";
        method.value = node.method();
        s.values.push_back(method);
        a.status.push_back(s);
        diagnostics->publish(a);
    }
    void publish(const builtin_interfaces::msg::Time &stamp) {
        const auto &e = *filter.estimate();
        nav_msgs::msg::Odometry o;
        o.header.stamp = stamp;
        o.header.frame_id = "odom";
        o.child_frame_id = "base_link";
        pose_msg(e.odom, o.pose);
        o.twist.twist.linear.x = e.forward_velocity;
        o.twist.twist.angular.z = e.yaw_rate;
        odom->publish(o);
        telemetry.record("odom_publish", rclcpp::Time(stamp).nanoseconds(), node.now().nanoseconds(),
                         RuntimeTelemetry::steady_ns(), 0., 20000., "published", true);
        const auto stamp_ns = rclcpp::Time(stamp).nanoseconds();
        // Соблюдаем частоту позы на карте 10 Гц, а для одометрии и TF сохраняем
        // все принятые колёсные обновления. Целые метки времени исключают накопление округлений.
        if (!last_pose_stamp || stamp_ns < *last_pose_stamp ||
            stamp_ns - *last_pose_stamp >= 100000000LL) {
            geometry_msgs::msg::PoseWithCovarianceStamped p;
            p.header.stamp = stamp;
            p.header.frame_id = "map";
            pose_msg(e.global, p.pose);
            pose->publish(p);
            telemetry.record("pose_publish", stamp_ns, node.now().nanoseconds(),
                             RuntimeTelemetry::steady_ns(), 0., 100000., "published", true);
            last_pose_stamp = stamp_ns;
        }
        auto tf = [&](const std::string &parent, const std::string &child, const Pose &v) {
            geometry_msgs::msg::TransformStamped t;
            t.header.stamp = stamp;
            t.header.frame_id = parent;
            t.child_frame_id = child;
            t.transform.translation.x = v.x();
            t.transform.translation.y = v.y();
            t.transform.rotation = quaternion(v.z());
            return t;
        };
        Pose map_odom = compose(e.global.pose, between(e.odom.pose, Pose::Zero()));
        std::vector<geometry_msgs::msg::TransformStamped> transforms{
            tf("odom", "base_link", e.odom.pose)};
        if (publish_map_tf)
            transforms.push_back(tf("map", "odom", map_odom));
        broadcaster.sendTransform(transforms);
    }
};
LocalizationNode::LocalizationNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("localization", options),
      method_(declare_parameter<std::string>("method", "classical")) {
    if (method_ != "classical" && method_ != "learned")
        throw std::invalid_argument("method must be classical or learned");
    impl_ = std::make_unique<Impl>(*this);
}
LocalizationNode::~LocalizationNode() = default;
}  // пространство имён capstone_localization
