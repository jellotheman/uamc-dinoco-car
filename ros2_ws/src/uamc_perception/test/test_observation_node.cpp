// The observation node over ROS: detections, the image they came from, camera_info, TF and a scan
// in; typed observations out, source camera, the image's own stamp (T8b, D5).
#include <chrono>
#include <cmath>
#include <filesystem>
#include <thread>
#include <vector>

#include "cv_bridge/cv_bridge.hpp"
#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "uamc_interfaces/msg/authority_status_v2.hpp"
#include "uamc_interfaces/msg/object_instance.hpp"
#include "uamc_interfaces/msg/object_observation.hpp"
#include "uamc_interfaces/msg/observation_meta.hpp"
#include "uamc_interfaces/msg/signal_observation.hpp"
#include "uamc_interfaces/msg/sign_observation.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

#include "observation_fixture.hpp"
#include "observation_node.hpp"

namespace uamc::observation
{
namespace
{
using namespace std::chrono_literals;
using uamc_interfaces::msg::ObservationMeta;

class ObservationNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    helper_ = std::make_shared<rclcpp::Node>("observation_test_helper");
    image_pub_ = helper_->create_publisher<sensor_msgs::msg::Image>("/camera/image_raw", rclcpp::SensorDataQoS());
    info_pub_ = helper_->create_publisher<sensor_msgs::msg::CameraInfo>(
      "/camera/camera_info", rclcpp::SensorDataQoS());
    scan_pub_ = helper_->create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS());
    detections_pub_ = helper_->create_publisher<vision_msgs::msg::Detection2DArray>(
      "/perception/detections", rclcpp::QoS(5));
    signs_sub_ = helper_->create_subscription<uamc_interfaces::msg::SignObservation>(
      "/perception/signs", 10, [this](uamc_interfaces::msg::SignObservation::ConstSharedPtr m) {signs_.push_back(*m);});
    signals_sub_ = helper_->create_subscription<uamc_interfaces::msg::SignalObservation>(
      "/perception/signals", 10,
      [this](uamc_interfaces::msg::SignalObservation::ConstSharedPtr m) {signals_.push_back(*m);});
    objects_sub_ = helper_->create_subscription<uamc_interfaces::msg::ObjectObservation>(
      "/perception/objects", 10,
      [this](uamc_interfaces::msg::ObjectObservation::ConstSharedPtr m) {objects_.push_back(*m);});

    // base_link -> the camera's optical frame, and base_link -> laser (identity).
    const CameraGeometry camera = sim_camera();
    const tf2::Transform body_from_camera = camera.camera_from_body.inverse();
    broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(helper_);
    geometry_msgs::msg::TransformStamped cam;
    cam.header.frame_id = "base_link";
    cam.child_frame_id = "camera_optical";
    cam.transform.translation.x = body_from_camera.getOrigin().x();
    cam.transform.translation.y = body_from_camera.getOrigin().y();
    cam.transform.translation.z = body_from_camera.getOrigin().z();
    const auto q = body_from_camera.getRotation();
    cam.transform.rotation.x = q.x();
    cam.transform.rotation.y = q.y();
    cam.transform.rotation.z = q.z();
    cam.transform.rotation.w = q.w();
    geometry_msgs::msg::TransformStamped laser;
    laser.header.frame_id = "base_link";
    laser.child_frame_id = "laser";
    laser.transform.rotation.w = 1.0;
    broadcaster_->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{cam, laser});
  }

  rclcpp::NodeOptions options() const
  {
    rclcpp::NodeOptions o;
    o.parameter_overrides({rclcpp::Parameter("scan_max_skew_s", 5.0)});
    return o;
  }

  template<typename Predicate>
  bool spin_until(Predicate done, std::chrono::milliseconds limit = 5000ms)
  {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(helper_);
    executor.add_node(node_);
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!done() && std::chrono::steady_clock::now() < end) {
      executor.spin_some(20ms);
    }
    executor.remove_node(helper_);
    executor.remove_node(node_);
    return done();
  }

  rclcpp::NodeOptions route_options() const
  {
    const auto data = std::filesystem::path(__FILE__).parent_path() / "../../uamc_course/test/data";
    return rclcpp::NodeOptions().parameter_overrides({
        {"route_observations", true},
        {"graph_file", (data / "Competition_track_graph.graphml").string()},
        {"overlay_file", (data / "practice_intermediate_section_overlay.yaml").string()},
        {"route_start_id", "start_route"},
        {"route_via", std::vector<std::string>{"318", "333"}},
        {"route_to", "227"}, {"route_min_radius_m", 0.411}});
  }

  // One camera frame at `stamp`: image, detections, info; a scan with a wall for the pedestrian.
  void send_frame(int stamp_ms, const cv::Mat & image, std::vector<Detected> boxes, bool scan, const rclcpp::Time * acquisition = nullptr)
  {
    std_msgs::msg::Header header;
    header.stamp.sec = 100 + stamp_ms / 1000;
    header.stamp.nanosec = static_cast<uint32_t>(stamp_ms % 1000) * 1000000U;
    if (acquisition) {header.stamp = *acquisition;}
    header.frame_id = "camera_optical";
    sensor_msgs::msg::CameraInfo info;
    info.header = header;
    info.width = kWidth;
    info.height = kHeight;
    info.k = {kFocal, 0, 320, 0, kFocal, 240, 0, 0, 1};
    info.p = {kFocal, 0, 320, 0, 0, kFocal, 240, 0, 0, 0, 1, 0};
    info.distortion_model = "plumb_bob";
    info.d = {0, 0, 0, 0, 0};
    info_pub_->publish(info);
    auto message = cv_bridge::CvImage(header, "bgr8", image).toImageMsg();
    image_pub_->publish(*message);
    if (scan) {
      sensor_msgs::msg::LaserScan s;
      s.header = header;
      s.header.frame_id = "laser";
      s.angle_min = -0.5F;
      s.angle_increment = 0.01F;
      s.range_min = 0.05F;
      s.range_max = 8.0F;
      for (int i = 0; i < 100; ++i) {
        const double angle = -0.5 + 0.01 * i;
        s.ranges.push_back(static_cast<float>(std::abs(angle) < 0.07 ? 1.23 / std::cos(angle) : 3.0));
      }
      scan_pub_->publish(s);
    }
    std::this_thread::sleep_for(30ms);
    spin_until([] {return false;}, 60ms);  // deliver the image and scan before the detections
    vision_msgs::msg::Detection2DArray array;
    array.header = header;
    for (const auto & b : boxes) {
      vision_msgs::msg::Detection2D d;
      d.header = header;
      vision_msgs::msg::ObjectHypothesisWithPose h;
      h.hypothesis.class_id = b.class_name;
      h.hypothesis.score = b.score;
      d.results.push_back(h);
      d.bbox.center.position.x = b.box.cx;
      d.bbox.center.position.y = b.box.cy;
      d.bbox.size_x = b.box.width;
      d.bbox.size_y = b.box.height;
      array.detections.push_back(d);
    }
    detections_pub_->publish(array);
  }

  std::shared_ptr<rclcpp::Node> helper_;
  std::shared_ptr<ObservationNode> node_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr detections_pub_;
  rclcpp::Subscription<uamc_interfaces::msg::SignObservation>::SharedPtr signs_sub_;
  rclcpp::Subscription<uamc_interfaces::msg::SignalObservation>::SharedPtr signals_sub_;
  rclcpp::Subscription<uamc_interfaces::msg::ObjectObservation>::SharedPtr objects_sub_;
  std::vector<uamc_interfaces::msg::SignObservation> signs_;
  std::vector<uamc_interfaces::msg::SignalObservation> signals_;
  std::vector<uamc_interfaces::msg::ObjectObservation> objects_;
};

TEST_F(ObservationNodeTest, SignsLightsAndPedestriansComeOutTypedWithSourceCameraAndTheImageStamp)
{
  node_ = std::make_shared<ObservationNode>(options());
  const CameraGeometry camera = sim_camera();
  for (int i = 0; i < 3; ++i) {
    cv::Mat image(kHeight, kWidth, CV_8UC3, cv::Scalar(120, 120, 120));
    std::vector<Detected> boxes;
    boxes.push_back({"stop", 0.8, sign_box(camera, 1.0, -0.25, 0.20, 0.06)});
    boxes.push_back({"traffic_light", 0.8, draw_housing(image, camera, 1.2, 0.25, 0, cv::Scalar(0, 0, 255))});
    const auto left = project(camera, 1.23, 0.06, 0.15);
    const auto right = project(camera, 1.23, -0.06, 0.15);
    boxes.push_back({"pedestrian", 0.6, {0.5 * (left.first + right.first), left.second,
        std::abs(left.first - right.first), 100}});
    send_frame(i * 150, image, boxes, true);
    spin_until([&] {return node_->frames_processed() >= static_cast<uint64_t>(i + 1);});
  }
  ASSERT_TRUE(spin_until([&] {return signs_.size() >= 3 && signals_.size() >= 3 && objects_.size() >= 3;}));

  const auto & signs = signs_.back();
  EXPECT_EQ(signs.meta.source, ObservationMeta::SOURCE_CAMERA);
  EXPECT_EQ(signs.meta.source_id, "observation_node");
  EXPECT_TRUE(signs.meta.valid);
  EXPECT_EQ(signs.header.frame_id, "base_link");
  EXPECT_EQ(signs.header.stamp.sec, 100);
  EXPECT_EQ(signs.header.stamp.nanosec, 300000000U) << "the image's own stamp, not the time of processing";
  ASSERT_EQ(signs.signs.size(), 1u);
  EXPECT_EQ(signs.signs[0].sign_class, "stop");
  EXPECT_EQ(signs.signs[0].votes, 3);
  EXPECT_EQ(signs.signs[0].vote_window, 5);
  EXPECT_TRUE(signs.signs[0].range_valid);
  EXPECT_NEAR(signs.signs[0].range_m, std::hypot(1.0, 0.25), 0.1);
  EXPECT_TRUE(signs.signs[0].landmark_id.empty()) << "no course configured";
  EXPECT_TRUE(signs_.front().signs.empty()) << "an unconfirmed sign is not published";

  const auto & signals = signals_.back();
  EXPECT_EQ(signals.meta.source, ObservationMeta::SOURCE_CAMERA);
  ASSERT_EQ(signals.signals.size(), 1u);
  EXPECT_EQ(signals.signals[0].state, uamc_interfaces::msg::SignalState::RED);

  const auto & objects = objects_.back();
  EXPECT_EQ(objects.meta.source, ObservationMeta::SOURCE_CAMERA);
  ASSERT_EQ(objects.objects.size(), 1u);
  EXPECT_EQ(objects.objects[0].object_class, uamc_interfaces::msg::ObjectInstance::CLASS_PEDESTRIAN);
  EXPECT_NEAR(objects.objects[0].pose.pose.position.x, 1.23, 0.05);
  EXPECT_FALSE(objects.objects[0].velocity_valid);
  EXPECT_GT(objects.objects[0].pose.covariance[0], 0.0);
}

// S4 (stage B review): the detection's image is found by time, so a slow detector (the Pi with the
// whole stack) still finds it. Twelve camera frames, 0.37 s, pass before the detection arrives.
TEST_F(ObservationNodeTest, RouteLandmarksAreOptIn)
{
  node_ = std::make_shared<ObservationNode>(options());
  EXPECT_EQ(node_->count_publishers("/perception/landmarks"), 0u);
  EXPECT_EQ(node_->count_publishers("/perception/zones"), 0u);
  EXPECT_EQ(node_->count_publishers("/perception/bays"), 0u);
}

TEST_F(ObservationNodeTest, RouteOccupancyHasScanProvenanceAndBaysAdvanceIndependently)
{
  using uamc_interfaces::msg::BayObservation;
  using uamc_interfaces::msg::ZoneObservation;
  using uamc_interfaces::msg::ObservationMeta;
  node_ = std::make_shared<ObservationNode>(route_options());
  std::vector<BayObservation> bays;
  std::vector<ZoneObservation> zones;
  auto bay_sub = helper_->create_subscription<BayObservation>("/perception/bays", 10,
    [&](BayObservation::ConstSharedPtr m) {bays.push_back(*m);});
  auto zone_sub = helper_->create_subscription<ZoneObservation>("/perception/zones", 10,
    [&](ZoneObservation::ConstSharedPtr m) {zones.push_back(*m);});
  ASSERT_TRUE(spin_until([&] {return scan_pub_->get_subscription_count() == 1 &&
    image_pub_->get_subscription_count() == 1 && zone_sub->get_publisher_count() == 1; }));
  const cv::Mat image(kHeight, kWidth, CV_8UC3, cv::Scalar(120, 120, 120));
  const auto no_scan = node_->now();
  send_frame(0, image, {}, false, &no_scan);
  ASSERT_TRUE(spin_until([&] {return zones.size() == 1;}));
  EXPECT_FALSE(zones.back().meta.valid);
  const auto stamp = node_->now();
  send_frame(0, image, {}, true, &stamp);
  ASSERT_TRUE(spin_until([&] {return zones.size() == 2 && bays.size() == 1;}));
  EXPECT_TRUE(zones.back().meta.valid);
  EXPECT_EQ(zones.back().meta.source, ObservationMeta::SOURCE_FUSED);
  ASSERT_EQ(zones.back().meta.inputs.size(), 2u);
  EXPECT_EQ(zones.back().meta.inputs.back().stamp, zones.back().header.stamp);
  ASSERT_FALSE(zones.back().zones.empty());
  EXPECT_EQ(zones.back().zones.front().occupancy, uamc_interfaces::msg::ZoneState::UNKNOWN);
  EXPECT_TRUE(bays.back().meta.valid);
  EXPECT_EQ(bays.back().meta.source, ObservationMeta::SOURCE_LIDAR);
  EXPECT_EQ(bays.back().meta.inputs.size(), 1u);
  EXPECT_EQ(bays.back().header.stamp, zones.back().header.stamp);
  EXPECT_EQ(bay_sub->get_publisher_count(), 1u);
  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "laser";
  scan.header.stamp = node_->now();
  scan.angle_increment = .01f;
  scan.range_min = .05f;
  scan.range_max = 8.f;
  scan.ranges = {1.f};
  scan_pub_->publish(scan);
  ASSERT_TRUE(spin_until([&] {return bays.size() == 2;}));
  EXPECT_EQ(bays.back().header.stamp, scan.header.stamp);
  EXPECT_EQ(zones.size(), 2u);
}

TEST_F(ObservationNodeTest, ConfirmedSignBootstrapsOnlyFromFreshPostArmFrames)
{
  using uamc_interfaces::msg::AuthorityStatusV2;
  using uamc_interfaces::msg::LandmarkEvent;
  using uamc_interfaces::msg::RouteProgress;
  node_ = std::make_shared<ObservationNode>(route_options());
  std::vector<LandmarkEvent> events;
  auto sub = helper_->create_subscription<LandmarkEvent>("/perception/landmarks", 10,
    [&](LandmarkEvent::ConstSharedPtr msg) {events.push_back(*msg);});
  auto authority = helper_->create_publisher<AuthorityStatusV2>("/authority/status", 10);
  auto progress = helper_->create_publisher<RouteProgress>("/localization/route_progress", 5);
  const auto data = std::filesystem::path(__FILE__).parent_path() / "../../uamc_course/test/data";
  const auto course = uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file((data / "Competition_track_graph.graphml").string()),
    uamc_course::load_overlay_file((data / "practice_intermediate_section_overlay.yaml").string()));
  const auto * sign = course->find_landmark("sign_crosswalk_junction_south");
  ASSERT_NE(sign, nullptr);
  geometry_msgs::msg::TransformStamped map;
  map.header.frame_id = "map";
  map.child_frame_id = "base_link";
  map.transform.translation.x = sign->x - std::cos(sign->yaw_rad);
  map.transform.translation.y = sign->y - std::sin(sign->yaw_rad);
  map.transform.rotation.z = std::sin(sign->yaw_rad / 2);
  map.transform.rotation.w = std::cos(sign->yaw_rad / 2);
  // Append the map transform without replacing the camera's static transform.
  auto map_broadcaster = std::make_shared<tf2_ros::StaticTransformBroadcaster>(helper_);
  map_broadcaster->sendTransform(map);
  ASSERT_TRUE(spin_until([&] {return sub->get_publisher_count() == 1 && authority->get_subscription_count() == 1;}));
  RouteProgress prior;
  prior.header.frame_id = "map";
  prior.header.stamp = node_->now();
  prior.route_id = "route";
  prior.course_revision = course->revision();
  prior.status = RouteProgress::ACQUIRING;
  const auto path = uamc_course::plan_route_reference(
    *course, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{});
  prior.route_s_m = std::max(0.0, path->s_of_edge_offset(sign->edge, sign->offset_m).front() - 1.0);
  const cv::Mat image(kHeight, kWidth, CV_8UC3, cv::Scalar(120, 120, 120));
  const auto box = sign_box(sim_camera(), 1.0, 0.30, 0.20, 0.06);
  const auto frame = [&](const rclcpp::Time & stamp, bool advancing = true) {
      prior.header.stamp = node_->now();
      progress->publish(prior);
      const auto count = signs_.size();
      send_frame(0, image, {{"crosswalk", 0.9, box}}, false, &stamp);
      if (advancing) {EXPECT_TRUE(spin_until([&] {return signs_.size() > count;}));}
      else {EXPECT_FALSE(spin_until([&] {return signs_.size() > count;}, 50ms));}
    };
  frame(node_->now());
  EXPECT_TRUE(events.empty());
  AuthorityStatusV2 arm;
  arm.armed = true;
  arm.identity.arm_id = "test-arm";
  arm.header.stamp = node_->now();
  authority->publish(arm);
  spin_until([] {return false;}, 30ms);
  frame(node_->now() - rclcpp::Duration::from_seconds(1.0), false);
  const auto first = node_->now();
  frame(first);
  frame(first, false);  // replay cannot count as another view
  frame(node_->now());
  EXPECT_TRUE(events.empty());
  const auto confirmed = node_->now();
  frame(confirmed);
  ASSERT_TRUE(spin_until([&] {return !events.empty();}));
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].kind, LandmarkEvent::KIND_SIGN);
  EXPECT_EQ(events[0].landmark_id, sign->id);
  EXPECT_EQ(events[0].header.stamp, static_cast<builtin_interfaces::msg::Time>(confirmed));
  EXPECT_NEAR(events[0].ahead_m, 1.0, 0.08);
  ASSERT_EQ(signs_.back().signs.size(), 1u);
  EXPECT_TRUE(signs_.back().signs[0].landmark_id.empty()) << "display does not use ACQUIRING";
  frame(confirmed, false);
  EXPECT_EQ(events.size(), 1u);
}

TEST_F(ObservationNodeTest, PaintedBayNeedsTwoConsecutiveViewsOnTheLandmarkEndpoint)
{
  using uamc_interfaces::msg::AuthorityStatusV2;
  using uamc_interfaces::msg::LandmarkEvent;
  using uamc_interfaces::msg::RouteProgress;
  for (const double height : {0.052, 0.042}) {
    SCOPED_TRACE(height);
    auto settings = route_options();
    settings.append_parameter_override("rear_axle_height", height);
    node_ = std::make_shared<ObservationNode>(settings);
    std::vector<LandmarkEvent> events;
    auto sub = helper_->create_subscription<LandmarkEvent>("/perception/landmarks", 10,
      [&](LandmarkEvent::ConstSharedPtr msg) {events.push_back(*msg);});
    auto authority = helper_->create_publisher<AuthorityStatusV2>("/authority/status", 10);
    auto progress = helper_->create_publisher<RouteProgress>("/localization/route_progress", 5);
    const auto data = std::filesystem::path(__FILE__).parent_path() / "../../uamc_course/test/data";
    const auto course = uamc_course::CourseSnapshot::build(
      uamc_course::load_graphml_file((data / "Competition_track_graph.graphml").string()),
      uamc_course::load_overlay_file((data / "practice_intermediate_section_overlay.yaml").string()));
    const auto * anchor = course->find_landmark("bay_s2");
    ASSERT_NE(anchor, nullptr);
    geometry_msgs::msg::TransformStamped map;
    map.header.frame_id = "map";
    map.child_frame_id = "base_link";
    map.transform.translation.x = anchor->x - 1.25 * std::cos(anchor->yaw_rad) + 0.29 * std::sin(anchor->yaw_rad);
    map.transform.translation.y = anchor->y - 1.25 * std::sin(anchor->yaw_rad) - 0.29 * std::cos(anchor->yaw_rad);
    map.transform.rotation.z = std::sin(anchor->yaw_rad / 2);
    map.transform.rotation.w = std::cos(anchor->yaw_rad / 2);
    auto map_broadcaster = std::make_shared<tf2_ros::StaticTransformBroadcaster>(helper_);
    map_broadcaster->sendTransform(map);
    ASSERT_TRUE(spin_until([&] {return sub->get_publisher_count() == 1 && authority->get_subscription_count() == 1;}));
    AuthorityStatusV2 arm;
    arm.armed = true;
    arm.identity.arm_id = "bay-arm";
    arm.header.stamp = node_->now();
    authority->publish(arm);
    spin_until([] {return false;}, 30ms);
    RouteProgress prior;
    prior.header.frame_id = "map";
    prior.route_id = "route";
    prior.course_revision = course->revision();
    prior.status = RouteProgress::LOCALISED;
    const auto path = uamc_course::plan_route_reference(
      *course, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{});
    prior.route_s_m = path->s_of_edge_offset(anchor->edge, anchor->offset_m).front() - 1.25;
    const CameraGeometry camera = sim_camera();
    const cv::Mat blank(kHeight, kWidth, CV_8UC3, cv::Scalar(55, 55, 55));
    cv::Mat paint = blank.clone();
    const auto point = [&](double x, double y) {
        const auto [u, v] = project(camera, x, y, -height);
        return cv::Point(cvRound(u), cvRound(v));
      };
    const auto white = cv::Scalar(245, 245, 245);
    cv::line(paint, point(0.88, 0.11), point(1.645, 0.11), white, 3);
    cv::line(paint, point(0.88, 0.46), point(1.645, 0.46), white, 3);
    cv::line(paint, point(0.88, 0.11), point(0.88, 0.46), white, 3);
    const auto frame = [&](const cv::Mat & image, bool parking_sign = false) {
        const auto stamp = node_->now();
        prior.header.stamp = stamp;
        progress->publish(prior);
        const auto count = signs_.size();
        std::vector<Detected> boxes;
        if (parking_sign) {boxes.push_back({"parking", 0.95, sign_box(camera, 1.25, 0.29, 0.2, 0.06)});}
        send_frame(0, image, boxes, false, &stamp);
        EXPECT_TRUE(spin_until([&] {return signs_.size() > count;}));
        return stamp;
      };
    frame(paint);
    frame(blank, true);
    frame(paint);
    EXPECT_TRUE(events.empty());
    const auto confirmed = frame(paint);
    ASSERT_TRUE(spin_until([&] {return !events.empty();}));
    ASSERT_EQ(events.size(), 1u);
    EXPECT_EQ(events[0].kind, LandmarkEvent::KIND_BAY);
    EXPECT_EQ(events[0].landmark_id, "bay_s2");
    EXPECT_EQ(events[0].header.stamp, static_cast<builtin_interfaces::msg::Time>(confirmed));
    EXPECT_NEAR(events[0].ahead_m, 1.26, 0.04);
    EXPECT_NEAR(events[0].lateral_m, 0.285, 0.03);
    EXPECT_EQ(node_->count_publishers("/perception/bays"), 1u);
    node_.reset();
  }
}

TEST_F(ObservationNodeTest, ALateDetectionStillFindsItsImageByTime)
{
  node_ = std::make_shared<ObservationNode>(options());
  const CameraGeometry camera = sim_camera();
  cv::Mat image(kHeight, kWidth, CV_8UC3, cv::Scalar(120, 120, 120));
  const auto box = draw_housing(image, camera, 1.2, 0.25, 0, cv::Scalar(0, 0, 255));
  auto header_at = [](int ms) {
      std_msgs::msg::Header header;
      header.stamp.sec = 100 + ms / 1000;
      header.stamp.nanosec = static_cast<uint32_t>(ms % 1000) * 1000000U;
      header.frame_id = "camera_optical";
      return header;
    };
  sensor_msgs::msg::CameraInfo info;
  info.header = header_at(0);
  info.width = kWidth;
  info.height = kHeight;
  info.k = {kFocal, 0, 320, 0, kFocal, 240, 0, 0, 1};
  info.p = {kFocal, 0, 320, 0, 0, kFocal, 240, 0, 0, 0, 1, 0};
  info.distortion_model = "plumb_bob";
  info.d = {0, 0, 0, 0, 0};
  for (int i = 0; i < 12; ++i) {
    info.header = header_at(i * 33);
    info_pub_->publish(info);
    image_pub_->publish(*cv_bridge::CvImage(header_at(i * 33), "bgr8", image).toImageMsg());
    spin_until([] {return false;}, 15ms);
  }
  vision_msgs::msg::Detection2DArray array;
  array.header = header_at(0);  // the oldest of the twelve
  vision_msgs::msg::Detection2D d;
  d.header = array.header;
  vision_msgs::msg::ObjectHypothesisWithPose h;
  h.hypothesis.class_id = "traffic_light";
  h.hypothesis.score = 0.8;
  d.results.push_back(h);
  d.bbox.center.position.x = box.cx;
  d.bbox.center.position.y = box.cy;
  d.bbox.size_x = box.width;
  d.bbox.size_y = box.height;
  array.detections.push_back(d);
  detections_pub_->publish(array);
  ASSERT_TRUE(spin_until([&] {return !signals_.empty();}));
  EXPECT_EQ(signals_.back().meta.reason.find("no longer buffered"), std::string::npos)
    << signals_.back().meta.reason;
  ASSERT_EQ(signals_.back().signals.size(), 1u);
  EXPECT_EQ(node_->missed_images(), 0u);
}

TEST_F(ObservationNodeTest, ADetectionWhoseImageIsGoneIsCountedNotSilent)
{
  node_ = std::make_shared<ObservationNode>(options());
  vision_msgs::msg::Detection2DArray array;
  array.header.stamp.sec = 100;
  array.header.frame_id = "camera_optical";
  detections_pub_->publish(array);
  ASSERT_TRUE(spin_until([&] {return !signals_.empty();}));
  EXPECT_EQ(node_->missed_images(), 1u);
  EXPECT_NE(signals_.back().meta.reason.find("no longer buffered"), std::string::npos);
}

TEST_F(ObservationNodeTest, PublishesNothingWhileThereAreNoDetections)
{
  node_ = std::make_shared<ObservationNode>(options());
  spin_until([] {return false;}, 300ms);
  EXPECT_TRUE(signs_.empty() && signals_.empty() && objects_.empty());
  EXPECT_EQ(node_->frames_processed(), 0u);
}

TEST_F(ObservationNodeTest, AnEmptyDetectionFrameIsAnEmptyObservationNotSilence)
{
  node_ = std::make_shared<ObservationNode>(options());
  send_frame(0, cv::Mat(kHeight, kWidth, CV_8UC3, cv::Scalar(120, 120, 120)), {}, false);
  ASSERT_TRUE(spin_until([&] {return !signs_.empty() && !signals_.empty() && !objects_.empty();}));
  EXPECT_TRUE(signs_[0].signs.empty());
  EXPECT_TRUE(signals_[0].signals.empty());
  EXPECT_TRUE(objects_[0].objects.empty());
  EXPECT_TRUE(signs_[0].meta.valid);
}

TEST_F(ObservationNodeTest, WithoutATransformASignIsStillConfirmedWithNoRange)
{
  // A node whose image frame has no TF: use a frame the broadcaster does not know.
  node_ = std::make_shared<ObservationNode>(options());
  const CameraGeometry camera = sim_camera();
  for (int i = 0; i < 3; ++i) {
    std_msgs::msg::Header header;
    header.stamp.sec = 200;
    header.stamp.nanosec = static_cast<uint32_t>(i) * 100000000U;
    header.frame_id = "unknown_optical";
    cv::Mat image(kHeight, kWidth, CV_8UC3, cv::Scalar(120, 120, 120));
    image_pub_->publish(*cv_bridge::CvImage(header, "bgr8", image).toImageMsg());
    spin_until([] {return false;}, 60ms);
    vision_msgs::msg::Detection2DArray array;
    array.header = header;
    vision_msgs::msg::Detection2D d;
    d.header = header;
    vision_msgs::msg::ObjectHypothesisWithPose h;
    h.hypothesis.class_id = "parking";
    h.hypothesis.score = 0.7;
    d.results.push_back(h);
    const auto box = sign_box(camera, 1.0, 0.0, 0.2, 0.06);
    d.bbox.center.position.x = box.cx;
    d.bbox.center.position.y = box.cy;
    d.bbox.size_x = box.width;
    d.bbox.size_y = box.height;
    array.detections.push_back(d);
    detections_pub_->publish(array);
    spin_until([&] {return node_->frames_processed() >= static_cast<uint64_t>(i + 1);});
  }
  ASSERT_TRUE(spin_until([&] {return signs_.size() >= 3;}));
  ASSERT_EQ(signs_.back().signs.size(), 1u);
  EXPECT_FALSE(signs_.back().signs[0].range_valid);
  EXPECT_FALSE(signs_.back().meta.reason.empty());
}

}  // namespace
}  // namespace uamc::observation
