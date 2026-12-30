// Copyright 2026 Jonathan Lippss
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "cav_self_test_sandbox/tester_component.hpp"

#include <autoware_perception_msgs/msg/predicted_objects.hpp>


/*
#include <autoware_internal_planning_msgs/msg/path_with_lane_id.hpp>
#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_perception_msgs/msg/predicted_object.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/shape.hpp>


#include <lanelet2_core/geometry/Polygon.h>
*/

#include <rclcpp/duration.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <thread>
#include <string>
#include <utility>

namespace autoware::cav_self_test_sandbox
{
namespace
{
//using PathWithLaneId = autoware_internal_planning_msgs::msg::PathWithLaneId;
constexpr double MAX_OFFSET_M = 1.0;   // Toleranz, an eure Anforderung anpassen
constexpr double MAX_PEER_AGE_SEC = 1.0;
constexpr double TEST_OBJECT_YAW = 1.0;
constexpr auto RECEIVE_TIMEOUT = std::chrono::seconds(2);

constexpr auto MAX_WAIT_FOR_FIRST_MSG = std::chrono::milliseconds{300};
constexpr auto MAX_AGE = std::chrono::milliseconds{800};
constexpr std::size_t MIN_MSG_COUNT = 1U;

/*
PathWithLaneId make_empty_path()
{
  return PathWithLaneId{};
}
*/
types::TestResult pass_result()
{
  types::TestResult r;
  r.result = types::TestResultStatus::PASS;
  return r;
}

types::TestResult fail_result(const types::error_map_t & error)
{
  types::TestResult r;
  r.result = types::TestResultStatus::FAIL;
  r.error = error;
  return r;
}

types::TestResult skip_result(const types::error_map_t & error)
{
  types::TestResult r;
  r.result = types::TestResultStatus::SKIP;
  r.error = error;
  return r;
}

std::string bool_to_string(const bool value) { return value ? "true" : "false"; }

int64_t to_ms(const rclcpp::Duration & duration)
{
  return static_cast<int64_t>(
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::nanoseconds{duration.nanoseconds()})
      .count());
}
}  // namespace

TesterComponent::TesterComponent(ICavTestable & cav_testable)
: cav_testable_(cav_testable)
{
  register_test_cases();
}

const std::vector<std::shared_ptr<const types::TestCase>> & TesterComponent::get_test_cases() const
{
  return test_cases_;
}

void TesterComponent::register_test_cases()
{
  test_cases_.clear();

  auto add = [this](
               const std::string & name,
               types::TestResult (TesterComponent::*method)()) {
    auto tc = std::make_shared<types::TestCase>();
    tc->name = name;
    test_cases_.push_back(tc);

    const std::size_t idx = test_cases_.size() - 1U;

    tc->test_function = [this, method, idx]() -> types::TestResult {
      // careful: this is only stable as long as test cases are not reordered/erased after registration
      const auto & tc_ptr = test_cases_[idx];

      // measures execution time but keeps the actual test logic isolated in the test_* method
      return run_timed(tc_ptr, [this, method]() { return (this->*method)(); });
    };
  };

  // TODO
  //add("test_predicted_objects_provider_available", &TesterComponent::test_predicted_objects_provider_available);
  //add("test_detection_area_geometric_misfit", &TesterComponent::test_detection_area_geometric_misfit);
   add("test_CAV_object_localisation_offset_Send", &TesterComponent::test_CAV_object_localisation_offset_Send);
}

// ----------
// Test cases
// ----------
/*
types::TestResult TesterComponent::test_predicted_objects_provider_available()
{
  auto snapshot = detection_area_testable_.capture_snapshot(make_empty_path());

  if (snapshot.pointcloud_detection_enabled) {
    return skip_result({
      {"reason",
       "Skipped because target_filtering.pointcloud=true, so predicted objects are not a required provider."},
      {"target_filtering.pointcloud", "true"}});
  }

  if (snapshot.dynamic_objects.received_count < MIN_MSG_COUNT) {
    std::this_thread::sleep_for(MAX_WAIT_FOR_FIRST_MSG);
    snapshot = detection_area_testable_.capture_snapshot(make_empty_path());
  }

  if (snapshot.dynamic_objects.received_count < MIN_MSG_COUNT) {
    return fail_result({
      {"reason",
       "Missing predicted objects provider (~input/dynamic_objects): no messages observed in the allowed wait window."},
      {"required_min_msg_count", std::to_string(MIN_MSG_COUNT)},
      {"received_msg_count", std::to_string(snapshot.dynamic_objects.received_count)},
      {"has_msg", bool_to_string(snapshot.dynamic_objects.has_msg)},
      {"max_wait_for_first_msg_ms", std::to_string(MAX_WAIT_FOR_FIRST_MSG.count())}});
  }

  if (!snapshot.dynamic_objects.last_receive_time.has_value()) {
    return fail_result({
      {"reason",
       "Predicted objects provider metadata is incomplete: last_receive_time is unavailable."},
      {"received_msg_count", std::to_string(snapshot.dynamic_objects.received_count)}});
  }

  const auto age = snapshot.capture_time - *snapshot.dynamic_objects.last_receive_time;
  const auto age_ms = std::max<int64_t>(0, to_ms(age));
  if (age_ms > MAX_AGE.count()) {
    return fail_result({
      {"reason",
       "Predicted objects provider is stale: latest observed message age exceeds MAX_AGE."},
      {"age_ms", std::to_string(age_ms)},
      {"max_age_ms", std::to_string(MAX_AGE.count())},
      {"received_msg_count", std::to_string(snapshot.dynamic_objects.received_count)}});
  }

  return pass_result();
}

types::TestResult TesterComponent::test_detection_area_geometric_misfit()
{
  // 1. Get detection area polygons from the lanelet map
  const auto detection_areas = detection_area_testable_.get_detection_areas();
  if (detection_areas.empty()) {
    return skip_result({
      {"reason", "No detection area polygons available from the regulatory element."}});c
  }

  // 2. Compute centroid of the first detection area polygon
  const auto & poly = detection_areas.front();
  if (poly.size() < 3) {
    return skip_result({
      {"reason", "Detection area polygon has fewer than 3 vertices."},
      {"vertex_count", std::to_string(poly.size())}});
  }

  double cx = 0.0, cy = 0.0, cz = 0.0;
  for (const auto & pt : poly) {
    cx += pt.x();
    cy += pt.y();
    cz += pt.z();
  }
  const double n = static_cast<double>(poly.size());
  cx /= n;
  cy /= n;
  cz /= n;

  // 3. Determine which object class to use for the synthetic object
  const auto enabled_label = detection_area_testable_.get_first_enabled_object_label();
  if (!enabled_label.has_value()) {
    return skip_result({
      {"reason",
       "No predicted-object class is enabled in target_filtering. "
       "The module is configured for pointcloud-only detection; "
       "geometric misfit test for predicted objects does not apply."}});
  }

  // 4. Read perception offset parameter (for fault injection demo)
  const double offset = detection_area_testable_.get_self_test_perception_offset();

  // Apply offset to the x-coordinate of the centroid
  const double injected_x = cx + offset;
  const double injected_y = cy;

  // 5. Create a synthetic PredictedObject at the (possibly offset) centroid
  autoware_perception_msgs::msg::PredictedObjects synthetic_objects;

  autoware_perception_msgs::msg::PredictedObject obj;
  obj.kinematics.initial_pose_with_covariance.pose.position.x = injected_x;
  obj.kinematics.initial_pose_with_covariance.pose.position.y = injected_y;
  obj.kinematics.initial_pose_with_covariance.pose.position.z = cz;
  obj.kinematics.initial_pose_with_covariance.pose.orientation.w = 1.0;

  // Give it a small box shape (1m x 1m x 1m) so the polygon intersection works
  obj.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  obj.shape.dimensions.x = 1.0;
  obj.shape.dimensions.y = 1.0;
  obj.shape.dimensions.z = 1.0;

  // Classify with the first enabled object class
  autoware_perception_msgs::msg::ObjectClassification cls;
  cls.label = enabled_label.value();
  cls.probability = 1.0;
  obj.classification.push_back(cls);

  synthetic_objects.objects.push_back(obj);

  // 6. Run the module's obstacle detection on the synthetic object
  const auto detected = detection_area_testable_.run_obstacle_detection(synthetic_objects);

  // 7. Evaluate
  if (detected.has_value()) {
    return pass_result();
  }

  return fail_result({
    {"reason",
     "Synthetic object placed at detection area centroid was NOT detected by the module's "
     "obstacle detection logic. This indicates a geometric misfit between perception output "
     "and the map's detection area polygon."},
    {"centroid_x", std::to_string(cx)},
    {"centroid_y", std::to_string(cy)},
    {"injected_x", std::to_string(injected_x)},
    {"injected_y", std::to_string(injected_y)},
    {"perception_offset_m", std::to_string(offset)}});
} */


types::TestResult TesterComponent::test_CAV_object_localisation_offset_Send()
{
  bool experimentationphase = false; // TODO delete me

  if (experimentationphase) {
    return skip_result({
      {"reason",
        "TODO CHANGE THIS experimenting"},
        {"target_filtering.pointcloud", "true"}});
  }
  // TODO
  // IF AV is RECIVEING test_CAV_object_localisation_offset test REQUEST
  // 1. Get Position for Syntetic Object from the CPM Message
  const auto ego_pose  = cav_testable_.get_ego_pose();
  const auto peer_pose = cav_testable_.get_peer_pose();

  if (!ego_pose){
    return skip_result({
      {"reason",
        "Ego pose is not yet set"}});
  }

  if (!peer_pose || peer_pose->age_sec > MAX_PEER_AGE_SEC){
    return skip_result({
      {"reason",
        "Peer_pose to old or not valid yet."}});
  }
  // 2. GENERATE syntetic component of same type at the position
  const double synthetic_x = 0.5 * (ego_pose->x + peer_pose->pose.x);
  const double synthetic_y = 0.5 * (ego_pose->y + peer_pose->pose.y);

  TestObject test_object;
  test_object.x = synthetic_x;
  test_object.y = synthetic_y;
  test_object.yaw = TEST_OBJECT_YAW;


  // 3. SEND cpm
  cav_testable_.send_test_objects({test_object});
  // 4. Wait for answer
  // 5. COMPARE Position and Orientation IF within tolerance: PASS, ELSE: FAIL
    // 5.1 If Fail block further objects from CPM stack
  // 6. Inject Syntetic object into perception
  // 7. Send own perception back to other CAV to allow for own testing
  // 8. If Own perception of objet is out of tollerance FAIL with acording message and reduce speed of AV

  return pass_result();
}


types::TestResult TesterComponent::test_CAV_object_localisation_offset_Recive()
{
  const auto ego = cav_testable_.get_ego_pose();
  if (!ego) {
    return skip_result({
      {"reason",
        "Ego pose is not yet set"}});
  }

  // 1. Inject Syntetic object into perception
  TestObject object;
  object.x = ego->x + 10.0 * std::cos(ego->yaw);  // 10 m vor dem Fahrzeug
  object.y = ego->y + 10.0 * std::sin(ego->yaw);
  object.yaw = ego->yaw;
  cav_testable_.inject_test_object(object);

  // 2. Extract and SEND percieved object
  auto perceived = cav_testable_.get_perceived_test_object();
  auto deadline = std::chrono::steady_clock::now() + RECEIVE_TIMEOUT;
  while (!perceived && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    perceived = cav_testable_.get_perceived_test_object();
  }
  if (!perceived) {
    return fail_result({
      {"reason",
        "Object not percived."}});
  }
  const auto sent_at = std::chrono::steady_clock::now();
  cav_testable_.send_test_objects({*perceived});

  // 3. WAIT for response from other CAV
  std::optional<ReceivedTestObject> response;
  deadline = sent_at + RECEIVE_TIMEOUT;
  while (std::chrono::steady_clock::now() < deadline) {
    const auto received = cav_testable_.get_received_test_object();
    const std::chrono::duration<double> since_send = std::chrono::steady_clock::now() - sent_at;
    if (received && received->age_sec < since_send.count()) {
      response = received;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (!response) {
    return skip_result({
      {"reason",
        "No answer from other CAV."}});
  }

  // 4. COMPARE Postion and Orientation IF within tolerance: PASS, ELSE: FAIL
  const double offset = std::hypot(response->pose.x - perceived->x, response->pose.y - perceived->y);
  const double yaw_error = std::abs(std::remainder(response->pose.yaw - perceived->yaw, 2.0 * M_PI));

  if (offset > 1.0) {
    return fail_result({
      {"reason",
        "Spatial offset to large" + std::to_string(offset)}});
  }

  const double yaw_error_deg = yaw_error * 180.0 / M_PI;  // 0 bis 180
  if (yaw_error_deg > 20.0) {
    return fail_result({
      {"reason",
        "Yaw offset to large" + std::to_string(yaw_error)}});
  }
  

    return pass_result();
}
}// namespace autoware::cav_self_test_sandbox
