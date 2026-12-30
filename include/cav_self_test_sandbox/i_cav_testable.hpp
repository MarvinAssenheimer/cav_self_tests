// Copyright 2026 Marvin Assenheimer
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

#include <optional>
#include <vector>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>


#ifndef CAV_SELF_TEST_SANDBOX__I_CAV_TESTABLE_HPP_
#define CAV_SELF_TEST_SANDBOX__I_CAV_TESTABLE_HPP_

namespace autoware::cav_self_test_sandbox
{
    struct TestObject
    {
        double x{0.0};
        double y{0.0};
        double yaw{0.0};

        double length{1.0};
        double width{1.0};
        double height{1.0};
    };

    struct Pose2D
    {
        double x{0.0};
        double y{0.0};
        double yaw{0.0};
    };

    struct PeerPose
    {
        Pose2D pose;
        double age_sec{0.0};
    };

    struct ReceivedTestObject
    {
        Pose2D pose;          // MGRS
        double age_sec{0.0};
    };

    class ICavTestable
    {
    public:
        virtual ~ICavTestable() = default;

        virtual std::optional<Pose2D> get_ego_pose() const = 0;
        virtual std::optional<PeerPose> get_peer_pose() const = 0;

        /// Sends the syntetic Object for the test to the other CAV
        virtual void send_test_objects(const std::vector<autoware::cav_self_test_sandbox::TestObject> &objects) = 0;

        virtual std::optional<ReceivedTestObject> get_received_test_object() const = 0;
        virtual std::optional<TestObject> get_perceived_test_object() const = 0;
        virtual void inject_test_object(const TestObject & object) = 0;
    };


}  // namespace autoware::cav_self_test_sandbox

#endif  // CAV_SELF_TEST_SANDBOX__I_CAV_TESTABLE_HPP_
