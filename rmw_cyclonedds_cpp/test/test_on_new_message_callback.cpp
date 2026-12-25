// Copyright 2026 Logivations GmbH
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

#include <gtest/gtest.h>

#include "rcutils/allocator.h"
#include "rcutils/strdup.h"
#include "rmw/rmw.h"
#include "rmw/qos_profiles.h"
#include "rmw_dds_common/msg/gid.hpp"
#include "rosidl_typesupport_cpp/message_type_support.hpp"

namespace
{

constexpr size_t kPublished = 3;

void add_events(const void * user_data, size_t number_of_events)
{
  *static_cast<size_t *>(const_cast<void *>(user_data)) += number_of_events;
}

class TestOnNewMessageCallback : public ::testing::Test
{
protected:
  void SetUp() override
  {
    init_options_ = rmw_get_zero_initialized_init_options();
    ASSERT_EQ(RMW_RET_OK, rmw_init_options_init(&init_options_, rcutils_get_default_allocator()));
    init_options_.enclave = rcutils_strdup("/", rcutils_get_default_allocator());
    ASSERT_NE(nullptr, init_options_.enclave);
    context_ = rmw_get_zero_initialized_context();
    ASSERT_EQ(RMW_RET_OK, rmw_init(&init_options_, &context_));
    node_ = rmw_create_node(&context_, "on_new_message_callback", "/");
    ASSERT_NE(nullptr, node_);
  }

  void TearDown() override
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_node(node_));
    EXPECT_EQ(RMW_RET_OK, rmw_shutdown(&context_));
    EXPECT_EQ(RMW_RET_OK, rmw_context_fini(&context_));
    EXPECT_EQ(RMW_RET_OK, rmw_init_options_fini(&init_options_));
  }

  // The number of events for kPublished messages that were delivered before the callback was set.
  // An events executor takes one message per event.
  size_t events_for_waiting_messages(const rmw_qos_profile_t & subscription_qos)
  {
    const auto * type_support =
      rosidl_typesupport_cpp::get_message_type_support_handle<rmw_dds_common::msg::Gid>();
    rmw_qos_profile_t publisher_qos = rmw_qos_profile_default;
    publisher_qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    const auto publisher_options = rmw_get_default_publisher_options();
    const auto subscription_options = rmw_get_default_subscription_options();
    rmw_publisher_t * publisher = rmw_create_publisher(
      node_, type_support, "/waiting_messages", &publisher_qos, &publisher_options);
    EXPECT_NE(nullptr, publisher);
    const rmw_dds_common::msg::Gid message;
    for (size_t i = 0; i < kPublished; i++) {
      EXPECT_EQ(RMW_RET_OK, rmw_publish(publisher, &message, nullptr));
    }
    // within a process, creating the subscription delivers the transient local messages
    rmw_subscription_t * subscription = rmw_create_subscription(
      node_, type_support, "/waiting_messages", &subscription_qos, &subscription_options);
    EXPECT_NE(nullptr, subscription);

    size_t events = 0;
    EXPECT_EQ(
      RMW_RET_OK,
      rmw_subscription_set_on_new_message_callback(subscription, add_events, &events));
    EXPECT_EQ(
      RMW_RET_OK, rmw_subscription_set_on_new_message_callback(subscription, nullptr, nullptr));

    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node_, subscription));
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node_, publisher));
    return events;
  }

  rmw_init_options_t init_options_;
  rmw_context_t context_;
  rmw_node_t * node_{nullptr};
};

}  // namespace

// Without an event for each of them, a subscription on an events executor stays this many messages
// behind for good: the rosbag recorder logged them one publish period (or more) late.
TEST_F(TestOnNewMessageCallback, keep_all_gets_an_event_for_every_waiting_message) {
  rmw_qos_profile_t qos = rmw_qos_profile_default;
  qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
  qos.history = RMW_QOS_POLICY_HISTORY_KEEP_ALL;
  EXPECT_EQ(kPublished, events_for_waiting_messages(qos));
}

// Messages that the reader has already replaced get no event
TEST_F(TestOnNewMessageCallback, keep_last_gets_at_most_depth_events) {
  rmw_qos_profile_t qos = rmw_qos_profile_default;
  qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
  qos.depth = kPublished - 1;
  EXPECT_EQ(kPublished - 1, events_for_waiting_messages(qos));
}
