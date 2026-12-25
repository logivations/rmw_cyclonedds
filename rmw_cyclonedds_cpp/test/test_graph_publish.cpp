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

#include <chrono>
#include <thread>
#include <vector>

#include "rcutils/allocator.h"
#include "rcutils/strdup.h"
#include "rmw/rmw.h"
#include "rmw_dds_common/msg/gid.hpp"
#include "rmw_dds_common/msg/participant_entities_info.hpp"
#include "rosidl_typesupport_cpp/message_type_support.hpp"

using namespace std::chrono_literals;
using rmw_dds_common::msg::ParticipantEntitiesInfo;

namespace
{

// Longer than the longest time a graph message is held back (100 ms)
constexpr auto QUIET = 150ms;

const rosidl_message_type_support_t * type_support()
{
  return rosidl_typesupport_cpp::get_message_type_support_handle<ParticipantEntitiesInfo>();
}

struct Context
{
  Context()
  {
    options = rmw_get_zero_initialized_init_options();
    EXPECT_EQ(RMW_RET_OK, rmw_init_options_init(&options, rcutils_get_default_allocator()));
    options.enclave = rcutils_strdup("/", rcutils_get_default_allocator());
    context = rmw_get_zero_initialized_context();
    EXPECT_EQ(RMW_RET_OK, rmw_init(&options, &context));
  }

  ~Context()
  {
    EXPECT_EQ(RMW_RET_OK, rmw_shutdown(&context));
    EXPECT_EQ(RMW_RET_OK, rmw_context_fini(&context));
    EXPECT_EQ(RMW_RET_OK, rmw_init_options_fini(&options));
  }

  rmw_init_options_t options;
  rmw_context_t context;
};

// Everything the participant under test sends on ros_discovery_info. Both participants are in this
// process, so a message is there as soon as it has been published.
class TestGraphPublish : public ::testing::Test
{
protected:
  void SetUp() override
  {
    observer_node_ = rmw_create_node(&observer_.context, "observer", "/");
    ASSERT_NE(nullptr, observer_node_);
    rmw_qos_profile_t qos = rmw_qos_profile_default;
    qos.avoid_ros_namespace_conventions = true;
    qos.history = RMW_QOS_POLICY_HISTORY_KEEP_ALL;
    qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    const auto options = rmw_get_default_subscription_options();
    graph_ = rmw_create_subscription(
      observer_node_, type_support(), "ros_discovery_info", &qos, &options);
    ASSERT_NE(nullptr, graph_);

    node_ = rmw_create_node(&tested_.context, "tested", "/");
    ASSERT_NE(nullptr, node_);
    // other participants may be on the domain: recognize the tested one by the name of its node
    ParticipantEntitiesInfo msg;
    bool taken = false;
    while (rmw_take(graph_, &msg, &taken, nullptr) == RMW_RET_OK && taken) {
      if (writers(msg) == 0 && msg.node_entities_info_seq[0].node_name == "tested") {
        tested_gid_ = msg.gid;
        return;
      }
    }
    FAIL() << "the new node was not announced at once";
  }

  void TearDown() override
  {
    destroy_tested();
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(observer_node_, graph_));
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_node(observer_node_));
  }

  void create_publishers(size_t n)
  {
    const auto options = rmw_get_default_publisher_options();
    for (size_t i = 0; i < n; i++) {
      publishers_.push_back(
        rmw_create_publisher(
          node_, type_support(), "/tested_topic", &rmw_qos_profile_default, &options));
      ASSERT_NE(nullptr, publishers_.back());
    }
  }

  void destroy_tested()
  {
    for (auto * publisher : publishers_) {
      EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node_, publisher));
    }
    publishers_.clear();
    if (node_ != nullptr) {
      EXPECT_EQ(RMW_RET_OK, rmw_destroy_node(node_));
      node_ = nullptr;
    }
  }

  // Number of writers of the first node, -1 without a node
  static int writers(const ParticipantEntitiesInfo & msg)
  {
    const auto & nodes = msg.node_entities_info_seq;
    return nodes.empty() ? -1 : static_cast<int>(nodes[0].writer_gid_seq.size());
  }

  // New messages of the tested participant, as the number of writers in each
  std::vector<int> take_new()
  {
    std::vector<int> result;
    ParticipantEntitiesInfo msg;
    bool taken = false;
    while (rmw_take(graph_, &msg, &taken, nullptr) == RMW_RET_OK && taken) {
      if (msg.gid == tested_gid_) {
        result.push_back(writers(msg));
      }
    }
    return result;
  }

  // The same, waiting for the message with this number of writers
  std::vector<int> take_until(int writers)
  {
    std::vector<int> result;
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while ((result.empty() || result.back() != writers) &&
      std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(1ms);
      const auto more = take_new();
      result.insert(result.end(), more.begin(), more.end());
    }
    return result;
  }

  Context observer_;
  Context tested_;
  rmw_node_t * observer_node_{nullptr};
  rmw_subscription_t * graph_{nullptr};
  rmw_node_t * node_{nullptr};
  std::vector<rmw_publisher_t *> publishers_;
  rmw_dds_common::msg::Gid tested_gid_;
};

TEST_F(TestGraphPublish, small_process_sends_every_change_at_once)
{
  for (int i = 1; i <= 50; i++) {
    create_publishers(1);
    EXPECT_EQ((std::vector<int>{i}), take_new());
  }
}

TEST_F(TestGraphPublish, burst_is_merged_and_its_last_state_sent)
{
  create_publishers(2000);
  const auto burst = take_until(2000);
  ASSERT_FALSE(burst.empty());
  EXPECT_EQ(2000, burst.back());
  // 100 single messages, then one per 10 us * endpoints. One per endpoint without merging.
  EXPECT_LT(burst.size(), 1000u);

  // the first change after a quiet period does not wait, the one right after it does
  std::this_thread::sleep_for(QUIET);
  create_publishers(1);
  EXPECT_EQ((std::vector<int>{2001}), take_new());
  create_publishers(1);
  EXPECT_EQ((std::vector<int>{2002}), take_until(2002));
}

TEST_F(TestGraphPublish, last_state_is_sent_when_the_context_ends)
{
  create_publishers(500);
  destroy_tested();
  const auto sent = take_new();
  ASSERT_FALSE(sent.empty());
  EXPECT_EQ(-1, sent.back());
}

}  // namespace
