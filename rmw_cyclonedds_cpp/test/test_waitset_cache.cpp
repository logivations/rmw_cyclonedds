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

#include <atomic>
#include <memory>
#include <thread>
#include <vector>

#include "rcutils/allocator.h"
#include "rcutils/strdup.h"
#include "rmw/rmw.h"

namespace
{

using GuardCondition = std::shared_ptr<rmw_guard_condition_t>;

class TestWaitsetCache : public ::testing::Test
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
  }

  void TearDown() override
  {
    EXPECT_EQ(RMW_RET_OK, rmw_shutdown(&context_));
    EXPECT_EQ(RMW_RET_OK, rmw_context_fini(&context_));
    EXPECT_EQ(RMW_RET_OK, rmw_init_options_fini(&init_options_));
  }

  GuardCondition make_guard_condition()
  {
    return GuardCondition(
      rmw_create_guard_condition(&context_),
      [](rmw_guard_condition_t * gc) {EXPECT_EQ(RMW_RET_OK, rmw_destroy_guard_condition(gc));});
  }

  // Trigger the last guard condition and expect the wait set to report that one and no other
  static bool wait_reports_last(
    rmw_wait_set_t * wait_set, const std::vector<GuardCondition> & guard_conditions)
  {
    EXPECT_EQ(RMW_RET_OK, rmw_trigger_guard_condition(guard_conditions.back().get()));
    std::vector<void *> storage;
    for (const auto & gc : guard_conditions) {
      storage.push_back(gc->data);
    }
    rmw_guard_conditions_t gcs{storage.size(), storage.data()};
    const rmw_time_t timeout = {5, 0};
    if (rmw_wait(nullptr, &gcs, nullptr, nullptr, nullptr, wait_set, &timeout) != RMW_RET_OK) {
      return false;
    }
    for (size_t i = 0; i + 1 < storage.size(); i++) {
      if (storage[i] != nullptr) {
        return false;
      }
    }
    return storage.back() != nullptr;
  }

  rmw_init_options_t init_options_;
  rmw_context_t context_;
};

}  // namespace

// Replace a guard condition the wait set has cached by one at the same address (with glibc's
// allocator, the property same_address tells how often).  The wait set must not take it for the
// cached one: it would not be attached and never wake up the wait set.
TEST_F(TestWaitsetCache, replaced_guard_condition_is_attached) {
  rmw_wait_set_t * wait_set = rmw_create_wait_set(&context_, 0);
  ASSERT_NE(nullptr, wait_set);
  std::vector<GuardCondition> guard_conditions{make_guard_condition(), make_guard_condition()};
  size_t same_address = 0;
  for (size_t i = 0; i < 100; i++) {
    ASSERT_TRUE(wait_reports_last(wait_set, guard_conditions)) << "replacement " << i;
    const void * previous = guard_conditions.back()->data;
    guard_conditions.back().reset();
    // glibc hands out the last freed block first, so every second one gets the address again
    make_guard_condition();
    guard_conditions.back() = make_guard_condition();
    same_address += previous == guard_conditions.back()->data;
  }
  RecordProperty("same_address", static_cast<int>(same_address));
  EXPECT_EQ(RMW_RET_OK, rmw_destroy_wait_set(wait_set));
}

// Two threads wait, each on its own wait set, for the latest set of guard conditions, while another
// thread replaces that set and destroys the previous one as soon as no thread waits for it anymore.
// The previous set is then still in the caches of the wait sets, one of which has often just
// started waiting for the new set.  It must not touch the destroyed ones, and no wakeup may get
// lost.
//
// Reading a destroyed guard condition usually goes unnoticed: this only catches that reliably with
// AddressSanitizer or ThreadSanitizer.
TEST_F(TestWaitsetCache, destroy_cached_guard_conditions_while_waiting) {
  using GuardConditionSet = std::vector<GuardCondition>;
  constexpr size_t kReplacements = 2000;
  const auto make_set = [this]() {
      auto set = std::make_shared<GuardConditionSet>();
      for (size_t i = 0; i < 64; i++) {
        set->push_back(make_guard_condition());
      }
      return set;
    };

  std::shared_ptr<GuardConditionSet> latest = make_set();
  std::atomic<bool> done{false};
  std::atomic<size_t> failures{0};
  std::vector<std::thread> threads;
  for (size_t t = 0; t < 2; t++) {
    threads.emplace_back(
      [&]() {
        rmw_wait_set_t * wait_set = rmw_create_wait_set(&context_, 0);
        const GuardCondition own = make_guard_condition();
        while (!done) {
          const auto set = std::atomic_load(&latest);
          GuardConditionSet guard_conditions(*set);
          guard_conditions.push_back(own);
          if (!wait_reports_last(wait_set, guard_conditions)) {
            failures++;
          }
        }
        if (rmw_destroy_wait_set(wait_set) != RMW_RET_OK) {
          failures++;
        }
      });
  }
  for (size_t i = 0; i < kReplacements && failures == 0; i++) {
    auto previous = std::atomic_exchange(&latest, make_set());
    while (previous.use_count() > 1) {
      std::this_thread::yield();
    }
    previous.reset();
  }
  done = true;
  for (auto & thread : threads) {
    thread.join();
  }
  EXPECT_EQ(0u, failures.load());
}
