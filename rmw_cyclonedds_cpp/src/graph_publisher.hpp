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

#ifndef GRAPH_PUBLISHER_HPP_
#define GRAPH_PUBLISHER_HPP_

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <mutex>
#include <utility>

#include "rcutils/logging_macros.h"

#include "rmw/error_handling.h"
#include "rmw/rmw.h"

#include "rmw_dds_common/msg/participant_entities_info.hpp"

/// Publishes the ROS graph of this participant (topic ros_discovery_info).
/**
 * rmw_dds_common hands over the complete list of nodes and endpoints of the participant each time
 * one of them is created or destroyed. Sending each of them makes creating N endpoints cost O(N^2),
 * in this process and in every process that listens.
 *
 * The first change after a quiet period is still sent at once, by the thread that made it. After a
 * message with E endpoints the next one waits E * 10 us (at most 100 ms); changes made in that time
 * are merged, the discovery thread sends the last state when the time is over. So the messages take
 * a small, fixed share of the time at any size. Below 100 endpoints (1 ms) nothing is ever delayed.
 *
 * The local graph cache is updated before this class is called: only other processes can see a
 * change later, and only the names of nodes and which node an endpoint belongs to. Endpoints
 * themselves are discovered by DDS.
 */
class GraphPublisher
{
public:
  using Message = rmw_dds_common::msg::ParticipantEntitiesInfo;
  using Clock = std::chrono::steady_clock;

  /// Send msg now, or keep it for the discovery thread.
  /**
   * Calls must be serialized (rmw_dds_common::Context holds its node_update_mutex).
   * wake_discovery_thread is called when that thread has to come back to send_pending().
   */
  template<typename WakeT>
  rmw_ret_t update(const rmw_publisher_t * pub, const Message & msg, WakeT wake_discovery_thread)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (may_defer_ && (sending_ || has_pending_ || Clock::now() < next_send_)) {
      pending_ = msg;
      if (!has_pending_) {
        has_pending_ = true;
        wake_discovery_thread();
      }
      return RMW_RET_OK;
    }
    const rmw_ret_t ret = rmw_publish(pub, &msg, nullptr);
    next_send_ = Clock::now() + quiet_time(msg);
    return ret;
  }

  /// Discovery thread: from now on it sends what update() keeps.
  void start_deferring()
  {
    std::lock_guard<std::mutex> guard(mutex_);
    may_defer_ = true;
  }

  /// Discovery thread, before it ends for whatever reason: send what is left, defer nothing more.
  void stop_deferring(const rmw_publisher_t * pub)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    may_defer_ = false;
    if (has_pending_) {
      has_pending_ = false;
      publish_kept(pub, pending_);
    }
  }

  /// Discovery thread: send the kept message if it is due.
  /**
   * \return time until it has to be called again, negative if nothing is kept
   */
  std::chrono::nanoseconds send_pending(const rmw_publisher_t * pub)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!has_pending_) {
      return std::chrono::nanoseconds(-1);
    }
    const auto now = Clock::now();
    if (now < next_send_) {
      return next_send_ - now;
    }
    std::swap(in_flight_, pending_);
    has_pending_ = false;
    sending_ = true;
    // Publishing can block until the readers have acknowledged: do not hold up the threads that
    // create endpoints meanwhile. sending_ keeps them from overtaking this message.
    lock.unlock();
    const bool sent = publish_kept(pub, in_flight_);
    lock.lock();
    sending_ = false;
    next_send_ = Clock::now() + (sent ? quiet_time(in_flight_) : max_quiet_time);
    if (!sent && !has_pending_) {
      // nobody else will send this state: try again
      std::swap(in_flight_, pending_);
      has_pending_ = true;
    }
    if (!has_pending_) {
      return std::chrono::nanoseconds(-1);
    }
    return std::max(next_send_ - Clock::now(), Clock::duration::zero());
  }

private:
  static constexpr std::chrono::microseconds quiet_time_per_endpoint{10};
  static constexpr std::chrono::milliseconds min_quiet_time{1};
  static constexpr std::chrono::milliseconds max_quiet_time{100};

  static Clock::duration quiet_time(const Message & msg)
  {
    std::size_t endpoints = 0;
    for (const auto & node : msg.node_entities_info_seq) {
      endpoints += node.reader_gid_seq.size() + node.writer_gid_seq.size();
    }
    const Clock::duration t = quiet_time_per_endpoint * endpoints;
    return t < min_quiet_time ? Clock::duration::zero() : std::min<Clock::duration>(
      t, max_quiet_time);
  }

  /// The creator of the endpoint is long gone, so an error can only be logged: once per outage.
  bool publish_kept(const rmw_publisher_t * pub, const Message & msg)
  {
    const bool sent = RMW_RET_OK == rmw_publish(pub, &msg, nullptr);
    if (!sent) {
      if (!failed_) {
        RCUTILS_LOG_ERROR_NAMED(
          "rmw_cyclonedds_cpp", "failed to publish the ROS graph of this process, will retry: %s",
          rmw_get_error_string().str);
      }
      rmw_reset_error();
    }
    failed_ = !sent;
    return sent;
  }

  std::mutex mutex_;  // protects everything up to next_send_
  bool may_defer_{false};
  bool has_pending_{false};
  bool sending_{false};
  Message pending_;
  Clock::time_point next_send_{};

  // only used by the discovery thread
  Message in_flight_;
  bool failed_{false};
};

#endif  // GRAPH_PUBLISHER_HPP_
