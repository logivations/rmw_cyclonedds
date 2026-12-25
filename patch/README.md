# Local patches for third-party components

## Events for messages waiting on a KEEP_ALL subscription (upstream commit, no patch file)

Cherry-pick of ros2/rmw_cyclonedds#584 (`6b51c41`; jazzy has it as `b70b71b`, #637, after
2.2.4), so it drops out with the next sync from upstream. Setting the new message callback
reports the messages that are already waiting, clipped to the QoS depth. The depth of a
KEEP_ALL reader reads 0, so they gave no event, and an events executor, which takes one
message per event, stayed that many messages behind for good. rosbag2 subscribes KEEP_ALL
when a publisher offers depth 1: the recorder logged such topics whole messages late.

## rmw_cyclonedds_take_response_leak.patch

Fixes a native memory leak in `rmw_cyclonedds_cpp` (`rmw_take_response_request`,
present in jazzy 2.2.3 and still in rolling as of 2026-07).

DDS request/reply shares one reply topic per service, so every client receives
every other client's responses and the rmw layer filters them by GUID. The
filtering loop deserializes each queued reply into the same message and skips
foreign ones **without freeing the deserialized content** — the next iteration
overwrites the sequence/string pointers and orphans the payload. Any deployment
where several processes hold clients for the same service (e.g.
server_side_segmentation + publish_camera_images + tracking all calling
`get_frame` on the same cameras) leaks one full response payload per skipped
foreign reply: measured 13–30 MB/min per process at site 10.123.205.10.

The patch fini's and re-initializes the message before each skipped iteration.
Its typesupport lookup tries the C introspection typesupport first and resets the
rcutils error state when that lookup fails (RTDTK-392): before, the lookup failed
for every reply to an rclpy client and the error state stayed set, so the next
unrelated error on the thread printed rcutils' "This error state is being
overwritten" warning (e.g. in every python node with a `bitbots_tf_buffer`).

## rmw_cyclonedds_waitset_cache_no_global_walk.patch

Destroying a subscription, guard condition (every rclcpp timer has one), service or client locked
every wait set of the process and dropped its cache (`clean_waitset_caches`), because the caches
held pointers to entities. The caches now hold unique numbers and DDS handles, nothing in them can
dangle, and no wait set has to be visited. This also closes the use-after-free of
ros2/rmw_cyclonedds#563 (upstream PR #648, still open as of 2026-12, fixes only that and keeps
the walk) and contains the detaching of event entities (upstream #632, on the jazzy branch after
2.2.4). When one of them comes in through a sync with upstream, keep the version of this patch.

## rmw_cyclonedds_deserialize_error_reset.patch

`rmw_deserialize` (jazzy 2.2.3) tries the C introspection typesupport first and
does not reset the rcutils error state when that fails, which it does for every
C++ (rclcpp) message, e.g. each `bitbots_tf_buffer` lookup from python. The
patch resets it like `get_typesupport()` does (RTDTK-392). Rolling no longer has
this: its `rmw_deserialize` goes through `make_message_value_type()`, which resets.

## rmw_cyclonedds_service_available_without_graph_walk.patch

`rmw_service_server_is_available` (behind `service_is_ready()` and `wait_for_service()`)
counted the readers of the request topic and the writers of the response topic in the graph
cache before it looked at the client's own matched endpoints. Both counts visit every endpoint
of the ROS graph: 2.2 to 2.6 ms per call on an AMR with 12,000 endpoints. The patch removes
them (jazzy 2.2.3 and rolling as of 2026-12 have them).

They came with the one-participant-per-context change (ros2/rmw_cyclonedds#145), which replaced
the check of the matched endpoints by them by accident; #190 brought that check back behind
them. They guard nothing: Cyclone DDS publishes an endpoint to the graph cache's reader before
it matches it and makes it unavailable to both at the same moment when it goes, but the cache
is updated by another thread. So the matched endpoints say "no server" at least as early, and
"server" at most the delay of that thread earlier, when requests already reach the server.

## Merged graph messages (`src/graph_publisher.hpp`, no patch file)

`rmw_dds_common` publishes the complete node and endpoint list of the process on
`ros_discovery_info` for every endpoint that is created or destroyed, so the cost
grows with the square of the number of endpoints (12,000 in our `amr_container`).
`GraphPublisher` still sends the first change after a quiet period at once and merges
bursts: the next message waits 10 us per endpoint of the last one, at most 100 ms, and
is sent by the existing discovery thread. Below 100 endpoints nothing is delayed.
Neither rmw_cyclonedds, rmw_dds_common nor rmw_fastrtps had this in rolling as of
2026-12.

## How the patches are applied (the proper path)

The patches are carried as a fork: `logivations/rmw_cyclonedds`, branch
`jazzy-fix-service-reply-leak` = upstream jazzy 2.2.3 (`54fbce9`) + these
patches. The fork is referenced in
`docker/dockerfile_dependencies/common/ros_nav_dependencies.repos`, so it is
built into `/code/ros2_ws` during the docker image build and its
`librmw_cyclonedds_cpp.so` shadows the stock `/opt/ros/jazzy` one through the
normal workspace overlay. The `.patch` files are the source of truth if the fork
branch ever needs to be recreated (apply them in the order listed here).

Remove the fork from the `.repos` file once all are fixed upstream in
ros2/rmw_cyclonedds (check `rmw_take_response_request`, `rmw_deserialize` and
`rmw_service_server_is_available` in rmw_cyclonedds_cpp/src/rmw_node.cpp).

## Site hotfix without an image rebuild

Applied on 10.123.205.10 on 2026-07-10; superseded by the image-build path at
the next release. Build inside the deep_cv container:

```bash
mkdir -p /code/rmw_patch_ws/src && cd /code/rmw_patch_ws/src
git clone -b jazzy https://github.com/ros2/rmw_cyclonedds.git
cd rmw_cyclonedds && git checkout 54fbce9   # 2.2.3 == version in /opt/ros/jazzy
git apply /code/deep_cv/patches/rmw_cyclonedds_take_response_leak.patch
git apply /code/deep_cv/patches/rmw_cyclonedds_deserialize_error_reset.patch
git apply /code/deep_cv/patches/rmw_cyclonedds_service_available_without_graph_walk.patch
cd /code/rmw_patch_ws
export CMAKE_PREFIX_PATH=/opt/ros/jazzy/install
export AMENT_PREFIX_PATH=/opt/ros/jazzy/install
export PYTHONPATH=/opt/ros/jazzy/install/lib/python3.12/site-packages:$PYTHONPATH
colcon build --base-paths src --build-base /code/rmw_patch_ws/build \
  --install-base /code/rmw_patch_ws/install \
  --packages-select rmw_cyclonedds_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release
```

(The explicit `--build-base/--install-base` matter: the container's
`/root/.colcon/defaults.yaml` otherwise writes into `/code/ros2_ws` and its
prefix scripts get regenerated — if `/opt/ros/jazzy` is not sourced at that
moment, the environment chain to it is lost for every later service start.)

Then prepend for each affected service in its monit conf:

```
LD_LIBRARY_PATH=/code/rmw_patch_ws/install/rmw_cyclonedds_cpp/lib:$LD_LIBRARY_PATH
```

and verify after restart with
`grep rmw_cyclonedds /proc/<pid>/maps` → must show `/code/rmw_patch_ws/...`.
