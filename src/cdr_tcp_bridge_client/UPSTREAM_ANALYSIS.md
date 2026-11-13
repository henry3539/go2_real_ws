# Upstream `lok-i/cdr_tcp_bridge` analysis and Go2 adaptation

This implementation was based on upstream commit `8b22fe8` (the revision inspected on 2026-11-03), not on a newly invented wire protocol.

## What upstream provides

`bridge.cpp` is one parameterized node: `role=server` subscribes with serialized generic subscriptions and sends, while `role=client` receives and uses a generic publisher to republish unchanged CDR.  Its `config.cpp` loads YAML channels (`id`, topic, ROS type, maximum rate, priority).  A single non-blocking TCP connection is accepted/connected with retry.  Upstream supports any ROS message whose installed type support can be found.

`generic_compat.hpp/.cpp` selects Humble's native `rclcpp::GenericSubscription` and `GenericPublisher` when present.  On Foxy it supplies equivalents built on `rcl_subscription_t`, `rcl_publisher_t`, `rcl_publish_serialized_message`, and a dynamically-loaded `lib<package>__rosidl_typesupport_cpp.so`.  The server package retains this source so it can subscribe to raw Foxy CDR without deserializing it.

`latest_slot.hpp` contains one mutex-protected `shared_ptr`. `offer()` increments `received`, overwrites a pending value and increments `dropped`; `take_if_due()` moves that one latest value out and can rate-limit it. It is explicitly bounded but is unsuitable for a 200 Hz IMU: samples that arrive while a point cloud is sent are overwritten. Upstream's unit test confirms exactly this overwrite behaviour.

Upstream tests cover deterministic big-endian header encoding/decoding, bad magic/version/oversize rejection, a TCP socket-pair round trip, idle and partial-frame timeout handling (`test_protocol.cpp`); LatestSlot replacement/rate limiting (`test_latest_slot.cpp`); and YAML defaults/rejections (`test_config.cpp`). They do not test a real sensor, QoS pairing, dual interfaces, or sustained IMU delivery.

## Stable v1 frame format

The header is exactly 32 bytes, network/big-endian, followed immediately by unmodified `rcl_serialized_message_t.buffer[0:buffer_length]` CDR bytes:

| Offset | Field |
| --- | --- |
| 0 | magic `0x43445254` (`CDRT`) |
| 4 | protocol version `1` (u16) |
| 6 | header length `32` (u16) |
| 8 | channel id (u16) |
| 10 | flags (u16, currently 0) |
| 12 | payload byte length (u32) |
| 16 | sequence (u64) |
| 24 | sender wall-clock timestamp in ns (u64) |

`protocol.cpp` has `write_exact` and `read_exact`: each loops over `send`/`recv`, waits with `poll`, and does not treat a TCP read as a message boundary. A receive timeout after a partial header/payload invalidates that TCP connection, which prevents losing framing alignment. Magic, version, header size, nonzero channel id, and configured maximum payload are all checked before allocating the payload vector.

Upstream reconnects a client after failed connect/closed peer and returns to `accept` after server send failure. Its default send and receive timeouts are 20/1000 ms and retry is 1000 ms. It logs source `received`, transmitted/published, LatestSlot overwrite and oversize counters only at DEBUG level. The upstream default QoS is `KeepLast(1)`, Best Effort, Volatile. It has shell scripts (`bridge_server.sh`, `bridge_client.sh`), rather than ROS launch files. The client script also forces `ROS_DOMAIN_ID=71`, localhost DDS, and CycloneDDS; that is inappropriate for this laptop because FAST-LIO2 would not see its publications.

## Adaptation decisions

The two Go2 packages retain the v1 header and raw payload exactly. Channel 1 is `livox_ros_driver2/msg/CustomMsg` on TCP/5556 and channel 2 is Imu on TCP/5557. Separate listener/client worker threads ensure a blocked point cloud cannot block IMU socket writes. The server uses FIFO queues, default CustomMsg depth 2 and IMU depth 4096. On a full queue it drops the oldest element, never silently overwrites a single latest slot, and logs `fifo_overflow`. The client logs received/published, sequence gaps, invalid frames, connection count, and average transport latency. Sequence gaps include drops before transmit and disconnect-era losses.

Payload limits are raised from upstream's 8 MiB to 16 MiB for CustomMsg and kept at 64 KiB for IMU. This is a ceiling, not a claim about actual MID360S message size; measure it on the robot before reducing it. All source and received CDR is copied byte-for-byte; no CustomMsg or IMU fields, header timestamps, or `frame_id` are reconstructed.

For CustomMsg, the server's generic subscription receives the DDS/RMW-produced `rclcpp::SerializedMessage`, including its CDR encapsulation and CDR alignment/padding. The TCP payload is an exact byte copy of that serialized buffer; the client hands it unchanged to a generic publisher for `livox_ros_driver2/msg/CustomMsg`. The bridge does not reinterpret the message or send its C++ layout. Foxy and Humble use the same generated `CustomMsg.idl` and DDS XCDR v1 representation for this message, so the encapsulation selects byte order and the type support handles `Header`, the aligned `uint64 timebase`, fixed `rsvd[3]`, and the dynamically sized `CustomPoint[]`. The CDRT payload length limits allocation before copying. The packet-level test verifies serialization/deserialization of every field, including multiple points, and two consecutive frames; actual Foxy/ARM64 execution remains a required dock-side verification.

The launch defaults use Best Effort/Keep Last 50/Volatile but both publisher and subscription QoS are parameters. Before deployment run `ros2 topic info -v /livox/lidar` and `ros2 topic info -v /livox/imu` on the dock, then `ros2 topic info -v /livox/lidar` for FAST-LIO2 on the laptop. Change both bridge ends and FAST-LIO2 configuration where needed; a Best Effort publisher cannot satisfy a Reliable subscriber.
