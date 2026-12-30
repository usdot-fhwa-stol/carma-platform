# traffic_auth_adapter

A ROS 2 lifecycle node that signs outbound Traffic Control Requests (message ID 244) and validates inbound Traffic Control Messages (message ID 245) with the TrafficAuth SDK. It ignores all other messages, and does not forward them.

```
cpp_message -- outbound_binary_msg --> sign (SDK) ------> signed_outbound_hex --> network_v2x_mqtt
cpp_message <-- inbound_binary_msg --- validate (SDK) <-- signed_inbound_hex <--- network_v2x_mqtt
```

| Topic | Type | Message | `header` | `message_type` |
| --- | --- | --- | --- | --- |
| `outbound_binary_msg` | `carma_driver_msgs/msg/ByteArray` | `content`: UPER encoded J2735 MessageFrame | Set by `cpp_message` | Set by `cpp_message` |
| `signed_outbound_hex` | `carma_msgs/msg/SignedMessage` | `hex`: signed IEEE 1609.2 message | Copied from `outbound_binary_msg` | Copied from `outbound_binary_msg` |
| `signed_inbound_hex` | `carma_msgs/msg/SignedMessage` | `hex`: signed IEEE 1609.2 message | Set by `network_v2x_mqtt` | Only used in logs, because the signature does not cover it |
| `inbound_binary_msg` | `carma_driver_msgs/msg/ByteArray` | `content`: UPER encoded J2735 MessageFrame | Copied from `signed_inbound_hex` | Always `TrafficControlMessage` |

`hex` has two characters per byte, without a `0x` prefix or spaces. The node publishes lowercase.

Requests which cannot be signed, and messages which cannot be validated, are dropped and logged. They are never forwarded unsigned or unvalidated. Successful messages (as hex) and ignored messages are logged at DEBUG level.

## TrafficAuth SDK

The SDK is a separate local HTTP service, which holds the certificates and keys. The node only calls `GET /state`, `POST /sign` and `POST /validate`.

## Parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `sdk_url` | `http://127.0.0.1:8081` | Base URL of the SDK |
| `request_timeout_ms` | `1000` | Longest time to wait for a reply from the SDK. The state check during configure waits at most 500 ms |
| `max_message_age_s` | `30` | Drop inbound messages which were signed longer ago than this, see below |

Parameters are read when the node is configured.

## Replayed messages

The SDK accepts a recorded message until its certificate expires, which can take days. The node therefore compares the signed `generationTime` with the system clock, and drops messages which were signed more than `max_message_age_s` ago, or more than that far in the future. Messages without a `generationTime` are dropped too.

- The clocks of the vehicle and the sender must be synchronized, otherwise valid messages are dropped.
- A message which is replayed within the limit is still accepted.

## Signing as a PSM

The SDK does not support the message IDs of traffic control messages, so they are signed and validated as a PSM (message ID 32, PSID `0x27`):

- **Outbound:** set the message ID to 32, sign, then put 244 back into the signed message.
- **Inbound:** set the message ID to 32, validate, then put 245 back into the validated message.

The hex topics therefore always carry the real message ID. The other side must do the same:

- A receiver of requests must set the ID to 32 before it validates, otherwise the signature check fails.
- A sender of Traffic Control Messages must sign with ID 32 and PSID `0x27`, then put 245 back. If it leaves 32 in place, the message is ignored.

## Known limitations

- **Message ID is not protected:** the signature covers the PSM ID, not the real one. Any validly signed PSM or Traffic Control Request passes validation as a Traffic Control Message if its ID is changed to 245 in transit. The rest of the message is protected.
