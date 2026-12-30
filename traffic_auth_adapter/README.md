# traffic_auth_adapter

A ROS 2 lifecycle node that signs outbound encoded messages and validates every inbound encoded message with the TrafficAuth SDK.

```
cpp_message -- outbound_binary_msg --> sign (SDK) ------> signed_outbound_hex --> network_v2x_mqtt
cpp_message <-- inbound_binary_msg --- validate (SDK) <-- signed_inbound_hex <--- network_v2x_mqtt
```

| Topic | Type | Message | `header` | `message_type` |
| --- | --- | --- | --- | --- |
| `outbound_binary_msg` | `carma_driver_msgs/msg/ByteArray` | `content`: UPER encoded J2735 MessageFrame | Set by `cpp_message` | Set by `cpp_message` |
| `signed_outbound_hex` | `carma_msgs/msg/SignedMessage` | `hex`: signed IEEE 1609.2 message | Copied from `outbound_binary_msg` | Copied from `outbound_binary_msg` |
| `signed_inbound_hex` | `carma_msgs/msg/SignedMessage` | `hex`: signed IEEE 1609.2 message | Set by `network_v2x_mqtt` | Only used in logs, because the signature does not cover it |
| `inbound_binary_msg` | `carma_driver_msgs/msg/ByteArray` | `content`: UPER encoded J2735 MessageFrame | Copied from `signed_inbound_hex` | Set from the validated message ID |

`hex` has two characters per byte, without a `0x` prefix or spaces. The node publishes lowercase.

Messages which cannot be signed or validated are dropped and logged. They are never forwarded unsigned or unvalidated. Successful messages are logged as hex at INFO level.

## TrafficAuth SDK

The SDK is a separate local HTTP service, which holds the certificates and keys. The node only calls `GET /state`, `POST /sign` and `POST /validate`.

## Parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `sdk_url` | `http://127.0.0.1:8081` | Base URL of the SDK |
| `wave_config_path` | empty | Path of the `wave.json` file, see below. Empty uses `config/wave.json` from this package |
| `request_timeout_ms` | `1000` | Longest time to wait for a reply from the SDK |
| `enable_psm_id_workaround` | `true` | Sign CARMA specific messages under the PSM message ID, see below |

Parameters are read when the node is configured.

## Message types

`config/wave.json` lists the name, message ID (decimal) and PSID (hex) of each message type. It is a copy of [`wave.json` from v2x_ros_driver](https://github.com/usdot-fhwa-stol/v2x-ros-driver/blob/develop/v2x_ros_driver/etc/wave.json), so keep the two in sync. `channel` and `priority` are not used.

- **Outbound:** messages are signed under the PSID for their message ID. Messages which are not in the file are dropped. The SDK must hold a certificate which allows the PSID and message type.
- **Inbound:** `message_type` is set to the name for the message ID, or `Unknown` if it is not in the file. `cpp_message` uses it to choose a decoder, so the names must match the ones it expects.

The node does not configure if the file is missing or not valid.

## CARMA specific messages

The SDK refuses to sign CARMA specific messages such as Traffic Control Requests (ID 244) and Traffic Control Messages (ID 245). With `enable_psm_id_workaround`, messages with IDs 240 to 247 are handled as follows:

- **Outbound:** set the message ID to the PSM ID (32), sign under the PSM PSID, then put the real ID back into the signed message.
- **Inbound:** set the message ID to the PSM ID, validate, then put the real ID back into the validated message.

`signed_outbound_hex` therefore always carries the real message ID. The other side must do the same:

- A receiver must set the ID to 32 before it validates, otherwise the signature check fails.
- A sender must put the real ID back after it signs. If it leaves the PSM ID in place, the message is published to CARMA as a PSM.

With the parameter off, these messages are dropped when signing.

## Known limitations

- **Message ID is not protected:** for CARMA specific messages the signature covers the PSM ID, not the real one. Someone who can change the message in transit can change its ID to or from any of 32 and 240 to 247 without failing validation. The rest of the message is protected.
- **PSID notation:** PSIDs are read as plain hex. `8003`, `8005`, `8010` and `BFEE` in `wave.json` may be in the IEEE 1609.12 p-encoded form instead, where `8003` means `0x83`. Confirm this before signing under them. BSM and PSM are not affected.
