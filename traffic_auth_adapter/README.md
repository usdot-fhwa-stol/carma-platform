# traffic_auth_adapter

ROS 2 lifecycle node which sits between `cpp_message` and `network_v2x_mqtt`. It signs every outbound message and validates every inbound message with the TrafficAuth SDK.

```
cpp_message -- outbound_binary_msg --> sign (SDK) ------> signed_outbound_hex --> network_v2x_mqtt
cpp_message <-- inbound_binary_msg --- validate (SDK) <-- signed_inbound_hex <--- network_v2x_mqtt
```

| Topic | Type | Content |
| --- | --- | --- |
| `outbound_binary_msg`, `inbound_binary_msg` | `carma_driver_msgs/msg/ByteArray` | UPER encoded J2735 MessageFrame |
| `signed_outbound_hex`, `signed_inbound_hex` | `std_msgs/msg/String` | Signed IEEE 1609.2 message as hex |

Messages which cannot be signed or validated are dropped and logged. They are never forwarded unsigned or unvalidated. Successful messages are logged as hex at INFO level.

## TrafficAuth SDK

The SDK is a separate local HTTP service, which holds the certificates and keys. The node only calls `GET /state`, `POST /sign` and `POST /validate`.

## Parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `sdk_url` | `http://127.0.0.1:8081` | Base URL of the SDK |
| `psid` | `32` | PSID that all messages are signed under. The SDK must hold a certificate which allows it |
| `request_timeout_ms` | `1000` | Longest time to wait for a reply from the SDK |
| `enable_bsm_id_workaround` | `true` | Sign CARMA specific messages under the BSM message ID, see below |

Parameters are read when the node is configured.

## CARMA specific messages

The SDK refuses to sign CARMA specific messages such as Traffic Control Requests (ID 244) and Traffic Control Messages (ID 245). With `enable_bsm_id_workaround`, messages with IDs 240 to 247 are handled as follows:

- **Outbound:** set the message ID to the BSM ID (20), sign, then put the real ID back into the signed message.
- **Inbound:** set the message ID to the BSM ID, validate, then put the real ID back into the validated message.

`signed_outbound_hex` therefore always carries the real message ID. The other side must do the same:

- A receiver must set the ID to 20 before it validates, otherwise the signature check fails.
- A sender must put the real ID back after it signs. If it leaves the BSM ID in place, the message is published to CARMA as a BSM.

With the parameter off, these messages are dropped when signing.

## Known limitations

- **Message ID is not protected:** for CARMA specific messages the signature covers the BSM ID, not the real one. Someone who can change the message in transit can change its ID to or from any of 20 and 240 to 247 without failing validation. The rest of the message is protected.
- **PSID:** all messages are signed under one PSID.
