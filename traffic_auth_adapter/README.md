# traffic_auth_adapter

ROS 2 lifecycle node which sits between the CARMA message nodes and the radio driver. It signs every outbound message and validates every inbound message with the TrafficAuth SDK.

```
CARMA -- outbound_binary_msg --> sign (SDK) ------> outbound_signed_binary_msg --> radio driver
CARMA <-- inbound_binary_msg --- validate (SDK) <-- inbound_signed_binary_msg <--- radio driver
```

All topics use `carma_driver_msgs/msg/ByteArray`. Messages which cannot be signed or validated are dropped and logged. They are never forwarded unsigned or unvalidated.

## TrafficAuth SDK

The SDK is a separate local HTTP service, which holds the certificates and keys. The node only calls `GET /state`, `POST /sign` and `POST /validate`.

## Parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `sdk_url` | `http://127.0.0.1:8081` | Base URL of the SDK |
| `psid` | `32` | PSID that all messages are signed under. The SDK must hold a certificate which allows it |
| `request_timeout_ms` | `1000` | Longest time to wait for a reply from the SDK |
| `enable_bsm_id_workaround` | `false` | Test only, see below |

Parameters are read when the node is configured.

## Known limitations

- **TCR and TCM:** the SDK refuses to sign Traffic Control Requests (ID 244) and Traffic Control Messages (ID 245), so they are dropped by default. For testing, `enable_bsm_id_workaround` signs CARMA specific messages (IDs 240 to 245) under the BSM message ID, and restores the real ID after validation. The signature then covers a mislabeled message, and the real ID is taken from the unsigned `message_type`. Both sides need this setting. Do not use it outside of testing.
- **PSID:** all messages are signed under one PSID.
