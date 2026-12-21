# Eclipse Mosquitto MQTT Broker (Docker)

Local development broker for `network_v2x_mqtt` using **Eclipse Mosquitto (`eclipse-mosquitto:2`)** with password authentication.

> **Security note:** This configuration uses plaintext MQTT on port `1883` for local development/testing. Enable TLS (`cafile`/`certfile`/`keyfile` on port `8883`) before exposing a broker on untrusted networks.

## Directory Structure

```text
broker/
├── .gitignore
├── docker-compose.yml
├── README.md
└── mosquitto/
    └── config/
        ├── mosquitto.conf
        └── passwd          # generated locally (gitignored)
```

## Quick Start (With Authentication)

Run all commands from the `broker/` directory.

### 1. Create the Password File

Generate `mosquitto/config/passwd` and set its ownership (`1883:1883`) and permissions (`0600`) in one step so the broker starts cleanly on the first run:

```bash
docker run --rm -it \
  -v "$(pwd)/mosquitto/config:/mosquitto/config" \
  eclipse-mosquitto:2 sh -c \
  'mosquitto_passwd -c /mosquitto/config/passwd mqtt_user && chown 1883:1883 /mosquitto/config/passwd && chmod 600 /mosquitto/config/passwd'
```

* `-it` is required for interactive password entry.
* To add more users later without overwriting existing ones, omit `-c`.
* For scripted/non-interactive setup, replace `mosquitto_passwd -c ...` with `mosquitto_passwd -b -c /mosquitto/config/passwd mqtt_user "$MQTT_PASSWORD"` (avoid passing literal passwords on the command line so they are not saved in shell history).

### 2. Start the Broker

```bash
docker compose up -d
docker compose ps
```

Wait until the status shows `Up ... (healthy)`.

### 3. Verify Pub/Sub

In Terminal 1, subscribe to the CARMA outbound topic:

```bash
docker compose exec mosquitto mosquitto_sub \
  -h localhost -p 1883 -t "carma/v2x/outbound" -u mqtt_user -P "your_password" -v
```

In Terminal 2, publish a test message:

```bash
docker compose exec mosquitto mosquitto_pub \
  -h localhost -p 1883 -t "carma/v2x/outbound" -m "00142500deadbeef" -u mqtt_user -P "your_password"
```

---

## Connecting `network_v2x_mqtt`

Update your `config/params.yaml` to match the credentials you created:

```yaml
/**:
  ros__parameters:
    broker_address: "localhost"
    broker_port: 1883
    client_id: "carma_network_v2x_mqtt"
    username: "mqtt_user"
    password: "your_password"
    qos: 0
    keepalive_sec: 60
    reconnect_interval_sec: 5
    mqtt_publish_topic: "carma/v2x/outbound"
    mqtt_subscribe_topic: "carma/v2x/inbound"
```

**If running `network_v2x_mqtt` inside a dev container:**
* If the dev container uses `--network host`, keep `broker_address: "localhost"`.
* Otherwise, use `host.docker.internal` (if mapped) or your host's Docker bridge IP (e.g., `172.17.0.1`).

---

## Throwaway No-Auth Broker (Optional)

If you just want a quick ephemeral broker for local smoke tests without creating a password file:

```bash
docker run --rm -p 127.0.0.1:1883:1883 eclipse-mosquitto:2 mosquitto -c /mosquitto-no-auth.conf
```

---

## Management & Troubleshooting

* **View live logs:**
  ```bash
  docker compose logs -f mosquitto
  ```
* **Stop broker (keep persisted data):**
  ```bash
  docker compose down
  ```
* **Stop broker and wipe persisted data volume:**
  ```bash
  docker compose down -v
  ```
* **Container restarting on startup:** Check `docker compose logs --tail=50 mosquitto`. The most common cause is a missing or unreadable `mosquitto/config/passwd` file (or Docker creating an empty directory named `passwd` if `docker compose up` was run before Step 1). Fix with:
  ```bash
  docker compose down
  rm -rf mosquitto/config/passwd
  # Re-run Step 1 to generate the passwd file, then:
  docker compose up -d
  ```
