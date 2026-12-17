# Eclipse Mosquitto MQTT Broker in Docker

Setup, configuration, and troubleshooting guide for running **Eclipse Mosquitto (`eclipse-mosquitto:2`)** with Docker Compose, including password authentication and volume permission fixes.

## Directory Structure

```text
.
├── docker-compose.yml
└── mosquitto/
    ├── config/
    │   ├── mosquitto.conf
    │   └── passwd
    ├── data/
    └── log/
```

## 1. Create Directories and Configuration

Create the local mount directories:

```bash
mkdir -p mosquitto/config mosquitto/data mosquitto/log
```

Create `mosquitto/config/mosquitto.conf`:

```conf
listener 1883
protocol mqtt

# Optional: enable MQTT over WebSockets on port 9001
listener 9001
protocol websockets

# Persist messages and subscriptions to /mosquitto/data
persistence true
persistence_location /mosquitto/data/

# Log to stdout and /mosquitto/log/mosquitto.log
log_dest stdout
log_dest file /mosquitto/log/mosquitto.log

# Require username/password authentication
allow_anonymous false
password_file /mosquitto/config/passwd
```

## 2. Create the Password File

Use `-it` so `mosquitto_passwd` can read your password interactively from the terminal (omitting `-it` or entering a blank password causes `Error: Empty password.`):

```bash
docker run --rm -it -v "$(pwd)/mosquitto/config:/mosquitto/config" eclipse-mosquitto:2 \
  mosquitto_passwd -c /mosquitto/config/passwd mqtt_user
```

To set a password non-interactively in a script or shell, use `-b`:

```bash
docker run --rm -v "$(pwd)/mosquitto/config:/mosquitto/config" eclipse-mosquitto:2 \
  mosquitto_passwd -b -c /mosquitto/config/passwd mqtt_user "your_password_here"
```

To add additional users later without overwriting existing entries, omit `-c`.

## 3. Configure and Start Docker Compose

Create `docker-compose.yml`:

```yaml
services:
  mosquitto:
    image: eclipse-mosquitto:2
    container_name: mosquitto
    ports:
      - "1883:1883"
      - "9001:9001"
    volumes:
      - ./mosquitto/config:/mosquitto/config
      - ./mosquitto/data:/mosquitto/data
      - ./mosquitto/log:/mosquitto/log
    restart: unless-stopped
```

Start the broker:

```bash
docker compose up -d
```

## 4. Troubleshooting & Verification

### Container in a `Restarting` Loop

If `docker compose exec` fails because the container is restarting, inspect the logs:

```bash
docker compose logs --tail=50 mosquitto
```

Common startup errors seen when `passwd` is missing or permissions do not match the container's `mosquitto` user (UID/GID `1883`):

* `Error: Unable to open log file /mosquitto/log/mosquitto.log for writing.`
* `password-file: Error: Unable to open pwfile "/mosquitto/config/passwd".`

### Fix Ownership and Permissions

Ensure `mosquitto/config/passwd` exists and is non-empty, then assign ownership to UID/GID `1883`:

```bash
sudo chown -R 1883:1883 mosquitto/
sudo chmod 640 mosquitto/config/passwd
docker compose up -d --force-recreate mosquitto
docker compose ps
```

### Test Pub/Sub

Subscribe to a test topic:

```bash
docker compose exec mosquitto mosquitto_sub -h localhost -p 1883 -t "test/topic" -u mqtt_user -P "your_password"
```

In another terminal, publish a test message:

```bash
docker compose exec mosquitto mosquitto_pub -h localhost -p 1883 -t "test/topic" -m "hello mqtt" -u mqtt_user -P "your_password"
```