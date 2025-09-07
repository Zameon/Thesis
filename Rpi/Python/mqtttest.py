import paho.mqtt.client as mqtt
import time

# MQTT Broker info
broker = 'localhost'  # Public broker for testing
port = 1883
topic = 'test/topic'

# Create MQTT client
client = mqtt.Client()

# Connect to the broker
client.connect(broker, port, keepalive=60)

# Publish a message every second
try:
    count = 0
    while True:
        message = f"Hello MQTT {count}"
        client.publish(topic, message)
        print(f"Sent: {message}")
        count += 1
        time.sleep(1)

except KeyboardInterrupt:
    print("Stopped by user")

# Disconnect
client.disconnect()
