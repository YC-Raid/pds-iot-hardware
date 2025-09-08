# ===== Imports =====
import time
import board
import busio
import serial
import adafruit_bme680
from mpu6050 import mpu6050
import ssl
import json
import paho.mqtt.client as mqtt
import datetime
import pytz

# ===== Timestamp Helper =====
def get_timestamps():
    utc_now = datetime.datetime.utcnow()
    sg_tz = pytz.timezone("Asia/Singapore")
    sg_now = datetime.datetime.now(sg_tz)
    return (
        utc_now.strftime("%Y-%m-%dT%H:%M:%SZ"),
        sg_now.strftime("%H:%M:%S"),
        sg_now.strftime("%d/%m/%Y"),
    )

# ===== AWS IoT Core Configuration =====
AWS_ENDPOINT = "audvx4u652rul-ats.iot.ap-southeast-1.amazonaws.com"
CLIENT_ID = "YC_BT_IOT"
TOPIC = "rp5/sensor"

# Paths to AWS credentials
PATH_TO_CERT = "/home/yc/Downloads/AWS Certs/[Device Certificate] 244ebdbda3d70f31e26bccede873933bd596d1c4dfbb9aef824e6209483ea36e-certificate.pem.crt"
PATH_TO_KEY = "/home/yc/Downloads/AWS Certs/[Private key file] 244ebdbda3d70f31e26bccede873933bd596d1c4dfbb9aef824e6209483ea36e-private.pem.key"
PATH_TO_ROOT = "/home/yc/Downloads/AWS Certs/[Amazon Root CA1 RSA 2048 bit key] AmazonRootCA1.pem"

# ===== MQTT Callbacks =====
def on_connect(client, userdata, flags, rc):
    print(f"[MQTT] Connected to AWS IoT with result code {rc}")

def on_disconnect(client, userdata, rc):
    print(f"[MQTT] Disconnected from AWS IoT with result code {rc}")

# ===== MQTT Client Setup =====
mqtt_client = mqtt.Client(client_id=CLIENT_ID)
mqtt_client.tls_set(ca_certs=PATH_TO_ROOT,
                    certfile=PATH_TO_CERT,
                    keyfile=PATH_TO_KEY,
                    tls_version=ssl.PROTOCOL_TLSv1_2)

mqtt_client.on_connect = on_connect
mqtt_client.on_disconnect = on_disconnect
mqtt_client.reconnect_delay_set(min_delay=1, max_delay=120)
mqtt_client.will_set("rp5/sensor/status", payload="offline", qos=1, retain=True)

mqtt_client.connect(AWS_ENDPOINT, 8883, 60)
mqtt_client.loop_start()  # ✅ Keeps connection alive!

# ===== PMS7003 Sensor Class =====
class PMS7003:
    HEADER_HIGH = 0x42
    HEADER_LOW = 0x4D
    FRAME_LENGTH = 32

    def __init__(self, port="/dev/ttyAMA0", baudrate=9600):
        self.ser = serial.Serial(port, baudrate, timeout=1)
        time.sleep(1)
        self.ser.reset_input_buffer()
        self.set_active_mode()
        self.wake_up()

    def set_active_mode(self):
        self.ser.write(bytearray([0x42, 0x4D, 0xE1, 0x00, 0x01, 0x01, 0x74]))

    def wake_up(self):
        self.ser.write(bytearray([0x42, 0x4D, 0xE4, 0x00, 0x01, 0x01, 0x77]))

    def read(self):
        if self.ser.in_waiting >= (self.FRAME_LENGTH + 2):
            raw_data = self.ser.read(self.ser.in_waiting)
            if len(raw_data) >= 2 and raw_data[0] == self.HEADER_HIGH and raw_data[1] == self.HEADER_LOW:
                frame = raw_data[2:2 + self.FRAME_LENGTH]
                if len(frame) == self.FRAME_LENGTH:
                    data = list(frame)
                    pm1_cf = (data[4] << 8) | data[5]
                    pm2_5_cf = (data[6] << 8) | data[7]
                    pm10_cf = (data[8] << 8) | data[9]
                    return {
                        "PM1.0": pm1_cf,
                        "PM2.5": pm2_5_cf,
                        "PM10": pm10_cf
                    }
        return None

# ===== Low-pass Filter =====
def low_pass_filter_accel(accel_data, previous_accel):
    alpha = 0.1
    return {
        "x": alpha * accel_data["x"] + (1 - alpha) * previous_accel["x"],
        "y": alpha * accel_data["y"] + (1 - alpha) * previous_accel["y"],
        "z": alpha * accel_data["z"] + (1 - alpha) * previous_accel["z"],
    }

def filter_sensor_data(accel_data, gyro_data, previous_accel, previous_gyro):
    return low_pass_filter_accel(accel_data, previous_accel), gyro_data

# ===== AWS IoT Payload Builder =====
def create_payload(temp, hum, pres, gas_val, accel, gyro, pm1, pm25, pm10):
    utc_iso, local_time, local_date = get_timestamps()
    payload = {
        "UTC Timestamp": utc_iso,
        "Local Date (SG)": local_date,
        "Local Time (SG)": local_time,
        "Temperature": round(float(temp), 2),
        "humidity": round(float(hum), 2),
        "pressure": round(float(pres), 2),
        "gas": round(float(gas_val), 2),
        "acceleration": {
            "x": round(accel["x"], 3),
            "y": round(accel["y"], 3),
            "z": round(accel["z"], 3)
        },
        "gyroscope": {
            "x": round(gyro["x"], 3),
            "y": round(gyro["y"], 3),
            "z": round(gyro["z"], 3)
        },
        "pm1.0": int(pm1),
        "pm2.5": int(pm25),
        "pm10": int(pm10)
    }
    return json.dumps(payload)

# ===== Sensor Initialization =====
i2c = busio.I2C(board.SCL, board.SDA)
bme680 = adafruit_bme680.Adafruit_BME680_I2C(i2c)
bme680.sea_level_pressure = 1013.25

mpu = mpu6050(0x68)
pms = PMS7003(port="/dev/ttyAMA0", baudrate=9600)

# ===== Main Loop =====
try:
    previous_accel = {"x": 0.0, "y": 0.0, "z": 0.0}
    previous_gyro = {"x": 0.0, "y": 0.0, "z": 0.0}

    while True:
        temperature = bme680.temperature
        humidity = bme680.humidity
        pressure = bme680.pressure
        gas = bme680.gas

        accel_data = mpu.get_accel_data()
        gyro_data = mpu.get_gyro_data()
        pm_data = pms.read()

        accel_filtered, gyro_filtered = filter_sensor_data(
            accel_data, gyro_data, previous_accel, previous_gyro)

        previous_accel = accel_filtered
        previous_gyro = gyro_filtered

        if pm_data:
            payload = create_payload(
                temperature, humidity, pressure, gas,
                accel_filtered, gyro_filtered,
                pm_data["PM1.0"], pm_data["PM2.5"], pm_data["PM10"]
            )
            mqtt_client.publish(TOPIC, payload, qos=1)
            print(f"[AWS IoT] Published to topic `{TOPIC}`\n")
        else:
            print("PMS7003 -> Data not available yet\n")

        time.sleep(10)

except KeyboardInterrupt:
    print("Stopping sensor readings...")
    if pms.ser.is_open:
        pms.ser.close()
    mqtt_client.disconnect()
    mqtt_client.loop_stop()  # Stop the loop on exit
