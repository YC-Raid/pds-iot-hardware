# ===== Imports =====
import time
import board
import busio
import serial
import adafruit_bme680
from mpu6050 import mpu6050
import requests
import math
import ssl
import json
import paho.mqtt.client as mqtt
import datetime
import pytz

# ===== Timestamp Helper =====
def get_timestamps():
    """
    Get UTC and Singapore local timestamps.
    Returns:
        utc_iso: UTC time in ISO 8601 format.
        local_time: Local time string in HH:MM:SS.
        local_date: Local date string in DD/MM/YYYY.
    """
    utc_now = datetime.datetime.utcnow()
    sg_tz = pytz.timezone("Asia/Singapore")
    sg_now = datetime.datetime.now(sg_tz)

    utc_iso = utc_now.strftime("%Y-%m-%dT%H:%M:%SZ")
    local_time = sg_now.strftime("%H:%M:%S")
    local_date = sg_now.strftime("%d/%m/%Y")

    return utc_iso, local_time, local_date

# ===== AWS IoT Core Configuration =====
AWS_ENDPOINT = "audvx4u652rul-ats.iot.ap-southeast-1.amazonaws.com"
CLIENT_ID = "YC_BT_IOT"
TOPIC = "rp5/sensor"

# Paths to AWS credentials
PATH_TO_CERT = "/home/yc/Downloads/AWS Certs/[Device Certificate] 244ebdbda3d70f31e26bccede873933bd596d1c4dfbb9aef824e6209483ea36e-certificate.pem.crt"
PATH_TO_KEY = "/home/yc/Downloads/AWS Certs/[Private key file] 244ebdbda3d70f31e26bccede873933bd596d1c4dfbb9aef824e6209483ea36e-private.pem.key"
PATH_TO_ROOT = "/home/yc/Downloads/AWS Certs/[Amazon Root CA1 RSA 2048 bit key] AmazonRootCA1.pem"

# ===== MQTT Client Callbacks =====
def on_connect(client, userdata, flags, rc):
    if rc == 0:
        print("[MQTT] Connected to AWS IoT")
        client.connected_flag = True
    else:
        print(f"[MQTT] Bad connection. Returned code={rc}")
        client.connected_flag = False

def on_disconnect(client, userdata, rc):
    print(f"[MQTT] Disconnected with result code {rc}")
    client.connected_flag = False

# ===== MQTT Client Setup =====
mqtt_client = mqtt.Client(client_id=CLIENT_ID)
mqtt_client.connected_flag = False
mqtt_client.on_connect = on_connect
mqtt_client.on_disconnect = on_disconnect
mqtt_client.tls_set(ca_certs=PATH_TO_ROOT,
                    certfile=PATH_TO_CERT,
                    keyfile=PATH_TO_KEY,
                    tls_version=ssl.PROTOCOL_TLSv1_2)

mqtt_client.connect(AWS_ENDPOINT, 8883, 60)
mqtt_client.loop_start()

# ===== PMS7003 Sensor Class =====
class PMS7003:
    """
    Interface class for PMS7003 particulate matter sensor.
    """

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
        """Switch PMS7003 to active mode (continuous reading)."""
        command = bytearray([0x42, 0x4D, 0xE1, 0x00, 0x01, 0x01, 0x74])
        self.ser.write(command)

    def wake_up(self):
        """Wake PMS7003 from sleep mode."""
        command = bytearray([0x42, 0x4D, 0xE4, 0x00, 0x01, 0x01, 0x77])
        self.ser.write(command)

    def read(self):
        """Read PM1.0, PM2.5, PM10 values from sensor."""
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
    """
    Apply low-pass filter to accelerometer data to reduce noise.
    """
    alpha = 0.1  # Smoothing factor
    return {
        "x": alpha * accel_data["x"] + (1 - alpha) * previous_accel["x"],
        "y": alpha * accel_data["y"] + (1 - alpha) * previous_accel["y"],
        "z": alpha * accel_data["z"] + (1 - alpha) * previous_accel["z"],
    }

# ===== Sensor Data Filtering =====
def filter_sensor_data(accel_data, gyro_data, previous_accel, previous_gyro):
    """
    Filter accelerometer data using a low-pass filter.
    Gyroscope data is passed through unchanged.
    """
    filtered_accel = low_pass_filter_accel(accel_data, previous_accel)
    filtered_gyro = gyro_data
    return filtered_accel, filtered_gyro

# ===== AWS IoT Payload Builder =====
def create_payload(temp, hum, pres, gas_val, accel, gyro, pm1, pm25, pm10):
    """
    Create JSON-formatted payload for AWS IoT.
    """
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
bme680.sea_level_pressure = 1013.25  # Default pressure at sea level

mpu = mpu6050(0x68)  # MPU6050 at I2C address 0x68
pms = PMS7003(port="/dev/ttyAMA0", baudrate=9600)

# ===== Main Loop =====
try:
    # Initialize previous readings
    previous_accel = {"x": 0.0, "y": 0.0, "z": 0.0}
    previous_gyro = {"x": 0.0, "y": 0.0, "z": 0.0}

    while True:
        # === Read Sensors ===
        temperature = bme680.temperature
        humidity = bme680.humidity
        pressure = bme680.pressure
        gas = bme680.gas

        accel_data = mpu.get_accel_data()
        gyro_data = mpu.get_gyro_data()
        pm_data = pms.read()

        # === Filter Sensor Data ===
        accel_filtered, gyro_filtered = filter_sensor_data(
            accel_data, gyro_data, previous_accel, previous_gyro)

        previous_accel = accel_filtered
        previous_gyro = gyro_filtered

        # === Get Timestamps ===
        utc_iso, local_time, local_date = get_timestamps()

        # === Print Sensor Data to CLI ===
        print("===== SENSOR READINGS =====")
        print(f"UTC Timestamp: {utc_iso}")
        print(f"Local Date (SG): {local_date}")
        print(f"Local Time (SG): {local_time}\n")

        print(f"BME680 -> Temperature: {temperature:.2f} °C")
        print(f"BME680 -> Humidity: {humidity:.2f} %")
        print(f"BME680 -> Pressure: {pressure:.2f} hPa")
        print(f"BME680 -> Gas Resistance: {gas:.2f} ohms\n")

        print("MPU6050 -> Acceleration (m/s²):")
        print(f"    X: {accel_filtered['x']:.3f}")
        print(f"    Y: {accel_filtered['y']:.3f}")
        print(f"    Z: {accel_filtered['z']:.3f}\n")

        print("MPU6050 -> Gyroscope (°/s):")
        print(f"    X: {gyro_filtered['x']:.3f}")
        print(f"    Y: {gyro_filtered['y']:.3f}")
        print(f"    Z: {gyro_filtered['z']:.3f}\n")

        # === Print PMS7003 Data ===
        if pm_data:
            print(f"PMS7003 -> PM1.0: {pm_data['PM1.0']} µg/m³")
            print(f"PMS7003 -> PM2.5: {pm_data['PM2.5']} µg/m³")
            print(f"PMS7003 -> PM10: {pm_data['PM10']} µg/m³")
            print()

            # === Publish Data to AWS IoT ===
            if mqtt_client.connected_flag:
                payload = create_payload(
                    temperature, humidity, pressure, gas,
                    accel_filtered, gyro_filtered,
                    pm_data["PM1.0"], pm_data["PM2.5"], pm_data["PM10"]
                )

                result = mqtt_client.publish(TOPIC, payload, qos=1)
                status = result.rc
                if status == mqtt.MQTT_ERR_SUCCESS:
                    print(f"[AWS IoT] Published to topic `{TOPIC}`")
                else:
                    print(f"[AWS IoT] Failed to publish message, status={status}")
            else:
                print("[AWS IoT] Client not connected. Skipping publish.")
        else:
            print("PMS7003 -> Data not available yet\n")

        print("----------------------------\n")
        time.sleep(10)

except KeyboardInterrupt:
    print("Stopping sensor readings...")
    if pms.ser.is_open:
        pms.ser.close()
    mqtt_client.loop_stop()
    mqtt_client.disconnect()
    print("Disconnected from MQTT and cleaned up.")
