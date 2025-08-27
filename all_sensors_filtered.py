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

# ===== Thingspeak Config =====
THINGSPEAK_WRITE_KEY = "E7AFOZNEU1YIOR1R"
THINGSPEAK_URL = "https://api.thingspeak.com/update"

# ===== AWS IoT Core Config =====
AWS_ENDPOINT = "audvx4u652rul-ats.iot.ap-southeast-1.amazonaws.com"
CLIENT_ID = "YC_BT_IOT"
TOPIC = "rp5/sensor"
PATH_TO_CERT = "/home/yc/Downloads/AWS Certs/[Device Certificate] 244ebdbda3d70f31e26bccede873933bd596d1c4dfbb9aef824e6209483ea36e-certificate.pem.crt"
PATH_TO_KEY = "/home/yc/Downloads/AWS Certs/[Private key file] 244ebdbda3d70f31e26bccede873933bd596d1c4dfbb9aef824e6209483ea36e-private.pem.key"
PATH_TO_ROOT = "/home/yc/Downloads/AWS Certs/[Amazon Root CA1 RSA 2048 bit key] AmazonRootCA1.pem"

# ===== MQTT Client Setup =====
mqtt_client = mqtt.Client(client_id=CLIENT_ID)
mqtt_client.tls_set(ca_certs=PATH_TO_ROOT,
                    certfile=PATH_TO_CERT,
                    keyfile=PATH_TO_KEY,
                    tls_version=ssl.PROTOCOL_TLSv1_2)
mqtt_client.connect(AWS_ENDPOINT, 8883, 60)

# ===== PMS7003 Sensor =====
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
        command = bytearray([0x42, 0x4D, 0xE1, 0x00, 0x01, 0x01, 0x74])
        self.ser.write(command)

    def wake_up(self):
        command = bytearray([0x42, 0x4D, 0xE4, 0x00, 0x01, 0x01, 0x77])
        self.ser.write(command)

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

# ===== Helper Functions =====
def accel_mag(a):
    # Calculate magnitude of acceleration, rounded to 3 decimal places
    return round(math.sqrt(a["x"]**2 + a["y"]**2 + a["z"]**2), 3)

def gyro_mag(g):
    # Calculate magnitude of gyroscope, rounded to 3 decimal places
    return round(math.sqrt(g["x"]**2 + g["y"]**2 + g["z"]**2), 3)

# Constants for filtering thresholds
GRAVITY = 9.81  # Gravity constant in m/s²
ACCEL_THRESHOLD = 0.01  # Acceleration threshold for stationary state (m/s²)
GYRO_THRESHOLD = 0.01  # Gyroscope threshold for stationary state (deg/s)

# Low-pass filter for accelerometer (to reduce noise)
def low_pass_filter_accel(accel_data, previous_accel):
    alpha = 0.1  # Smoothing factor (adjust for stronger/weak smoothing)
    return {
        "x": alpha * accel_data["x"] + (1 - alpha) * previous_accel["x"],
        "y": alpha * accel_data["y"] + (1 - alpha) * previous_accel["y"],
        "z": alpha * accel_data["z"] + (1 - alpha) * previous_accel["z"],
    }

# Apply filter and stationary check for accelerometer and gyroscope
def filter_sensor_data(accel_data, gyro_data, previous_accel, previous_gyro):
    # Apply low-pass filter for accelerometer
    filtered_accel = low_pass_filter_accel(accel_data, previous_accel)
    
    # Calculate magnitude of the filtered acceleration
    accel_magnitude = accel_mag(filtered_accel)

    # If the acceleration is close to gravity (stationary), treat it as stationary
    if abs(accel_magnitude - GRAVITY) < ACCEL_THRESHOLD:
        accel_magnitude = 0.0  # Set to zero if stationary

    # Apply a bias correction or reset to zero for the gyroscope if stationary
    gyro_magnitude = gyro_mag(gyro_data)

    if gyro_magnitude < GYRO_THRESHOLD:
        gyro_magnitude = 0.0  # Set to zero if stationary
    
    # Update previous sensor readings for the next cycle
    return accel_magnitude, gyro_magnitude, filtered_accel, gyro_data  # Return new filtered values and last readings

# ===== AWS Payload JSON for IoT Core =====
def create_payload(temp, hum, pres, gas_val, accel, gyro, pm1, pm25, pm10):
    # Ensure all fields are rounded to match the CLI output precision
    payload = {
        "temperature": round(float(temp), 2),  # Temperature with 2 decimal places
        "humidity": round(float(hum), 2),      # Humidity with 2 decimal places
        "pressure": round(float(pres), 2),     # Pressure with 2 decimal places
        "gas": round(float(gas_val), 2),       # Gas resistance with 2 decimal places
        "acceleration": accel,      # Acceleration magnitude with 3 decimal places
        "gyroscope": gyro,           # Gyroscope magnitude with 3 decimal places
        "pm1.0": int(pm1),                     # PM1.0 as integer
        "pm2.5": int(pm25),                    # PM2.5 as integer
        "pm10": int(pm10)                      # PM10 as integer
    }
    return json.dumps(payload)  # Convert the dictionary to a JSON string
    
# ===== ThingSpeak =====

def publish_to_thingspeak(temp, hum, pres, gas_val, accel, gyro, pm25, pm10):
    data = {
        "api_key": THINGSPEAK_WRITE_KEY,
        "field1": float(temp),
        "field2": float(hum),
        "field3": float(pres),
        "field4": float(gas_val),
        "field5": round(accel, 3),
        "field6": round(gyro, 3),
        "field7": int(pm25),
        "field8": int(pm10),
    }
    try:
        r = requests.post(THINGSPEAK_URL, data=data, timeout=5)
        if r.status_code == 200 and r.text != "0":
            print(f"[ThingSpeak] Data sent successfully. Entry ID: {r.text}\n")
        elif r.text == "0":
            print("[ThingSpeak] Rate limit hit or duplicate data, skipping.\n")
        else:
            print(f"[ThingSpeak] Error: {r.status_code} {r.text}\n")
    except Exception as e:
        print(f"[ThingSpeak] Failed to send data: {e}\n")

# ===== Initialize Sensors =====
i2c = busio.I2C(board.SCL, board.SDA)
bme680 = adafruit_bme680.Adafruit_BME680_I2C(i2c)
bme680.sea_level_pressure = 1013.25

mpu = mpu6050(0x68)
pms = PMS7003(port="/dev/ttyAMA0", baudrate=9600)

# ===== Main Loop =====
try:
    # Initialize previous sensor data for filtering
    previous_accel = {"x": 0.0, "y": 0.0, "z": 0.0}
    previous_gyro = {"x": 0.0, "y": 0.0, "z": 0.0}

    while True:
        # Read sensors
        temperature = bme680.temperature
        humidity = bme680.humidity
        pressure = bme680.pressure
        gas = bme680.gas

        accel_data = mpu.get_accel_data()
        gyro_data = mpu.get_gyro_data()
        pm_data = pms.read()

        # Filter the sensor data and get the new filtered accelerometer/gyroscope magnitudes
        accel_filtered, gyro_filtered, previous_accel, previous_gyro = filter_sensor_data(
            accel_data, gyro_data, previous_accel, previous_gyro)

        # Print filtered data
        print("===== SENSOR READINGS =====")
        print(f"BME680 -> Temperature: {temperature:.2f} °C")
        print(f"BME680 -> Humidity: {humidity:.2f} %")
        print(f"BME680 -> Pressure: {pressure:.2f} hPa")
        print(f"BME680 -> Gas Resistance: {gas} ohms\n")

        print(f"MPU6050 -> Acceleration: {accel_filtered:.3f} m/s²")
        print(f"MPU6050 -> Gyroscope: {gyro_filtered:.3f} °/s\n")
        
        if pm_data:
            print(f"PMS7003 -> PM1.0: {pm_data['PM1.0']} µg/m³")
            print(f"PMS7003 -> PM2.5: {pm_data['PM2.5']} µg/m³")
            print(f"PMS7003 -> PM10: {pm_data['PM10']} µg/m³")
            print("============================\n")

            # Create payload for AWS IoT Core
            payload = create_payload(
                temperature, humidity, pressure, gas,
                accel_filtered, gyro_filtered, pm_data["PM1.0"],
                pm_data["PM2.5"], pm_data["PM10"]
            )
            
            # Publish to AWS IoT Core
            mqtt_client.publish(TOPIC, payload, qos=1)
            print(f"[AWS IoT] Published to topic `{TOPIC}`")

            # Publish to ThingSpeak
            publish_to_thingspeak(
                temperature, humidity, pressure, gas, accel_filtered, gyro_filtered, pm_data["PM2.5"], pm_data["PM10"])

        else:
            print("PMS7003 -> Data not available yet\n")
            print("ThingSpeak and AWS IoT Core is not able to be published\n")

        time.sleep(15)  # ThingSpeak free tier limit

except KeyboardInterrupt:
    print("Stopping sensor readings...")
    if pms.ser.is_open:
        pms.ser.close()
    mqtt_client.disconnect()
