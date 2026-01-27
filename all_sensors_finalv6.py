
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
import csv   # <--- ADDED for USB
import os    # <--- ADDED for USB
from gpiozero import LED, Button # <--- ADDED for Hardware

# ===== CONFIGURATION =====
# HARDWARE PINS
LED_PIN = 27           # Physical Pin 13
REED_PIN = 17          # Physical Pin 11

# USB CONFIGURATION
# Run 'ls /media/yc/' to find your specific USB name
USB_MOUNT_POINT = "/media/yc/SENSORDATA" 
USB_LOG_FILE = os.path.join(USB_MOUNT_POINT, "sensor_log.csv")

# AWS CONFIG
AWS_ENDPOINT = "audvx4u652rul-ats.iot.ap-southeast-1.amazonaws.com"
CLIENT_ID = "YC_BT_IOT"
TOPIC = "rp5/sensor"
PATH_TO_CERT = "/home/yc/Downloads/AWS Certs/[Device Certificate] 244ebdbda3d70f31e26bccede873933bd596d1c4dfbb9aef824e6209483ea36e-certificate.pem.crt"
PATH_TO_KEY = "/home/yc/Downloads/AWS Certs/[Private key file] 244ebdbda3d70f31e26bccede873933bd596d1c4dfbb9aef824e6209483ea36e-private.pem.key"
PATH_TO_ROOT = "/home/yc/Downloads/AWS Certs/[Amazon Root CA1 RSA 2048 bit key] AmazonRootCA1.pem"

# ===== HARDWARE INITIALIZATION =====
# LED & Button
status_led = LED(LED_PIN, initial_value=True)
reed_switch = Button(REED_PIN, pull_up=True, bounce_time=0.1)

# I2C Sensors
i2c = busio.I2C(board.SCL, board.SDA)
# REVERTED TO ORIGINAL: Uses default address 0x77
bme680 = adafruit_bme680.Adafruit_BME680_I2C(i2c) 
bme680.sea_level_pressure = 1013.25 
mpu = mpu6050(0x68)

# ===== GLOBAL VARIABLES (Door State) =====
door_state = {
    "status": "OPEN" if reed_switch.is_pressed else "CLOSED", 
    "open_count": 0,
    "close_count": 0,
    "last_event_ts": datetime.datetime.now().strftime("%H:%M:%S")
}

# ===== HELPER FUNCTIONS =====
def get_timestamps():
    utc_now = datetime.datetime.utcnow()
    sg_tz = pytz.timezone("Asia/Singapore")
    sg_now = datetime.datetime.now(sg_tz)
    utc_iso = utc_now.strftime("%Y-%m-%dT%H:%M:%SZ")
    local_time = sg_now.strftime("%H:%M:%S")
    local_date = sg_now.strftime("%d/%m/%Y")
    return utc_iso, local_time, local_date

def flash_led_aws():
    """Pattern: Slow blink for Data Send"""
    status_led.blink(on_time=0.3, off_time=0.3, n=2, background=True)

def flash_led_door():
    """Pattern: Very fast strobe for Magnet Detection"""
    status_led.blink(on_time=0.05, off_time=0.05, n=3, background=False)
    status_led.on()

def log_to_usb(data_dict):
    """Saves data to USB CSV"""
    try:
        if not os.path.exists(USB_MOUNT_POINT):
            print(f"[USB] Error: Mount point {USB_MOUNT_POINT} not found.")
            return

        file_exists = os.path.isfile(USB_LOG_FILE)
        
        with open(USB_LOG_FILE, 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=data_dict.keys())
            if not file_exists:
                writer.writeheader()
            writer.writerow(data_dict)
            print("[USB] Log saved.")
    except Exception as e:
        print(f"[USB ERROR] Write failed: {e}")

# ===== INTERRUPT HANDLERS (DOOR) =====
def on_magnet_close():
    print("\n>> [DOOR EVENT] CLOSED")
    door_state["status"] = "CLOSED"
    door_state["close_count"] += 1
    flash_led_door()

def on_magnet_open():
    print("\n>> [DOOR EVENT] OPENED")
    door_state["status"] = "OPEN"
    door_state["open_count"] += 1
    flash_led_door()

reed_switch.when_pressed = on_magnet_close
reed_switch.when_released = on_magnet_open

# ===== PMS7003 CLASS (Robust) =====
class PMS7003:
    HEADER_HIGH = 0x42
    HEADER_LOW = 0x4D
    FRAME_LENGTH = 32

    def __init__(self, port="/dev/ttyAMA0", baudrate=9600):
        self.ser = None
        try:
            self.ser = serial.Serial(port, baudrate, timeout=1)
            time.sleep(1)
            self.ser.reset_input_buffer()
            self.set_active_mode()
            self.wake_up()
        except Exception as e:
            print(f"[PMS7003] Init Failed: {e}")

    def set_active_mode(self):
        if self.ser: self.ser.write(bytearray([0x42, 0x4D, 0xE1, 0x00, 0x01, 0x01, 0x74]))

    def wake_up(self):
        if self.ser: self.ser.write(bytearray([0x42, 0x4D, 0xE4, 0x00, 0x01, 0x01, 0x77]))

    def read(self):
        if self.ser is None: return None
        if hasattr(self.ser, 'in_waiting'): waiting = self.ser.in_waiting
        else: waiting = self.ser.inWaiting()

        if waiting >= (self.FRAME_LENGTH + 2):
            try:
                raw_data = self.ser.read(waiting)
                idx = raw_data.find(b'\x42\x4d')
                if idx != -1 and len(raw_data) >= idx + self.FRAME_LENGTH:
                    frame = raw_data[idx:idx + self.FRAME_LENGTH]
                    data = list(frame)
                    return {
                        "PM1.0": (data[4] << 8) | data[5],
                        "PM2.5": (data[6] << 8) | data[7],
                        "PM10": (data[8] << 8) | data[9]
                    }
            except Exception: pass
        return None

pms = PMS7003()

# ===== FILTERS =====
def low_pass_filter_accel(accel_data, previous_accel):
    alpha = 0.1 
    return {
        "x": alpha * accel_data["x"] + (1 - alpha) * previous_accel["x"],
        "y": alpha * accel_data["y"] + (1 - alpha) * previous_accel["y"],
        "z": alpha * accel_data["z"] + (1 - alpha) * previous_accel["z"],
    }

def filter_sensor_data(accel_data, gyro_data, previous_accel, previous_gyro):
    filtered_accel = low_pass_filter_accel(accel_data, previous_accel)
    filtered_gyro = gyro_data
    return filtered_accel, filtered_gyro

# ===== AWS PAYLOAD BUILDER =====
def create_payload(temp, hum, pres, gas_val, accel, gyro, pm1, pm25, pm10):
    utc_iso, local_time, local_date = get_timestamps()
    
    # Intrusion Logic
    current_hour = int(local_time.split(":")[0])
    intrusion = True if (door_state["status"] == "OPEN" and 0 <= current_hour < 6) else False

    # EXACT ORIGINAL STRUCTURE + New Fields Appended
    payload = {
        "UTC Timestamp": utc_iso,
        "Local Date (SG)": local_date,
        "Local Time (SG)": local_time,
        "Temperature": round(float(temp), 2),  # Capital T preserved
        "humidity": round(float(hum), 2),      # Lowercase h preserved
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
        "pm10": int(pm10),
        # === NEW FIELDS (Safe to add) ===
        "Door_Status": door_state["status"],
        "Door_Opens": door_state["open_count"],
        "Door_Closes": door_state["close_count"],
        "Intrusion_Alert": intrusion
    }
    return json.dumps(payload)

# ===== MQTT Setup =====
def on_connect(client, userdata, flags, rc):
    print("[MQTT] Connected" if rc == 0 else f"[MQTT] Failed rc={rc}")
    client.connected_flag = (rc == 0)

mqtt_client = mqtt.Client(client_id=CLIENT_ID)
mqtt_client.connected_flag = False
mqtt_client.on_connect = on_connect
mqtt_client.tls_set(ca_certs=PATH_TO_ROOT, certfile=PATH_TO_CERT, keyfile=PATH_TO_KEY, tls_version=ssl.PROTOCOL_TLSv1_2)
mqtt_client.connect(AWS_ENDPOINT, 8883, 60)
mqtt_client.loop_start()

# ===== MAIN LOOP =====
try:
    previous_accel = {"x": 0.0, "y": 0.0, "z": 0.0}
    previous_gyro = {"x": 0.0, "y": 0.0, "z": 0.0}
    print("===== SENSOR SYSTEM LIVE =====")

    while True:
        # === Read Sensors ===
        temperature = bme680.temperature
        humidity = bme680.humidity
        pressure = bme680.pressure
        gas = bme680.gas
        
        # Raw data
        accel_data = mpu.get_accel_data()
        gyro_data = mpu.get_gyro_data()
        
        # === CALIBRATION FIX (Applied Here) ===
        # 1. Fix Gyro Drift (Subtracting the offsets you found)
        gyro_data['x'] -= 15.11
        gyro_data['y'] -= 0.80
        gyro_data['z'] -= -2.68  # Subtracting a negative = Adding

        # 2. Fix Accel Tilt (Force Y and Z to 0, keep X as Gravity)
        # We DO NOT correct X because 9.95 is real gravity.
        accel_data['y'] -= -0.88
        accel_data['z'] -= 1.35
        # ======================================
        
        # Use default values if PMS read fails (Prevents crash)
        pm_data = pms.read() or {"PM1.0": 0, "PM2.5": 0, "PM10": 0}

        # === Filter ===
        accel_filtered, gyro_filtered = filter_sensor_data(
            accel_data, gyro_data, previous_accel, previous_gyro)

        previous_accel = accel_filtered
        previous_gyro = gyro_filtered

        # === Timestamps ===
        utc_iso, local_time, local_date = get_timestamps()

        # === CLI Output (Original Format) ===
        print("===== SENSOR READINGS =====")
        print(f"UTC Timestamp: {utc_iso}")
        print(f"Local Date (SG): {local_date}")
        print(f"Local Time (SG): {local_time}\n")

        print(f"BME680 -> Temperature: {temperature:.2f} °C")
        print(f"BME680 -> Humidity: {humidity:.2f} %")
        print(f"BME680 -> Pressure: {pressure:.2f} hPa")
        print(f"BME680 -> Gas Resistance: {gas:.2f} ohms\n")

        print("MPU6050 -> Acceleration (m/s²):")
        print(f"    X: {accel_filtered['x']:.3f} Y: {accel_filtered['y']:.3f} Z: {accel_filtered['z']:.3f}")

        print("MPU6050 -> Gyroscope (°/s):")
        print(f"    X: {gyro_filtered['x']:.3f} Y: {gyro_filtered['y']:.3f} Z: {gyro_filtered['z']:.3f}")

        print("PMS7003 -> Air Quality:")
        print(f"    PM1.0: {pm_data['PM1.0']} | PM2.5: {pm_data['PM2.5']} | PM10: {pm_data['PM10']}")
        
        print("SECURITY -> Door Status:")
        print(f"    Status: {door_state['status']} | Opens: {door_state['open_count']}\n")

        # === Publish to AWS ===
        if mqtt_client.connected_flag:
            payload = create_payload(
                temperature, humidity, pressure, gas,
                accel_filtered, gyro_filtered,
                pm_data["PM1.0"], pm_data["PM2.5"], pm_data["PM10"]
            )

            result = mqtt_client.publish(TOPIC, payload, qos=1)
            if result.rc == mqtt.MQTT_ERR_SUCCESS:
                print(f"[AWS IoT] Published to topic {TOPIC}")
                flash_led_aws() # Blink LED on success
            else:
                print(f"[AWS IoT] Failed to publish message")
        else:
            print("[AWS IoT] Client not connected.")

        # === USB Logging (ULTIMATE GROUND TRUTH) ===
        current_hour = int(local_time.split(":")[0])
        intrusion = True if (door_state["status"] == "OPEN" and 0 <= current_hour < 6) else False
        # ~ intrusion = True if (door_state["status"] == "OPEN") else False 	# Just to try for Intruder and Red Alarm
        # Disregard the Intruder test as it is creating a conflict with the frontend. Will be doing this feature on my frontend webapp for calculations, instead of via python code due inflexibility.
        
        usb_data = {
            "Date": local_date,
            "Time": local_time,
            "Temp": round(temperature, 2),
            "Humidity": round(humidity, 2),
            "Pressure": round(pressure, 2),
            "Gas_Res": round(gas, 2),             
            "PM1.0": pm_data["PM1.0"],            
            "PM2.5": pm_data["PM2.5"],
            "PM10": pm_data["PM10"],             
            "Accel_X": round(accel_filtered["x"], 3),
            "Accel_Y": round(accel_filtered["y"], 3),
            "Accel_Z": round(accel_filtered["z"], 3),
            "Gyro_X": round(gyro_filtered["x"], 3),  
            "Gyro_Y": round(gyro_filtered["y"], 3),  
            "Gyro_Z": round(gyro_filtered["z"], 3),  
            "Door_Status": door_state["status"],
            "Door_Opens": door_state["open_count"],   
            "Door_Closes": door_state["close_count"], 
            "Intrusion": intrusion
        }
        log_to_usb(usb_data)

        print("----------------------------\n")
        time.sleep(10)

except KeyboardInterrupt:
    print("Stopping...")
    if pms.ser and pms.ser.is_open:
        pms.ser.close()
    status_led.off()
    mqtt_client.loop_stop()
    mqtt_client.disconnect()
    print("Disconnected.")
