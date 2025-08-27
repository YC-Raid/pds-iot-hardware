import time
import board
import busio
import serial
import adafruit_bme680
from mpu6050 import mpu6050
    #FOR Thingspeak
import requests
import math

# ===== Thingspeak Config =====
THINGSPEAK_WRITE_KEY = "E7AFOZNEU1YIOR1R"
THINGSPEAK_URL = "https://api.thingspeak.com/update"

class PMS7003:
    HEADER_HIGH = 0x42
    HEADER_LOW = 0x4D
    FRAME_LENGTH = 32

    def __init__(self, port="/dev/ttyAMA0", baudrate=9600):
        # Initialize serial connection to PMS7003
        self.ser = serial.Serial(port, baudrate, timeout=1)
        time.sleep(1)  # Wait for the sensor to initialize
        self.ser.reset_input_buffer()
        self.set_active_mode()  # Set sensor to active mode
        self.wake_up()  # Wake up the sensor if it's in sleep mode

    def set_active_mode(self):
        # Command to set sensor to active mode (continuous transmission)
        command = bytearray([0x42, 0x4D, 0xE1, 0x00, 0x01, 0x01, 0x74])
        self.ser.write(command)
        #print("Sent command to set active mode.")

    def wake_up(self):
        # Command to wake up the sensor (just in case it's in sleep mode)
        command = bytearray([0x42, 0x4D, 0xE4, 0x00, 0x01, 0x01, 0x77])
        self.ser.write(command)
        #print("Sent command to wake up the sensor.")

    def read(self):
        # Check if there is data available
        if self.ser.in_waiting >= (self.FRAME_LENGTH + 2):  # Ensure enough bytes to read
            raw_data = self.ser.read(self.ser.in_waiting)  # Read all available data
            #print(f"[DEBUG] Raw data received (as hex): {raw_data.hex()}")  # Print raw data as hex

            # Check if the header is valid
            if len(raw_data) >= 2 and raw_data[0] == self.HEADER_HIGH and raw_data[1] == self.HEADER_LOW:
                frame = raw_data[2:2 + self.FRAME_LENGTH]  # Extract the frame data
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
            # No valid data available yet
            return None

# ===== Helper Functions =====
def accel_mag(a):
    return math.sqrt(a["x"]**2 + a["y"]**2 + a["z"]**2)

def gyro_mag(g):
    return math.sqrt(g["x"]**2 + g["y"]**2 + g["z"]**2)

def publish_to_thingspeak(temp, hum, pres, gas_val, accel, gyro, pm25, pm10):
    data = {
        "api_key": THINGSPEAK_WRITE_KEY,
        "field1": float(temp),
        "field2": float(hum),
        "field3": float(pres),
        "field4": float(gas_val),
        "field5": round(accel_mag(accel), 3),
        "field6": round(gyro_mag(gyro), 3),
        "field7": int(pm25),
        "field8": int(pm10),
    }
    try:
        r = requests.post(THINGSPEAK_URL, data=data, timeout=5)
        if r.status_code == 200 and r.text != "0":
            print(f"[ThingSpeak] Data sent successfully. Entry ID: {r.text}")
        elif r.text == "0":
            print("[ThingSpeak] Rate limit hit or duplicate data, skipping.")
        else:
            print(f"[ThingSpeak] Error: {r.status_code} {r.text}")
    except Exception as e:
        print(f"[ThingSpeak] Failed to send data: {e}")

# ===== Initialize Sensors =====
i2c = busio.I2C(board.SCL, board.SDA)
bme680 = adafruit_bme680.Adafruit_BME680_I2C(i2c)
bme680.sea_level_pressure = 1013.25  # Set this for your location

mpu = mpu6050(0x68)

pms = PMS7003(port="/dev/ttyAMA0", baudrate=9600)

try:
    while True:
        # Read BME680 data
        temperature = bme680.temperature
        humidity = bme680.humidity
        pressure = bme680.pressure
        gas = bme680.gas

        # Read MPU6050 data
        accel_data = mpu.get_accel_data()
        gyro_data = mpu.get_gyro_data()

        # Read PMS7003 data (non-blocking)
        pm_data = pms.read()

        print("===== SENSOR READINGS =====")
        print(f"BME680 -> Temperature: {temperature:.2f} °C")
        print(f"BME680 -> Humidity: {humidity:.2f} %")
        print(f"BME680 -> Pressure: {pressure:.2f} hPa")
        print(f"BME680 -> Gas Resistance: {gas} ohms\n")

        print(f"MPU6050 -> Acceleration: {accel_data}")
        print(f"MPU6050 -> Gyroscope: {gyro_data}\n")


        if pm_data:
            # Safe to access PM values now
            print(f"PMS7003 -> PM1.0: {pm_data['PM1.0']} µg/m³")
            print(f"PMS7003 -> PM2.5: {pm_data['PM2.5']} µg/m³")
            print(f"PMS7003 -> PM10: {pm_data['PM10']} µg/m³")
            print("============================\n")
            
            #Safe to publish now
            publish_to_thingspeak(
            temperature, humidity, pressure, gas, accel_data, gyro_data, pm_data["PM2.5"], pm_data["PM10"]
            )
        else:
            print("PMS7003 -> Data not available yet")
            print("ThingSpeak is not able to be published")

        time.sleep(15)  # ThingSpeak free tier limit

except KeyboardInterrupt:
    print("Stopping sensor readings...")
    if pms.ser.is_open:
        pms.ser.close()

