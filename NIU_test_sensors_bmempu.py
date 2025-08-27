import time
import board
import busio

# BME680 setup
import adafruit_bme680
i2c = busio.I2C(board.SCL, board.SDA)
bme680 = adafruit_bme680.Adafruit_BME680_I2C(i2c)

# Optional: Set sea level pressure in hPa for altitude calculation
bme680.sea_level_pressure = 1013.25

# MPU6050 setup
from mpu6050 import mpu6050
mpu = mpu6050(0x68)

while True:
    # Read BME680
    temp = bme680.temperature
    gas = bme680.gas
    humidity = bme680.humidity
    pressure = bme680.pressure
    altitude = bme680.altitude

    # Read MPU6050
    accel = mpu.get_accel_data()
    gyro = mpu.get_gyro_data()

    print("------ BME680 ------")
    print(f"Temp: {temp:.2f} C")
    print(f"Gas: {gas} ohm")
    print(f"Humidity: {humidity:.2f} %")
    print(f"Pressure: {pressure:.2f} hPa")
    print(f"Altitude: {altitude:.2f} m")

    print("------ MPU6050 ------")
    print(f"Accelerometer: {accel}")
    print(f"Gyroscope: {gyro}")
    print()

    time.sleep(2)
