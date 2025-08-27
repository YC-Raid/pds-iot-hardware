import time
import board
import busio
import adafruit_bme680
from mpu6050 import mpu6050
from pms7003.pms7003 import PMS7003

# I2C setup for BME680 + MPU6050
i2c = board.I2C()
bme680 = adafruit_bme680.Adafruit_BME680_I2C(i2c)
mpu = mpu6050(0x68)

# UART setup for PMS7003
uart = busio.UART(tx=board.TX, rx=board.RX, baudrate=9600, timeout=1)
pms = PMS7003(uart)

while True:
    # BME680 readings
    print(f"Temp: {bme680.temperature:.2f} C")
    print(f"Humidity: {bme680.humidity:.2f} %")
    print(f"Pressure: {bme680.pressure:.2f} hPa")
    print(f"Gas: {bme680.gas} ohms")

    # MPU6050 readings
    accel_data = mpu.get_accel_data()
    gyro_data = mpu.get_gyro_data()
    print(f"Accel: {accel_data}")
    print(f"Gyro: {gyro_data}")

    # PMS7003 readings
    try:
        data = pms.read()
        print(f"PM1.0: {data['pm1.0']} µg/m³")
        print(f"PM2.5: {data['pm2.5']} µg/m³")
        print(f"PM10: {data['pm10']} µg/m³")
    except Exception as e:
        print("PMS7003 read error:", e)

    print("-" * 30)
    time.sleep(2)