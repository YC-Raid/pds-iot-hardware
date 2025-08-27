import serial
import struct
import sys

class PMS7003:
    HEADER_HIGH = 0x42
    HEADER_LOW = 0x4D
    FRAME_LENGTH = 32

    def init(self, port="/dev/serial0", baudrate=9600):
        try:
            self.ser = serial.Serial(port, baudrate, timeout=2)
        except serial.SerialException as e:
            print(f"[ERROR] Could not open PMS7003 serial port {port}: {e}")
            sys.exit(1)  # stop execution if port can't be opened

    def read(self):
        """Reads a single frame of data from PMS7003 sensor."""
        while True:
            first_byte = self.ser.read()
            if first_byte == bytes([self.HEADER_HIGH]):
                second_byte = self.ser.read()
                if second_byte == bytes([self.HEADER_LOW]):
                    frame = self.ser.read(self.FRAME_LENGTH)
                    if len(frame) == self.FRAME_LENGTH:
                        data = struct.unpack(">HHHHHHHHHHHH", frame[:24])
                        return {
                            "pm1_0_cf1": data[0],
                            "pm2_5_cf1": data[1],
                            "pm10_cf1": data[2],
                            "pm1_0_atm": data[3],
                            "pm2_5_atm": data[4],
                            "pm10_atm": data[5],
                        }