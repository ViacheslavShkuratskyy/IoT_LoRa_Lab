import spidev
import Jetson.GPIO as GPIO
import time

RESET_PIN = 7

GPIO.setmode(GPIO.BOARD)
GPIO.setup(RESET_PIN, GPIO.OUT, initial=GPIO.HIGH)

GPIO.output(RESET_PIN, GPIO.LOW)
time.sleep(0.01)
GPIO.output(RESET_PIN, GPIO.HIGH)
time.sleep(0.1)

spi = spidev.SpiDev()

try:
    spi.open(0, 0)
    spi.max_speed_hz = 100000
    spi.mode = 0

    response = spi.xfer2([0x42, 0x00])

    print("SX1276 version:", hex(response[1]))

finally:
    spi.close()
    GPIO.cleanup()
