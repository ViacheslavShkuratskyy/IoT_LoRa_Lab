
import time
import spidev
import Jetson.GPIO as GPIO

# Hardware connections
RESET_PIN = 7

# Radio settings
FREQUENCY_HZ = 433300000
MESSAGE = "Hello from Jetson LoRa transmitter!"

# SX1276 register addresses
REG_FIFO = 0x00
REG_OP_MODE = 0x01
REG_FRF_MSB = 0x06
REG_PA_CONFIG = 0x09
REG_FIFO_ADDR_PTR = 0x0D
REG_FIFO_TX_BASE_ADDR = 0x0E
REG_IRQ_FLAGS = 0x12
REG_MODEM_CONFIG_1 = 0x1D
REG_MODEM_CONFIG_2 = 0x1E
REG_PREAMBLE_MSB = 0x20
REG_PREAMBLE_LSB = 0x21
REG_PAYLOAD_LENGTH = 0x22
REG_MODEM_CONFIG_3 = 0x26
REG_SYNC_WORD = 0x39
REG_VERSION = 0x42

# Operating modes
MODE_SLEEP = 0x88
MODE_STANDBY = 0x89
MODE_TX = 0x8B

spi = None

def write_reg(address, value):
    spi.xfer2([address | 0x80, value & 0xFF])

def read_reg(address):
    return spi.xfer2([address & 0x7F, 0x00])[1]

try:
    # Configure reset GPIO
    GPIO.setmode(GPIO.BOARD)
    GPIO.setup(RESET_PIN, GPIO.OUT, initial=GPIO.HIGH)

    # Reset the radio
    GPIO.output(RESET_PIN, GPIO.LOW)
    time.sleep(0.01)
    GPIO.output(RESET_PIN, GPIO.HIGH)
    time.sleep(0.1)

    # Open SPI bus 0, chip select 0
    spi = spidev.SpiDev()
    spi.open(0, 0)
    spi.max_speed_hz = 100000
    spi.mode = 0

    # Check SX1276 chip
    version = read_reg(REG_VERSION)
    print("SX1276 version:", hex(version))

    #!!!!!!!!!
    if version != 0x12:
        raise RuntimeError("SX1276 not detected. Check wiring and SPI.")

    # Enter sleep, then enable LoRa mode and low-frequency operation
    write_reg(REG_OP_MODE, 0x00)
    time.sleep(0.01)
    write_reg(REG_OP_MODE, MODE_SLEEP)
    time.sleep(0.01)

    # Enter standby
    write_reg(REG_OP_MODE, MODE_STANDBY)
    time.sleep(0.01)

    # Set frequency
    frf = int(FREQUENCY_HZ * (2**19) / 32000000)
    write_reg(REG_FRF_MSB, (frf >> 16) & 0xFF)
    write_reg(REG_FRF_MSB + 1, (frf >> 8) & 0xFF)
    write_reg(REG_FRF_MSB + 2, frf & 0xFF)

    # Set low transmit power using PA_BOOST: approximately 2 dBm
    write_reg(REG_PA_CONFIG, 0x80)

    # Configure LoRa: BW 125 kHz, coding rate 4/5, explicit header
    write_reg(REG_MODEM_CONFIG_1, 0x72)

    # Spreading factor 7, CRC enabled
    write_reg(REG_MODEM_CONFIG_2, 0x74)

    # Automatic gain control enabled
    write_reg(REG_MODEM_CONFIG_3, 0x04)

    # Preamble length: 8 symbols
    write_reg(REG_PREAMBLE_MSB, 0x00)
    write_reg(REG_PREAMBLE_LSB, 0x08)

    # Private LoRa sync word
    write_reg(REG_SYNC_WORD, 0x34)

    # Set FIFO transmit base address
    tx_base = read_reg(REG_FIFO_TX_BASE_ADDR)
    write_reg(REG_FIFO_ADDR_PTR, tx_base)

    # Prepare message
    payload = MESSAGE.encode("utf-8")

    if len(payload) > 255:
        raise ValueError("Message is too long.")

    # Clear previous interrupt flags
    write_reg(REG_IRQ_FLAGS, 0xFF)

    # Write message into radio FIFO
    spi.xfer2([REG_FIFO | 0x80] + list(payload))

    # Set message length
    write_reg(REG_PAYLOAD_LENGTH, len(payload))

    print("Sending:", MESSAGE)

    # Start transmission
    write_reg(REG_OP_MODE, MODE_TX)

    # Wait for transmission-complete flag
    timeout = time.time() + 15

    while time.time() < timeout:
        irq_flags = read_reg(REG_IRQ_FLAGS)

        if irq_flags & 0x08:  # TxDone
            print("Transmission completed successfully.")
            write_reg(REG_IRQ_FLAGS, 0x08)
            break

        time.sleep(0.05)
    else:
        raise TimeoutError("Transmission timed out.")

    # Return radio to standby
    write_reg(REG_OP_MODE, MODE_STANDBY)

finally:
    if spi is not None:
        spi.close()

    GPIO.cleanup()
    print("Program finished.")
