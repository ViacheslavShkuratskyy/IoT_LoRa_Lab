
import spidev
import Jetson.GPIO as GPIO
import time

# -------------------------------
# Hardware configuration
# -------------------------------

RESET_PIN = 7

GPIO.setmode(GPIO.BOARD)
GPIO.setup(RESET_PIN, GPIO.OUT, initial=GPIO.HIGH)

# Reset the SX1276
GPIO.output(RESET_PIN, GPIO.LOW)
time.sleep(0.01)
GPIO.output(RESET_PIN, GPIO.HIGH)
time.sleep(0.1)

# -------------------------------
# SPI configuration
# -------------------------------

spi = spidev.SpiDev()
spi.open(0, 0)
spi.max_speed_hz = 100000
spi.mode = 0

# -------------------------------
# SX1276 registers
# -------------------------------

REG_FIFO = 0x00
REG_OP_MODE = 0x01
REG_FRF_MSB = 0x06
REG_FRF_MID = 0x07
REG_FRF_LSB = 0x08
REG_FIFO_ADDR_PTR = 0x0D
REG_FIFO_RX_BASE_ADDR = 0x0F
REG_FIFO_RX_CURRENT_ADDR = 0x10
REG_IRQ_FLAGS = 0x12
REG_RX_NB_BYTES = 0x13
REG_PKT_SNR_VALUE = 0x19
REG_PKT_RSSI_VALUE = 0x1A
REG_MODEM_CONFIG1 = 0x1D
REG_MODEM_CONFIG2 = 0x1E
REG_PREAMBLE_MSB = 0x20
REG_PREAMBLE_LSB = 0x21
REG_MODEM_CONFIG3 = 0x26
REG_DETECT_OPTIMIZE = 0x31
REG_DETECTION_THRESHOLD = 0x37
REG_SYNC_WORD = 0x39
REG_DIO_MAPPING1 = 0x40

# -------------------------------
# SPI read/write functions
# -------------------------------

def write_reg(address, value):
    spi.xfer2([address | 0x80, value])

def read_reg(address):
    result = spi.xfer2([address & 0x7F, 0x00])
    return result[1]

# -------------------------------
# Configure receiver
# -------------------------------

def configure_receiver():

    # LoRa sleep mode
    write_reg(REG_OP_MODE, 0x80)
    time.sleep(0.05)

    # Frequency: 433.3 MHz
    write_reg(REG_FRF_MSB, 0x6C)
    write_reg(REG_FRF_MID, 0x53)
    write_reg(REG_FRF_LSB, 0x33)

    # FIFO receive base address
    write_reg(REG_FIFO_RX_BASE_ADDR, 0x00)

    # Bandwidth 125 kHz
    # Coding rate 4/5
    # Explicit header mode
    write_reg(REG_MODEM_CONFIG1, 0x72)

    # Spreading factor 7
    # Payload CRC enabled
    write_reg(REG_MODEM_CONFIG2, 0x74)

    # Automatic gain control
    write_reg(REG_MODEM_CONFIG3, 0x04)

    # Preamble length = 8
    write_reg(REG_PREAMBLE_MSB, 0x00)
    write_reg(REG_PREAMBLE_LSB, 0x08)

    # LoRa sync word
    write_reg(REG_SYNC_WORD, 0x34)

    # SF7 detection settings
    write_reg(REG_DETECT_OPTIMIZE, 0x03)
    write_reg(REG_DETECTION_THRESHOLD, 0x0A)

    # LNA gain boost
    write_reg(0x0C, 0x23)

    # Clear all pending interrupt flags
    write_reg(REG_IRQ_FLAGS, 0xFF)

    # Enter standby mode
    write_reg(REG_OP_MODE, 0x81)
    time.sleep(0.05)

    # Enter continuous receive mode
    write_reg(REG_OP_MODE, 0x85)

    print("LoRa receiver started.")
    print("Frequency: 433.3 MHz")
    print("Waiting for messages...\n")


# -------------------------------
# Receive messages
# -------------------------------

def receive_messages():

    while True:

        irq_flags = read_reg(REG_IRQ_FLAGS)

        # Check RxDone interrupt
        if irq_flags & 0x40:

            # Check payload CRC error
            if irq_flags & 0x20:
                print("Packet received with CRC error")

            else:
                # Get received packet length
                packet_length = read_reg(REG_RX_NB_BYTES)

                # Get FIFO address of received packet
                fifo_address = read_reg(REG_FIFO_RX_CURRENT_ADDR)

                # Set FIFO pointer
                write_reg(REG_FIFO_ADDR_PTR, fifo_address)

                # Read packet bytes
                response = spi.xfer2(
                    [REG_FIFO] + [0x00] * packet_length
                )

                packet = bytes(response[1:])

                # Convert received bytes to text
                message = packet.decode(
                    "utf-8", errors="replace"
                )

                # Read signal information
                raw_rssi = read_reg(REG_PKT_RSSI_VALUE)
                raw_snr = read_reg(REG_PKT_SNR_VALUE)

                if raw_snr > 127:
                    raw_snr -= 256

                snr = raw_snr / 4.0
                rssi = raw_rssi - 164

                print("--------------------------------")
                print("Message received:", message)
                print("Packet length:", packet_length)
                print("RSSI:", rssi, "dBm")
                print("SNR:", snr, "dB")
                print("--------------------------------\n")

            # Clear interrupt flags
            write_reg(REG_IRQ_FLAGS, 0xFF)

        time.sleep(0.01)


# -------------------------------
# Main program
# -------------------------------

try:
    configure_receiver()
    receive_messages()

except KeyboardInterrupt:
    print("\nReceiver stopped.")

finally:
    spi.close()
    GPIO.cleanup()
