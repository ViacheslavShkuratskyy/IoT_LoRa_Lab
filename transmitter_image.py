
import os
import sys
import time
import hashlib
import struct
import random
import subprocess
import spidev
import Jetson.GPIO as GPIO
from PIL import Image
import pillow_avif

# --------------------------------------------------
# Configuration
# --------------------------------------------------

RESET_PIN = 7
FREQUENCY_HZ = 433300000

IMAGE_DIR = os.path.expanduser("~/lora-project/images")

AVIF_QUALITY = 5
JXL_QUALITY = 50
JXL_EFFORT = 9

CHUNK_SIZE = 180
MAX_RETRIES = 5
ACK_TIMEOUT = 3.0

# --------------------------------------------------
# Packet protocol
# --------------------------------------------------

MAGIC = b"LR"
HEADER = struct.Struct("!2sBIHH")

TYPE_START = 1
TYPE_DATA = 2
TYPE_END = 3
TYPE_ACK = 4

# --------------------------------------------------
# SX1276 registers
# --------------------------------------------------

REG_FIFO = 0x00
REG_OP_MODE = 0x01
REG_FRF_MSB = 0x06
REG_PA_CONFIG = 0x09
REG_FIFO_ADDR_PTR = 0x0D
REG_FIFO_TX_BASE_ADDR = 0x0E
REG_FIFO_RX_BASE_ADDR = 0x0F
REG_FIFO_RX_CURRENT_ADDR = 0x10
REG_IRQ_FLAGS = 0x12
REG_RX_NB_BYTES = 0x13
REG_MODEM_CONFIG_1 = 0x1D
REG_MODEM_CONFIG_2 = 0x1E
REG_PREAMBLE_MSB = 0x20
REG_PREAMBLE_LSB = 0x21
REG_MODEM_CONFIG_3 = 0x26
REG_SYNC_WORD = 0x39
REG_VERSION = 0x42

MODE_SLEEP = 0x88
MODE_STANDBY = 0x89
MODE_TX = 0x8B
MODE_RX_CONTINUOUS = 0x8D

spi = None


# --------------------------------------------------
# SPI functions
# --------------------------------------------------

def write_reg(address, value):
    spi.xfer2([address | 0x80, value & 0xFF])


def read_reg(address):
    return spi.xfer2([address & 0x7F, 0x00])[1]


def reset_radio():
    GPIO.setmode(GPIO.BOARD)
    GPIO.setup(RESET_PIN, GPIO.OUT, initial=GPIO.HIGH)
    GPIO.output(RESET_PIN, GPIO.LOW)
    time.sleep(0.01)
    GPIO.output(RESET_PIN, GPIO.HIGH)
    time.sleep(0.1)


def configure_radio():
    version = read_reg(REG_VERSION)
    print("SX1276 version:", hex(version))

    if version != 0x12:
        raise RuntimeError("SX1276 not detected. Check wiring.")

    write_reg(REG_OP_MODE, MODE_SLEEP)
    time.sleep(0.01)
    write_reg(REG_OP_MODE, MODE_STANDBY)
    time.sleep(0.01)

    frf = int(FREQUENCY_HZ * (2**19) / 32000000)

    write_reg(REG_FRF_MSB, (frf >> 16) & 0xFF)
    write_reg(REG_FRF_MSB + 1, (frf >> 8) & 0xFF)
    write_reg(REG_FRF_MSB + 2, frf & 0xFF)

    write_reg(REG_FIFO_TX_BASE_ADDR, 0x00)
    write_reg(REG_FIFO_RX_BASE_ADDR, 0x00)

    write_reg(REG_PA_CONFIG, 0x80)

    write_reg(REG_MODEM_CONFIG_1, 0x72)
    write_reg(REG_MODEM_CONFIG_2, 0x74)
    write_reg(REG_MODEM_CONFIG_3, 0x04)

    write_reg(REG_PREAMBLE_MSB, 0x00)
    write_reg(REG_PREAMBLE_LSB, 0x08)
    write_reg(REG_SYNC_WORD, 0x34)

    write_reg(0x31, 0x03)
    write_reg(0x37, 0x0A)
    write_reg(0x0C, 0x23)

    write_reg(REG_IRQ_FLAGS, 0xFF)


# --------------------------------------------------
# Packet transmission
# --------------------------------------------------

def transmit_packet(packet):
    if len(packet) > 255:
        raise ValueError("LoRa packet exceeds 255 bytes.")

    write_reg(REG_OP_MODE, MODE_STANDBY)
    write_reg(REG_FIFO_ADDR_PTR, 0x00)
    write_reg(REG_IRQ_FLAGS, 0xFF)

    spi.xfer2([REG_FIFO | 0x80] + list(packet))
    write_reg(0x22, len(packet))

    write_reg(REG_OP_MODE, MODE_TX)

    deadline = time.time() + 5.0

    while time.time() < deadline:
        if read_reg(REG_IRQ_FLAGS) & 0x08:
            write_reg(REG_IRQ_FLAGS, 0xFF)
            return True

        time.sleep(0.005)

    write_reg(REG_OP_MODE, MODE_STANDBY)
    raise TimeoutError("LoRa transmission timed out.")


# --------------------------------------------------
# Packet reception and acknowledgements
# --------------------------------------------------

def receive_ack(expected_file_id, expected_sequence, total):
    deadline = time.time() + ACK_TIMEOUT

    write_reg(REG_IRQ_FLAGS, 0xFF)
    write_reg(REG_OP_MODE, MODE_RX_CONTINUOUS)

    while time.time() < deadline:
        flags = read_reg(REG_IRQ_FLAGS)

        if flags & 0x40:
            if flags & 0x20:
                write_reg(REG_IRQ_FLAGS, 0xFF)
                continue

            length = read_reg(REG_RX_NB_BYTES)
            address = read_reg(REG_FIFO_RX_CURRENT_ADDR)

            write_reg(REG_FIFO_ADDR_PTR, address)
            response = spi.xfer2([REG_FIFO] + [0x00] * length)

            packet = bytes(response[1:])
            write_reg(REG_IRQ_FLAGS, 0xFF)

            if len(packet) != HEADER.size:
                continue

            magic, packet_type, file_id, sequence, packet_total = (
                HEADER.unpack(packet)
            )

            if (
                magic == MAGIC
                and packet_type == TYPE_ACK
                and file_id == expected_file_id
                and sequence == expected_sequence
                and packet_total == total
            ):
                write_reg(REG_OP_MODE, MODE_STANDBY)
                return True

        time.sleep(0.005)

    write_reg(REG_OP_MODE, MODE_STANDBY)
    return False


def send_reliably(packet, file_id, sequence, total):
    for attempt in range(1, MAX_RETRIES + 1):
        print(
            f"Sending packet {sequence} "
            f"(attempt {attempt}/{MAX_RETRIES})"
        )

        transmit_packet(packet)

        if receive_ack(file_id, sequence, total):
            return True

        print("No acknowledgement received. Retrying...")

    raise TimeoutError(
        f"Packet {sequence} failed after {MAX_RETRIES} attempts."
    )


# --------------------------------------------------
# Image selection and compression
# --------------------------------------------------

def select_image():
    images = sorted(
        filename for filename in os.listdir(IMAGE_DIR)
        if filename.lower().endswith((".jpg", ".jpeg", ".png"))
    )

    if not images:
        raise FileNotFoundError(
            f"No supported images found in {IMAGE_DIR}"
        )

    print("\nAvailable images:\n")

    for index, filename in enumerate(images, start=1):
        path = os.path.join(IMAGE_DIR, filename)
        size_kb = os.path.getsize(path) / 1024

        print(f"{index}. {filename} ({size_kb:.1f} KB)")

    while True:
        choice = input("\nSelect image number: ").strip()

        try:
            selected = int(choice)

            if 1 <= selected <= len(images):
                return os.path.join(IMAGE_DIR, images[selected - 1])

        except ValueError:
            pass

        print("Invalid selection. Try again.")


def select_codec():
    print("\nCompression format:")
    print("1. AVIF")
    print("2. JPEG XL")

    while True:
        choice = input("Select format (1 or 2): ").strip()

        if choice == "1":
            return "avif"

        if choice == "2":
            return "jxl"

        print("Invalid selection. Try again.")


def compress_image(input_path, codec):
    base = os.path.splitext(os.path.basename(input_path))[0]

    output_path = os.path.join(
        "/tmp",
        f"{base}_compressed.{codec}"
    )

    print("\nCompressing image...")

    if codec == "avif":
        image = Image.open(input_path).convert("RGB")

        image.save(
            output_path,
            format="AVIF",
            lossless=False,
            quality=AVIF_QUALITY
        )

    elif codec == "jxl":
        command = [
            "cjxl",
            input_path,
            output_path,
            "--quality", str(JXL_QUALITY),
            "--effort", str(JXL_EFFORT),
            "--lossless_jpeg", "0"
        ]

        result = subprocess.run(
            command,
            capture_output=True,
            text=True
        )

        if result.returncode != 0:
            raise RuntimeError(
                "JPEG XL compression failed:\n" + result.stderr
            )

    else:
        raise ValueError("Unsupported compression format.")

    if not os.path.exists(output_path):
        raise RuntimeError("Compressed output file was not created.")

    print("Compression completed.")
    print("Compressed file:", output_path)
    print(
        "Compressed size:",
        f"{os.path.getsize(output_path) / 1024:.2f} KB"
    )

    return output_path


# --------------------------------------------------
# Image transfer
# --------------------------------------------------

def send_image(file_path):
    filename = os.path.basename(file_path)
    file_size = os.path.getsize(file_path)

    with open(file_path, "rb") as image_file:
        file_data = image_file.read()

    digest = hashlib.sha256(file_data).digest()

    total = (len(file_data) + CHUNK_SIZE - 1) // CHUNK_SIZE

    if total > 65535:
        raise ValueError("Image requires too many packets.")

    file_id = random.randint(1, 0xFFFFFFFF)

    filename_bytes = filename.encode("utf-8")

    if len(filename_bytes) > 255:
        raise ValueError("Filename is too long.")

    metadata = (
        bytes([len(filename_bytes)])
        + filename_bytes
        + struct.pack("!I", file_size)
        + digest
        + struct.pack("!H", CHUNK_SIZE)
    )

    print("\nTransfer information")
    print("File:", filename)
    print("Size:", file_size, "bytes")
    print("Data packets:", total)
    print("File ID:", hex(file_id))

    # Send file metadata.
    start_packet = HEADER.pack(
        MAGIC, TYPE_START, file_id, 0, total
    ) + metadata

    send_reliably(start_packet, file_id, 0, total)

    # Send image data.
    for sequence in range(total):
        start = sequence * CHUNK_SIZE
        end = start + CHUNK_SIZE

        chunk = file_data[start:end]

        packet = HEADER.pack(
            MAGIC, TYPE_DATA, file_id, sequence, total
        ) + chunk

        send_reliably(packet, file_id, sequence, total)

        progress = (sequence + 1) / total * 100

        print(f"Progress: {progress:.1f}%")

    # Send end-of-file marker.
    end_packet = HEADER.pack(
        MAGIC, TYPE_END, file_id, total, total
    )

    send_reliably(end_packet, file_id, total, total)

    print("\nImage transfer completed successfully.")


# --------------------------------------------------
# Main program
# --------------------------------------------------

try:
    if not os.path.isdir(IMAGE_DIR):
        raise FileNotFoundError(
            f"Image directory not found: {IMAGE_DIR}"
        )

    selected_image = select_image()
    selected_codec = select_codec()

    compressed_file = compress_image(
        selected_image,
        selected_codec
    )

    reset_radio()

    spi = spidev.SpiDev()
    spi.open(0, 0)
    spi.max_speed_hz = 100000
    spi.mode = 0

    configure_radio()

    print("\nLoRa transmitter ready.")
    print("Frequency: 433.3 MHz")

    input(
        "\nStart the receiver on the other Jetson, "
        "then press Enter to begin transfer..."
    )

    send_image(compressed_file)

except KeyboardInterrupt:
    print("\nTransmission cancelled.")

finally:
    if spi is not None:
        spi.close()

    GPIO.cleanup()
    print("Program finished.")
