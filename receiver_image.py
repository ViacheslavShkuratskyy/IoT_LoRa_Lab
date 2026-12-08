
import os
import time
import hashlib
import struct
import spidev
import Jetson.GPIO as GPIO

# Hardware
RESET_PIN = 7
FREQUENCY_HZ = 433300000

# Packet format
MAGIC = b"LR"
HEADER = struct.Struct("!2sBIHH")

TYPE_START = 1
TYPE_DATA = 2
TYPE_END = 3
TYPE_ACK = 4

# SX1276 registers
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

# LoRa modes for 433 MHz
MODE_SLEEP = 0x88
MODE_STANDBY = 0x89
MODE_TX = 0x8B
MODE_RX_CONTINUOUS = 0x8D

RECEIVED_DIR = os.path.expanduser("~/lora-project/received")

spi = None
current_file = None
completed_files = set()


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
        raise RuntimeError("SX1276 not detected. Check the wiring.")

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
    start_receiving()


def start_receiving():
    write_reg(REG_IRQ_FLAGS, 0xFF)
    write_reg(REG_OP_MODE, MODE_RX_CONTINUOUS)


def receive_packet(timeout=1.0):
    deadline = time.time() + timeout

    while time.time() < deadline:
        flags = read_reg(REG_IRQ_FLAGS)

        if flags & 0x40:  # RxDone
            if flags & 0x20:  # Payload CRC error
                write_reg(REG_IRQ_FLAGS, 0xFF)
                continue

            length = read_reg(REG_RX_NB_BYTES)
            address = read_reg(REG_FIFO_RX_CURRENT_ADDR)

            write_reg(REG_FIFO_ADDR_PTR, address)
            response = spi.xfer2([REG_FIFO] + [0x00] * length)

            write_reg(REG_IRQ_FLAGS, 0xFF)
            return bytes(response[1:])

        time.sleep(0.005)

    return None


def send_ack(file_id, sequence, total):
    packet = HEADER.pack(
        MAGIC, TYPE_ACK, file_id, sequence, total
    )

    write_reg(REG_OP_MODE, MODE_STANDBY)
    write_reg(REG_FIFO_ADDR_PTR, 0x00)
    write_reg(REG_IRQ_FLAGS, 0xFF)

    spi.xfer2([REG_FIFO | 0x80] + list(packet))
    write_reg(0x22, len(packet))
    write_reg(REG_OP_MODE, MODE_TX)

    deadline = time.time() + 3.0

    while time.time() < deadline:
        if read_reg(REG_IRQ_FLAGS) & 0x08:
            write_reg(REG_IRQ_FLAGS, 0xFF)
            start_receiving()
            return True
        time.sleep(0.005)

    write_reg(REG_OP_MODE, MODE_STANDBY)
    start_receiving()
    print("Warning: acknowledgement transmission timed out.")
    return False


def close_current_file(delete=False):
    global current_file

    if current_file is None:
        return

    try:
        current_file["handle"].close()
    except Exception:
        pass

    if delete:
        try:
            os.remove(current_file["temporary_path"])
        except FileNotFoundError:
            pass

    current_file = None


def handle_packet(packet):
    global current_file

    if len(packet) < HEADER.size:
        return

    magic, packet_type, file_id, sequence, total = HEADER.unpack(
        packet[:HEADER.size]
    )
    payload = packet[HEADER.size:]

    if magic != MAGIC:
        return

    # File information packet
    if packet_type == TYPE_START:
        if file_id in completed_files:
            send_ack(file_id, sequence, total)
            return

        if current_file is not None and current_file["file_id"] == file_id:
            send_ack(file_id, sequence, total)
            return

        if len(payload) < 1:
            return

        name_length = payload[0]
        minimum_length = 1 + name_length + 4 + 32 + 2

        if len(payload) < minimum_length:
            return

        try:
            filename = payload[1:1 + name_length].decode("utf-8")
            position = 1 + name_length

            file_size = struct.unpack(
                "!I", payload[position:position + 4]
            )[0]
            position += 4

            expected_hash = payload[position:position + 32]
            position += 32

            chunk_size = struct.unpack(
                "!H", payload[position:position + 2]
            )[0]

            filename = os.path.basename(filename)

            if not filename or chunk_size == 0:
                return

        except (UnicodeDecodeError, struct.error):
            return

        close_current_file(delete=True)

        os.makedirs(RECEIVED_DIR, exist_ok=True)

        temporary_path = os.path.join(
            RECEIVED_DIR, f"{file_id:08x}.part"
        )

        handle = open(temporary_path, "wb")

        current_file = {
            "file_id": file_id,
            "filename": filename,
            "file_size": file_size,
            "expected_hash": expected_hash,
            "chunk_size": chunk_size,
            "total": total,
            "next_sequence": 0,
            "handle": handle,
            "hasher": hashlib.sha256(),
            "temporary_path": temporary_path,
        }

        print("\nReceiving file:", filename)
        print("Expected size:", file_size, "bytes")
        print("Packets:", total)

        send_ack(file_id, sequence, total)
        return

    if current_file is None:
        if packet_type == TYPE_END and (file_id, total) in completed_files:
            send_ack(file_id, sequence, total)
        return

    if current_file["file_id"] != file_id:
        return

    if current_file["total"] != total:
        return

    # Image data packet
    if packet_type == TYPE_DATA:
        expected = current_file["next_sequence"]

        # Duplicate packet: acknowledge it again.
        if sequence < expected:
            send_ack(file_id, sequence, total)
            return

        # Only accept the next packet in sequence.
        if sequence != expected or sequence >= total:
            return

        current_file["handle"].write(payload)
        current_file["hasher"].update(payload)
        current_file["next_sequence"] += 1

        if current_file["next_sequence"] % 10 == 0:
            print(
                "Received packets:",
                current_file["next_sequence"],
                "/",
                total
            )

        send_ack(file_id, sequence, total)
        return

    # End-of-file packet
    if packet_type == TYPE_END:
        if sequence != total or current_file["next_sequence"] != total:
            return

        current_file["handle"].flush()
        current_file["handle"].close()

        actual_size = os.path.getsize(
            current_file["temporary_path"]
        )
        actual_hash = current_file["hasher"].digest()

        valid = (
            actual_size == current_file["file_size"]
            and actual_hash == current_file["expected_hash"]
        )

        if not valid:
            print("ERROR: File size or SHA-256 check failed.")
            close_current_file(delete=True)
            return

        filename = current_file["filename"]
        destination = os.path.join(RECEIVED_DIR, filename)

        if os.path.exists(destination):
            stem, extension = os.path.splitext(filename)
            destination = os.path.join(
                RECEIVED_DIR,
                f"{stem}_{file_id:08x}{extension}"
            )

        os.replace(current_file["temporary_path"], destination)

        print("\nFile received successfully!")
        print("Saved to:", destination)
        print("Size:", actual_size, "bytes")
        print("SHA-256:", actual_hash.hex())

        completed_files.add((file_id, total))
        current_file = None

        send_ack(file_id, sequence, total)


try:
    os.makedirs(RECEIVED_DIR, exist_ok=True)

    reset_radio()

    spi = spidev.SpiDev()
    spi.open(0, 0)
    spi.max_speed_hz = 100000
    spi.mode = 0

    configure_radio()

    print("\nLoRa receiver started.")
    print("Frequency: 433.3 MHz")
    print("Saving files in:", RECEIVED_DIR)
    print("Waiting for image transfers...\n")

    while True:
        packet = receive_packet(timeout=1.0)

        if packet is not None:
            handle_packet(packet)

except KeyboardInterrupt:
    print("\nReceiver stopped.")

finally:
    close_current_file(delete=False)

    if spi is not None:
        spi.close()

    GPIO.cleanup()
    print("Program finished.")
