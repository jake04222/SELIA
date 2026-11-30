import time
import serial

PORT = '/dev/ttyUSB0'
SLAVE_ID = 1
BAUDRATE = 115200

REGISTROS = [
    (0x2018, "Velocity smoothing factor"),
    (0x2019, "Current loop Kp"),
    (0x201A, "Current loop Ki"),
    (0x201B, "Feedforward smoothing factor"),
    (0x201C, "Torque smoothing factor"),
    (0x201D, "Velocity Loop Kp"),
    (0x201E, "Velocity Loop Ki"),
    (0x201F, "Velocity Loop Kf"),
    (0x2020, "Position Loop Kp"),
    (0x2021, "Position Loop Kf"),
    (0x2022, "RS485 Node ID"),
    (0x2023, "RS485 Baud Rate"),
    (0x2024, "Reserve"),
]

def calcular_crc(data):
    crc = 0xFFFF
    for pos in data:
        crc ^= pos
        for _ in range(8):
            if (crc & 1) != 0:
                crc >>= 1
                crc ^= 0xA001
            else:
                crc >>= 1
    return crc.to_bytes(2, 'little')

def leer_bloque_registros(ser, reg_inicio, cantidad):
    trama = bytearray([
        SLAVE_ID, 0x03,
        (reg_inicio >> 8) & 0xFF, reg_inicio & 0xFF,
        (cantidad >> 8) & 0xFF, cantidad & 0xFF
    ])
    ser.reset_input_buffer()
    ser.write(trama + calcular_crc(trama))
    ser.flush()
    time.sleep(0.05)

    bytes_esperados = 5 + (cantidad * 2)
    resp = ser.read(bytes_esperados)

    if len(resp) != bytes_esperados:
        raise Exception(f"Respuesta incompleta ({len(resp)}/{bytes_esperados} bytes)")
    if resp[-2:] != calcular_crc(resp[:-2]):
        raise Exception("Error de CRC en la respuesta")

    valores = []
    for i in range(cantidad):
        idx = 3 + (i * 2)
        val = int.from_bytes(resp[idx:idx+2], 'big', signed=False)
        valores.append(val)
    return valores

def main():
    ser = None
    try:
        ser = serial.Serial(PORT, BAUDRATE, bytesize=8, parity='N', stopbits=1, timeout=1)
        time.sleep(0.1)

        # Lee los 13 registros consecutivos desde 0x2018 hasta 0x2024
        valores = leer_bloque_registros(ser, 0x2018, len(REGISTROS))

        print("=== LECTURA REGISTROS ZLTECH (SLAVE_ID 1) ===")
        for (reg, nombre), valor in zip(REGISTROS, valores):
            print(f"0x{reg:04X} | {nombre:<30} : {valor}")

    except Exception as e:
        print(f"Error de comunicacion: {e}")

    finally:
        if ser and ser.is_open:
            ser.close()

if __name__ == "__main__":
    main()
