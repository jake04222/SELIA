import time
import serial

PORT = '/dev/ttyUSB0'
SLAVE_ID = 1
BAUDRATE = 115200

# Valores solicitados segun la tabla de registros ZLTECH
PARAMETROS_ESCRIBIR = [
    (0x2019, 3000, "Current loop Kp"),
    (0x201A, 800,  "Current loop Ki"),
    (0x201D, 80,   "Velocity Loop Kp (Speed Kp)"),
    (0x201E, 2000, "Velocity Loop Ki (Speed Ki)"),
    (0x201F, 0,    "Velocity Loop Kf (Speed Kf)"),
    (0x2020, 200,  "Position Loop Kp"),
    (0x2021, 0,    "Position Loop Kf"),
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

def escribir_registro(ser, reg, valor, nombre):
    trama = bytearray([
        SLAVE_ID, 0x06,
        (reg >> 8) & 0xFF, reg & 0xFF,
        (valor >> 8) & 0xFF, valor & 0xFF
    ])
    trama_completa = trama + calcular_crc(trama)
    ser.reset_input_buffer()
    ser.write(trama_completa)
    ser.flush()
    time.sleep(0.05)

    resp = ser.read(8)
    if resp == trama_completa:
        print(f"[OK] 0x{reg:04X} ({nombre:<28}) -> {valor}")
        return True
    else:
        print(f"[ERROR] No se pudo escribir 0x{reg:04X} ({nombre})")
        return False

def main():
    ser = None
    try:
        ser = serial.Serial(PORT, BAUDRATE, bytesize=8, parity='N', stopbits=1, timeout=1)
        time.sleep(0.1)

        print("=== ESCRIBIENDO PARAMETROS PID EN ZLTECH ===")
        exito_total = True

        for reg, val, nombre in PARAMETROS_ESCRIBIR:
            if not escribir_registro(ser, reg, val, nombre):
                exito_total = False

        # Guardar cambios en memoria EEPROM del driver (Registro 0x2010 = 1)
        if exito_total:
            print("\nGuardando en memoria EEPROM...")
            escribir_registro(ser, 0x2010, 1, "Guardar en EEPROM")
            print("Proceso finalizado correctamente.")
        else:
            print("\nHubo errores al escribir algunos registros. Revisa la conexion.")

    except Exception as e:
        print(f"Error de comunicacion: {e}")

    finally:
        if ser and ser.is_open:
            ser.close()

if __name__ == "__main__":
    main()
