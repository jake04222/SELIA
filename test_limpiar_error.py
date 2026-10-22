import serial
import time
import sys

# Manejo de entrada por teclado sin presionar Enter
try:
    import msvcrt
    def leer_tecla():
        if msvcrt.kbhit():
            return msvcrt.getch().decode('utf-8', errors='ignore').lower()
        return None
except ImportError:
    import select
    def leer_tecla():
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1).lower()
        return None

# --- CONFIGURACIÓN DE CONEXIÓN ---
PORT = 'COM9' 
BAUDRATE = 115200
SLAVE_ID = 1

def calcular_crc(data):
    crc = 0xFFFF
    for pos in data:
        crc ^= pos
        for i in range(8):
            if (crc & 1) != 0:
                crc >>= 1
                crc ^= 0xA001
            else:
                crc >>= 1
    return crc.to_bytes(2, 'little')

def enviar_trama(ser, trama_base):
    trama_completa = trama_base + calcular_crc(trama_base)
    ser.write(trama_completa)
    time.sleep(0.05)
    if ser.in_waiting:
        ser.read(ser.in_waiting)

def limpiar_errores(ser):
    print("\n[!] Enviando comando CLEAR FAULT (0x200E -> 0x0006)...")
    # Trama Modbus RTU para escribir 0x0006 en registro 0x200E
    enviar_trama(ser, bytearray([SLAVE_ID, 0x06, 0x20, 0x0E, 0x00, 0x06]))
    print("[✓] Comando enviado.")

def main():
    try:
        ser = serial.Serial(PORT, BAUDRATE, timeout=1)
        print("==================================================")
        print(f" Conectado exitosamente al driver ZLTECH en {PORT}")
        print("==================================================")
        print(" Controles de la terminal:")
        print("  - Tecla 'p' : Enviar comando para LIMPIAR ERRORES (0x06)")
        print("  - Tecla 's' : SALIR y cerrar el programa")
        print("==================================================\n")

        ejecutando = True
        while ejecutando:
            tecla = leer_tecla()
            if tecla == 'p':
                limpiar_errores(ser)
            elif tecla == 's':
                print("\n[S] Cerrando programa y puerto serie...")
                ejecutando = False
            
            time.sleep(0.05)

    except Exception as e:
        print(f"\n[ERROR] No se pudo conectar al puerto {PORT}: {e}")
    finally:
        if 'ser' in locals() and ser.is_open:
            ser.close()
            print("Puerto serie cerrado correctamente.")

if __name__ == "__main__":
    main()