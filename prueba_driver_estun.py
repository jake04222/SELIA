#comunicacion con driver ASCII
# import serial
# import time

# s=serial.Serial("COM8",9600,bytesize=8,parity="O",stopbits=1,timeout=1)

# def lrc(d):
#     return (-sum(d))&255

# data=bytes([1,3,8,6,0,1])
# frame=b":"+data.hex().upper().encode()+f"{lrc(data):02X}".encode()+b"\r\n"

# print("TX:",frame.decode())
# s.write(frame)
# time.sleep(0.2)

# r=s.read(100)

# if r:
#     print("RX:",r.hex(" ").upper())
#     print("ASCII:",r.decode(errors="replace"))
#     print("COMUNICACION OK")
# else:
#     print("SIN RESPUESTA")

# s.close()




#arrancar el motor

import serial
import time

s=serial.Serial("COM8",9600,bytesize=8,parity="O",stopbits=1,timeout=1)

def lrc(d):
    return (-sum(d))&255

def write(addr,value):
    d=bytes([1,6,addr>>8,addr&255,value>>8,value&255])
    f=b":"+d.hex().upper().encode()+f"{lrc(d):02X}".encode()+b"\r\n"
    s.write(f)
    time.sleep(0.1)
    r=s.read(50)
    print("TX:",f.decode().strip())
    if r: print("RX:",r.decode(errors="replace").strip())

print("p = ARRANCAR  |  l = PARAR  |  q = SALIR")
print("Velocidad JOG: 500 RPM")

try:
    while True:
        c=input("> ").lower()

        if c=="p":
            print("ARRANCANDO...")
            write(0x1023,1)
            time.sleep(0.2)
            write(0x1024,1)

        elif c=="l":
            print("PARANDO...")
            write(0x1024,0)
            time.sleep(0.2)
            write(0x1023,0)

        elif c=="q":
            write(0x1024,0)
            time.sleep(0.2)
            write(0x1023,0)
            print("Servo detenido.")
            break

finally:
    s.close()