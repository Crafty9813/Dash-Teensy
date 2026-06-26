import socket
import struct

UDP_IP = "172.31.201.50"
UDP_PORT = 8888

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

packet = struct.pack(
    "<ffffB",      # 4 floats + uint32
    0.6,           # amplitude
    1.0,           # frequency
    40.0,          # kp
    0.5,           # kd
    1              # MIT_MODE
)

sock.sendto(packet, (UDP_IP, UDP_PORT))