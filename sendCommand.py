import socket
import struct
import tkinter as tk
from tkinter import ttk

UDP_IP = "172.31.201.50"
UDP_PORT = 8888

MENU_MODE = 0
MIT_MODE = 5

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

root = tk.Tk()
root.title("UDP Command Sender")

root.geometry("600x250") # Initial size
root.minsize(600, 250)

root.columnconfigure(0, weight=1)
root.rowconfigure(0, weight=1)

amp = tk.DoubleVar(value=0.6)
freq = tk.DoubleVar(value=1.0)
kp = tk.DoubleVar(value=40.0)
kd = tk.DoubleVar(value=0.5)
mode = tk.BooleanVar(value=False)

def add_slider(label, var, frm, to, resolution):
    frame = ttk.Frame(root)
    frame.pack(fill="x", padx=10, pady=5)

    ttk.Label(frame, text=label, width=10).pack(side="left")

    value = ttk.Label(frame, width=8)
    value.pack(side="right")

    def update(v):
        value.configure(text=f"{float(v):.3f}")

    scale = ttk.Scale(
        frame,
        variable=var,
        from_=frm,
        to=to,
        orient="horizontal",
        command=update,
    )
    scale.pack(fill="x", expand=True)

    update(var.get())

add_slider("Amplitude", amp, 0.0, 2.0, 0.01)
add_slider("Frequency", freq, 0.0, 10.0, 0.01)
add_slider("Kp", kp, 0.0, 100.0, 1.0)
add_slider("Kd", kd, 0.0, 5.0, 0.01)

ttk.Checkbutton(root, text="MIT Mode", variable=mode).pack(pady=10)

status = ttk.Label(root, text="")
status.pack()

def send_packet():
    packet = struct.pack(
        "<ffffI", # 4 floats + uint32
        amp.get(), # amplitude
        freq.get(), # frequency
        kp.get(), # kp
        kd.get(), # kd
        MIT_MODE if mode.get() else MENU_MODE, # mode
    )

    sock.sendto(packet, (UDP_IP, UDP_PORT))

    status.config(
        text=f"Sent: A={amp.get():.2f}  "
             f"F={freq.get():.2f}  "
             f"Kp={kp.get():.1f}  "
             f"Kd={kd.get():.2f}  "
             f"Mode={'MIT' if mode.get() else 'MENU'}"
    )

ttk.Button(root, text="Send Command", command=send_packet).pack(pady=15)
root.mainloop()
