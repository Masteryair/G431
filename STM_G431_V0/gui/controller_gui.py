import threading
import time
from collections import deque
import tkinter as tk
from tkinter import ttk, messagebox

import serial
from serial.tools import list_ports

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure


class MotorGui:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("B-G431B-ESC1 Motor Controller")

        self.ser = None
        self.reader_thread = None
        self.stop_reader = threading.Event()

        self.last_state = "0"
        self.last_state_name = "IDLE"
        self.last_fault = "0"
        self.last_pos = 0.0
        self.last_spd = 0.0
        self.last_ia = 0.0
        self.last_ib = 0.0
        self.last_ic = 0.0
        self.last_iq = 0.0
        self.last_id = 0.0
        self.last_vbus = 0.0

        self.plot_t = deque(maxlen=400)
        self.plot_iq = deque(maxlen=400)
        self.plot_pos = deque(maxlen=400)
        self.t0 = time.time()

        self._build_ui()
        self._refresh_ports()
        self._update_plot()

    def _build_ui(self):
        top = ttk.Frame(self.root, padding=10)
        top.pack(fill=tk.X)

        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value="115200")

        ttk.Label(top, text="Port").grid(row=0, column=0, sticky=tk.W)
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=20, state="readonly")
        self.port_combo.grid(row=0, column=1, padx=5)

        ttk.Button(top, text="Refresh", command=self._refresh_ports).grid(row=0, column=2, padx=5)

        ttk.Label(top, text="Baud").grid(row=0, column=3, sticky=tk.W)
        ttk.Entry(top, textvariable=self.baud_var, width=10).grid(row=0, column=4, padx=5)

        self.connect_btn = ttk.Button(top, text="Connect", command=self._toggle_connection)
        self.connect_btn.grid(row=0, column=5, padx=5)

        cmd = ttk.LabelFrame(self.root, text="Motion Commands", padding=10)
        cmd.pack(fill=tk.X, padx=10, pady=5)

        self.mode_var = tk.StringVar(value="POSITION")
        ttk.Label(cmd, text="Mode").grid(row=0, column=0, sticky=tk.W)
        ttk.Combobox(cmd, textvariable=self.mode_var, values=["TORQUE", "SPEED", "POSITION"], width=12, state="readonly").grid(row=0, column=1, padx=5)

        self.target_var = tk.StringVar(value="0.0")
        ttk.Label(cmd, text="Target").grid(row=0, column=2, sticky=tk.W)
        ttk.Entry(cmd, textvariable=self.target_var, width=10).grid(row=0, column=3, padx=5)

        self.max_speed_var = tk.StringVar(value="20.0")
        ttk.Label(cmd, text="Max Speed").grid(row=0, column=4, sticky=tk.W)
        ttk.Entry(cmd, textvariable=self.max_speed_var, width=10).grid(row=0, column=5, padx=5)

        self.max_accel_var = tk.StringVar(value="30.0")
        ttk.Label(cmd, text="Max Accel").grid(row=0, column=6, sticky=tk.W)
        ttk.Entry(cmd, textvariable=self.max_accel_var, width=10).grid(row=0, column=7, padx=5)

        ttk.Button(cmd, text="Enable", command=self._enable).grid(row=1, column=0, pady=8)
        ttk.Button(cmd, text="Apply", command=self._apply).grid(row=1, column=1, pady=8)
        ttk.Button(cmd, text="Stop", command=self._stop).grid(row=1, column=2, pady=8)
        ttk.Button(cmd, text="Clear Fault", command=self._clear_fault).grid(row=1, column=3, pady=8)

        status = ttk.LabelFrame(self.root, text="Telemetry", padding=10)
        status.pack(fill=tk.X, padx=10, pady=5)

        self.status_var = tk.StringVar(value="Disconnected")
        ttk.Label(status, textvariable=self.status_var, font=("Segoe UI", 10, "bold")).grid(row=0, column=0, columnspan=6, sticky=tk.W)

        self.pos_var = tk.StringVar(value="0.0")
        self.spd_var = tk.StringVar(value="0.0")
        self.iq_var = tk.StringVar(value="0.0")
        self.id_var = tk.StringVar(value="0.0")
        self.vbus_var = tk.StringVar(value="0.0")
        self.ia_var = tk.StringVar(value="0.0")
        self.ib_var = tk.StringVar(value="0.0")
        self.ic_var = tk.StringVar(value="0.0")

        ttk.Label(status, text="Position").grid(row=1, column=0, sticky=tk.W)
        ttk.Label(status, textvariable=self.pos_var).grid(row=1, column=1, sticky=tk.W)
        ttk.Label(status, text="Speed").grid(row=1, column=2, sticky=tk.W)
        ttk.Label(status, textvariable=self.spd_var).grid(row=1, column=3, sticky=tk.W)
        ttk.Label(status, text="Iq").grid(row=1, column=4, sticky=tk.W)
        ttk.Label(status, textvariable=self.iq_var).grid(row=1, column=5, sticky=tk.W)

        ttk.Label(status, text="Id").grid(row=2, column=0, sticky=tk.W)
        ttk.Label(status, textvariable=self.id_var).grid(row=2, column=1, sticky=tk.W)
        ttk.Label(status, text="Vbus").grid(row=2, column=2, sticky=tk.W)
        ttk.Label(status, textvariable=self.vbus_var).grid(row=2, column=3, sticky=tk.W)
        ttk.Label(status, text="Ia").grid(row=2, column=4, sticky=tk.W)
        ttk.Label(status, textvariable=self.ia_var).grid(row=2, column=5, sticky=tk.W)

        ttk.Label(status, text="Ib").grid(row=3, column=0, sticky=tk.W)
        ttk.Label(status, textvariable=self.ib_var).grid(row=3, column=1, sticky=tk.W)
        ttk.Label(status, text="Ic").grid(row=3, column=2, sticky=tk.W)
        ttk.Label(status, textvariable=self.ic_var).grid(row=3, column=3, sticky=tk.W)

        log_box = ttk.LabelFrame(self.root, text="Controller Events", padding=8)
        log_box.pack(fill=tk.BOTH, expand=False, padx=10, pady=5)
        self.event_text = tk.Text(log_box, height=6, wrap=tk.NONE)
        self.event_text.pack(fill=tk.BOTH, expand=True)
        self.event_text.configure(state=tk.DISABLED)

        fig = Figure(figsize=(9, 3.8), dpi=100)
        self.ax_iq = fig.add_subplot(121)
        self.ax_pos = fig.add_subplot(122)
        self.ax_iq.set_title("Iq")
        self.ax_pos.set_title("Position")
        self.ax_iq.grid(True)
        self.ax_pos.grid(True)

        self.line_iq, = self.ax_iq.plot([], [], lw=1.5)
        self.line_pos, = self.ax_pos.plot([], [], lw=1.5)

        canvas = FigureCanvasTkAgg(fig, master=self.root)
        canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True, padx=10, pady=5)
        self.canvas = canvas

    def _refresh_ports(self):
        ports = [p.device for p in list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def _toggle_connection(self):
        if self.ser is None:
            self._connect()
        else:
            self._disconnect()

    def _connect(self):
        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror("Error", "Select a serial port")
            return

        baud = int(self.baud_var.get().strip())
        self.ser = serial.Serial(port, baudrate=baud, timeout=0.05)

        self.stop_reader.clear()
        self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.reader_thread.start()

        self.connect_btn.configure(text="Disconnect")
        self.status_var.set(f"Connected: {port}")

    def _disconnect(self):
        self.stop_reader.set()
        if self.reader_thread is not None:
            self.reader_thread.join(timeout=0.4)
        self.reader_thread = None

        if self.ser is not None:
            self.ser.close()
        self.ser = None

        self.connect_btn.configure(text="Connect")
        self.status_var.set("Disconnected")

    def _send(self, line: str):
        if self.ser is None:
            return
        self.ser.write((line + "\n").encode("utf-8"))

    def _enable(self):
        self._send("ENABLE 1")

    def _apply(self):
        mode = self.mode_var.get().strip().upper()
        target = self.target_var.get().strip()
        max_speed = self.max_speed_var.get().strip()
        max_accel = self.max_accel_var.get().strip()

        self._send(f"MODE {mode}")
        self._send(f"LIMIT_SPEED {max_speed}")
        self._send(f"LIMIT_ACCEL {max_accel}")

        if mode == "TORQUE":
            self._send(f"TORQUE {target}")
        elif mode == "SPEED":
            self._send(f"SPEED {target}")
        else:
            self._send(f"POSITION {target}")

    def _stop(self):
        self._send("STOP")

    def _clear_fault(self):
        self._send("CLEAR_FAULT")

    def _reader_loop(self):
        while not self.stop_reader.is_set():
            if self.ser is None:
                return
            try:
                raw = self.ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="ignore").strip()
                if line.startswith("TEL "):
                    self._handle_telemetry(line)
                elif line.startswith("EVT "):
                    self.root.after(0, lambda msg=line: self._append_event(msg))
            except Exception:
                self.root.after(0, lambda: self.status_var.set("Serial read error"))
                return

    def _append_event(self, msg: str):
        self.event_text.configure(state=tk.NORMAL)
        self.event_text.insert(tk.END, msg + "\n")
        self.event_text.see(tk.END)
        self.event_text.configure(state=tk.DISABLED)

    def _handle_telemetry(self, line: str):
        fields = {}
        for part in line.split()[1:]:
            if "=" in part:
                k, v = part.split("=", 1)
                fields[k] = v

        self.last_state = fields.get("state", self.last_state)
        self.last_state_name = fields.get("state_name", self.last_state_name)
        self.last_fault = fields.get("fault", self.last_fault)
        self.last_pos = float(fields.get("pos", self.last_pos))
        self.last_spd = float(fields.get("spd", self.last_spd))
        self.last_ia = float(fields.get("ia", self.last_ia))
        self.last_ib = float(fields.get("ib", self.last_ib))
        self.last_ic = float(fields.get("ic", self.last_ic))
        self.last_id = float(fields.get("id", self.last_id))
        self.last_iq = float(fields.get("iq", self.last_iq))
        self.last_vbus = float(fields.get("vbus", self.last_vbus))

        t = time.time() - self.t0
        self.plot_t.append(t)
        self.plot_iq.append(self.last_iq)
        self.plot_pos.append(self.last_pos)

        self.root.after(0, self._update_labels)

    def _update_labels(self):
        self.status_var.set(f"state={self.last_state_name}({self.last_state}) fault={self.last_fault}")
        self.pos_var.set(f"{self.last_pos:.4f}")
        self.spd_var.set(f"{self.last_spd:.4f}")
        self.iq_var.set(f"{self.last_iq:.4f}")
        self.id_var.set(f"{self.last_id:.4f}")
        self.vbus_var.set(f"{self.last_vbus:.3f}")
        self.ia_var.set(f"{self.last_ia:.4f}")
        self.ib_var.set(f"{self.last_ib:.4f}")
        self.ic_var.set(f"{self.last_ic:.4f}")

    def _update_plot(self):
        if len(self.plot_t) > 2:
            xs = list(self.plot_t)
            self.line_iq.set_data(xs, list(self.plot_iq))
            self.line_pos.set_data(xs, list(self.plot_pos))

            self.ax_iq.set_xlim(xs[0], xs[-1])
            self.ax_pos.set_xlim(xs[0], xs[-1])

            iq_min = min(self.plot_iq)
            iq_max = max(self.plot_iq)
            if iq_min == iq_max:
                iq_min -= 1.0
                iq_max += 1.0
            self.ax_iq.set_ylim(iq_min - 0.2, iq_max + 0.2)

            pos_min = min(self.plot_pos)
            pos_max = max(self.plot_pos)
            if pos_min == pos_max:
                pos_min -= 1.0
                pos_max += 1.0
            self.ax_pos.set_ylim(pos_min - 0.2, pos_max + 0.2)

            self.canvas.draw_idle()

        self.root.after(100, self._update_plot)


def main():
    root = tk.Tk()
    app = MotorGui(root)

    def on_close():
        app._disconnect()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()


if __name__ == "__main__":
    main()
