import serial
import time
import math
import threading
import re

class RobotController:
    def __init__(self, port='/dev/ttyACM0', baudrate=115200):
        try:
            self.ser = serial.Serial(port, baudrate, timeout=0.1)
            print(f"[INFO] Terhubung ke {port} pada {baudrate} baud.")
        except serial.SerialException as e:
            print(f"[ERROR] Gagal membuka port: {e}")
            exit(1)

        # State Odometri Robot (Di-update otomatis dari data ACC Arduino)
        self.odom_x = 0.0  # Merepresentasikan Kumulatif FWD
        self.odom_y = 0.0  # Merepresentasikan Kumulatif STRF
        self.odom_theta_deg = 0.0

        # State Target saat ini (Untuk pengecekan wait_until_idle)
        self.target_x = 0.0
        self.target_y = 0.0
        self.target_theta_deg = 0.0

        # Setup background thread untuk membaca serial
        self.running = True
        self.read_thread = threading.Thread(target=self._read_serial_loop)
        self.read_thread.daemon = True
        self.read_thread.start()

    def _read_serial_loop(self):
        """Thread background yang sudah disesuaikan dengan printData() Arduino."""
        # Regex disesuaikan dengan: "ACC -> FWD: 0.000 STRF: 0.000 T: 0.00"
        pos_pattern = re.compile(r"ACC -> FWD:\s*([-\d.]+)\s*STRF:\s*([-\d.]+)\s*T:\s*([-\d.]+)")
       
        while self.running:
            if self.ser.in_waiting > 0:
                try:
                    line = self.ser.readline().decode('utf-8').strip()
                    match = pos_pattern.search(line)
                    if match:
                        self.odom_x = float(match.group(1))
                        self.odom_y = float(match.group(2))
                        self.odom_theta_deg = float(match.group(3))
                    else:
                        if line and not line.startswith("ACC ->"):
                            # Print pesan debug/log dari Arduino selain data telemetri
                            print(f"[ARDUINO]: {line}")
                except Exception:
                    pass
            time.sleep(0.01)

    def send_cmd(self, cmd_str):
        """Fungsi dasar untuk mengirim string ke serial."""
        self.ser.write((cmd_str + "\n").encode('utf-8'))

    # ==========================================
    # KONTROL AKTUATOR
    # ==========================================
    def set_servo(self, pin, angle):
        """Mengirim perintah V <pin> <angle>"""
        self.send_cmd(f"V {pin} {angle}")
       
    def set_pneumatics(self, front_state, back_state):
        """Mengirim perintah P <front> <back>"""
        front_val = 1 if front_state else 0
        back_val = 1 if back_state else 0
        self.send_cmd(f"P {front_val} {back_val}")
       
    def set_deadwheels(self, state):
        """Mengirim perintah W <1 atau 0>"""
        self.send_cmd(f"W {1 if state else 0}")
       
    def trigger_buzzer(self, duration_ms):
        """Mengirim perintah B <duration>"""
        self.send_cmd(f"B {duration_ms}")

    def e_stop(self):
        """Menghentikan robot secara darurat (Command 'S')."""
        self.send_cmd("S")
        print("[PY CMD] EMERGENCY STOP ACTIVATED")

    def zero_odom(self):
        """Mereset koordinat dan me-reset ESTOP (Command 'Z')."""
        self.send_cmd("Z")
        self.target_x = 0.0
        self.target_y = 0.0
        self.target_theta_deg = 0.0
        print("[PY CMD] Zero Odometry")

    # ==========================================
    # KONTROL KINEMATIK (SUDAH DISINKRONKAN)
    # ==========================================
    def move_relative(self, forward=0.0, left=0.0, turn_deg=0.0):
        """
        Mengirim delta pergerakan relatif langsung ke Arduino.
        Catatan arah kinematika roda Arduino:
        Maju = forward (+), Mundur = forward (-)
        Kanan = strafe (+), Kiri = strafe (-) -> Maka input 'left' dibalik menjadi negatif.
        """
        strafe_arduino = -left
       
        # Set target baru untuk dibaca oleh fungsi wait_until_idle
        self.target_x = self.odom_x + forward
        self.target_y = self.odom_y + strafe_arduino
        self.target_theta_deg = self.odom_theta_deg + turn_deg

        # Kirim perintah G ke Arduino dengan format derajat untuk parameter ke-3
        self.send_cmd(f"G {forward:.3f} {strafe_arduino:.3f} {turn_deg:.2f}")

    def wait_until_idle(self, dist_tol=0.02, angle_tol=2.0, timeout=15.0):
        """Mem-blokir alur kode Python sampai posisi lokal robot sinkron dengan target."""
        start_time = time.time()
        while time.time() - start_time < timeout:
            # Hitung error jarak di ruang translasi akumulatif
            dist_err = math.hypot(self.target_x - self.odom_x, self.target_y - self.odom_y)
           
            # Hitung selisih sudut terkecil
            angle_err = abs((self.target_theta_deg - self.odom_theta_deg + 180) % 360 - 180)

            if dist_err <= dist_tol and angle_err <= angle_tol:
                time.sleep(0.4) # Jeda penstabilan robot
                return True
            time.sleep(0.05)
           
        print("[WARNING] Timeout! Robot tidak mencapai target dalam batas waktu.")
        return False

    # ==========================================
    # KUMPULAN MACRO SEQUENCE
    # ==========================================
    def macro_M(self):
        """Sequence Macro M Sisi Python (Berjalan Paralel Tanpa Nabrak Logika C++)"""
        print("[MACRO-M] 1. Lowering Arm...")
        self.set_servo(pin=1, angle=113) # armDown = 113 sesuai config Arduino
        time.sleep(0.6)

        print("[MACRO-M] 2. Moving Left 0.70m & Back 1.20m...")
        self.move_relative(forward=-1.20, left=0.70)
        self.wait_until_idle()

        print("[MACRO-M] 3. Moving Back 20cm...")
        self.move_relative(forward=-0.20)
        self.wait_until_idle()

        print("[MACRO-M] 4. Moving Left 3cm...")
        self.move_relative(left=0.03)
        self.wait_until_idle()

        print("[MACRO-M] 5. Arrived! Closing Gripper...")
        self.set_servo(pin=0, angle=30) # gripClose = 30
        time.sleep(0.5)

        print("[MACRO-M] 6. Raising Arm Up...")
        self.set_servo(pin=1, angle=30) # armUp = 30
        time.sleep(0.6)

        print("[MACRO-M] 7. Moving Forward 0.5m...")
        self.move_relative(forward=0.50)
        self.wait_until_idle()

        print("[MACRO-M] 8. Forward complete. Rotating 180 Degrees...")
        time.sleep(1.0)
        self.move_relative(turn_deg=180.0)
        self.wait_until_idle()

        print("[MACRO-M] 9. ALL SEQUENCES COMPLETED SUCCESSFULLY!")
        self.trigger_buzzer(300)

    def macro_N(self):
        """Sequence Macro N Sisi Python"""
        print("[MACRO-N] 1. Extending BOTH pneumatics...")
        self.set_pneumatics(front_state=True, back_state=True)
        self.set_deadwheels(False)
        time.sleep(0.4)

        print("[MACRO-N] 2. Pneu Extend complete. Moving Forward 55cm...")
        self.move_relative(forward=0.50)
        self.wait_until_idle()

        print("[MACRO-N] 3. Arrived. Retracting FRONT pneumatic...")
        self.set_pneumatics(front_state=False, back_state=True)
        time.sleep(0.4)

        print("[MACRO-N] 4. Front Pneu Retract complete. Moving Forward 47cm...")
        self.move_relative(forward=0.47)
        self.wait_until_idle()

        print("[MACRO-N] 5. Arrived. Retracting BACK pneumatic...")
        self.set_pneumatics(front_state=False, back_state=False)
        time.sleep(0.4)

        print("[MACRO-N] 6. Back Pneu Retract complete. Moving Forward 17cm...")
        self.move_relative(forward=0.17)
        self.wait_until_idle()

        print("[MACRO-N] 7. SEQUENCE COMPLETED SUCCESSFULLY!")
        self.trigger_buzzer(300)

    def close(self):
        self.running = False
        self.read_thread.join()
        self.ser.close()

# Loop antar-muka terminal (Main Loop tetap sama)
if __name__ == "__main__":
    # Ganti port sesuai OS (misal 'COM3' di Windows atau '/dev/ttyACM0' di Linux/Raspberry Pi)
    robot = RobotController(port='/dev/ttyACM0', baudrate=115200)
    time.sleep(2)

    print("\n=========================================")
    print("--- Python Robot Master Controller Ready ---")
    print("=========================================")
   
    try:
        while True:
            cmd_input = input(">> ").strip().lower()
            if not cmd_input: continue
           
            parts = cmd_input.split()
            cmd = parts[0]
            val = float(parts[1]) if len(parts) > 1 else 0.0

            if cmd == 'f':   robot.move_relative(forward=val)
            elif cmd == 'b': robot.move_relative(forward=-val)
            elif cmd == 'l': robot.move_relative(left=val)
            elif cmd == 'r': robot.move_relative(left=-val)
            elif cmd == 'm': threading.Thread(target=robot.macro_M).start()
            elif cmd == 'n': threading.Thread(target=robot.macro_N).start()
            elif cmd == 'z': robot.zero_odom()
            elif cmd == 's': robot.e_stop()
            elif cmd == 'q': break
            else: print("[!] Command tidak dikenal")
    except KeyboardInterrupt:
        print("\nDihentikan.")
    finally:
        robot.close()
