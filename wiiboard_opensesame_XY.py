from wiiboard import Wiiboard, EXTENSION_8BYTES, INPUT_STATUS, INPUT_READ_DATA, TOP_RIGHT, BOTTOM_RIGHT, TOP_LEFT, BOTTOM_LEFT
import bluetooth
import select
import time
import csv
from datetime import datetime
import socket
import threading

# Dimensions physiques du plateau Wii Balance Board (en mm)
BOARD_WIDTH_MM  = 433   # axe gauche-droite (X)
BOARD_HEIGHT_MM = 238   # axe avant-arrière (Y)

def b2i(b):
    return int.from_bytes(b, byteorder='big')


class MyWiiboard(Wiiboard):
    def __init__(self):
        self.controlsocket = bluetooth.BluetoothSocket(bluetooth.L2CAP)
        self.receivesocket  = bluetooth.BluetoothSocket(bluetooth.L2CAP)
        self.calibration    = [[1e4, 1e4, 1e4, 1e4] for _ in range(3)]
        self.calibration_requested = False
        self.light_state    = False
        self.button_down    = False
        self.battery        = 0.0
        self.running        = True
        self.last_keepalive_time = 0
        self.mass_count     = 0

        # Tare
        self.tare_values      = {'top_right': 0, 'bottom_right': 0, 'top_left': 0, 'bottom_left': 0}
        self.tare_samples     = []
        self.is_tared         = False
        self.tare_sample_count = 20

        # Enregistrement CSV
        self.start_time    = None
        self.csv_file      = None
        self.csv_writer    = None
        self.data_recording = False

        # Marqueurs OpenSesame
        self.current_condition  = "repos"
        self.current_trial      = 0
        self.current_bloc       = 0
        self.marker_socket      = None
        self.marker_thread      = None
        self.marker_running     = False

    # ------------------------------------------------------------------
    # Serveur de marqueurs
    # ------------------------------------------------------------------
    def start_marker_server(self, port=12345):
        self.marker_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.marker_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.marker_socket.bind(('localhost', port))
        self.marker_socket.listen(1)
        self.marker_running = True
        print(f"✓ Serveur de marqueurs démarré sur port {port}")
        print("En attente de connexion d'OpenSesame...\n")
        self.marker_thread = threading.Thread(target=self._marker_listener, daemon=True)
        self.marker_thread.start()

    def _marker_listener(self):
        conn, addr = self.marker_socket.accept()
        print(f"✓ OpenSesame connecté depuis {addr}\n")
        while self.marker_running:
            try:
                data = conn.recv(1024).decode('utf-8').strip()
                if data:
                    # Format: "TRIAL:15;BLOC:2;CONDITION:faire_droit"
                    parts = data.split(';')
                    for part in parts:
                        if ':' in part:
                            key, value = part.split(':', 1)
                            if key == 'TRIAL':
                                self.current_trial = int(value)
                            elif key == 'BLOC':
                                self.current_bloc = int(value)
                            elif key == 'CONDITION':
                                self.current_condition = value
                    print(f"[MARQUEUR] Trial {self.current_trial} | Bloc {self.current_bloc} | Condition: {self.current_condition}")
            except:
                break
        conn.close()

    def stop_marker_server(self):
        self.marker_running = False
        if self.marker_socket:
            self.marker_socket.close()

    # ------------------------------------------------------------------
    # Connexion
    # ------------------------------------------------------------------
    def connect(self, address):
        print(f"Connexion à {address}...")
        self.controlsocket.connect((address, 0x11))
        self.receivesocket.connect((address, 0x13))
        print("Demande calibration...")
        self.send(b'\x17', b"\x04\xA4\x00\x24\x00\x18")
        self.calibration_requested = True
        print("Connexion extension...")
        self.send(b'\x16', b"\x04\xA4\x00\x40\x00")
        print("Activation reporting...")
        self.reporting()
        self.last_keepalive_time = time.time()
        print("Demande statut...")
        self.status()
        self.light(1)
        print("✓ Connexion complète!\n")

    # ------------------------------------------------------------------
    # Enregistrement CSV
    # ------------------------------------------------------------------
    def start_recording(self, participant_id="participant"):
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename  = f"wiiboard_{participant_id}_{timestamp}.csv"
        self.csv_file   = open(filename, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            'temps_sec',
            'trial', 'bloc', 'condition',
            'top_right_kg', 'top_left_kg', 'bottom_right_kg', 'bottom_left_kg',
            'total_kg',
            'cop_x_mm', 'cop_y_mm',
            'cop_x_pct', 'cop_y_pct',
            'mouvement'
        ])
        self.start_time     = time.time()
        self.data_recording = True
        print(f"✓ Enregistrement démarré: {filename}\n")
        return filename

    def stop_recording(self):
        if self.csv_file:
            self.csv_file.close()
            self.data_recording = False
            print("\n✓ Enregistrement terminé!")

    # ------------------------------------------------------------------
    # Traitement des données capteurs
    # ------------------------------------------------------------------
    def get_mass(self, data):
        return {
            'top_right':    self.calc_mass(b2i(data[0:2]), TOP_RIGHT),
            'bottom_right': self.calc_mass(b2i(data[2:4]), BOTTOM_RIGHT),
            'top_left':     self.calc_mass(b2i(data[4:6]), TOP_LEFT),
            'bottom_left':  self.calc_mass(b2i(data[6:8]), BOTTOM_LEFT),
        }

    def perform_tare(self):
        if len(self.tare_samples) < self.tare_sample_count:
            return False
        avg = lambda key: sum(s[key] for s in self.tare_samples) / len(self.tare_samples)
        self.tare_values = {
            'top_right':    avg('top_right'),
            'bottom_right': avg('bottom_right'),
            'top_left':     avg('top_left'),
            'bottom_left':  avg('bottom_left'),
        }
        print(f"\n✓ TARE EFFECTUÉE:")
        for k, v in self.tare_values.items():
            print(f"  Offset {k}: {v:.2f} kg")
        print(f"  Total offset: {sum(self.tare_values.values()):.2f} kg\n")
        self.is_tared   = True
        self.tare_samples = []
        return True

    def apply_tare(self, mass):
        if not self.is_tared:
            return mass
        return {k: max(0, mass[k] - self.tare_values[k]) for k in mass}

    def calculate_cop(self, mass):
        """
        Retourne le CoP en mm (origine = centre du plateau) et en %.
        Convention :
          X positif → droite du participant
          Y positif → arrière du participant
        Capteurs : top = avant, bottom = arrière, left = gauche, right = droite.
        """
        total = sum(mass.values())
        if total < 0.5:
            return 0.0, 0.0, 0.0, 0.0

        left  = mass['top_left']  + mass['bottom_left']
        right = mass['top_right'] + mass['bottom_right']
        front = mass['top_left']  + mass['top_right']
        back  = mass['bottom_left'] + mass['bottom_right']

        # Pourcentage : [-100 ; +100]
        cop_x_pct = ((right - left) / total) * 100.0
        cop_y_pct = ((back - front) / total) * 100.0

        # Millimètres (demi-largeur/hauteur * ratio)
        cop_x_mm = (cop_x_pct / 100.0) * (BOARD_WIDTH_MM  / 2.0)
        cop_y_mm = (cop_y_pct / 100.0) * (BOARD_HEIGHT_MM / 2.0)

        return cop_x_mm, cop_y_mm, cop_x_pct, cop_y_pct

    def detect_movement(self, mass):
        total = sum(mass.values())
        if total < 1.0:
            return None
        left  = mass['top_left']  + mass['bottom_left']
        right = mass['top_right'] + mass['bottom_right']
        delta_lr  = left - right
        threshold = 0.02 * total
        if delta_lr > threshold:
            return 'GAUCHE'
        elif delta_lr < -threshold:
            return 'DROITE'
        else:
            return 'STABLE'

    # ------------------------------------------------------------------
    # Boucle principale
    # ------------------------------------------------------------------
    def loop(self):
        print("Démarrage de la boucle de réception...\n")
        while self.running and self.receivesocket:
            if time.time() - self.last_keepalive_time > 2.5:
                self.status()
                self.last_keepalive_time = time.time()

            ready = select.select([self.receivesocket], [], [], 0.5)
            if ready[0]:
                try:
                    data = self.receivesocket.recv(25)
                except bluetooth.BluetoothError as e:
                    print(f"\n❌ Erreur Bluetooth: {e}")
                    break
                except Exception as e:
                    print(f"\n❌ Erreur inattendue: {e}")
                    break

                if len(data) < 2:
                    continue

                input_type = data[1:2]
                if input_type == INPUT_STATUS:
                    self.battery    = b2i(data[7:9]) / 200.0
                    self.light_state = (data[4] & 0x10) == 0x10
                    self.on_status()

                elif input_type == INPUT_READ_DATA:
                    if self.calibration_requested:
                        length   = b2i(data[4:5]) // 16 + 1
                        cal_data = data[7:7 + length]
                        def cal(d):
                            return [b2i(d[j:j+2]) for j in [0, 2, 4, 6]]
                        if length == 16:
                            self.calibration = [cal(cal_data[0:8]), cal(cal_data[8:16]), [10000]*4]
                        elif length < 16:
                            self.calibration[2] = cal(cal_data[0:8])
                            self.calibration_requested = False
                            self.on_calibrated()

                elif input_type == EXTENSION_8BYTES:
                    button_state = b2i(data[2:4])
                    self.check_button(button_state)
                    mass_data = self.get_mass(data[4:12])
                    self.on_mass(mass_data)

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def on_mass(self, mass):
        # Phase de tare
        if not self.is_tared:
            self.tare_samples.append(mass)
            print(f"[TARE] Échantillon {len(self.tare_samples)}/{self.tare_sample_count}...", end='\r')
            if self.perform_tare():
                print("\n>>> TARE TERMINÉE! Prêt pour l'expérience! <<<\n")
            return

        mass_tared = self.apply_tare(mass)
        total      = sum(mass_tared.values())

        if total < 1.0:
            self.mass_count += 1
            if self.mass_count % 20 == 0:
                print(f"[INFO] En attente... ({self.mass_count} mesures)")
            return

        self.mass_count = 0
        cop_x_mm, cop_y_mm, cop_x_pct, cop_y_pct = self.calculate_cop(mass_tared)
        movement = self.detect_movement(mass_tared)

        if self.data_recording and self.start_time:
            elapsed = time.time() - self.start_time
            self.csv_writer.writerow([
                f"{elapsed:.3f}",
                self.current_trial,
                self.current_bloc,
                self.current_condition,
                f"{mass_tared['top_right']:.3f}",
                f"{mass_tared['top_left']:.3f}",
                f"{mass_tared['bottom_right']:.3f}",
                f"{mass_tared['bottom_left']:.3f}",
                f"{total:.3f}",
                f"{cop_x_mm:.2f}",
                f"{cop_y_mm:.2f}",
                f"{cop_x_pct:.2f}",
                f"{cop_y_pct:.2f}",
                movement if movement else ''
            ])

        # Affichage console allégé
        if self.mass_count % 5 == 0:
            print(
                f"[B{self.current_bloc}-T{self.current_trial:02d}] "
                f"{self.current_condition:25s} | "
                f"Total: {total:5.1f} kg | "
                f"CoP X:{cop_x_mm:+7.1f} mm ({cop_x_pct:+5.1f}%) "
                f"Y:{cop_y_mm:+7.1f} mm ({cop_y_pct:+5.1f}%) | "
                f"{movement if movement else 'N/A':>7}"
            )

    def on_calibrated(self):
        print("\n✓✓✓ CALIBRATION TERMINÉE ✓✓✓")
        print(f"Collecte de {self.tare_sample_count} échantillons pour la tare...")
        print("GARDEZ LA BALANCE VIDE!\n")
        self.light(1)

    def on_status(self):
        self.reporting()
        self.light(1)


# ========== POINT D'ENTRÉE ==========
wii_address = "00:1E:35:F8:6D:DC"

print("="*70)
print("EXPÉRIENCE WII BALANCE BOARD + OPENSESAME")
print("="*70)
print("\nINSTRUCTIONS:")
print("1. Balance VIDE")
print("2. Appuyez sur SYNC sur la balance")
print("3. Appuyez sur ENTRÉE ici")
print("4. NE TOUCHEZ PAS pendant la tare (2-3 sec)")
print("5. Lancez OpenSesame APRÈS que ce script soit prêt")
print("="*70)

participant_id = input("\nID Participant (ex: P001): ").strip()
if not participant_id:
    participant_id = "participant"

input("\nAppuyez sur ENTRÉE pour continuer...")

board = MyWiiboard()

try:
    board.connect(wii_address)
    board.start_marker_server(port=12345)
    print("\n>>> Attendez la fin de la tare... <<<\n")
    time.sleep(3)
    filename = board.start_recording(participant_id)
    print(f"Les données seront sauvegardées dans: {filename}")
    print("\n>>> PRÊT! Lancez maintenant OpenSesame! <<<\n")
    board.loop()

except KeyboardInterrupt:
    print("\n\nArrêt par l'utilisateur (Ctrl+C).")
except Exception as e:
    print(f"\n❌ Erreur critique: {e}")
    import traceback
    traceback.print_exc()
finally:
    board.stop_marker_server()
    board.stop_recording()
    board.close()
    print("Déconnecté.")
