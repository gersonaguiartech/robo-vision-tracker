import cv2
import numpy as np
import math
import time
import threading
import serial
import serial.tools.list_ports


class VisionTracker:
    """
    Motor de Visão Computacional para Robô 4WD (LIMIAR / ECOSHUB).
    Suporta 3 modos em tempo real:
      - 'linha': Seguidor de linha (limiarização adaptativa/inversa na região inferior)
      - 'cor': Rastreamento de objeto por máscara HSV (ex: alvo verde/laranja)
      - 'aruco': Deteção de marcadores fiduciais ArUco (DICT_4X4_50)
    """

    def __init__(self, camera_index=0, serial_port=None, baudrate=9600):
        self.camera_index = camera_index
        self.mode = "linha"  # 'linha' | 'cor' | 'aruco'
        self.target_color = "verde"  # 'verde' | 'laranja' | 'azul'
        self.running = False
        self.lock = threading.Lock()

        # Estado de telemetria
        self.telemetry = {
            "mode": self.mode,
            "target_color": self.target_color,
            "detected": False,
            "command": "PARAR",
            "angle_deg": 0.0,
            "offset_px": 0,
            "fps": 0.0,
            "serial_connected": False,
            "serial_port": serial_port or "Simulador (Sem Arduino)",
            "aruco_id": None,
            "last_packet": "S"
        }

        # Configuração opcional de porta serial (Arduino / L293D / L298N)
        self.ser = None
        if serial_port:
            self.connect_serial(serial_port, baudrate)

        # Detector ArUco (compatível com OpenCV 4.7+)
        try:
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters()
            self.aruco_detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
        except Exception:
            self.aruco_detector = None

        self.latest_jpeg = None
        self.cap = None

    def list_serial_ports(self):
        return [p.device for p in serial.tools.list_ports.comports()]

    def connect_serial(self, port, baudrate=9600):
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
            self.ser = serial.Serial(port, baudrate, timeout=0.05)
            time.sleep(1.5)  # Aguarda reset do Arduino Uno/Nano
            with self.lock:
                self.telemetry["serial_connected"] = True
                self.telemetry["serial_port"] = port
            return True, f"Conectado em {port}"
        except Exception as e:
            with self.lock:
                self.telemetry["serial_connected"] = False
                self.telemetry["serial_port"] = "Simulador (Sem Arduino)"
            return False, str(e)

    def set_mode(self, mode, color=None):
        with self.lock:
            if mode in ("linha", "cor", "aruco"):
                self.mode = mode
                self.telemetry["mode"] = mode
            if color in ("verde", "laranja", "azul"):
                self.target_color = color
                self.telemetry["target_color"] = color

    def _compute_steering(self, cx, cy, frame_w, frame_h):
        center_x = frame_w // 2
        offset_px = int(cx - center_x)
        dy = max(1, frame_h - cy)
        angle_deg = round(math.degrees(math.atan2(offset_px, dy)), 1)

        deadzone = int(frame_w * 0.08)
        if abs(offset_px) <= deadzone:
            cmd, packet = "CENTRO (FRENTE)", "F"
        elif offset_px < -deadzone:
            cmd, packet = "ESQUERDA", "L"
        else:
            cmd, packet = "DIREITA", "R"

        return offset_px, angle_deg, cmd, packet

    def _send_serial_packet(self, packet):
        if self.ser and self.ser.is_open:
            try:
                self.ser.write((packet + "\n").encode("ascii"))
            except Exception:
                with self.lock:
                    self.telemetry["serial_connected"] = False

    def _process_line(self, frame):
        h, w, _ = frame.shape
        roi_y = int(h * 0.55)
        roi = frame[roi_y:h, :]

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (7, 7), 0)
        _, thresh = cv2.threshold(blur, 95, 255, cv2.THRESH_BINARY_INV)

        contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.rectangle(frame, (0, roi_y), (w - 1, h - 1), (56, 189, 248), 2)

        if contours:
            largest = max(contours, key=cv2.contourArea)
            if cv2.contourArea(largest) > 600:
                M = cv2.moments(largest)
                if M["m00"] > 0:
                    cx = int(M["m10"] / M["m00"])
                    cy = int(M["m01"] / M["m00"]) + roi_y
                    shifted = largest + np.array([[[0, roi_y]]])
                    cv2.drawContours(frame, [shifted], -1, (16, 185, 129), 2)
                    return True, cx, cy, None
        return False, w // 2, h // 2, None

    def _process_color(self, frame, color_name):
        h, w, _ = frame.shape
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        ranges = {
            "verde": (np.array([35, 70, 50]), np.array([85, 255, 255])),
            "laranja": (np.array([5, 110, 90]), np.array([22, 255, 255])),
            "azul": (np.array([95, 80, 50]), np.array([130, 255, 255])),
        }
        low, high = ranges.get(color_name, ranges["verde"])
        mask = cv2.inRange(hsv, low, high)
        mask = cv2.erode(mask, None, iterations=2)
        mask = cv2.dilate(mask, None, iterations=2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            largest = max(contours, key=cv2.contourArea)
            if cv2.contourArea(largest) > 900:
                x, y, bw, bh = cv2.boundingRect(largest)
                cx, cy = x + bw // 2, y + bh // 2
                cv2.rectangle(frame, (x, y), (x + bw, y + bh), (249, 115, 22), 2)
                cv2.putText(frame, f"ALVO: {color_name.upper()}", (x, max(20, y - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (249, 115, 22), 2)
                return True, cx, cy, None
        return False, w // 2, h // 2, None

    def _process_aruco(self, frame):
        h, w, _ = frame.shape
        if self.aruco_detector is None:
            cv2.putText(frame, "ArUco indisponivel nesta versao OpenCV", (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            return False, w // 2, h // 2, None

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.aruco_detector.detectMarkers(gray)
        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            pts = corners[0][0]
            cx = int(np.mean(pts[:, 0]))
            cy = int(np.mean(pts[:, 1]))
            marker_id = int(ids[0][0])
            return True, cx, cy, marker_id
        return False, w // 2, h // 2, None

    def _generate_synthetic_frame(self, t):
        w, h = 640, 480
        frame = np.full((h, w, 3), (242, 240, 235), dtype=np.uint8)
        for gx in range(0, w, 40):
            cv2.line(frame, (gx, 0), (gx, h), (225, 222, 215), 1)
        for gy in range(0, h, 40):
            cv2.line(frame, (0, gy), (w, gy), (225, 222, 215), 1)

        cx = int(w / 2 + math.sin(t * 1.4) * 165)
        if self.mode == "linha":
            pts = np.array([
                [int(w / 2 + math.sin(t * 1.4) * 80), 220],
                [cx, 350],
                [int(w / 2 + math.sin(t * 1.4) * 120), 480]
            ], np.int32)
            cv2.polylines(frame, [pts], False, (25, 25, 30), 26)
        else:
            bgr_map = {"verde": (60, 180, 75), "laranja": (30, 115, 245), "azul": (235, 110, 40)}
            cv2.circle(frame, (cx, 250), 42, bgr_map.get(self.target_color, (60, 180, 75)), -1)

        cv2.putText(frame, "MODO SIMULACAO (Webcam nao detetada)", (16, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.58, (80, 80, 90), 2)
        return frame

    def start(self):
        if self.running:
            return
        self.running = True
        self.cap = cv2.VideoCapture(self.camera_index)
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        prev_time = time.time()
        while self.running:
            ok, frame = (self.cap.read() if self.cap and self.cap.isOpened() else (False, None))
            if not ok or frame is None:
                frame = self._generate_synthetic_frame(time.time())
            else:
                frame = cv2.resize(frame, (640, 480))

            h, w, _ = frame.shape
            with self.lock:
                current_mode = self.mode
                current_color = self.target_color

            if current_mode == "linha":
                detected, cx, cy, aruco_id = self._process_line(frame)
            elif current_mode == "cor":
                detected, cx, cy, aruco_id = self._process_color(frame, current_color)
            else:
                detected, cx, cy, aruco_id = self._process_aruco(frame)

            cv2.line(frame, (w // 2, 0), (w // 2, h), (150, 150, 160), 1)

            if detected:
                offset_px, angle_deg, cmd, packet = self._compute_steering(cx, cy, w, h)
                cv2.line(frame, (w // 2, h), (cx, cy), (37, 99, 235), 3)
                cv2.circle(frame, (cx, cy), 8, (225, 29, 72), -1)
            else:
                offset_px, angle_deg, cmd, packet = 0, 0.0, "BUSCANDO ALVO (PARAR)", "S"

            self._send_serial_packet(packet)

            now = time.time()
            fps = round(1.0 / max(0.001, now - prev_time), 1)
            prev_time = now

            with self.lock:
                self.telemetry.update({
                    "detected": detected,
                    "command": cmd,
                    "angle_deg": angle_deg,
                    "offset_px": offset_px,
                    "fps": fps,
                    "aruco_id": aruco_id,
                    "last_packet": packet
                })

            ret, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
            if ret:
                with self.lock:
                    self.latest_jpeg = buf.tobytes()

            time.sleep(0.02)

    def get_frame_jpeg(self):
        with self.lock:
            return self.latest_jpeg

    def get_telemetry(self):
        with self.lock:
            return dict(self.telemetry)
