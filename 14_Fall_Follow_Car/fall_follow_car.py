"""
樹莓派 5｜跌倒偵測 + 視覺跟隨小車（整合版）

功能：
1. YOLO-pose + ByteTrack：鎖定特定人跟隨／跌倒（路人不觸發）
2. ESP32-UWB 距離 + 1×VL53L0X 正前避障（O:mm）
3. 確認跌倒 → 緊急煞停 X + LINE
4. 網頁：跟隨／跌倒開關、鎖定目標、手動遙控、UWB／正前 ToF
"""

from __future__ import annotations

import os
import re
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import serial
from dotenv import load_dotenv
from flask import Flask, Response, jsonify, render_template_string, request, send_file
from ultralytics import YOLO

BASE_DIR = Path(__file__).resolve().parent
load_dotenv(BASE_DIR / '.env')
import line_media as fall  # noqa: E402

APP_VERSION = 'fall-follow-2026-11-30-lost-bias'

# --- 硬體 / 網路 ---
CAMERA_INDEX = int(os.getenv('CAMERA_INDEX', '0'))
HOST = os.getenv('HOST', '0.0.0.0')
PORT = int(os.getenv('PORT', '5001'))

UWB_SERIAL_PORT = os.getenv('UWB_SERIAL_PORT', '/dev/ttyUSB0').strip()
UWB_BAUD = int(os.getenv('UWB_BAUD', '115200'))
# LINE 官方帳號加入連結（例：https://line.me/R/ti/p/@xxxx）
LINE_OA_URL = os.getenv('LINE_OA_URL', '').strip()

_motor_port_raw = os.getenv('MOTOR_SERIAL_PORT', 'uwb').strip()
_pi5_trap = {'/dev/serial0', '/dev/ttyama0', '/dev/ttyama10', 'serial0', 'ttyama0'}
if _motor_port_raw.lower() in {'', 'uwb', 'same', 'auto'} or _motor_port_raw.lower() in _pi5_trap:
  if _motor_port_raw and _motor_port_raw.lower() not in {'', 'uwb', 'same', 'auto'}:
    print(
        f'⚠️ MOTOR_SERIAL_PORT={_motor_port_raw} 在無 USB-TTL 架構下不可靠，'
        f'改走 UWB USB 轉發 ({UWB_SERIAL_PORT})'
    )
  MOTOR_SERIAL_PORT = UWB_SERIAL_PORT
else:
  MOTOR_SERIAL_PORT = _motor_port_raw
MOTOR_BAUD = int(
    os.getenv(
        'MOTOR_BAUD',
        str(UWB_BAUD if MOTOR_SERIAL_PORT == UWB_SERIAL_PORT else 9600),
    )
)
MOTOR_VIA_UWB = MOTOR_SERIAL_PORT == UWB_SERIAL_PORT

# --- 跟隨參數 ---
START_DIST = float(os.getenv('START_DIST', '2.7'))
STOP_DIST = float(os.getenv('STOP_DIST', '2.5'))
# UWB 若偏大（實際更近），設負值校正，例如 -0.8
UWB_DIST_OFFSET_M = float(os.getenv('UWB_DIST_OFFSET_M', '0'))
# 正前 ToF 近於此 mm 也禁止 F（UWB 偏大時保命；VL53 有效約 2m 內）
FOLLOW_TOF_STOP_MM = int(os.getenv('FOLLOW_TOF_STOP_MM', '1600'))
# ===== 置中優先：人在畫面內先慢速轉到中央，再談前進 =====
# 外側灰線＝DEADZONE（偏出才開始轉）；內側黑線＝EXIT（進入就停轉，防過衝）
CENTER_DEADZONE = float(os.getenv('CENTER_DEADZONE', '0.30'))  # 外側：超過才開始微轉
CENTER_EXIT = float(os.getenv('CENTER_EXIT', '0.22'))  # 內側：轉的時候進這條就停
FORWARD_OFFSET_MAX = float(os.getenv('FORWARD_OFFSET_MAX', '0.18'))
FEET_DEADZONE_SCALE = float(os.getenv('FEET_DEADZONE_SCALE', '1.15'))
FORWARD_AFTER_TURN_SECONDS = float(os.getenv('FORWARD_AFTER_TURN_SECONDS', '0.40'))
# 平滑太重會讓過衝後 last_seen 還停在舊側
OFFSET_SMOOTH = float(os.getenv('OFFSET_SMOOTH', '0.35'))
CONT_TURN_MAX_SECONDS = float(os.getenv('CONT_TURN_MAX_SECONDS', '1.20'))
CONT_SETTLE_SECONDS = float(os.getenv('CONT_SETTLE_SECONDS', '0.35'))
EXIT_SIDE_ENTER = float(os.getenv('EXIT_SIDE_ENTER', '0.16'))
SOFT_LOCK_WHEN_VISIBLE = os.getenv('SOFT_LOCK_WHEN_VISIBLE', '1').strip() not in {
    '0',
    'false',
    'False',
}
OFFSET_SIGN = float(os.getenv('OFFSET_SIGN', '1'))  # 鏡像鏡頭改 -1
# pulse：轉 1s → 停 1s 看骨架／確認黑框內是否指定人 → 不是再轉
TURN_MODE = os.getenv('TURN_MODE', 'pulse').strip().lower() or 'pulse'
TURN_BURST_SECONDS = float(os.getenv('TURN_BURST_SECONDS', '1.0'))
TURN_SETTLE_SECONDS = float(os.getenv('TURN_SETTLE_SECONDS', '1.0'))
STEER_MIN_HOLD_SECONDS = float(os.getenv('STEER_MIN_HOLD_SECONDS', '0.12'))
FOLLOW_SETTLE_SECONDS = float(os.getenv('FOLLOW_SETTLE_SECONDS', '0.8'))
AIM_FEET = os.getenv('AIM_FEET', '1').strip() not in {'0', 'false', 'False'}
# 只見下半身／腳仍在畫面 → 不左右偏轉；腳出畫才往離開方向微轉
FEET_INFRAME_NO_TURN = os.getenv('FEET_INFRAME_NO_TURN', '1').strip() not in {
    '0',
    'false',
    'False',
}
FEET_EXIT_BIAS_SECONDS = float(os.getenv('FEET_EXIT_BIAS_SECONDS', '2.0'))
KP_AIM_CONF = float(os.getenv('KP_AIM_CONF', '0.18'))
KP_FEET_CONF = float(os.getenv('KP_FEET_CONF', '0.12'))
YOLO_CONF = float(os.getenv('YOLO_CONF', '0.20'))  # 略降，模糊時較易仍抓到人
UWB_STALE_SECONDS = float(os.getenv('UWB_STALE_SECONDS', '1.0'))
TOF_STALE_SECONDS = float(os.getenv('TOF_STALE_SECONDS', '1.0'))
CMD_INTERVAL_SECONDS = float(os.getenv('CMD_INTERVAL_SECONDS', '0.12'))
CMD_HEARTBEAT_SECONDS = float(os.getenv('CMD_HEARTBEAT_SECONDS', '0.8'))
# 預設 640x480（Pi 較穩）；可在 .env 改
FRAME_WIDTH = int(os.getenv('FRAME_WIDTH', '640'))
FRAME_HEIGHT = int(os.getenv('FRAME_HEIGHT', '480'))
YOLO_IMGSZ = int(os.getenv('YOLO_IMGSZ', '320'))
STOP_FOLLOW_ON_FALL = os.getenv('STOP_FOLLOW_ON_FALL', '1').strip() not in {'0', 'false', 'False'}
ENABLE_GESTURE_LOCK = os.getenv('ENABLE_GESTURE_LOCK', '1').strip() not in {'0', 'false', 'False'}
GESTURE_LOCK_SECONDS = float(os.getenv('GESTURE_LOCK_SECONDS', '1.2'))
# HSV：放寬角度／模糊時仍認回同一人（模板仍是鎖定當下的衣物色）
HSV_REID_THRESHOLD = float(os.getenv('HSV_REID_THRESHOLD', '0.48'))
HSV_REID_REACQUIRE = float(os.getenv('HSV_REID_REACQUIRE', '0.30'))
HSV_REID_MARGIN = float(os.getenv('HSV_REID_MARGIN', '0.06'))
HSV_ID_VERIFY = float(os.getenv('HSV_ID_VERIFY', '0.25'))
# 鎖定 ID 還在畫面時：外觀再差也先黏住（避免路人搶鎖）
LOCK_STICKY_ID = os.getenv('LOCK_STICKY_ID', '1').strip() not in {'0', 'false', 'False'}
# 指定人被擋住／丟 ID 後，多久內禁止改認別人（模糊掉幀先撐住）
LOCK_MISS_GRACE_SECONDS = float(os.getenv('LOCK_MISS_GRACE_SECONDS', '2.5'))
# 重認時：離上次位置太遠的人扣分（路人橫切中央也不該贏）
LOCK_POS_PENALTY = float(os.getenv('LOCK_POS_PENALTY', '0.65'))
# 相容舊 .env 名稱（若仍寫 HSV_REID_SEARCH 則當重認門檻用）
_hsv_search_legacy = os.getenv('HSV_REID_SEARCH', '').strip()
if _hsv_search_legacy:
  try:
    HSV_REID_REACQUIRE = float(_hsv_search_legacy)
  except ValueError:
    pass
LOST_GRACE_SECONDS = float(os.getenv('LOST_GRACE_SECONDS', '0.35'))
# 丟失目標：往最後方向 L/R 微轉（不自轉）；轉→停看骨架→確認指定人
SEARCH_BIAS_SECONDS = float(os.getenv('SEARCH_BIAS_SECONDS', '8.0'))
LOST_BIAS_BURST_SECONDS = float(os.getenv('LOST_BIAS_BURST_SECONDS', '1.0'))
LOST_BIAS_SETTLE_SECONDS = float(os.getenv('LOST_BIAS_SETTLE_SECONDS', '1.0'))
LOST_SPIN_DIRECT = os.getenv('LOST_SPIN_DIRECT', '0').strip() not in {'0', 'false', 'False'}
# （舊自轉參數保留相容，預設不再用於丟失搜尋）
Z_TIMEOUT_SECONDS = float(os.getenv('Z_TIMEOUT_SECONDS', '5.0'))
SEARCH_SPIN_BURST_SECONDS = float(os.getenv('SEARCH_SPIN_BURST_SECONDS', '1.0'))
SEARCH_SPIN_SETTLE_SECONDS = float(os.getenv('SEARCH_SPIN_SETTLE_SECONDS', '0.70'))
SEARCH_SPIN_FLIP_SECONDS = float(os.getenv('SEARCH_SPIN_FLIP_SECONDS', '2.2'))
STUCK_SECONDS = float(os.getenv('STUCK_SECONDS', '4.0'))
STUCK_DIST_EPS = float(os.getenv('STUCK_DIST_EPS', '0.15'))
AVOID_MM = int(os.getenv('AVOID_MM', '450'))
TRACKER_CFG = os.getenv('TRACKER_CFG', 'bytetrack.yaml').strip() or 'bytetrack.yaml'

DIST_LINE_RE = re.compile(r'D:\s*([0-9]+(?:\.[0-9]+)?)', re.IGNORECASE)
DIST_LEGACY_RE = re.compile(r'\[CAR\]\s*([0-9]+(?:\.[0-9]+)?)\s*m', re.IGNORECASE)
# 單顆正前：O:320 ；相容舊四顆格式時取第 2 欄（正前）
TOF_LINE_RE = re.compile(r'O:\s*(\d+)(?:\s*,\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+))?', re.IGNORECASE)
TOF_LABEL = '正前'

app = Flask(__name__)

state_lock = threading.Lock()
is_following = False
is_detecting = False
fall_start_time: float | None = None
last_alert_time = 0.0
active_event = None
fall_status = 'fall OFF'
fall_suspect_elapsed = 0.0
fall_alert_active = False
fall_alert_ts = ''
latest_distance: float | None = None
last_distance_time = 0.0
latest_tof_mm = 8190
last_tof_time = 0.0
latest_cmd = 'S'
latest_status = '待機'
person_offset = 0.0
person_seen = False
was_forward = False
latest_jpeg: bytes | None = None
jpeg_lock = threading.Lock()
control_stop = threading.Event()
last_buffer_time = 0.0

# --- 特定人鎖定 ---
locked_target_id: int | None = None
locked_target_hist: np.ndarray | None = None
lock_request_center = False
gesture_raise_since: dict[int, float] = {}
manual_cmd: str | None = None
manual_cmd_until = 0.0

# --- 跟隨復原／正前避障狀態 ---
last_seen_offset = 0.0
last_bias_dir: str | None = None  # 'L' | 'R'：人往哪側離開
last_center_cmd: str | None = None  # 最近一次置中 L/R（判過衝用）
# 指定人明確在左／右；若之後沒回中間就出畫 → 判定往該側離開
person_clear_side: str | None = None  # 'L' | 'R'
person_recentered = True  # 自上次明確偏左／右後，是否曾回到中間
offset_history: deque[tuple[float, float]] = deque(maxlen=40)
target_lost_since: float | None = None
search_spin_since: float | None = None
search_spin_phase = 'burst'  # 'burst' | 'settle'
search_spin_until = 0.0
search_spin_cmd = 'Z'  # 'Z' 正轉 | 'V' 反轉
search_spin_flipped = False
search_bias_cmd: str | None = None  # 遺失當下鎖死的微轉方向 L/R
search_exhausted = False
stuck_forward_since: float | None = None
stuck_dist_ref: float | None = None
follow_recovery_note = ''
# 置中滯回／轉向狀態
steer_latch: str | None = None  # 'L' | 'R' | None
steer_latch_since = 0.0
turn_pulse_phase = 'burst'  # 'burst' | 'settle'
turn_pulse_until = 0.0
turn_pulse_dir: str | None = None
aim_mode_note = 'body'
last_aim_lower = False  # 上一幀是否只見腳／下半身
feet_exit_dir: str | None = None  # 腳離開畫面的方向 L/R
follow_engage_at: float | None = None
locked_target_hist_upper: np.ndarray | None = None
lock_miss_since: float | None = None
last_lock_offset = 0.0
last_lock_bbox: tuple[int, int, int, int] | None = None
smoothed_offset: float | None = None
last_turn_cmd_at = 0.0

print('正在載入 YOLO-pose...')
model = YOLO('yolov8n-pose.pt')
cap = cv2.VideoCapture(CAMERA_INDEX)
if cap.isOpened():
  cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
  cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)
  # 縮短取像等待，避免沒鏡頭／壞裝置時卡住整支程式
  try:
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
  except Exception:
    pass
  print(f'✅ 相機已開啟 index={CAMERA_INDEX}', flush=True)
else:
  print(
      f'⚠️ 相機無法開啟 index={CAMERA_INDEX}：'
      f'網頁仍顯示 UWB／正前 ToF；跟隨／跌倒需接回鏡頭',
      flush=True,
  )


def _placeholder_frame(msg: str = 'NO CAMERA') -> np.ndarray:
  frame = np.zeros((FRAME_HEIGHT, FRAME_WIDTH, 3), dtype=np.uint8)
  cv2.putText(
      frame, msg, (20, FRAME_HEIGHT // 2),
      cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 200, 255), 2, cv2.LINE_AA,
  )
  with state_lock:
    dist = latest_distance
    tof = latest_tof_mm
    cmd = latest_cmd
  y = 40
  cv2.putText(
      frame, f'UWB: {dist if dist is not None else "--"} m  CMD: {cmd}',
      (20, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA,
  )
  y += 28
  cv2.putText(
      frame, f'ToF front: {tof} mm',
      (20, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 255, 200), 1, cv2.LINE_AA,
  )
  return frame


def _publish_jpeg(frame: np.ndarray) -> None:
  global latest_jpeg
  ok_jpg, jpg_buf = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
  if ok_jpg:
    with jpeg_lock:
      latest_jpeg = jpg_buf.tobytes()


class SerialReader:
  """背景讀取 UWB 距離與正前 VL53 O:；可與馬達命令共用同一 USB 口。"""

  def __init__(self, port: str, baud: int):
    self.port = port
    self.baud = baud
    self._ser: serial.Serial | None = None
    self._io_lock = threading.Lock()
    self._stop = threading.Event()
    self._thread: threading.Thread | None = None
    self.ok = False
    self.last_error = ''

  def start(self) -> None:
    self._thread = threading.Thread(target=self._run, daemon=True)
    self._thread.start()

  def close(self) -> None:
    self._stop.set()
    with self._io_lock:
      if self._ser and self._ser.is_open:
        try:
          self._ser.close()
        except Exception:
          pass

  def _open(self) -> bool:
    try:
      self._ser = serial.Serial(self.port, self.baud, timeout=0.2)
      self.ok = True
      self.last_error = ''
      print(f'✅ UWB Serial 已開: {self.port} @ {self.baud}')
      return True
    except Exception as e:
      self.ok = False
      self.last_error = str(e)
      print(f'⚠️ 無法開啟 UWB Serial ({self.port}): {e}')
      return False

  def write_cmd(self, cmd: str) -> bool:
    payload = f'{cmd}\n'.encode('ascii')
    with self._io_lock:
      if self._ser is None or not self._ser.is_open:
        if not self._open():
          return False
      try:
        self._ser.write(payload)
        self._ser.flush()
        return True
      except Exception as e:
        self.ok = False
        self.last_error = str(e)
        print(f'⚠️ UWB Serial 寫入命令失敗: {e}')
        try:
          if self._ser:
            self._ser.close()
        except Exception:
          pass
        self._ser = None
        return False

  def _run(self) -> None:
    global latest_distance, last_distance_time, latest_tof_mm, last_tof_time
    while not self._stop.is_set():
      with self._io_lock:
        need_open = self._ser is None or not self._ser.is_open
      if need_open:
        with self._io_lock:
          if not self._open():
            pass
        if not self.ok:
          time.sleep(2.0)
          continue
      try:
        with self._io_lock:
          raw = self._ser.readline() if self._ser else b''
        if not raw:
          continue
        line = raw.decode('utf-8', errors='ignore').strip()
        if not line:
          continue
        if 'FWD' in line.upper() or line.upper().startswith('CMD'):
          print(f'📥 ESP32: {line}', flush=True)

        m_tof = TOF_LINE_RE.search(line)
        if m_tof:
          # 單顆 O:mm；若舊四顆格式則取正前（第 2 欄）
          if m_tof.group(2) is not None:
            val = int(m_tof.group(2))
          else:
            val = int(m_tof.group(1))
          with state_lock:
            latest_tof_mm = val
            last_tof_time = time.time()
          if not hasattr(self, '_tof_log_n'):
            self._tof_log_n = 0
          self._tof_log_n += 1
          if self._tof_log_n <= 5 or self._tof_log_n % 25 == 0:
            print(f'📥 O front: {val}', flush=True)
          continue

        m = DIST_LINE_RE.search(line) or DIST_LEGACY_RE.search(line)
        if not m:
          continue
        dist = float(m.group(1))
        if 0.05 < dist < 40.0:
          with state_lock:
            latest_distance = dist
            last_distance_time = time.time()
          if not hasattr(self, '_dist_log_n'):
            self._dist_log_n = 0
          self._dist_log_n += 1
          if self._dist_log_n <= 5 or self._dist_log_n % 25 == 0:
            print(f'📥 D: {dist:.2f}', flush=True)
      except Exception as e:
        self.ok = False
        self.last_error = str(e)
        print(f'⚠️ UWB Serial 讀取錯誤: {e}')
        with self._io_lock:
          try:
            if self._ser:
              self._ser.close()
          except Exception:
            pass
          self._ser = None
        time.sleep(1.0)


class MotorCommander:
  def __init__(self, port: str, baud: int, shared_uwb: SerialReader | None = None):
    self.port = port
    self.baud = baud
    self._shared_uwb = shared_uwb
    self._ser: serial.Serial | None = None
    self.ok = False
    self.last_error = ''
    self._last_sent = ''
    self._last_sent_at = 0.0
    self.via_uwb = shared_uwb is not None

  def open(self) -> bool:
    if self._shared_uwb is not None:
      ok = self._shared_uwb.write_cmd('S')
      self.ok = ok
      self.last_error = '' if ok else self._shared_uwb.last_error
      if ok:
        print(f'✅ Motor 經 UWB USB 轉發: {self.port} @ {self.baud}')
      else:
        print(f'⚠️ Motor 經 UWB 轉發尚未就緒: {self.last_error}')
      return ok
    try:
      self._ser = serial.Serial(self.port, self.baud, timeout=0.1)
      self.ok = True
      self.last_error = ''
      print(f'✅ Motor Serial 已開: {self.port} @ {self.baud}')
      self.send('S', force=True)
      return True
    except Exception as e:
      self.ok = False
      self.last_error = str(e)
      print(f'⚠️ 無法開啟 Motor Serial ({self.port}): {e}')
      return False

  def close(self) -> None:
    try:
      self.send('X', force=True)
    except Exception:
      pass
    if self._shared_uwb is not None:
      return
    if self._ser and self._ser.is_open:
      try:
        self._ser.close()
      except Exception:
        pass

  def send(self, cmd: str, force: bool = False) -> None:
    cmd = (cmd or 'S').upper()[:1]
    now = time.time()
    # 相同命令：一般節流；S/X 心跳再拉長，減少 SoftSerial 洗版
    if not force and cmd == self._last_sent:
      gap = (
          CMD_HEARTBEAT_SECONDS
          if cmd in {'S', 'X'}
          else CMD_INTERVAL_SECONDS
      )
      if (now - self._last_sent_at) < gap:
        return

    if self._shared_uwb is not None:
      if self._shared_uwb.write_cmd(cmd):
        if cmd != self._last_sent:
          print(f'📤 經 USB 送馬達命令 -> ESP32: {cmd}')
        self._last_sent = cmd
        self._last_sent_at = now
        self.ok = True
        self.last_error = ''
      else:
        self.ok = False
        self.last_error = self._shared_uwb.last_error
      return

    if self._ser is None or not self._ser.is_open:
      if not self.open():
        return
    try:
      self._ser.write(f'{cmd}\n'.encode('ascii'))
      self._ser.flush()
      self._last_sent = cmd
      self._last_sent_at = now
      self.ok = True
    except Exception as e:
      self.ok = False
      self.last_error = str(e)
      print(f'⚠️ 送馬達命令失敗: {e}')
      try:
        if self._ser:
          self._ser.close()
      except Exception:
        pass
      self._ser = None


uwb_reader = SerialReader(UWB_SERIAL_PORT, UWB_BAUD)
motor = MotorCommander(
    MOTOR_SERIAL_PORT,
    MOTOR_BAUD,
    shared_uwb=uwb_reader if MOTOR_VIA_UWB else None,
)
print(
    f'🔧 馬達出口: {MOTOR_SERIAL_PORT}'
    + ('（經車上 ESP32 USB→Serial2→UNO）' if MOTOR_VIA_UWB else '（獨立序列埠）')
)


def upper_hsv_hist(frame: np.ndarray, bbox: tuple[int, int, int, int]) -> np.ndarray | None:
  x1, y1, x2, y2 = bbox
  h = max(1, y2 - y1)
  w = max(1, x2 - x1)
  uy2 = y1 + max(1, h // 2)
  x1c, y1c = max(0, x1), max(0, y1)
  x2c, y2c = min(frame.shape[1], x2), min(frame.shape[0], uy2)
  if x2c <= x1c or y2c <= y1c:
    return None
  roi = frame[y1c:y2c, x1c:x2c]
  if roi.size < 50:
    return None
  hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
  hist = cv2.calcHist([hsv], [0, 1], None, [30, 32], [0, 180, 0, 256])
  cv2.normalize(hist, hist, 0, 1, cv2.NORM_MINMAX)
  return hist


def lower_hsv_hist(frame: np.ndarray, bbox: tuple[int, int, int, int]) -> np.ndarray | None:
  """下半身／腳 ROI（只拍到腳時仍可做外觀輔助）。"""
  x1, y1, x2, y2 = bbox
  h = max(1, y2 - y1)
  ly1 = y1 + h // 2
  x1c, y1c = max(0, x1), max(0, ly1)
  x2c, y2c = min(frame.shape[1], x2), min(frame.shape[0], y2)
  if x2c <= x1c or y2c <= y1c:
    return None
  roi = frame[y1c:y2c, x1c:x2c]
  if roi.size < 40:
    return None
  hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
  hist = cv2.calcHist([hsv], [0, 1], None, [30, 32], [0, 180, 0, 256])
  cv2.normalize(hist, hist, 0, 1, cv2.NORM_MINMAX)
  return hist


def hist_similarity(a: np.ndarray | None, b: np.ndarray | None) -> float:
  if a is None or b is None:
    return -1.0
  return float(cv2.compareHist(a, b, cv2.HISTCMP_CORREL))


def _mean_kp_x(kpts, idxs: tuple[int, ...], min_conf: float) -> float | None:
  xs: list[float] = []
  for i in idxs:
    pt = fall._kp_xy(kpts, i, min_conf=min_conf)
    if pt is not None:
      xs.append(pt[0])
  if not xs:
    return None
  return sum(xs) / len(xs)


def aim_cx_and_mode(
    kpts,
    bbox: tuple[int, int, int, int],
    frame_w: float,
    frame_h: float,
) -> tuple[float, str]:
  """瞄準點：有肩／髖一定先用（直線跟隨穩）；只有上身關鍵點都沒有才用腳。"""
  del frame_w
  x1, y1, x2, y2 = bbox
  # 幾乎只剩下半身：上緣很低、或貼底且框不夠高
  lower_only = y1 > frame_h * 0.42
  box_h = max(1.0, float(y2 - y1))
  feet_crop = (y2 >= frame_h * 0.95) and (box_h < frame_h * 0.48) and (y1 > frame_h * 0.35)

  def _upper_aim() -> tuple[float, str] | None:
    if kpts is None:
      return None
    for idxs, label in (
        ((5, 6), 'shoulders'),
        ((11, 12), 'hips'),
    ):
      mx = _mean_kp_x(kpts, idxs, KP_AIM_CONF)
      if mx is not None:
        return mx, label
    return None

  def _feet_aim() -> tuple[float, str] | None:
    if not AIM_FEET or kpts is None:
      return None
    for idxs, label in (
        ((15, 16), 'feet'),
        ((13, 14), 'knees'),
    ):
      mx = _mean_kp_x(kpts, idxs, KP_FEET_CONF)
      if mx is not None:
        return mx, label
    return None

  # 只要看得到上身，絕不用腳（走路換腳會讓車突然偏轉再直行撞人）
  upper = _upper_aim()
  if upper is not None:
    return upper

  if AIM_FEET and (lower_only or feet_crop):
    feet = _feet_aim()
    if feet is not None:
      return feet
    return (x1 + x2) / 2.0, 'legs-box'

  feet = _feet_aim()
  if feet is not None:
    return feet
  if lower_only or feet_crop:
    return (x1 + x2) / 2.0, 'legs-box'
  return (x1 + x2) / 2.0, 'body'


def _smooth_offset(raw: float) -> float:
  global smoothed_offset
  alpha = min(max(OFFSET_SMOOTH, 0.0), 0.95)
  if alpha <= 0.0 or smoothed_offset is None:
    smoothed_offset = float(raw)
  else:
    smoothed_offset = alpha * float(smoothed_offset) + (1.0 - alpha) * float(raw)
  return float(smoothed_offset)


def clothing_hist(person: dict) -> np.ndarray | None:
  """衣物特徵優先上半身（紫衣等）；沒有才用下半身。"""
  up = person.get('hist_upper')
  if up is not None:
    return up
  if person.get('hist') is not None:
    return person['hist']
  return person.get('hist_lower')


def offset_from_cx(cx: float, frame_w: float) -> float:
  return (cx / max(frame_w, 1.0)) * 2.0 - 1.0


def extract_tracks(result, frame: np.ndarray) -> list[dict]:
  """解析 YOLO track 結果為人物列表（含腳優先 offset）。"""
  people: list[dict] = []
  if result.boxes is None or len(result.boxes) == 0:
    return people
  boxes = result.boxes
  n = len(boxes)
  ids = boxes.id
  fw = float(frame.shape[1])
  fh = float(frame.shape[0])
  for i in range(n):
    xyxy = boxes.xyxy[i].tolist()
    x1, y1, x2, y2 = [int(v) for v in xyxy]
    tid = int(ids[i].item()) if ids is not None else None
    conf = float(boxes.conf[i].item()) if boxes.conf is not None else 0.0
    kpts = None
    if result.keypoints is not None and i < len(result.keypoints.data):
      kpts = result.keypoints.data[i]
    bbox = (x1, y1, x2, y2)
    cx, aim_mode = aim_cx_and_mode(kpts, bbox, fw, fh)
    offset = offset_from_cx(cx, fw)
    up = upper_hsv_hist(frame, bbox)
    low = lower_hsv_hist(frame, bbox)
    people.append(
        {
            'index': i,
            'track_id': tid,
            'bbox': bbox,
            'offset': offset,
            'aim_cx': cx,
            'aim_mode': aim_mode,
            'conf': conf,
            'kpts': kpts,
            'hist_upper': up,
            'hist_lower': low,
            'hist': up if up is not None else low,
        }
    )
  return people


def hand_raised(kpts) -> bool:
  """單手手腕高於同側肩膀（門檻放寬，較易舉手鎖定）。"""
  if kpts is None:
    return False
  # 5/6 肩, 9/10 腕
  for sh_i, wr_i in ((5, 9), (6, 10)):
    sh = fall._kp_xy(kpts, sh_i, min_conf=0.20)
    wr = fall._kp_xy(kpts, wr_i, min_conf=0.20)
    if sh and wr and wr[1] < sh[1] - 12:
      return True
  return False


def _uwb_dist_m(distance: float | None) -> float | None:
  if distance is None:
    return None
  return float(distance) + float(UWB_DIST_OFFSET_M)


def _set_lock_template(person: dict) -> None:
  global locked_target_hist, locked_target_hist_upper
  ch = clothing_hist(person)
  locked_target_hist = ch
  locked_target_hist_upper = person.get('hist_upper')


def _remember_lock_pose(person: dict) -> None:
  global last_lock_offset, last_lock_bbox, lock_miss_since
  last_lock_offset = float(person.get('offset', 0.0))
  last_lock_bbox = tuple(person['bbox']) if person.get('bbox') is not None else None
  lock_miss_since = None


def _person_lock_sim(person: dict) -> float:
  """與鎖定衣物 HSV 模板相似度（無模板回 -1）。"""
  if locked_target_hist is None:
    return -1.0
  return max(
      hist_similarity(locked_target_hist, clothing_hist(person)),
      hist_similarity(locked_target_hist_upper, person.get('hist_upper')),
      hist_similarity(locked_target_hist, person.get('hist_lower')),
  )


def _pick_spatial_sticky(people: list[dict]) -> dict | None:
  """微轉模糊常丟 track_id：人還在上次位置附近就立刻黏上，不必重跑辨識等待。"""
  if not people or locked_target_id is None:
    return None
  cands: list[tuple[float, float, dict]] = []
  for p in people:
    if p.get('track_id') is None:
      continue
    pos_err = abs(float(p['offset']) - float(last_lock_offset))
    bbox_err = _bbox_center_dist(
        last_lock_bbox,
        tuple(p['bbox']) if p.get('bbox') is not None else None,
    )
    if pos_err > 0.40 and bbox_err > 0.28:
      continue
    sim = _person_lock_sim(p)
    cands.append((pos_err + 0.55 * bbox_err, sim, p))
  if not cands:
    return None
  cands.sort(key=lambda x: (x[0], -x[1]))
  # 多個人都近：優先位置最近；若第二名外觀明顯更像才換
  best_err, best_sim, best_p = cands[0]
  if len(cands) >= 2:
    err2, sim2, p2 = cands[1]
    if err2 - best_err < 0.08 and sim2 >= best_sim + 0.12 and sim2 >= HSV_REID_REACQUIRE:
      return p2
  return best_p


def _bbox_center_dist(a: tuple[int, int, int, int] | None, b: tuple[int, int, int, int] | None) -> float:
  if a is None or b is None:
    return 1.0
  ax = 0.5 * (a[0] + a[2])
  ay = 0.5 * (a[1] + a[3])
  bx = 0.5 * (b[0] + b[2])
  by = 0.5 * (b[1] + b[3])
  # 正規化到約 0~1.4（對角）
  return min(1.5, ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5 / 640.0)


def resolve_locked_target(people: list[dict], frame: np.ndarray) -> tuple[dict | None, str]:
  """處理鎖定／手勢／HSV 重連。指定人還在就黏住，不因路人橫切改鎖。"""
  global locked_target_id, locked_target_hist, lock_request_center, gesture_raise_since
  global search_exhausted, locked_target_hist_upper, lock_miss_since

  del frame
  note = 'unlocked'
  now = time.time()

  # 網頁：鎖定畫面中央
  if lock_request_center:
    lock_request_center = False
    if people:
      best = min(people, key=lambda p: abs(p['offset']))
      if best['track_id'] is not None:
        locked_target_id = best['track_id']
        _set_lock_template(best)
        _remember_lock_pose(best)
        note = f'locked center id={locked_target_id}'
        print(f'🎯 鎖定中央目標 ID={locked_target_id}（已存衣物 HSV）', flush=True)
      else:
        note = 'lock failed: no track id'
    else:
      note = 'lock failed: no person'

  # 手勢自動鎖定（尚未鎖定時）
  if ENABLE_GESTURE_LOCK and locked_target_id is None:
    active_ids = set()
    for p in people:
      tid = p['track_id']
      if tid is None:
        continue
      active_ids.add(tid)
      if hand_raised(p['kpts']):
        gesture_raise_since.setdefault(tid, now)
        if now - gesture_raise_since[tid] >= GESTURE_LOCK_SECONDS:
          locked_target_id = tid
          _set_lock_template(p)
          _remember_lock_pose(p)
          note = f'gesture lock id={tid}'
          print(f'✋ 手勢鎖定目標 ID={tid}（已存衣物 HSV）', flush=True)
          gesture_raise_since.clear()
          break
      else:
        gesture_raise_since.pop(tid, None)
    for tid in list(gesture_raise_since.keys()):
      if tid not in active_ids:
        gesture_raise_since.pop(tid, None)

  if locked_target_id is None:
    lock_miss_since = None
    return None, note if note != 'unlocked' else 'unlocked'

  # track_id 還在：預設死黏（深色衣服／路人經過也不改鎖）
  id_hit = None
  for p in people:
    if p['track_id'] == locked_target_id:
      id_hit = p
      break

  if id_hit is not None:
    if locked_target_hist is None:
      _set_lock_template(id_hit)
      _remember_lock_pose(id_hit)
      return id_hit, f'locked id={locked_target_id}'

    sim = max(
        hist_similarity(locked_target_hist, clothing_hist(id_hit)),
        hist_similarity(locked_target_hist_upper, id_hit.get('hist_upper')),
        hist_similarity(locked_target_hist, id_hit.get('hist_lower')),
    )
    if LOCK_STICKY_ID:
      # ID 仍在就死黏；門檻放寬更新模板，角度／光線變了也能跟上
      if (
          clothing_hist(id_hit) is not None
          and sim >= min(HSV_REID_THRESHOLD, HSV_REID_REACQUIRE + 0.08)
      ):
        _set_lock_template(id_hit)
      _remember_lock_pose(id_hit)
      return id_hit, f'locked sticky id={locked_target_id} sim={sim:.2f}'

    if sim < 0 or sim >= HSV_ID_VERIFY:
      if clothing_hist(id_hit) is not None and sim >= HSV_REID_THRESHOLD:
        _set_lock_template(id_hit)
      _remember_lock_pose(id_hit)
      return id_hit, f'locked id={locked_target_id}'

    print(
        f'⚠️ ID={locked_target_id} 外觀不符 '
        f'(sim={sim:.2f} < {HSV_ID_VERIFY:.2f}) → 疑似對調，改 HSV 搜尋',
        flush=True,
    )

  # ID 暫時消失（微轉模糊常見）：人還在原位置 → 立刻位置黏住，不要每次重辨識
  sticky = _pick_spatial_sticky(people)
  if sticky is not None:
    old = locked_target_id
    new_id = sticky['track_id']
    sim = _person_lock_sim(sticky)
    locked_target_id = new_id
    if sim >= max(0.20, HSV_REID_REACQUIRE * 0.75) and clothing_hist(sticky) is not None:
      _set_lock_template(sticky)
    _remember_lock_pose(sticky)
    if old != new_id:
      print(
          f'📌 位置黏住 ID {old} → {new_id} '
          f'(off={float(sticky["offset"]):+.2f} sim={sim:.2f})',
          flush=True,
      )
    return sticky, f'pos-sticky {old}->{new_id} sim={sim:.2f}'

  # 附近沒人：寬限內停住等（真的被擋住）
  if lock_miss_since is None:
    lock_miss_since = now
  miss_for = now - lock_miss_since
  if miss_for < LOCK_MISS_GRACE_SECONDS:
    return None, (
        f'locked id={locked_target_id} occluded hold '
        f'{miss_for:.1f}s/{LOCK_MISS_GRACE_SECONDS:.1f}s'
    )

  # 寬限過後才 HSV 重認：偏好「還在上次位置附近」；單人近距離可更寬鬆
  if locked_target_hist is not None and people:
    thr = HSV_REID_REACQUIRE
    scored: list[tuple[float, float, dict]] = []
    near_only: list[tuple[float, float, dict]] = []
    for p in people:
      if p['track_id'] is None:
        continue
      sim = max(
          hist_similarity(locked_target_hist, clothing_hist(p)),
          hist_similarity(locked_target_hist_upper, p.get('hist_upper')),
          hist_similarity(locked_target_hist, p.get('hist_lower')),
      )
      pos_err = abs(float(p['offset']) - float(last_lock_offset))
      bbox_err = _bbox_center_dist(last_lock_bbox, tuple(p['bbox']))
      pos_score = 1.0 - min(1.0, 0.7 * pos_err + 0.5 * bbox_err)
      in_black = abs(float(p['offset'])) <= abs(CENTER_DEADZONE)
      if in_black:
        local_thr = thr * 0.72
      elif pos_err < 0.28:
        local_thr = thr * 0.85
      else:
        local_thr = thr
      if sim < local_thr:
        if (in_black or pos_err < 0.22) and sim >= thr * 0.65:
          near_only.append((sim + LOCK_POS_PENALTY * (pos_score - 0.5), sim, p))
        continue
      score = sim + LOCK_POS_PENALTY * (pos_score - 0.5)
      if in_black:
        score += 0.12
      scored.append((score, sim, p))
    pool = scored if scored else near_only
    if pool:
      pool.sort(key=lambda x: x[0], reverse=True)
      best_score, best_sim, best_p = pool[0]
      if len(pool) > 1 and (best_score - pool[1][0]) < HSV_REID_MARGIN:
        return None, f'locked id={locked_target_id} LOST (ambiguous reid)'
      if (
          abs(float(best_p['offset']) - float(last_lock_offset)) > 0.55
          and best_sim < HSV_REID_THRESHOLD
      ):
        return None, f'locked id={locked_target_id} LOST (reject far reid)'
      old = locked_target_id
      locked_target_id = best_p['track_id']
      search_exhausted = False
      if best_p.get('hist_upper') is not None and best_sim >= HSV_REID_REACQUIRE:
        _set_lock_template(best_p)
      _remember_lock_pose(best_p)
      print(
          f'🔁 HSV 衣物重認: {old} → {locked_target_id} '
          f'(sim={best_sim:.2f}, thr={thr:.2f})',
          flush=True,
      )
      return best_p, f're-id {old}->{locked_target_id}'

  return None, f'locked id={locked_target_id} LOST'


def _tof_fresh(tof_age: float) -> bool:
  return tof_age <= TOF_STALE_SECONDS


def _apply_front_tof_guard(cmd: str, tof_mm: int, tof_age: float) -> tuple[str, str]:
  """僅正前：前進過近則停。無側／後方感測。"""
  if cmd != 'F' or not _tof_fresh(tof_age):
    return cmd, ''
  if int(tof_mm) < AVOID_MM:
    return 'S', f'tof: front {tof_mm}mm < {AVOID_MM} -> S'
  return cmd, ''


def _reset_steer_pulse() -> None:
  global steer_latch, steer_latch_since, turn_pulse_phase, turn_pulse_until, turn_pulse_dir
  steer_latch = None
  steer_latch_since = 0.0
  turn_pulse_phase = 'burst'
  turn_pulse_until = 0.0
  turn_pulse_dir = None


def _is_lower_body_aim(mode: str | None = None) -> bool:
  m = aim_mode_note if mode is None else mode
  return m in {'feet', 'knees', 'legs-box'}


def _center_first_turn(offset: float, now: float) -> tuple[str | None, str]:
  """人在畫面：偏出死區才 L/R；一回到死區內立刻停轉。"""
  global steer_latch, steer_latch_since, turn_pulse_phase, turn_pulse_until, turn_pulse_dir
  global last_turn_cmd_at, last_center_cmd

  # 只見下半身／腳還在畫面 → 不左右偏轉（等腳出畫才依離開方向微轉）
  if FEET_INFRAME_NO_TURN and _is_lower_body_aim():
    _reset_steer_pulse()
    return None, f'lower-body in-frame hold (no turn) aim={aim_mode_note}'

  enter = max(abs(CENTER_DEADZONE), 0.08)
  # 停轉帶要夠寬：一進 EXIT 就停，避免單側輪慣性轉過中線又反向晃
  stop_dz = min(max(abs(CENTER_EXIT), enter * 0.65), enter * 0.92)

  # 最高優先：已在停轉帶 → 絕對不轉
  if abs(offset) <= stop_dz:
    _reset_steer_pulse()
    return None, f'in-deadzone aim={aim_mode_note} off={offset:+.2f}'

  if abs(offset) <= enter and steer_latch is None:
    return None, f'in-deadzone aim={aim_mode_note} off={offset:+.2f}'

  if steer_latch == 'L':
    # 回到停轉帶、或已越過中央偏右 → 立刻停（防過衝）
    if offset >= -stop_dz:
      _reset_steer_pulse()
      return None, f'stop-L aim={aim_mode_note} off={offset:+.2f}'
    need = 'L'
  elif steer_latch == 'R':
    if offset <= stop_dz:
      _reset_steer_pulse()
      return None, f'stop-R aim={aim_mode_note} off={offset:+.2f}'
    need = 'R'
  else:
    if offset < -enter:
      steer_latch = 'L'
      steer_latch_since = now
      need = 'L'
    elif offset > enter:
      steer_latch = 'R'
      steer_latch_since = now
      need = 'R'
    else:
      return None, f'already centered ({aim_mode_note}) off={offset:+.2f}'

  last_turn_cmd_at = now
  last_center_cmd = need

  # continuous：人進黑線才停（上面已判斷）
  if TURN_MODE != 'pulse':
    return need, f'center-first {need} zone aim={aim_mode_note} off={offset:+.2f}'

  # pulse：轉 TURN_BURST → 停 TURN_SETTLE 看骨架／黑框確認
  if turn_pulse_dir != need:
    turn_pulse_dir = need
    turn_pulse_phase = 'burst'
    turn_pulse_until = now + max(0.2, TURN_BURST_SECONDS)

  if now >= turn_pulse_until:
    if turn_pulse_phase == 'burst':
      turn_pulse_phase = 'settle'
      turn_pulse_until = now + max(0.2, TURN_SETTLE_SECONDS)
    else:
      # 停看結束仍不在黑框 → 再轉 1 秒
      turn_pulse_phase = 'burst'
      turn_pulse_until = now + max(0.2, TURN_BURST_SECONDS)

  if turn_pulse_phase == 'settle':
    # 停看期間：人已進黑框 → 視為確認到位，結束轉向
    if abs(offset) <= enter:
      _reset_steer_pulse()
      return None, f'settle confirm in-black-box off={offset:+.2f}'
    left = max(0.0, turn_pulse_until - now)
    return 'S', (
        f'center-first settle {left:.1f}s look-skel '
        f'after {need} off={offset:+.2f}'
    )
  return need, f'center-first {need} pulse aim={aim_mode_note} off={offset:+.2f}'


def _update_person_exit_side(offset: float) -> None:
  """追蹤指定人在畫面左／右；回中間會標記 recentered。"""
  global person_clear_side, person_recentered, last_bias_dir
  enter = max(0.08, abs(EXIT_SIDE_ENTER))
  # 回中間（用 EXIT 內層，表示已置中過）
  if abs(offset) <= max(0.06, abs(CENTER_EXIT) * 0.85):
    person_recentered = True
    return
  if offset <= -enter:
    person_clear_side = 'L'
    person_recentered = False
    last_bias_dir = 'L'
  elif offset >= enter:
    person_clear_side = 'R'
    person_recentered = False
    last_bias_dir = 'R'


def _bias_dir_from_last_seen(now: float | None = None) -> str:
  """失去目標時決定搜尋側：永遠回傳 L 或 R。

  優先：指定人曾明確在右／左，且之後沒回到中間就出畫 → 判定往該側離開。
  """
  if now is None:
    now = time.time()

  # 1) 人在右側（或左側）走出畫面、沒回中間 → 直接判該側
  if person_clear_side in {'L', 'R'} and not person_recentered:
    return person_clear_side

  # 2) 最後位置仍明顯偏左／右
  if last_seen_offset <= -EXIT_SIDE_ENTER:
    return 'L'
  if last_seen_offset >= EXIT_SIDE_ENTER:
    return 'R'

  recent = [o for t, o in offset_history if (now - t) <= 0.7]
  if len(recent) >= 2:
    first_side = None
    last_side = None
    for o in recent:
      if o < -0.06:
        side = 'L'
      elif o > 0.06:
        side = 'R'
      else:
        continue
      if first_side is None:
        first_side = side
      last_side = side
    if first_side and last_side and first_side != last_side:
      return last_side
    delta = recent[-1] - recent[0]
    if (
        last_center_cmd == 'R'
        and (now - last_turn_cmd_at) < 2.0
        and delta < -0.04
    ):
      return 'L'
    if (
        last_center_cmd == 'L'
        and (now - last_turn_cmd_at) < 2.0
        and delta > 0.04
    ):
      return 'R'

  # 3) 剛置中過衝：含糊位置時往轉向反側找
  if person_recentered and last_center_cmd in {'L', 'R'} and (now - last_turn_cmd_at) < 2.5:
    if abs(last_seen_offset) < 0.35:
      return 'L' if last_center_cmd == 'R' else 'R'

  if person_clear_side in {'L', 'R'}:
    return person_clear_side
  if last_seen_offset < -0.02:
    return 'L'
  if last_seen_offset > 0.02:
    return 'R'
  if last_bias_dir in {'L', 'R'}:
    return last_bias_dir
  if last_center_cmd in {'L', 'R'}:
    return last_center_cmd
  return 'L'


def _search_spin_dir_cmd(now: float | None = None) -> str:
  """依失去前方位選正轉 Z 或反轉 V。"""
  bias = search_bias_cmd or _bias_dir_from_last_seen(now)
  if bias == 'R':
    return 'V'
  return 'Z'


def _recover_when_target_lost(now: float) -> tuple[str, str, bool]:
  """目標丟失：往最後偵測方向 L/R 微轉（不自轉）；轉→停看→再轉。"""
  global target_lost_since, follow_recovery_note, search_spin_since, search_bias_cmd
  global feet_exit_dir, search_spin_phase, search_spin_until, search_exhausted

  _reset_steer_pulse()
  if target_lost_since is None:
    target_lost_since = now
    search_spin_since = now
    search_exhausted = False
    # 優先腳離開方向，否則最後看到的左右
    search_bias_cmd = (
        feet_exit_dir
        if feet_exit_dir in {'L', 'R'}
        else _bias_dir_from_last_seen(now)
    )
    if search_bias_cmd not in {'L', 'R'}:
      search_bias_cmd = 'L'
    search_spin_phase = 'burst'
    search_spin_until = now + max(0.2, LOST_BIAS_BURST_SECONDS)
    print(
        f'🔎 lost → micro-bias {search_bias_cmd} '
        f'(off={last_seen_offset:+.2f} feet={last_aim_lower})',
        flush=True,
    )

  if search_exhausted:
    follow_recovery_note = 'lost bias done: hold S'
    return 'S', follow_recovery_note, False

  lost_for = now - target_lost_since
  if lost_for < LOST_GRACE_SECONDS:
    follow_recovery_note = f'lost grace {lost_for:.1f}s hold'
    return 'S', follow_recovery_note, False

  after = lost_for - LOST_GRACE_SECONDS
  bias_window = max(FEET_EXIT_BIAS_SECONDS, SEARCH_BIAS_SECONDS)
  if after >= bias_window:
    search_exhausted = True
    follow_recovery_note = f'lost bias timeout {after:.0f}s → S'
    print(f'⚠️ {follow_recovery_note}', flush=True)
    return 'S', follow_recovery_note, False

  # 與跟隨相同：轉 1s → 停 1s 看骨架（停看時由 soft-lock／HSV 確認指定人）
  if now >= search_spin_until:
    if search_spin_phase == 'burst':
      search_spin_phase = 'settle'
      search_spin_until = now + max(0.2, LOST_BIAS_SETTLE_SECONDS)
    else:
      search_spin_phase = 'burst'
      search_spin_until = now + max(0.2, LOST_BIAS_BURST_SECONDS)

  if search_spin_phase == 'settle':
    left = max(0.0, search_spin_until - now)
    follow_recovery_note = (
        f'lost settle {left:.1f}s look-skel after {search_bias_cmd} '
        f'({after:.1f}s)'
    )
    return 'S', follow_recovery_note, False

  follow_recovery_note = (
      f'lost bias {search_bias_cmd} '
      f'{max(0.0, search_spin_until - now):.1f}s ({after:.1f}s)'
  )
  return search_bias_cmd, follow_recovery_note, False


def _stuck_recover(
    cmd: str,
    distance: float | None,
    dist_ok: bool,
    now: float,
) -> tuple[str, str]:
  """
  情境5：無碰觸開關時，用「一直 F 但 UWB 距離沒拉近」推估卡住／細障。
  單顆正前無側向空檔 → 卡住直接停。
  """
  global stuck_forward_since, stuck_dist_ref, follow_recovery_note

  if cmd != 'F' or not dist_ok or distance is None:
    stuck_forward_since = None
    stuck_dist_ref = None
    return cmd, ''

  if stuck_forward_since is None:
    stuck_forward_since = now
    stuck_dist_ref = distance
    return cmd, ''

  if now - stuck_forward_since < STUCK_SECONDS:
    return cmd, ''

  moved_closer = distance < (stuck_dist_ref - STUCK_DIST_EPS)
  if moved_closer:
    stuck_forward_since = now
    stuck_dist_ref = distance
    return cmd, ''

  stuck_forward_since = None
  stuck_dist_ref = None
  follow_recovery_note = 'stuck: UWB not closing -> S'
  return 'S', follow_recovery_note


def _follow_centered_motion(
    offset: float,
    distance: float | None,
    dist_ok: bool,
    prev_forward: bool,
    now: float,
    tag: str,
    tof_mm: int = 8190,
    tof_age: float = 999.0,
) -> tuple[str, str, bool]:
  """人在畫面：先慢速差速轉到置中；置中後才依距離 F。只見腳可置中但不前進。"""
  turn_cmd, turn_note = _center_first_turn(offset, now)
  if turn_cmd is not None:
    # 畫面內置中用 L/R（兩輪同向慢轉）；不是 Z 自轉
    return turn_cmd, f'{tag} {turn_note}', False

  fwd_gate = min(abs(FORWARD_OFFSET_MAX), abs(CENTER_DEADZONE))
  if abs(offset) > fwd_gate:
    return 'S', f'{tag} wait-center off={offset:+.2f} aim={aim_mode_note}', False

  since_turn = now - last_turn_cmd_at if last_turn_cmd_at else 999.0
  if since_turn < FORWARD_AFTER_TURN_SECONDS:
    left = FORWARD_AFTER_TURN_SECONDS - since_turn
    return 'S', f'{tag} post-turn hold {left:.2f}s (no F yet)', False

  # 只見腳／下半身仍在畫面：不前進（偏轉已在 _center_first_turn 關掉）
  if _is_lower_body_aim():
    return 'S', f'{tag} lower-body in-frame hold aim={aim_mode_note}', False

  dist = _uwb_dist_m(distance) if dist_ok else None
  tof_blocks = _tof_fresh(tof_age) and int(tof_mm) < FOLLOW_TOF_STOP_MM
  if tof_blocks:
    return 'S', f'{tag} ToF {tof_mm}mm < {FOLLOW_TOF_STOP_MM} stop F', False

  if dist is None:
    return 'S', f'{tag} centered UWB stale -> S', False
  # 先判停止：≤STOP 必停（避免 UWB 偏大時一直 F 到 1.x m）
  if dist <= STOP_DIST:
    return 'S', f'{tag} stop dist {dist:.2f}m ≤ {STOP_DIST:.2f}m', False
  if dist >= START_DIST:
    return 'F', f'{tag} go dist {dist:.2f}m ≥ {START_DIST:.2f}m', True
  if prev_forward and dist > STOP_DIST:
    return 'F', f'{tag} band keep F {dist:.2f}m', True
  return 'S', f'{tag} band keep S {dist:.2f}m', False


def decide_command(
    has_person: bool,
    offset: float,
    distance: float | None,
    dist_age: float,
    following: bool,
    prev_forward: bool,
    fall_emergency: bool = False,
    need_lock: bool = False,
    tof_mm: int = 8190,
    tof_age: float = 999.0,
    now: float | None = None,
    people_visible: int = 0,
    nearest_offset: float = 0.0,
    nearest_hsv_sim: float = -1.0,
    zone_hsv_sim: float = -1.0,
    zone_offset: float | None = None,
) -> tuple[str, str, bool]:
  global last_seen_offset, last_bias_dir, target_lost_since, search_spin_since
  global search_exhausted, stuck_forward_since, stuck_dist_ref, follow_recovery_note
  global follow_engage_at, search_bias_cmd, search_spin_flipped
  global person_clear_side, person_recentered
  global turn_pulse_phase, turn_pulse_until, turn_pulse_dir

  if now is None:
    now = time.time()

  # 正規化左右（鏡頭鏡像時 OFFSET_SIGN=-1）
  sign = OFFSET_SIGN if OFFSET_SIGN != 0 else 1.0
  offset = float(offset) * sign
  nearest_offset = float(nearest_offset) * sign
  if zone_offset is not None:
    zone_offset = float(zone_offset) * sign

  if fall_emergency:
    follow_recovery_note = ''
    _reset_steer_pulse()
    return 'X', 'FALL confirmed -> E-STOP', False

  if not following:
    target_lost_since = None
    search_spin_since = None
    search_bias_cmd = None
    search_exhausted = False
    stuck_forward_since = None
    follow_recovery_note = ''
    follow_engage_at = None
    _reset_steer_pulse()
    return 'S', 'follow OFF (preview)', False

  if need_lock:
    _reset_steer_pulse()
    return 'S', 'follow ON but no TARGET lock', False

  dist_ok = distance is not None and dist_age <= UWB_STALE_SECONDS

  # 開啟跟隨後短暫穩定（整段強制 S，不再例外放行轉向）
  if follow_engage_at is not None and (now - follow_engage_at) < FOLLOW_SETTLE_SECONDS:
    settle_left = FOLLOW_SETTLE_SECONDS - (now - follow_engage_at)
    return 'S', f'follow settle {settle_left:.1f}s hold', False

  # 鎖定目標暫時 LOST
  if not has_person:
    stuck_forward_since = None
    stuck_dist_ref = None
    # 真的附近沒人：寬限內停住。人還在附近時 resolve 應已位置黏住，這裡當後備
    if (
        lock_miss_since is not None
        and (now - lock_miss_since) < LOCK_MISS_GRACE_SECONDS
        and people_visible <= 0
    ):
      left = LOCK_MISS_GRACE_SECONDS - (now - lock_miss_since)
      follow_recovery_note = f'lock occluded hold {left:.1f}s'
      return 'S', follow_recovery_note, False
    # 畫面有骨架：先確認是不是指定人；不是就繼續往最後方向微轉
    if SOFT_LOCK_WHEN_VISIBLE and people_visible > 0:
      use_off = None
      use_note = ''
      lost_searching = target_lost_since is not None
      near_pos = abs(float(nearest_offset) - float(last_lock_offset)) <= 0.40
      hsv_ok_zone = zone_offset is not None and zone_hsv_sim >= HSV_REID_REACQUIRE
      hsv_ok_near = nearest_hsv_sim >= HSV_REID_REACQUIRE
      if hsv_ok_zone:
        use_off = float(zone_offset)
        use_note = f'verify target sim={zone_hsv_sim:.2f} off={use_off:+.2f}'
      elif hsv_ok_near:
        use_off = float(nearest_offset)
        use_note = f'verify target sim={nearest_hsv_sim:.2f} off={use_off:+.2f}'
      elif near_pos and not lost_searching:
        # 尚未進入「丟失搜尋」：微轉中 ID 跳動可用位置連續
        use_off = float(nearest_offset)
        use_note = f'pos-keep hsv={nearest_hsv_sim:.2f} off={use_off:+.2f}'
      else:
        # 有人體但不是指定人（或丟失搜尋中不夠像）→ 繼續微轉
        follow_recovery_note = (
            f'skel not-target z={zone_hsv_sim:.2f} n={nearest_hsv_sim:.2f} '
            f'→ keep bias'
        )
        return _recover_when_target_lost(now)

      follow_recovery_note = use_note
      last_seen_offset = use_off
      offset_history.append((now, last_seen_offset))
      _update_person_exit_side(last_seen_offset)
      target_lost_since = None
      search_spin_since = None
      search_bias_cmd = None
      search_spin_flipped = False
      search_exhausted = False
      cmd, status, nxt = _follow_centered_motion(
          use_off, distance, dist_ok, prev_forward, now, 'soft',
          tof_mm=tof_mm, tof_age=tof_age,
      )
    else:
      return _recover_when_target_lost(now)
  else:
    last_seen_offset = float(offset)
    offset_history.append((now, last_seen_offset))
    _update_person_exit_side(last_seen_offset)
    target_lost_since = None
    search_spin_since = None
    search_bias_cmd = None
    search_spin_flipped = False
    search_exhausted = False
    follow_recovery_note = ''
    cmd, status, nxt = _follow_centered_motion(
        offset, distance, dist_ok, prev_forward, now, 'lock',
        tof_mm=tof_mm, tof_age=tof_age,
    )

  guarded, gnote = _apply_front_tof_guard(cmd, tof_mm, tof_age)
  if gnote:
    status = f'{status} | {gnote}'
    follow_recovery_note = gnote
  cmd = guarded
  if cmd != 'F':
    nxt = False if cmd in {'S', 'X', 'Z', 'V'} else prev_forward

  stuck_cmd, snote = _stuck_recover(cmd, distance, dist_ok, now)
  if snote:
    status = f'{status} | {snote}'
    follow_recovery_note = snote
    cmd = stuck_cmd
    nxt = cmd == 'F'

  return cmd, status, nxt


def handle_fall_logic(pose, annotated_frame, detecting: bool) -> tuple[str, bool, float]:
  """回傳 (fall_status_en, fall_emergency_now, suspect_elapsed)."""
  global fall_start_time, last_alert_time, active_event, is_following
  global fall_alert_active, fall_alert_ts

  emergency = False
  status = 'fall OFF'
  elapsed = 0.0
  if not detecting:
    if active_event is not None:
      fall.discard_suspect_event(active_event, '偵測已關閉')
      active_event = None
    fall_start_time = None
    return status, False, 0.0

  if pose is None:
    if active_event is not None:
      fall.discard_suspect_event(active_event, '畫面中失去鎖定目標')
      active_event = None
    fall_start_time = None
    return 'fall: no locked target', False, 0.0

  is_falling, is_fall_lateral, is_fall_frontal, *_rest = pose
  now = time.time()

  if is_falling:
    if fall_start_time is None:
      fall_start_time = now
      if active_event is None:
        active_event = fall.start_suspect_event(annotated_frame.copy())
    else:
      if active_event is not None:
        fall.append_event_frame(active_event, annotated_frame)

    elapsed = now - fall_start_time
    if elapsed >= fall.FALL_CONFIRM_SECONDS:
      status = f'FALL confirmed {elapsed:.1f}s'
      if (now - last_alert_time) > fall.ALERT_COOLDOWN_SECONDS:
        print('🚨 確認跌倒 → 急停 + LINE')
        event_to_finalize = active_event
        active_event = None
        original_path = preview_path = video_path = None
        if event_to_finalize is not None:
          original_path, preview_path, video_path = fall.finalize_confirmed_event(
              event_to_finalize, annotated_frame.copy()
          )
        else:
          stamp = fall._now_stamp()
          dest = fall.CONFIRMED_DIR / stamp
          dest.mkdir(parents=True, exist_ok=True)
          original_path, preview_path = fall.save_line_images(
              annotated_frame, 'fall', dest
          )

        fall_type = '側向跌倒' if is_fall_lateral else '正面/背面跌倒'
        alert_msg = (
            '【🚨 緊急安全通報】\n'
            '跟隨小車系統偵測到「鎖定目標」跌倒倒地！\n'
            f'倒地型態: {fall_type}\n'
            f'持續時間: {round(elapsed, 1)} 秒\n'
            f'影片含跌倒前約 {fall.ROLLING_BUFFER_SECONDS:g} 秒前情＋倒地過程\n'
            '小車已緊急煞停，請立即確認現場！'
        )
        motor.send('X', force=True)
        if STOP_FOLLOW_ON_FALL:
          with state_lock:
            is_following = False
        emergency = True
        fall_alert_active = True
        fall_alert_ts = time.strftime('%Y-%m-%d %H:%M:%S')
        threading.Thread(
            target=fall.send_fall_alert,
            args=(alert_msg, original_path, preview_path, video_path),
            daemon=True,
        ).start()
        last_alert_time = now
        active_event = fall.start_suspect_event(annotated_frame.copy())
      else:
        emergency = True
        status = f'FALL cooldown ({elapsed:.1f}s)'
    else:
      status = f'fall suspect {elapsed:.1f}s'
  else:
    if active_event is not None:
      fall.discard_suspect_event(active_event, '恢復站立/坐姿')
      active_event = None
    fall_start_time = None
    status = 'fall: normal pose'
    elapsed = 0.0

  return status, emergency, elapsed


def draw_people(
    frame: np.ndarray,
    people: list[dict],
    locked_id: int | None,
    target: dict | None,
) -> np.ndarray:
  for p in people:
    x1, y1, x2, y2 = p['bbox']
    tid = p['track_id']
    is_tgt = target is not None and p is target
    if is_tgt:
      cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 3)
      aim_cx = int(p.get('aim_cx', (x1 + x2) / 2))
      aim_mode = str(p.get('aim_mode', 'body'))
      cv2.circle(frame, (aim_cx, min(frame.shape[0] - 8, y2 - 6)), 6, (0, 255, 255), -1)
      cv2.line(frame, (aim_cx, y1), (aim_cx, y2), (0, 255, 255), 1)
      cv2.putText(
          frame, f'LOCK {aim_mode}', (x1, max(22, y1 - 10)),
          cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2, cv2.LINE_AA,
      )
      # 畫鎖定目標骨架
      kpts = p['kpts']
      if kpts is not None:
        for i in range(len(kpts)):
          xy = fall._kp_xy(kpts, i, min_conf=0.3)
          if xy:
            cv2.circle(frame, (int(xy[0]), int(xy[1])), 3, (0, 255, 0), -1)
        # 簡化骨架連線
        for a, b in (
            (5, 6), (5, 11), (6, 12), (11, 12),
            (5, 9), (6, 10), (11, 13), (12, 14),
            (0, 5), (0, 6),
        ):
          pa, pb = fall._kp_xy(kpts, a, 0.3), fall._kp_xy(kpts, b, 0.3)
          if pa and pb:
            cv2.line(
                frame,
                (int(pa[0]), int(pa[1])),
                (int(pb[0]), int(pb[1])),
                (0, 200, 0),
                2,
            )
    else:
      cv2.rectangle(frame, (x1, y1), (x2, y2), (100, 100, 100), 1)
  if locked_id is not None and target is None:
    cv2.putText(
        frame,
        '尋找目標中…',
        (12, FRAME_HEIGHT - 18),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (0, 165, 255),
        2,
        cv2.LINE_AA,
    )
  return frame


def draw_hud(
    frame,
    has_person: bool,
    offset: float,
    distance: float | None,
    dist_age: float,
    cmd: str,
    status: str,
    following: bool,
    detecting: bool,
    fall_txt: str,
    lock_txt: str,
    tof_mm: int = 8190,
):
  """畫面只留置中導線與精簡狀態列（詳細狀態改由網頁顯示）。"""
  del has_person, offset, distance, dist_age, status, fall_txt, lock_txt, tof_mm
  h, w = frame.shape[:2]
  cx = w // 2
  half_enter = int(CENTER_DEADZONE * (w / 2))
  half_exit = int(CENTER_EXIT * (w / 2))

  # 外側灰線＝開始轉（DEADZONE）；內側黑線＝停轉（EXIT）
  cv2.line(frame, (cx - half_enter, 0), (cx - half_enter, h), (120, 120, 120), 2)
  cv2.line(frame, (cx + half_enter, 0), (cx + half_enter, h), (120, 120, 120), 2)
  cv2.line(frame, (cx - half_exit, 0), (cx - half_exit, h), (40, 40, 40), 4)
  cv2.line(frame, (cx + half_exit, 0), (cx + half_exit, h), (40, 40, 40), 4)
  cv2.line(frame, (cx, 0), (cx, h), (0, 220, 255), 1)

  follow_zh = '跟隨中' if following else '待機'
  fall_zh = '跌倒偵測' if detecting else ''
  cmd_map = {
      'F': '前進', 'B': '倒退', 'L': '微左', 'R': '微右',
      'A': '左轉', 'D': '右轉', 'Z': '正轉', 'V': '反轉', 'S': '停止', 'X': '急停',
  }
  cmd_zh = cmd_map.get(cmd, cmd)
  parts = [follow_zh]
  if fall_zh:
    parts.append(fall_zh)
  parts.append(cmd_zh)
  label = '  ·  '.join(parts)

  bar_h = 36
  overlay = frame.copy()
  cv2.rectangle(overlay, (0, h - bar_h), (w, h), (0, 0, 0), -1)
  cv2.addWeighted(overlay, 0.4, frame, 0.6, 0, frame)
  cv2.putText(
      frame, label, (12, h - 12),
      cv2.FONT_HERSHEY_SIMPLEX, 0.55, (240, 240, 240), 1, cv2.LINE_AA,
  )
  return frame


def control_loop() -> None:
  global latest_cmd, latest_status, person_offset, person_seen, was_forward
  global latest_jpeg, fall_status, last_buffer_time, fall_suspect_elapsed
  global manual_cmd, manual_cmd_until

  print('=== CONTROL LOOP THREAD ENTER ===', flush=True)
  camera_ok = bool(cap is not None and cap.isOpened())
  if not camera_ok:
    print(
        '=== CONTROL LOOP RUNNING (NO CAMERA: telemetry + manual only) ===',
        flush=True,
    )
  else:
    print('=== CONTROL LOOP RUNNING (follow + fall + lock + front ToF) ===', flush=True)
  frame_interval = 1.0 / fall.CLIP_FPS

  while not control_stop.is_set():
    # 無相機：仍刷新佔位畫面與手動／急停，讓網頁 UWB／ToF 可看
    if not camera_ok:
      now = time.time()
      with state_lock:
        following = is_following
        man_cmd = manual_cmd
        man_until = manual_cmd_until
        distance = latest_distance
        dist_age = now - last_distance_time if last_distance_time else 999.0
        tof_snapshot = latest_tof_mm
        tof_age = now - last_tof_time if last_tof_time else 999.0

      cmd, status = 'S', 'no camera: follow vision disabled'
      next_forward = False
      if man_cmd and now <= man_until:
        cmd, status, next_forward = man_cmd, f'manual {man_cmd}', man_cmd == 'F'
      elif following:
        status = 'no camera: auto-follow paused (UWB/ToF live)'

      if cmd == 'F':
        guarded, gnote = _apply_front_tof_guard(cmd, tof_snapshot, tof_age)
        if gnote:
          status = f'{status} | {gnote}'
        cmd = guarded

      motor.send(cmd, force=(cmd == 'X'))
      with state_lock:
        latest_cmd = cmd
        latest_status = status
        person_seen = False
        was_forward = next_forward
        fall_status = 'fall: need camera'
      _publish_jpeg(_placeholder_frame('NO CAMERA — UWB/ToF'))
      time.sleep(0.2)
      continue

    ok, frame = cap.read()
    if not ok:
      _publish_jpeg(_placeholder_frame('CAMERA READ FAIL'))
      time.sleep(0.05)
      continue

    try:
      if frame.shape[1] != FRAME_WIDTH or frame.shape[0] != FRAME_HEIGHT:
        frame = cv2.resize(frame, (FRAME_WIDTH, FRAME_HEIGHT))

      results = model.track(
          source=frame,
          persist=True,
          tracker=TRACKER_CFG,
          imgsz=YOLO_IMGSZ,
          conf=YOLO_CONF,
          verbose=False,
      )
      result = results[0]
      people = extract_tracks(result, frame)
      target, lock_note = resolve_locked_target(people, frame)

      annotated = frame.copy()
      annotated = draw_people(annotated, people, locked_target_id, target)

      global aim_mode_note, smoothed_offset, last_aim_lower, feet_exit_dir
      has_person = target is not None
      if target is not None:
        offset = _smooth_offset(float(target['offset']))
        aim_mode_note = str(target.get('aim_mode') or 'body')
        bbox = target['bbox']
        if _is_lower_body_aim(aim_mode_note):
          last_aim_lower = True
          if offset < -0.08:
            feet_exit_dir = 'L'
          elif offset > 0.08:
            feet_exit_dir = 'R'
        else:
          last_aim_lower = False
          feet_exit_dir = None
      else:
        smoothed_offset = None
        offset = 0.0
        # 下半身／腳剛從畫面消失 → 留下離開方向供微轉
        if last_aim_lower and feet_exit_dir not in {'L', 'R'}:
          feet_exit_dir = _bias_dir_from_last_seen(time.time())
        aim_mode_note = 'lost'
        bbox = None

      pose = None
      if target is not None and target['kpts'] is not None:
        x1, y1, x2, y2 = target['bbox']
        pose = fall.analyze_pose_xywh_kpts(
            (x1 + x2) / 2.0,
            (y1 + y2) / 2.0,
            float(x2 - x1),
            float(y2 - y1),
            target['kpts'],
        )

      now = time.time()
      if now - last_buffer_time >= frame_interval:
        ok_jpg, jpg_buf = cv2.imencode(
            '.jpg', annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 70]
        )
        if ok_jpg:
          fall.rolling_buffer.append(jpg_buf.tobytes())
        last_buffer_time = now

      with state_lock:
        following = is_following
        detecting = is_detecting
        distance = latest_distance
        dist_age = time.time() - last_distance_time if last_distance_time else 999.0
        prev_forward = was_forward
        tof_snapshot = latest_tof_mm
        tof_age = time.time() - last_tof_time if last_tof_time else 999.0
        man_cmd = manual_cmd
        man_until = manual_cmd_until
        locked = locked_target_id

      # 跌倒只看鎖定目標
      if detecting and locked is None:
        f_status, fall_emergency, suspect_el = (
            'fall: need TARGET lock',
            False,
            0.0,
        )
      else:
        f_status, fall_emergency, suspect_el = handle_fall_logic(
            pose, annotated, detecting
        )

      need_lock = locked is None
      nearest_off = 0.0
      nearest_sim = -1.0
      zone_off = None
      zone_sim = -1.0
      if people:
        # soft-lock：靠近上次鎖定位置／最後方位，不要撿橫切過中央的路人
        ref = float(last_lock_offset if locked_target_id is not None else last_seen_offset)
        nearest_p = min(people, key=lambda p: abs(float(p['offset']) - ref))
        nearest_off = _smooth_offset(float(nearest_p['offset']))
        nearest_sim = _person_lock_sim(nearest_p)
        # 黑框內最佳衣物相似度（停看確認指定人）
        zone_people = [
            p for p in people if abs(float(p['offset'])) <= abs(CENTER_DEADZONE)
        ]
        if zone_people:
          best_z = max(zone_people, key=_person_lock_sim)
          zone_sim = _person_lock_sim(best_z)
          zone_off = float(best_z['offset'])
      cmd, status, next_forward = decide_command(
          has_person,
          offset,
          distance,
          dist_age,
          following,
          prev_forward,
          fall_emergency=fall_emergency,
          need_lock=need_lock,
          tof_mm=tof_snapshot,
          tof_age=tof_age,
          now=now,
          people_visible=len(people),
          nearest_offset=nearest_off,
          nearest_hsv_sim=nearest_sim,
          zone_hsv_sim=zone_sim,
          zone_offset=zone_off,
      )
      if following and cmd in {'L', 'R', 'Z', 'V'}:
        print(
            f'🧭 cmd={cmd} off={offset:+.2f} nearest={nearest_off:+.2f} '
            f'lock={has_person} people={len(people)} | {status}',
            flush=True,
        )

      # 手動遙控：跟隨 OFF 時才生效；X 永遠可急停
      if man_cmd and now <= man_until:
        if man_cmd == 'X' or not following:
          cmd = man_cmd
          status = f'manual {man_cmd}'
          next_forward = man_cmd == 'F'
      elif man_cmd and now > man_until:
        with state_lock:
          if manual_cmd == man_cmd:
            manual_cmd = None

      if cmd == 'F':
        guarded, gnote = _apply_front_tof_guard(cmd, tof_snapshot, tof_age)
        if gnote:
          status = f'{status} | {gnote}'
          cmd = guarded
          next_forward = False

      if fall_emergency:
        motor.send('X', force=True)
        next_forward = False
      elif following:
        # Z/V pulse 短促：force 確保每幀都送，不被節流吃掉
        motor.send(cmd, force=(cmd in {'Z', 'V', 'S', 'X'}))
      elif man_cmd and now <= man_until and man_cmd in {'F', 'B', 'L', 'R', 'A', 'D', 'S', 'X', 'Z', 'V'}:
        motor.send(cmd, force=True)
        if man_cmd in {'S', 'X'}:
          next_forward = False
      else:
        motor.send('S')
        next_forward = False

      lock_txt = (
          f'TARGET ID:{locked}' if locked is not None else 'TARGET: none'
      ) + f' | {lock_note}'

      with state_lock:
        latest_cmd = cmd
        latest_status = status
        fall_status = f_status
        fall_suspect_elapsed = suspect_el
        person_offset = offset
        person_seen = has_person
        was_forward = next_forward

      hud = draw_hud(
          annotated,
          has_person,
          offset,
          distance,
          dist_age,
          cmd,
          status,
          following,
          detecting,
          f_status,
          lock_txt,
          tof_snapshot,
      )
      ret, jpg = cv2.imencode('.jpg', hud)
      if ret:
        with jpeg_lock:
          latest_jpeg = jpg.tobytes()
    except Exception as e:
      print(f'控制迴圈例外: {e}')
      time.sleep(0.1)


def generate_frames():
  while not control_stop.is_set():
    with jpeg_lock:
      frame = latest_jpeg
    if frame is None:
      ok_jpg, jpg_buf = cv2.imencode(
          '.jpg',
          _placeholder_frame('WAITING'),
          [int(cv2.IMWRITE_JPEG_QUALITY), 60],
      )
      frame = jpg_buf.tobytes() if ok_jpg else None
      if frame is None:
        time.sleep(0.1)
        continue
    yield (
        b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + frame + b'\r\n'
    )
    time.sleep(0.05)


INDEX_HTML = """
<!doctype html>
<html lang="zh-Hant">
<head>
  <meta charset="utf-8"/>
  <meta name="viewport" content="width=device-width, initial-scale=1"/>
  <title>陪伴小車控制台</title>
  <link rel="preconnect" href="https://fonts.googleapis.com"/>
  <link rel="preconnect" href="https://fonts.gstatic.com" crossorigin/>
  <link href="https://fonts.googleapis.com/css2?family=Noto+Sans+TC:wght@400;500;700&display=swap" rel="stylesheet"/>
  <style>
    :root {
      --bg0: #0c1218; --bg1: #15202b; --panel: rgba(22, 32, 43, .92);
      --line: #2a3a4a; --text: #eef3f8; --muted: #8fa3b5;
      --ok: #2a9d5c; --danger: #d64545; --warn: #c47d12; --accent: #3b82c4;
      --chip: #1c2a38;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0; min-height: 100vh; color: var(--text);
      font-family: "Noto Sans TC", "Segoe UI", sans-serif;
      background:
        radial-gradient(900px 420px at 12% -10%, rgba(59,130,196,.22), transparent 60%),
        radial-gradient(700px 380px at 100% 0%, rgba(42,157,92,.12), transparent 55%),
        linear-gradient(165deg, var(--bg0), var(--bg1) 55%, #101820);
    }
    main { max-width: 1120px; margin: 0 auto; padding: 20px 16px 28px; }
    .top {
      display: flex; align-items: flex-end; justify-content: space-between;
      gap: 12px; flex-wrap: wrap; margin-bottom: 16px;
    }
    .brand h1 { margin: 0; font-size: 1.55rem; font-weight: 700; letter-spacing: .02em; }
    .brand p { margin: 6px 0 0; color: var(--muted); font-size: .92rem; }
    .live-pills { display: flex; gap: 8px; flex-wrap: wrap; }
    .pill {
      display: inline-flex; align-items: center; gap: 8px;
      padding: 8px 12px; border-radius: 999px; background: var(--chip);
      border: 1px solid var(--line); font-size: .85rem;
    }
    .dot { width: 8px; height: 8px; border-radius: 50%; background: #667; }
    .pill.on .dot { background: var(--ok); box-shadow: 0 0 0 3px rgba(42,157,92,.25); }
    .pill.warn .dot { background: var(--warn); }
    .banner {
      display: none; background: linear-gradient(90deg, #8b1a1a, #b91c1c);
      color: #fff; padding: 12px 14px; border-radius: 14px; margin-bottom: 14px;
      font-weight: 700; align-items: center; justify-content: space-between; gap: 12px; flex-wrap: wrap;
    }
    .banner.show { display: flex; }
    .grid { display: grid; grid-template-columns: 1.55fr .95fr; gap: 14px; }
    @media (max-width: 900px) { .grid { grid-template-columns: 1fr; } }
    .card {
      background: var(--panel); border: 1px solid var(--line);
      border-radius: 18px; padding: 14px; backdrop-filter: blur(8px);
    }
    .card h2 {
      margin: 0 0 10px; font-size: .95rem; font-weight: 500; color: var(--muted);
      letter-spacing: .04em;
    }
    .row { display: flex; gap: 8px; flex-wrap: wrap; margin-bottom: 10px; }
    button {
      border: 0; border-radius: 12px; padding: 11px 14px; font-size: .92rem;
      cursor: pointer; color: #fff; font-family: inherit; font-weight: 500;
      transition: transform .12s ease, filter .12s ease;
    }
    button:hover { filter: brightness(1.08); }
    button:active { transform: scale(.98); }
    button:disabled { opacity: .38; cursor: not-allowed; filter: none; }
    .on { background: var(--ok); }
    .off { background: var(--danger); }
    .warn { background: var(--warn); }
    .ghost { background: #334155; }
    .accent { background: var(--accent); }
    .line-btn {
      display: flex; align-items: center; justify-content: center; gap: 8px;
      width: 100%; text-decoration: none; color: #fff; font-weight: 700;
      background: #06C755; border-radius: 12px; padding: 12px 14px;
      transition: filter .12s ease, transform .12s ease;
    }
    .line-btn:hover { filter: brightness(1.06); }
    .line-btn:active { transform: scale(.98); }
    .feed-wrap {
      position: relative; border-radius: 14px; overflow: hidden;
      border: 1px solid var(--line); background: #000; aspect-ratio: 4/3;
    }
    .feed-wrap img { width: 100%; height: 100%; object-fit: cover; display: block; }
    .status-grid {
      display: grid; grid-template-columns: 1fr 1fr; gap: 8px; margin-top: 12px;
    }
    .stat {
      background: #121a22; border: 1px solid var(--line); border-radius: 14px; padding: 12px;
    }
    .stat .k { font-size: .78rem; color: var(--muted); margin-bottom: 4px; }
    .stat .v { font-size: 1.05rem; font-weight: 700; }
    .stat .v.muted { color: var(--muted); font-weight: 500; font-size: .95rem; }
    .msg {
      margin-top: 10px; padding: 12px 14px; border-radius: 14px;
      background: #121a22; border: 1px solid var(--line); color: #d7e4ef;
      font-size: .92rem; line-height: 1.5; min-height: 3.2em;
    }
    .aside { display: flex; flex-direction: column; gap: 12px; }
    .pad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; max-width: 260px; }
    .pad .spacer { visibility: hidden; }
    .pad button[data-hold] { touch-action: none; user-select: none; }
    .metric-big {
      font-size: 2rem; font-weight: 700; font-variant-numeric: tabular-nums; letter-spacing: .02em;
    }
    .metric-sub { margin-top: 4px; color: var(--muted); font-size: .85rem; }
    .meter {
      height: 8px; background: #243040; border-radius: 99px; overflow: hidden; margin-top: 10px;
    }
    .meter > span { display: block; height: 100%; background: #3cb371; width: 0%; transition: width .25s ease; }
    .meter.danger > span { background: #e74c3c; }
    details.hint { margin-top: 14px; color: var(--muted); font-size: .8rem; opacity: .9; }
    details.hint summary { cursor: pointer; }
    details.hint p { margin: 8px 0 0; line-height: 1.5; }
  </style>
</head>
<body>
  <main>
    <div id="alertBanner" class="banner">
      <span id="alertText">已確認跌倒！</span>
      <button class="ghost" onclick="api('/api/clear_alert','POST')">解除警報</button>
    </div>

    <div class="top">
      <div class="brand">
        <h1>陪伴小車</h1>
        <p>跌倒偵測 · 視覺跟隨 · 正前避障</p>
      </div>
      <div class="live-pills">
        <div class="pill" id="pillFollow"><span class="dot"></span><span>跟隨關閉</span></div>
        <div class="pill" id="pillFall"><span class="dot"></span><span>跌倒關閉</span></div>
        <div class="pill" id="pillLock"><span class="dot"></span><span>尚未鎖定</span></div>
      </div>
    </div>

    <div class="grid">
      <section class="card">
        <div class="row">
          <button class="on" onclick="api('/start_follow')">開啟跟隨</button>
          <button class="off" onclick="api('/stop_follow')">停止跟隨</button>
          <button class="warn" onclick="api('/start_detection')">開啟跌倒偵測</button>
          <button class="off" onclick="api('/stop_detection')">關閉跌倒偵測</button>
        </div>
        <div class="row">
          <button class="accent" onclick="api('/api/lock_center','POST')">鎖定畫面中央</button>
          <button class="ghost" onclick="api('/api/unlock_target','POST')">解除鎖定</button>
        </div>
        <div class="feed-wrap">
          <img src="/video_feed" alt="即時畫面"/>
        </div>
        <div class="status-grid">
          <div class="stat"><div class="k">目前動作</div><div class="v" id="statCmd">停止</div></div>
          <div class="stat"><div class="k">跌倒狀態</div><div class="v" id="statFall">關閉</div></div>
          <div class="stat"><div class="k">目標</div><div class="v" id="statTarget">未鎖定</div></div>
          <div class="stat"><div class="k">連線</div><div class="v muted" id="statLink">檢查中…</div></div>
        </div>
        <div class="msg" id="statusMsg">準備就緒</div>
      </section>

      <aside class="aside">
        <section class="card">
          <h2>手動遙控</h2>
          <p class="metric-sub" style="margin:0 0 10px">跟隨開啟時方向鍵停用；緊急煞停永遠可用</p>
          <div class="pad">
            <span class="spacer"></span>
            <button id="btnF" class="on" data-hold="F">前進</button>
            <span class="spacer"></span>
            <button id="btnL" class="accent" data-hold="A">左轉</button>
            <button id="btnS" class="ghost" onclick="tap('S')">停止</button>
            <button id="btnR" class="accent" data-hold="D">右轉</button>
            <button id="btnZ" class="accent" data-hold="Z">正轉</button>
            <button id="btnB" class="ghost" data-hold="B">倒退</button>
            <button id="btnV" class="accent" data-hold="V">反轉</button>
            <button class="off" onclick="tap('X')">緊急煞停</button>
            <span class="spacer"></span>
          </div>
        </section>

        <section class="card">
          <h2>距離</h2>
          <div class="metric-big" id="uwbBox">--</div>
          <div class="metric-sub" id="uwbAge">尚無資料</div>
        </section>

        <section class="card">
          <h2>正前障礙</h2>
          <div class="metric-big" id="tofVal">--</div>
          <div class="metric-sub" id="tofAge">單位 mm</div>
          <div class="meter" id="tofMeter"><span id="tofBar"></span></div>
        </section>

        <section class="card">
          <h2>LINE 通知</h2>
          <p class="metric-sub" style="margin:0 0 12px">加入官方帳號，跌倒確認時即時收到文字、照片與影片</p>
          {% if line_oa_url %}
          <a class="line-btn" href="{{ line_oa_url }}" target="_blank" rel="noopener noreferrer">加入 LINE 官方帳號</a>
          {% else %}
          <button class="ghost" type="button" disabled title="請在 .env 設定 LINE_OA_URL">尚未設定加入連結</button>
          <p class="metric-sub" style="margin-top:8px">在 .env 填入 LINE_OA_URL=https://line.me/R/ti/p/@你的帳號</p>
          {% endif %}
        </section>
      </aside>
    </div>

    <details class="hint">
      <summary>進階參數</summary>
      <p>
        置中死區 ±{{ deadzone }} · 前進 ≥ {{ start }}m · 停止 &lt; {{ stop }}m ·
        跌倒確認 {{ confirm }}s · 正前避障 {{ avoid }}mm · {{ version }}
      </p>
    </details>
  </main>
  <script>
    const AVOID = {{ avoid }};
    const CMD_ZH = {F:'前進', B:'倒退', L:'微左', R:'微右', A:'左轉', D:'右轉', Z:'正轉', V:'反轉', S:'停止', X:'緊急煞停'};
    let holdTimer = null;
    let following = false;

    let holdActive = null; // 目前按住的命令
    async function api(path, method='GET', body=null, doRefresh=true) {
      const opt = { method };
      if (body) {
        opt.headers = {'Content-Type': 'application/json'};
        opt.body = JSON.stringify(body);
      }
      await fetch(path, opt);
      // 按住期間不要每次 refresh，避免 DOM 更新弄丟 pointer → 提早變 S／像直行
      if (doRefresh) refresh();
    }
    async function tap(cmd) {
      await api('/api/manual_cmd', 'POST', {cmd, hold_ms: 200});
    }
    function hold(cmd) {
      if (following && cmd !== 'X') return;
      holdActive = cmd;
      const ms = 900;
      api('/api/manual_cmd', 'POST', {cmd, hold_ms: ms}, false);
      if (holdTimer) clearInterval(holdTimer);
      holdTimer = setInterval(() => {
        if (holdActive !== cmd) return;
        api('/api/manual_cmd', 'POST', {cmd, hold_ms: ms}, false);
      }, 200);
    }
    function releaseHold() {
      if (holdTimer) { clearInterval(holdTimer); holdTimer = null; }
      holdActive = null;
      api('/api/manual_cmd', 'POST', {cmd: 'S', hold_ms: 250}, true);
    }
    // pointer：只在真正 pointerup／cancel 鬆手；不要聽 lostpointercapture（手機常誤觸）
    document.querySelectorAll('[data-hold]').forEach((el) => {
      const cmd = el.getAttribute('data-hold');
      el.addEventListener('pointerdown', (e) => {
        if (e.button != null && e.button !== 0) return;
        e.preventDefault();
        try { el.setPointerCapture(e.pointerId); } catch (_) {}
        hold(cmd);
      });
      el.addEventListener('pointerup', (e) => {
        e.preventDefault();
        releaseHold();
      });
      el.addEventListener('pointercancel', () => releaseHold());
    });
    function setManualEnabled(on) {
      following = on;
      ['btnF','btnB','btnL','btnR','btnZ','btnV'].forEach(id => {
        const el = document.getElementById(id);
        if (el) el.disabled = on;
      });
    }
    function setPill(id, on, text, cls) {
      const el = document.getElementById(id);
      if (!el) return;
      el.className = 'pill' + (cls ? ' ' + cls : (on ? ' on' : ''));
      el.querySelector('span:last-child').textContent = text;
    }
    function humanFall(j) {
      if (!j.detecting) return '關閉';
      if (j.fall_alert_active) return '已確認跌倒';
      if (j.fall_suspect_elapsed > 0 && j.fall_suspect_elapsed < j.fall_confirm_seconds) {
        return '疑似跌倒 ' + Number(j.fall_suspect_elapsed).toFixed(1) + 's';
      }
      const s = String(j.fall_status || '');
      if (s.includes('normal')) return '正常';
      if (s.includes('need TARGET') || s.includes('no locked')) return '需先鎖定';
      return '偵測中';
    }
    function humanMsg(j) {
      if (j.fall_alert_active) return '已確認跌倒，車輛已緊急煞停。';
      if (j.search_exhausted) return '搜尋逾時已停止，請再鎖定目標或讓指定人入鏡。';
      const rec = String(j.recovery || '');
      if (rec.includes('lost grace')) return '目標暫時消失，稍候重連…';
      if (rec.includes('search bias')) return '依最後方位搜尋中…';
      if (rec.includes('search spin')) return '原地搜尋目標中…';
      if (rec.includes('stuck')) return '疑似卡住，已停止前進。';
      if (rec.includes('tof: front')) return '正前過近，已停止。';
      if (!j.locked_target_id) return '請先鎖定畫面中央的人，再開啟跟隨。';
      if (j.following && j.person_seen) return '正在跟隨鎖定目標。';
      if (j.following && !j.person_seen) return '跟隨中，但尚未看到鎖定目標。';
      return '準備就緒。';
    }

    async function refresh() {
      try {
        const r = await fetch('/api/status?t=' + Date.now(), { cache: 'no-store' });
        if (!r.ok) throw new Error('HTTP ' + r.status);
        const j = await r.json();
        setManualEnabled(!!j.following);

        const banner = document.getElementById('alertBanner');
        if (banner) {
          if (j.fall_alert_active) {
            banner.classList.add('show');
            const at = document.getElementById('alertText');
            if (at) at.textContent = '已確認跌倒！';
          } else banner.classList.remove('show');
        }

        setPill('pillFollow', !!j.following, j.following ? '跟隨中' : '跟隨關閉', j.following ? 'on' : '');
        setPill('pillFall', !!j.detecting, j.detecting ? '跌倒偵測中' : '跌倒關閉', j.detecting ? 'warn' : '');
        const locked = j.locked_target_id != null;
        setPill('pillLock', locked, locked ? ('已鎖定 #' + j.locked_target_id) : '尚未鎖定', locked ? 'on' : '');

        document.getElementById('statCmd').textContent = CMD_ZH[j.cmd] || (j.cmd || '停止');
        document.getElementById('statFall').textContent = humanFall(j);
        document.getElementById('statTarget').textContent = locked
          ? (j.person_seen ? '鎖定目標在畫面中' : '尋找目標中')
          : '未鎖定';
        const linkOk = !!j.uwb_ok && !!j.motor_ok;
        document.getElementById('statLink').textContent = linkOk ? '感測 / 馬達正常' : '連線異常，請檢查 USB';
        document.getElementById('statusMsg').textContent = humanMsg(j);

        const dist = j.distance;
        const dAge = Number(j.distance_age);
        const uwbStale = dAge > Number(j.uwb_stale_seconds || 1);
        document.getElementById('uwbBox').textContent =
          (dist === null || dist === undefined) ? '--' : (Number(dist).toFixed(2) + ' m');
        document.getElementById('uwbAge').textContent =
          (!Number.isFinite(dAge) || dAge > 60) ? '尚無資料'
            : (uwbStale ? '訊號逾時' : '即時');

        const tof = Number(j.tof_mm);
        const tAge = Number(j.tof_age);
        const tofShow = Number.isFinite(tof) ? tof : 8190;
        document.getElementById('tofVal').textContent =
          (tofShow >= 8000) ? '--' : (tofShow + ' mm');
        document.getElementById('tofAge').textContent =
          (!Number.isFinite(tAge) || tAge > 2) ? '訊號逾時或無資料'
            : (tofShow < AVOID ? '過近，前進會停止' : '安全距離');
        const meter = document.getElementById('tofMeter');
        const bar = document.getElementById('tofBar');
        const pct = Math.max(0, Math.min(100, (tofShow / 1000) * 100));
        if (bar) bar.style.width = pct + '%';
        if (meter) meter.className = 'meter' + (tofShow < AVOID ? ' danger' : '');
      } catch (e) {
        console.error(e);
        document.getElementById('statusMsg').textContent = '無法更新狀態，請重新整理頁面。';
      }
    }
    refresh();
    setInterval(refresh, 400);
  </script>
</body>
</html>
"""


@app.route('/')
def index():
  return render_template_string(
      INDEX_HTML,
      deadzone=CENTER_DEADZONE,
      start=START_DIST,
      stop=STOP_DIST,
      confirm=fall.FALL_CONFIRM_SECONDS,
      sens=fall.FALL_SENSITIVITY,
      avoid=AVOID_MM,
      uwb=UWB_SERIAL_PORT,
      gesture='ON' if ENABLE_GESTURE_LOCK else 'OFF',
      version=APP_VERSION,
      line_oa_url=LINE_OA_URL,
  )


@app.route('/video_feed')
def video_feed():
  return Response(generate_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')


@app.route('/media/<path:subpath>')
def media_files(subpath: str):
  target = (BASE_DIR / subpath).resolve()
  events_root = (BASE_DIR / 'events').resolve()
  if not str(target).startswith(str(events_root)) or not target.is_file():
    return 'Not Found', 404
  return send_file(target)


@app.route('/start_follow')
def start_follow():
  global is_following, follow_engage_at, search_exhausted
  global target_lost_since, search_spin_since, search_bias_cmd
  with state_lock:
    is_following = True
    follow_engage_at = time.time()
    search_exhausted = False
    target_lost_since = None
    search_spin_since = None
    search_bias_cmd = None
  _reset_steer_pulse()
  # 開啟跟隨先停穩，不要再送測試自轉 Z（舊版會一開跟隨就左轉丟目標）
  motor.send('S', force=True)
  print(
      f'▶️ 開啟跟隨｜settle={FOLLOW_SETTLE_SECONDS:.1f}s｜via_uwb={MOTOR_VIA_UWB}',
      flush=True,
  )
  return jsonify({'ok': True, 'following': True})


@app.route('/stop_follow')
def stop_follow():
  global is_following, manual_cmd, follow_engage_at
  with state_lock:
    is_following = False
    manual_cmd = None
    follow_engage_at = None
  _reset_steer_pulse()
  motor.send('S', force=True)
  print('⏹️ 停止跟隨', flush=True)
  return jsonify({'ok': True, 'following': False})


@app.route('/start_detection')
def start_detection():
  global is_detecting
  with state_lock:
    is_detecting = True
  print('▶️ 開啟跌倒偵測', flush=True)
  return jsonify({'ok': True, 'detecting': True})


@app.route('/stop_detection')
def stop_detection():
  global is_detecting, active_event, fall_start_time
  with state_lock:
    is_detecting = False
  if active_event is not None:
    fall.discard_suspect_event(active_event, '手動關閉偵測')
    active_event = None
  fall_start_time = None
  print('⏹️ 關閉跌倒偵測', flush=True)
  return jsonify({'ok': True, 'detecting': False})


@app.route('/api/lock_center', methods=['POST', 'GET'])
def api_lock_center():
  global lock_request_center
  with state_lock:
    lock_request_center = True
  return jsonify({'ok': True, 'msg': 'lock center requested'})


@app.route('/api/unlock_target', methods=['POST', 'GET'])
def api_unlock_target():
  global locked_target_id, locked_target_hist, locked_target_hist_upper, gesture_raise_since
  global target_lost_since, search_spin_since, search_exhausted, search_bias_cmd
  global stuck_forward_since, stuck_dist_ref, follow_recovery_note
  global lock_miss_since, last_lock_offset, last_lock_bbox
  global person_clear_side, person_recentered, last_aim_lower, feet_exit_dir
  with state_lock:
    locked_target_id = None
    locked_target_hist = None
    locked_target_hist_upper = None
    gesture_raise_since.clear()
    target_lost_since = None
    search_spin_since = None
    search_bias_cmd = None
    search_exhausted = False
    stuck_forward_since = None
    stuck_dist_ref = None
    follow_recovery_note = ''
    lock_miss_since = None
    last_lock_offset = 0.0
    last_lock_bbox = None
    person_clear_side = None
    person_recentered = True
    last_aim_lower = False
    feet_exit_dir = None
  _reset_steer_pulse()
  print('🔓 已解除目標鎖定', flush=True)
  return jsonify({'ok': True, 'locked_target_id': None})


@app.route('/api/manual_cmd', methods=['POST'])
def api_manual_cmd():
  global manual_cmd, manual_cmd_until
  data = request.get_json(silent=True) or {}
  cmd = str(data.get('cmd', 'S')).upper()[:1]
  if cmd not in {'F', 'B', 'L', 'R', 'A', 'D', 'Z', 'V', 'S', 'X'}:
    return jsonify({'ok': False, 'error': 'invalid cmd'}), 400
  hold_ms = float(data.get('hold_ms', 300))
  hold_ms = max(80.0, min(hold_ms, 2000.0))

  with state_lock:
    following = is_following

  # 安全互鎖：跟隨 ON 時禁用方向鍵；X 永遠允許
  if following and cmd not in {'X', 'S'}:
    return jsonify({'ok': False, 'error': 'follow ON: manual steer disabled'}), 409

  with state_lock:
    manual_cmd = cmd
    manual_cmd_until = time.time() + (hold_ms / 1000.0)

  if cmd == 'X':
    motor.send('X', force=True)
  return jsonify({'ok': True, 'cmd': cmd})


@app.route('/api/clear_alert', methods=['POST', 'GET'])
def api_clear_alert():
  global fall_alert_active, fall_alert_ts
  with state_lock:
    fall_alert_active = False
    fall_alert_ts = ''
  return jsonify({'ok': True})


@app.route('/status')
@app.route('/api/status')
def status():
  with state_lock:
    dist = latest_distance
    age = time.time() - last_distance_time if last_distance_time else 999.0
    tof_age = time.time() - last_tof_time if last_tof_time else 999.0
    return jsonify(
        {
            'following': is_following,
            'detecting': is_detecting,
            'cmd': latest_cmd,
            'status': latest_status,
            'fall_status': fall_status,
            'fall_suspect_elapsed': fall_suspect_elapsed,
            'fall_confirm_seconds': fall.FALL_CONFIRM_SECONDS,
            'fall_alert_active': fall_alert_active,
            'fall_alert_ts': fall_alert_ts,
            'distance': dist,
            'distance_age': age,
            'uwb_stale_seconds': UWB_STALE_SECONDS,
            'vl53_enabled': True,
            'tof_mm': latest_tof_mm,
            'tof_age': tof_age,
            'tof_label': TOF_LABEL,
            'avoid_mm': AVOID_MM,
            'recovery': follow_recovery_note,
            'search_exhausted': search_exhausted,
            'person_seen': person_seen,
            'offset': person_offset,
            'locked_target_id': locked_target_id,
            'uwb_ok': uwb_reader.ok,
            'uwb_error': uwb_reader.last_error,
            'motor_ok': motor.ok,
            'motor_error': motor.last_error,
            'motor_via_uwb': motor.via_uwb,
            'motor_port': MOTOR_SERIAL_PORT,
            'version': APP_VERSION,
        }
    )


if __name__ == '__main__':
  print(f'=== APP_VERSION={APP_VERSION} ===', flush=True)
  print(f'=== FILE={Path(__file__).resolve()} ===', flush=True)
  print(
      f'=== FOLLOW START={START_DIST:g}m STOP={STOP_DIST:g}m '
      f'UWB_OFFSET={UWB_DIST_OFFSET_M:g} ToF_STOP={FOLLOW_TOF_STOP_MM}mm ===',
      flush=True,
  )
  print(
      f'=== CAMERA {FRAME_WIDTH}x{FRAME_HEIGHT} YOLO_IMGSZ={YOLO_IMGSZ} '
      f'conf={YOLO_CONF:g} ===',
      flush=True,
  )
  print(f'=== FALL_SENSITIVITY={fall.FALL_SENSITIVITY:g} ===', flush=True)
  print(f'=== TRACKER={TRACKER_CFG} VL53=front-only AVOID_MM={AVOID_MM} ===', flush=True)
  uwb_reader.start()
  motor.open()
  print('=== STARTING CONTROL THREAD ===', flush=True)
  control_thread = threading.Thread(target=control_loop, name='control_loop', daemon=True)
  control_thread.start()
  time.sleep(0.5)
  print(f'=== CONTROL THREAD ALIVE={control_thread.is_alive()} ===', flush=True)
  print(f'🌐 開啟 http://<樹莓派IP>:{PORT}', flush=True)
  try:
    app.run(host=HOST, port=PORT, threaded=True, use_reloader=False)
  finally:
    control_stop.set()
    motor.close()
    uwb_reader.close()
    cap.release()
