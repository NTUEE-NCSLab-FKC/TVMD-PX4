#!/usr/bin/env python3
"""
PFA Roll + Pitch Cone (Coning) Tracking — DEBUG_VECT stream (pymavlink)
=======================================================================
pfa_rollpitch_cone.py 的串流版：姿態指令不再用 PARAM_SET，而是以 CMD_HZ 連續送
MAVLink DEBUG_VECT "att_cmd"，由 pfa_pos_control 以角速度外插成連續的指令。
原地懸停，roll 與 pitch 以相差 90° 的正弦波擺動，機身傾斜方向繞圈（錐形擺動），
位置維持不動。

■ 需要的韌體
  pfa_pos_control 需含 PFA_ATT_SRC / PFA_ATT_TOUT / PFA_ATT_EXTR / PFA_ATT_SLEW
  （啟動時會檢查）。腳本在開始時設 PFA_ATT_SRC = 1，結束或中止時設回 0。

■ 姿態指令怎麼送進 PX4
    θ_roll(t)  = ROLL_AMP_DEG  · e(t) · sin(ωt)
    θ_pitch(t) = PITCH_AMP_DEG · e(t) · sin(ωt + PITCH_PHASE_DEG)
    ω = 2π / SINE_PERIOD_S，e(t) 為最小 jerk 淡入 / 淡出包絡
  每拍送 DEBUG_VECT(name="att_cmd", x = roll°, y = pitch°, z = 取樣時間 t [s])。
  DEBUG_VECT 只有三個欄位，所以角速度不另外送：韌體用最近兩筆的
    rate = (θ_k − θ_{k−1}) / (z_k − z_{k−1})
  算出（用送出端時間，到達時間的抖動不影響；掉一包只是跨兩個週期），
  兩筆之間外插 θ = θ_k + rate · age（age ≤ PFA_ATT_EXTR），數傳停頓時指令不會卡住。
  超過 PFA_ATT_TOUT 沒收到新值 → 以 PFA_ATT_SLEW 漸變回 PFA_DES_ROLL/PITCH（= 0）。

■ 延遲補償（CMD_LEAD_ROLL_S / CMD_LEAD_PITCH_S，每軸各自）
  SITL（12_57_28 / 13_05_51）實測姿態比 setpoint 落後 0.37–0.42 s，扣掉延遲後誤差只剩
  1.5–3°；延遲主要來自姿態迴路（P/D、沒有角速度前饋），不是數傳。腳本送出
    送出 roll(t)  = 參考 roll(t + CMD_LEAD_ROLL_S)
    送出 pitch(t) = 參考 pitch(t + CMD_LEAD_PITCH_S)
  對單一頻率的正弦 / 錐形擺動等於把各軸相位提前 ω·lead，讓實測姿態對齊參考軌跡(t)。
  兩軸的姿態迴路延遲不一定相同（實機 log 549 / 550：roll 約 0.27 s、pitch 約 0.46 s），
  所以各自設定。DEBUG_VECT 的 z 仍是取樣時間 t（韌體以 Δ值/Δz 算角速度，與提前量無關）。
  結束時印出每軸的「剩餘延遲」與建議值；延遲會隨振幅 / 週期 / 增益改變。lead = 0 即不補償。

■ 姿態偏差補償（BIAS_*）
  指令 0° 懸停時實測姿態有穩態偏差 b（SITL 14_38_27：roll ≈ +1.0°、pitch ≈ +2.4°；
  重心 / 力矩干擾，姿態迴路沒有積分）。擺動前先以 0° 懸停 BIAS_MEASURE_S 秒量測
  平均偏差 b，之後串流送出
    送出值(t) = 參考軌跡(t + lead) − b
  讓「實測」姿態以真正的 0° 為中心擺動。量完後先送 −b 懸停 BIAS_SETTLE_S 秒並印出
  殘差；擺動結束後的懸停也維持 −b，降落前才關串流。補償只移動指令，干擾力矩仍在，
  兩側可用的舵機角度不對稱。統計的誤差是 參考 − 實測。

■ 量測
  ATTITUDE（實際姿態）與 ATTITUDE_TARGET（pfa_pos_control 發布、姿態讓步之後的
  setpoint）各 10 Hz。結束時統計：指令 − 實際、setpoint − 實際、合成傾角。
  姿態讓步會把超出 PFA_YIELD_TILT 的指令限制住，此時 cmd 與 sp 會不同。

■ 數傳頻寬（57600 baud，每方向約 5.7 kB/s）
  上行：DEBUG_VECT 約 42 B × CMD_HZ（30 Hz ≈ 1.3 kB/s）+ setpoint 約 65 B × SP_RATE_HZ
  （20 Hz ≈ 1.3 kB/s）。下行：ATTITUDE + ATTITUDE_TARGET + LOCAL_POSITION_NED 約 1 kB/s。
  SITL（UDP）可把 CMD_HZ 提高到 50。

■ 安全
  - 期間若離開 OFFBOARD 或被上鎖，立即停止串流並把 PFA_ATT_SRC 設回 0、
    PFA_DES_ROLL/PITCH 設回 0，之後不再切換模式，交給飛手 / failsafe 處理
  - 腳本當掉或斷線：韌體在 PFA_ATT_TOUT 後自己漸變回參數值（0°）
  - 任何例外 / Ctrl-C 也會先把參數設回再離開

■ 起飛
  與 pfa_pitch_tracking_smooth.py 相同的平滑起飛。OFFBOARD 下必須 PFA_TKF_BYP = 1。

Usage: python3 pfa_rollpitch_cone_stream.py [connection]   (預設 udp:127.0.0.1:14550)
"""

import time
import sys
import math
import struct
import threading
from pymavlink import mavutil

# ─────────────────────────────────────────────────────────────
# Configuration
# ─────────────────────────────────────────────────────────────
CONNECTION        = sys.argv[1] if len(sys.argv) > 1 else 'udp:127.0.0.1:14550'

TARGET_ALT_M      = 1.0    # 懸停高度 (m)；光流 SENS_FLOW_MINHGT = 0.8 m，建議 ≥ 1.0

ROLL_AMP_DEG      = 20.0   # roll 振幅 (deg)，正值 = 右翼朝下
PITCH_AMP_DEG     = 20.0   # pitch 振幅 (deg)，正值 = 機頭朝上
SINE_PERIOD_S     = 10   # 正弦週期 (s)；峰值角速度 = 2π·A/T（20°, 10 s → 12.6°/s）
CONE_CCW          = True   # True: 俯視逆時針（後→右→前→左）; False: 順時針
PITCH_PHASE_DEG   = 90.0 if CONE_CCW else -90.0   # pitch 相對 roll 的相位 (deg)
NUM_CYCLES        = 4      # 滿振幅的完整週期數
ENV_RAMP_S        = SINE_PERIOD_S   # 振幅包絡淡入 / 淡出時間 (s)
MAX_AMP_DEG       = 60.0   # 振幅硬上限 (deg)

CMD_HZ            = 30.0   # DEBUG_VECT "att_cmd" 送出頻率 (Hz)；SITL 可 50，57600 數傳建議 ≤ 30
CMD_LEAD_ROLL_S   = 0.27   # roll 指令提前量 (s)：送 t + lead 的值，補償姿態迴路延遲；0 = 不補償
CMD_LEAD_PITCH_S  = 0.46   # pitch 指令提前量 (s)（實機 log 549 / 550 估計值）
# 韌體串流參數；None = 不改 FCU 目前的值
ATT_TOUT_S        = None   # PFA_ATT_TOUT：多久沒收到就回到參數值 (s，預設 0.5)
ATT_EXTR_S        = None   # PFA_ATT_EXTR：外插最長時間 (s，預設 0.3)
ATT_SLEW_DPS      = None   # PFA_ATT_SLEW：切換來源時的漸變速率 (deg/s，預設 60)

HOVER_BEFORE_S    = 5.0    # 開始擺動前的懸停時間 (s)

# 姿態偏差補償：送出值 = 參考 − 偏差 b（b = 指令 0° 懸停時的實測平均姿態）
BIAS_COMP         = True   # False = 不補償
BIAS_MEASURE_S    = 5.0    # 量測時間 (s)：PFA_DES_ROLL/PITCH = 0°、無串流時懸停，取實測平均
BIAS_MAX_DEG      = 8.0    # 偏差上限 (deg)：超過視為異常，補償量限制在 ±BIAS_MAX_DEG
BIAS_SETTLE_S     = 3.0    # 送 −b 後等待姿態穩定、再驗證殘差的時間 (s)
HOVER_AFTER_S     = 5.0    # 擺動結束、姿態歸零後的懸停時間 (s)
ALT_TOL           = 0.25   # 高度穩定容許誤差 (m)
HOVER_STABLE_TIME = 2.0    # 高度在容許範圍內需持續的時間 (s)
ALT_WAIT_TIMEOUT  = 15.0   # 等待高度穩定的上限 (s)

# 平滑起飛
CLIMB_PEAK_MPS    = 0.2    # 爬升最小 jerk 曲線的峰值速度 (m/s)
CLIMB_MIN_S       = 3.0    # 爬升最短時間 (s)
TAKEOFF_SETTLE_S  = 0.5    # PX4 起飛緩升結束後再多等的時間 (s)
MIN_JERK_PEAK     = 1.875  # 最小 jerk 曲線：峰值速度 = 1.875 × 距離 / 時間

# offboard setpoint 串流頻率 (Hz)。PX4 只要求間隔 < COM_OF_LOSS_T (1 s)；
# 經 57600 baud 數傳時每筆 65 B，10 Hz ≈ 650 B/s 已足夠且不壅塞鏈路
SP_RATE_HZ        = 20.0
LOG_PERIOD_S      = 0.5    # 追蹤狀態印出間隔 (s)

# 遙測串流 (msg id → Hz)：ATTITUDE 10 Hz（姿態追蹤）、LOCAL_POSITION_NED 5 Hz、
# ATTITUDE_TARGET 10 Hz（讓步後的 setpoint）、SERVO_OUTPUT_RAW 2 Hz（舵機角度監看）
_STREAMS_HZ = {30: 10.0, 83: 10.0, 32: 5.0, 36: 2.0}

_OMEGA     = 2.0 * math.pi / SINE_PERIOD_S
_PHASE_RAD = math.radians(PITCH_PHASE_DEG)
_FULL_S    = NUM_CYCLES * SINE_PERIOD_S
_TOTAL_S   = 2.0 * ENV_RAMP_S + _FULL_S

if max(abs(ROLL_AMP_DEG), abs(PITCH_AMP_DEG)) > MAX_AMP_DEG:
    sys.exit(f"ROLL/PITCH_AMP_DEG 超過 MAX_AMP_DEG = {MAX_AMP_DEG}°")

# ─────────────────────────────────────────────────────────────
# Connect
# ─────────────────────────────────────────────────────────────
print(f"Connecting to PX4 ({CONNECTION})...")
master = mavutil.mavlink_connection(CONNECTION)
master.wait_heartbeat()
master.target_component = 1
print(f"  Connected – system {master.target_system}, component {master.target_component}")
print(f"  Plan (cone, {'CCW' if CONE_CCW else 'CW'}): alt={TARGET_ALT_M} m  roll ±{ROLL_AMP_DEG}°  pitch ±{PITCH_AMP_DEG}°  "
      f"period={SINE_PERIOD_S} s  phase={PITCH_PHASE_DEG}°  "
      f"{ENV_RAMP_S:.0f} s fade-in + {NUM_CYCLES} cycles + {ENV_RAMP_S:.0f} s fade-out "
      f"= {_TOTAL_S:.0f} s  (DEBUG_VECT @ {CMD_HZ:.0f} Hz, lead roll {CMD_LEAD_ROLL_S:.2f} s / pitch {CMD_LEAD_PITCH_S:.2f} s)")
print(f"  Peak rate: roll {math.degrees(_OMEGA) * math.radians(ROLL_AMP_DEG):.1f}°/s  "
      f"pitch {math.degrees(_OMEGA) * math.radians(PITCH_AMP_DEG):.1f}°/s")

# PX4 在 GCS link 預設不一定送這些訊息（或頻率很低），用 MAV_CMD_SET_MESSAGE_INTERVAL 訂閱
for _msg_id, _hz in _STREAMS_HZ.items():
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
        float(_msg_id), 1e6 / _hz,
        0, 0, 0, 0, 0)
    time.sleep(0.05)
print("  Requested ATTITUDE 10 Hz + ATTITUDE_TARGET 10 Hz + LOCAL_POSITION_NED 5 Hz + SERVO_OUTPUT_RAW 2 Hz")


# ─────────────────────────────────────────────────────────────
# Telemetry state cache（只由 _rx_worker 寫入，主執行緒只讀）
# ─────────────────────────────────────────────────────────────
_ned    = {'x': 0.0, 'y': 0.0, 'z': -0.01, 't': 0.0}   # LOCAL_POSITION_NED
_att    = {'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0, 't': 0.0}  # ATTITUDE (NED/FRD)
_att_sp = {'roll': 0.0, 'pitch': 0.0, 't': 0.0}               # ATTITUDE_TARGET（讓步後）
# SERVO_OUTPUT_RAW：實機 servos 在 port=1 (AUX)；SITL 全部在 port=0（ch4-11 = servos）
_act    = {'servos': [], 'sitl_detected': False}
_hb     = {'main_mode': None, 'sub_mode': None, 'armed': False, 't': 0.0}  # 飛控 HEARTBEAT
_params   = {}                         # PARAM_VALUE: name → (value, recv_time)
_param_cv = threading.Condition()

_PX4_MODE_NAMES = {1: 'MANUAL', 2: 'ALTCTL', 3: 'POSCTL', 4: 'AUTO',
                   5: 'ACRO', 6: 'OFFBOARD', 7: 'STABILIZED', 8: 'RATTITUDE'}


def _handle_msg(msg):
    t = msg.get_type()
    if t == 'LOCAL_POSITION_NED':
        _ned['x'], _ned['y'], _ned['z'] = msg.x, msg.y, msg.z
        _ned['t'] = time.time()
    elif t == 'ATTITUDE':
        _att['roll'], _att['pitch'], _att['yaw'] = msg.roll, msg.pitch, msg.yaw
        _att['t'] = time.time()
    elif t == 'ATTITUDE_TARGET':
        w, x, y, z = msg.q
        _att_sp['roll']  = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        _att_sp['pitch'] = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
        _att_sp['t'] = time.time()
    elif t == 'HEARTBEAT':
        # 只看飛控本身的 heartbeat（排除 GCS / MAVProxy / companion）
        if (msg.get_srcSystem() != master.target_system
                or msg.type == mavutil.mavlink.MAV_TYPE_GCS
                or msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID):
            return
        main_mode = (msg.custom_mode >> 16) & 0xFF
        sub_mode  = (msg.custom_mode >> 24) & 0xFF
        if _hb['main_mode'] is not None and main_mode != _hb['main_mode']:
            print(f"\n  [MODE] {_PX4_MODE_NAMES.get(_hb['main_mode'], _hb['main_mode'])}"
                  f" → {_PX4_MODE_NAMES.get(main_mode, main_mode)}"
                  f"  (setpoint 最大間隔 {_sp_stat['max_gap']*1000:.0f} ms)", flush=True)
        _hb['main_mode'], _hb['sub_mode'] = main_mode, sub_mode
        _hb['armed'] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        _hb['t'] = time.time()
    elif t == 'PARAM_VALUE':
        name = msg.param_id.rstrip('\x00')
        with _param_cv:
            _params[name] = (msg.param_value, time.time())
            _param_cv.notify_all()
    elif t == 'STATUSTEXT':
        print(f"\n  [PX4] {msg.text.rstrip(chr(0))}", flush=True)
    elif t == 'SERVO_OUTPUT_RAW':
        ch = [msg.servo1_raw,  msg.servo2_raw,  msg.servo3_raw,  msg.servo4_raw,
              msg.servo5_raw,  msg.servo6_raw,  msg.servo7_raw,  msg.servo8_raw,
              msg.servo9_raw,  msg.servo10_raw, msg.servo11_raw, msg.servo12_raw]
        if msg.port == 0:
            if not _act['sitl_detected'] and any(1100 < v < 1900 for v in ch[4:12]):
                _act['sitl_detected'] = True
            if _act['sitl_detected']:
                _act['servos'] = ch[4:12]
        elif msg.port == 1:
            _act['sitl_detected'] = False   # 有 port=1 → 實機
            _act['servos'] = ch[:8]


def _rx_worker():
    """唯一讀取 socket 的執行緒。主執行緒完全不呼叫 recv_match，
    因此任何等待（ACK、模式、arm）都不會卡住 setpoint 串流。"""
    while _running.is_set():
        try:
            msg = master.recv_match(blocking=True, timeout=0.1)
        except Exception as e:          # 單一壞封包不應終止接收執行緒
            print(f"\n  [RX] error: {e}", flush=True)
            continue
        if msg is not None and msg.get_type() != 'BAD_DATA':
            _handle_msg(msg)


def servo_max_deg():
    """所有舵機中偏轉最大的角度（±30° ↔ 1200–1800 µs）；無資料回傳 None。"""
    s = _act['servos']
    if not s:
        return None
    return max(abs(v - 1500) / 300.0 * 30.0 for v in s)


# ─────────────────────────────────────────────────────────────
# Background setpoint thread
# 唯一負責 offboard setpoint 的執行緒，固定 SP_RATE_HZ 發送，與主迴圈完全解耦。
# PX4 offboardCheck：offboard_control_mode 超過 COM_OF_LOSS_T（預設 1 s）未更新
# 即判定 offboard signal lost → failsafe 切到 Position mode。
# ─────────────────────────────────────────────────────────────
_tx_lock   = threading.Lock()      # pymavlink 的 mav.send() 非 thread-safe（seq 計數）
_running   = threading.Event()     # rx / setpoint 執行緒存活旗標
_running.set()
# 目前 setpoint (NED)：((x, y, z), (vx, vy, vz), (ax, ay, az), yaw)。
# 主執行緒以單一 tuple 指派更新（原子操作），_sp_worker 每次讀一份完整快照。
_sp_pvay   = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)
# position + velocity + acceleration + yaw，只忽略 yaw_rate (bit 11)
_SP_TYPE_MASK = 0b0000100000000000
_sp_active = threading.Event()
_sp_active.set()
_sp_stat   = {'last': 0.0, 'max_gap': 0.0}


def _send(fn, *args):
    with _tx_lock:
        fn(*args)


def _sp_worker():
    period = 1.0 / SP_RATE_HZ
    next_t = time.monotonic()
    while _running.is_set():
        if _sp_active.is_set():
            (x, y, z), (vx, vy, vz), (ax, ay, az), yaw = _sp_pvay
            _send(master.mav.set_position_target_local_ned_send,
                  0, master.target_system, master.target_component,
                  mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                  _SP_TYPE_MASK,
                  x, y, z,
                  vx, vy, vz,
                  ax, ay, az,
                  yaw, 0)
            now = time.monotonic()
            if _sp_stat['last']:
                gap = now - _sp_stat['last']
                _sp_stat['max_gap'] = max(_sp_stat['max_gap'], gap)
                if gap > 0.3:
                    print(f"\n  [SP] WARNING: setpoint gap {gap*1000:.0f} ms", flush=True)
            _sp_stat['last'] = now
        # 以絕對時間排程，避免 sleep 誤差累積；落後太多則重新對齊
        next_t += period
        delay = next_t - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        else:
            next_t = time.monotonic()


_rx_thread = threading.Thread(target=_rx_worker, daemon=True)
_sp_thread = threading.Thread(target=_sp_worker, daemon=True)
_rx_thread.start()
_sp_thread.start()


# ─────────────────────────────────────────────────────────────
# MAVLink helpers（皆不讀 socket，只讀 _rx_worker 的快取）
# ─────────────────────────────────────────────────────────────

def set_pva(p, v=(0.0, 0.0, 0.0), a=(0.0, 0.0, 0.0), yaw=None):
    """更新 setpoint 位置 / 速度 / 加速度 / yaw (NED)；實際發送由 _sp_worker 負責。"""
    global _sp_pvay
    _sp_pvay = (tuple(p), tuple(v), tuple(a), _sp_pvay[3] if yaw is None else yaw)


def min_jerk(t: float, T: float):
    """最小 jerk 曲線 s(t)∈[0,1]：回傳 (s, ṡ, s̈)，起訖速度與加速度皆為 0。"""
    if t <= 0.0:
        return 0.0, 0.0, 0.0
    if t >= T:
        return 1.0, 0.0, 0.0
    u = t / T
    return (u**3 * (10.0 - 15.0 * u + 6.0 * u * u),
            30.0 * u * u * (1.0 - u) ** 2 / T,
            60.0 * u * (1.0 - u) * (1.0 - 2.0 * u) / (T * T))


def param_set(name: str, value: float, retries: int = 5, timeout: float = 1.5) -> bool:
    """PARAM_SET + 等待 PARAM_VALUE ACK，並驗證 FCU 回傳值與設定值一致。
    ACK 由 _rx_worker 接收，等待期間 setpoint 串流不受影響。"""
    nb = name.encode('utf-8')
    for attempt in range(retries):
        t_sent = time.time()
        _send(master.mav.param_set_send,
              master.target_system, master.target_component,
              nb, float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        with _param_cv:
            got = _param_cv.wait_for(
                lambda: name in _params and _params[name][1] >= t_sent, timeout)
            actual = _params[name][0] if got else None
        if got:
            if abs(actual - value) < 0.01:
                return True
            print(f"    FCU ACK mismatch: {name} = {actual:.4f}  (sent {value:.4f})"
                  f"  retry {attempt+1}/{retries}")
    return False


_stream_t0 = time.time()   # DEBUG_VECT z 的時間基準（整個串流共用一個時鐘，角速度才連續）


def send_att_cmd(roll_deg: float, pitch_deg: float):
    """DEBUG_VECT "att_cmd"：x = roll°、y = pitch°、z = 取樣時間 (s，韌體用來算角速度)。"""
    _send(master.mav.debug_vect_send, b'att_cmd', int(time.time() * 1e6),
          float(roll_deg), float(pitch_deg), float(time.time() - _stream_t0))

def send_att_meta(b_roll: float, b_pitch: float, n: int = 10, dt: float = 0.2):
    """給 log 還原參考 ref(t) 用（韌體不使用）：
      DEBUG_VECT "att_meta"：x = 偏差 b_roll°、y = b_pitch°、z = roll 的 lead (s)
      DEBUG_VECT "att_lead"：x = roll lead (s)、y = pitch lead (s)、z = 0
    事後由 att_cmd 還原 ref_roll(z + lead_roll) = x + b_roll，pitch 同理。
    在 att_cmd 串流開始前送（debug_vect 是單一 topic，同時送會漏記），
    共 n 組、間隔 dt，讓 logger 有時間訂閱到這個 topic。"""
    for _ in range(n):
        _send(master.mav.debug_vect_send, b'att_meta', int(time.time() * 1e6),
              float(b_roll), float(b_pitch), float(CMD_LEAD_ROLL_S))
        time.sleep(dt / 2)
        _send(master.mav.debug_vect_send, b'att_lead', int(time.time() * 1e6),
              float(CMD_LEAD_ROLL_S), float(CMD_LEAD_PITCH_S), 0.0)
        time.sleep(dt / 2)



def sample_attitude(duration: float, stream=None):
    """取樣 duration 秒的實測 roll / pitch (deg)；stream = (roll°, pitch°) 時同時以 CMD_HZ 串流。
    回傳 (roll 平均, pitch 平均, roll σ, pitch σ)。"""
    rs, ps = [], []
    end = time.time() + duration
    while time.time() < end:
        if stream is not None:
            send_att_cmd(*stream)
        rs.append(math.degrees(_att['roll']))
        ps.append(math.degrees(_att['pitch']))
        time.sleep(1.0 / CMD_HZ if stream is not None else 0.05)
    mr, mp = sum(rs) / len(rs), sum(ps) / len(ps)
    sr = math.sqrt(sum((v - mr) ** 2 for v in rs) / len(rs))
    sp = math.sqrt(sum((v - mp) ** 2 for v in ps) / len(ps))
    return mr, mp, sr, sp


def param_set_int(name: str, value: int, retries: int = 5, timeout: float = 1.5) -> bool:
    """INT32 參數的 PARAM_SET + ACK（PX4 以 bytewise 方式傳 int，值放在 float 的位元裡）。"""
    import struct
    raw = struct.unpack('<f', struct.pack('<i', int(value)))[0]
    nb = name.encode('utf-8')
    for _ in range(retries):
        t_sent = time.time()
        _send(master.mav.param_set_send,
              master.target_system, master.target_component,
              nb, raw, mavutil.mavlink.MAV_PARAM_TYPE_INT32)
        with _param_cv:
            got = _param_cv.wait_for(
                lambda: name in _params and _params[name][1] >= t_sent, timeout)
            actual = _params[name][0] if got else None
        if got and struct.unpack('<i', struct.pack('<f', actual))[0] == int(value):
            return True
    return False


def att_src_off():
    """PFA_ATT_SRC = 0（姿態回到參數來源）。"""
    ok = param_set_int('PFA_ATT_SRC', 0)
    print(f"  PFA_ATT_SRC = 0 ... {'OK' if ok else 'FAILED'}")
    if not ok:
        print("  ✗ PFA_ATT_SRC 無法設回 0，請在 QGC 手動設定！（串流停止後韌體仍會逾時回到參數值）")


def param_get(name: str, timeout: float = 3.0):
    t_sent = time.time()
    _send(master.mav.param_request_read_send,
          master.target_system, master.target_component,
          name.encode('utf-8'), -1)
    with _param_cv:
        if _param_cv.wait_for(
                lambda: name in _params and _params[name][1] >= t_sent, timeout):
            return _params[name][0]
    return None


def fcu_param(name: str, default: float = float('nan')) -> float:
    """快取中 FCU 最後回報的參數值。"""
    with _param_cv:
        return _params[name][0] if name in _params else default


def tilt_deg(r_deg: float, p_deg: float) -> float:
    c = math.cos(math.radians(r_deg)) * math.cos(math.radians(p_deg))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def zero_attitude_params():
    """PFA_DES_ROLL/PITCH 設回 0（等 ACK 並驗證）。"""
    for name in ('PFA_DES_ROLL', 'PFA_DES_PITCH'):
        ok = param_set(name, 0.0)
        print(f"  {name} = 0 ... {'OK' if ok else 'FAILED'}")
        if not ok:
            print(f"  ✗ {name} 無法設回 0，請立即在 QGC 手動設定！")


def wait_until(cond, timeout: float) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


def wait_for_mode(target_main_mode: int, timeout: float = 5) -> bool:
    return wait_until(lambda: _hb['main_mode'] == target_main_mode, timeout)


def wait_for_armed(timeout: float = 5) -> bool:
    return wait_until(lambda: _hb['armed'], timeout)


def flight_ok() -> bool:
    return _hb['main_mode'] == 6 and _hb['armed']


def set_mode_offboard():
    _send(master.mav.command_long_send,
          master.target_system, master.target_component,
          mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
          float(mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
          6.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def set_mode_land():
    _send(master.mav.command_long_send,
          master.target_system, master.target_component,
          mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
          float(mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
          4.0, 6.0, 0.0, 0.0, 0.0, 0.0)


def arm(force: bool = False):
    _send(master.mav.command_long_send,
          master.target_system, master.target_component,
          mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
          1.0, 21196.0 if force else 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def shutdown(code: int):
    _sp_active.clear()
    _running.clear()
    sys.exit(code)


# ─────────────────────────────────────────────────────────────
# Sine profile
# ─────────────────────────────────────────────────────────────
def envelope(t: float) -> float:
    """振幅包絡：淡入（最小 jerk）→ 1 → 淡出（最小 jerk）。"""
    if t < ENV_RAMP_S:
        return min_jerk(t, ENV_RAMP_S)[0]
    if t < ENV_RAMP_S + _FULL_S:
        return 1.0
    return 1.0 - min_jerk(t - ENV_RAMP_S - _FULL_S, ENV_RAMP_S)[0]


def attitude_cmd_deg(t: float):
    """t 秒時的 (roll, pitch) 指令 (deg，PX4 慣例)。"""
    e = envelope(t)
    return (ROLL_AMP_DEG  * e * math.sin(_OMEGA * t),
            PITCH_AMP_DEG * e * math.sin(_OMEGA * t + _PHASE_RAD))


# ─────────────────────────────────────────────────────────────
# Step 0 – PFA 姿態參數歸零、讀取起飛緩升與推力參數
# ─────────────────────────────────────────────────────────────
print("\n[Step 0] PFA_DES_ROLL/PITCH = 0°, PFA_ATT_SRC = 1 (DEBUG_VECT)")
zero_attitude_params()
if param_get('PFA_ATT_SRC') is None:
    print("  ERROR: FCU 沒有 PFA_ATT_SRC 參數 → 韌體不含 DEBUG_VECT 姿態串流，請更新 pfa_pos_control。")
    shutdown(1)
for _name, _val in (('PFA_ATT_TOUT', ATT_TOUT_S), ('PFA_ATT_EXTR', ATT_EXTR_S), ('PFA_ATT_SLEW', ATT_SLEW_DPS)):
    if _val is not None:
        print(f"  {_name} = {_val} ... {'OK' if param_set(_name, _val) else 'FAILED'}")
if not param_set_int('PFA_ATT_SRC', 1):
    print("  ERROR: PFA_ATT_SRC = 1 設定失敗。")
    shutdown(1)
print("  PFA_ATT_SRC = 1 ... OK")
# 先送一筆 debug_vect 讓 topic 出現：logger 對新 topic 要一段時間才會訂閱，
# 否則之後真正的 att_meta 可能漏記
send_att_meta(0.0, 0.0, n=1)
_sdlog = param_get('SDLOG_PROFILE')
if _sdlog is not None:
    _sdlog = struct.unpack('<i', struct.pack('<f', _sdlog))[0]
    if not (_sdlog & 32):
        print(f"  NOTE: SDLOG_PROFILE = {_sdlog} 不含 32（Debug topics）→ debug_vect 不會被記錄，"
              f"事後無法還原參考姿態 ref(t)；改成 {_sdlog | 32} 並重開機")
_slew = param_get('PFA_ATT_SLEW')
_peak = max(abs(ROLL_AMP_DEG), abs(PITCH_AMP_DEG)) * _OMEGA
if _slew is not None and _slew <= _peak:
    print(f"  WARNING: PFA_ATT_SLEW {_slew:.0f}°/s ≤ 峰值角速度 {_peak:.0f}°/s，"
          f"串流開始 / 恢復時指令可能追不上")
print(f"  PFA_ATT_TOUT={param_get('PFA_ATT_TOUT')}  PFA_ATT_EXTR={param_get('PFA_ATT_EXTR')}  "
      f"PFA_ATT_SLEW={_slew}")

print("\n[Step 1] Checking local position / attitude...")
if not wait_until(lambda: _ned['t'] > 0.0 and _att['t'] > 0.0, 5.0):
    print("  ERROR: No LOCAL_POSITION_NED / ATTITUDE received. Is EKF2 running?")
    shutdown(1)
ground     = (_ned['x'], _ned['y'], _ned['z'])
ground_yaw = _att['yaw']
print(f"  OK – NED position: ({ground[0]:.2f}, {ground[1]:.2f}, {ground[2]:.2f})  "
      f"yaw={math.degrees(ground_yaw):.1f}°")

tkf_byp = param_get('PFA_TKF_BYP')
spool_s = param_get('COM_SPOOLUP_TIME')
ramp_s  = param_get('MPC_TKO_RAMP_T')
mass    = param_get('PFA_VEH_MASS')
f_max   = param_get('PFA_MAX_THR')
if tkf_byp is not None and int(round(tkf_byp)) == 0:
    print("  WARNING: PFA_TKF_BYP = 0 → OFFBOARD 下收不到 want_takeoff，推力上限會卡在 0.1，"
          "請改回 1。")
spool_s = 1.0 if spool_s is None else spool_s
ramp_s  = 3.0 if ramp_s  is None else ramp_s
TAKEOFF_WAIT_S = spool_s + ramp_s + TAKEOFF_SETTLE_S
print(f"  Takeoff ramp: COM_SPOOLUP_TIME={spool_s:.1f} s + MPC_TKO_RAMP_T={ramp_s:.1f} s "
      f"→ wait {TAKEOFF_WAIT_S:.1f} s after arming before climbing")

# 各軸機身側向推力 ≈ T_hover·sin(θ)，需小於 _thrust_xy_max = 0.3
if mass and f_max:
    t_hover = mass * 9.81 / f_max
    worst   = max(abs(ROLL_AMP_DEG), abs(PITCH_AMP_DEG))
    need    = t_hover * math.sin(math.radians(worst))
    print(f"  Hover thrust (PFA_VEH_MASS/PFA_MAX_THR) ≈ {t_hover:.2f} → "
          f"lateral thrust at {worst:.0f}° ≈ {need:.2f} (limit 0.30)")
    if need > 0.25:
        print("  WARNING: 側向推力接近 _thrust_xy_max 0.3，位置可能保持不住；"
              "若實際懸停推力比參數大（PFA_MAX_THR 偏高），餘裕會更小。")

# ─────────────────────────────────────────────────────────────
# Step 2 – Stream setpoints → OFFBOARD → Arm
# ─────────────────────────────────────────────────────────────
# 解鎖前 setpoint = 目前地面位置與航向（高度誤差 0），而不是 TARGET_ALT_M
print(f"\n[Step 2] Streaming ground-position setpoints (5 s)...")
set_pva(ground, yaw=ground_yaw)
time.sleep(5.0)

print("  Requesting OFFBOARD mode...")
set_mode_offboard()
if wait_for_mode(6):
    print("  OFFBOARD confirmed.")
else:
    time.sleep(2.5)
    set_mode_offboard()
    print("  OFFBOARD confirmed." if wait_for_mode(6)
          else "  WARNING: not confirmed, continuing.")

print("  Arming...")
time.sleep(1.0)
arm()
armed = wait_for_armed(5.0)
if not armed:
    arm(force=True)
    armed = wait_for_armed(5.0)
if not armed:
    print("  ERROR: Failed to arm.")
    shutdown(1)
print("  Armed.")

# ─────────────────────────────────────────────────────────────
# Step 3 – 平滑起飛（等 PX4 起飛緩升 → 最小 jerk 爬升）
# ─────────────────────────────────────────────────────────────
print(f"\n[Step 3a] Holding ground position for {TAKEOFF_WAIT_S:.1f} s (PX4 takeoff ramp)...")
time.sleep(TAKEOFF_WAIT_S)

z0   = _ned['z']                              # 從目前高度開始（NED，向下為正）
dz   = -TARGET_ALT_M - z0                     # NED 位移（爬升為負）
T_cl = max(CLIMB_MIN_S, MIN_JERK_PEAK * abs(dz) / CLIMB_PEAK_MPS)
print(f"\n[Step 3b] Smooth climb {-z0:.2f} m → {TARGET_ALT_M:.2f} m in {T_cl:.1f} s "
      f"(feedforward: p + v + a)")
t_cl0      = time.time()
last_print = 0.0
while True:
    t = time.time() - t_cl0
    s_, sd, sdd = min_jerk(t, T_cl)
    set_pva((ground[0], ground[1], z0 + s_ * dz), (0.0, 0.0, sd * dz), (0.0, 0.0, sdd * dz))
    now = time.time()
    if now - last_print > LOG_PERIOD_S:
        print(f"    {t:4.1f}s  alt_cmd={-(z0 + s_ * dz):.2f} m  alt={-_ned['z']:.2f} m")
        last_print = now
    if t >= T_cl:
        break
    time.sleep(0.05)
hover_p = (ground[0], ground[1], -TARGET_ALT_M)
set_pva(hover_p)   # 爬升結束：保持目標高度，前饋歸零

print(f"\n[Step 3c] Waiting for altitude (±{ALT_TOL} m for {HOVER_STABLE_TIME:.0f} s, "
      f"timeout {ALT_WAIT_TIMEOUT:.0f} s)...")
stable_since = None
t_ph = time.time()
while True:
    now = time.time()
    stable_since = (stable_since or now) if abs(TARGET_ALT_M + _ned['z']) < ALT_TOL else None
    if stable_since and now - stable_since >= HOVER_STABLE_TIME:
        print(f"  Stable at {-_ned['z']:.2f} m.")
        break
    if now - t_ph > ALT_WAIT_TIMEOUT:
        print(f"  Timeout – alt={-_ned['z']:.2f} m, continuing.")
        break
    time.sleep(0.05)

print(f"\n[Step 4] Level hover for {HOVER_BEFORE_S:.0f} s...")
time.sleep(HOVER_BEFORE_S)

bias_r = bias_p = 0.0
if BIAS_COMP:
    print(f"\n[Step 4b] Measuring attitude bias for {BIAS_MEASURE_S:.0f} s (command 0°, no stream)...")
    mr, mp, sr, sp = sample_attitude(BIAS_MEASURE_S)
    print(f"  measured roll {mr:+.1f}° (σ {sr:.1f}°)   pitch {mp:+.1f}° (σ {sp:.1f}°)")
    bias_r = max(-BIAS_MAX_DEG, min(BIAS_MAX_DEG, mr))
    bias_p = max(-BIAS_MAX_DEG, min(BIAS_MAX_DEG, mp))
    if (bias_r, bias_p) != (mr, mp):
        print(f"  WARNING: bias exceeds ±{BIAS_MAX_DEG:.0f}° → clipped to roll {bias_r:+.1f}°, "
              f"pitch {bias_p:+.1f}°（請檢查重心 / 電纜）")
    send_att_meta(bias_r, bias_p)          # 給 log：還原 ref(t) 用
    print(f"\n[Step 4c] Bias compensation: stream roll {-bias_r:+.1f}°, pitch {-bias_p:+.1f}° "
          f"for {BIAS_SETTLE_S:.0f} s")
    _stream_t0 = time.time()
    sample_attitude(max(0.0, BIAS_SETTLE_S - 2.0) + 0.5, stream=(-bias_r, -bias_p))
    cr, cp, _, _ = sample_attitude(2.0, stream=(-bias_r, -bias_p))
    print(f"  after compensation: roll {cr:+.1f}°  pitch {cp:+.1f}°  (目標 0°)")

# ─────────────────────────────────────────────────────────────
# Step 5 – roll + pitch 錐形追蹤（DEBUG_VECT @ CMD_HZ）
# ─────────────────────────────────────────────────────────────
print(f"\n[Step 5] Roll/pitch cone tracking for {_TOTAL_S:.0f} s (DEBUG_VECT)")
print(f"  {'t':>5}  {'env':>4}  {'roll_ref':>8} {'sp':>6} {'roll':>6}  "
      f"{'pitch_ref':>9} {'sp':>6} {'pitch':>6}  {'alt':>5}  {'xy_err':>6}  {'servo':>5}"
      f"   (ref = 參考軌跡(t)；送出 roll ref(t + {CMD_LEAD_ROLL_S:.2f} s)、pitch ref(t + {CMD_LEAD_PITCH_S:.2f} s) − b，"
      f"b = ({bias_r:+.1f}°, {bias_p:+.1f}°))")

n_sent     = 0
err_r, err_p, err_xy = [], [], []      # 指令 − 實際
err_sr, err_sp = [], []                # setpoint（讓步後）− 實際
tilt_cmd, tilt_sp, tilt_meas = [], [], []   # 合成傾角 (deg)
lag_log    = []                        # (t, roll_meas, pitch_meas)：估計剩餘延遲
aborted    = False
cmd_dt     = 1.0 / CMD_HZ
elapsed    = 0.0

try:
    if not BIAS_COMP:
        send_att_meta(0.0, 0.0)
    t0         = time.time()
    if not BIAS_COMP:
        _stream_t0 = t0
    last_print = 0.0
    next_tick  = 0.0
    while True:
        t = time.time() - t0
        if t >= _TOTAL_S:
            break
        if not flight_ok():
            mode = _PX4_MODE_NAMES.get(_hb['main_mode'], _hb['main_mode'])
            print(f"\n  ✗ Left OFFBOARD / disarmed (mode={mode}, armed={_hb['armed']}) "
                  f"→ aborting")
            aborted = True
            break

        # 值 = 參考(t + 各軸 lead) − 偏差；z = 串流時鐘（韌體以 Δ值/Δz 算角速度，兩者一致）
        roll_c  = attitude_cmd_deg(min(t + CMD_LEAD_ROLL_S, _TOTAL_S))[0]
        pitch_c = attitude_cmd_deg(min(t + CMD_LEAD_PITCH_S, _TOTAL_S))[1]
        send_att_cmd(roll_c - bias_r, pitch_c - bias_p)
        n_sent += 1

        roll_now, pitch_now = attitude_cmd_deg(t)   # 參考軌跡(t)：實測姿態要對齊的目標
        sp_r    = math.degrees(_att_sp['roll'])
        sp_p    = math.degrees(_att_sp['pitch'])
        roll_m  = math.degrees(_att['roll'])
        pitch_m = math.degrees(_att['pitch'])
        xy_e    = math.hypot(hover_p[0] - _ned['x'], hover_p[1] - _ned['y'])
        if ENV_RAMP_S <= t < ENV_RAMP_S + _FULL_S:
            err_r.append(roll_now - roll_m)
            err_p.append(pitch_now - pitch_m)
            err_sr.append(sp_r - roll_m)
            err_sp.append(sp_p - pitch_m)
            err_xy.append(xy_e)
            tilt_cmd.append(tilt_deg(roll_now, pitch_now))
            tilt_sp.append(tilt_deg(sp_r, sp_p))
            tilt_meas.append(tilt_deg(roll_m, pitch_m))
            lag_log.append((t, roll_m, pitch_m))

        now = time.time()
        if now - last_print >= LOG_PERIOD_S:
            sv = servo_max_deg()
            sv_s = f"{sv:4.1f}°" if sv is not None else "  n/a"
            print(f"  {t:5.1f}  {envelope(t):4.2f}  {roll_now:+8.1f} {sp_r:+6.1f} {roll_m:+6.1f}  "
                  f"{pitch_now:+9.1f} {sp_p:+6.1f} {pitch_m:+6.1f}  {-_ned['z']:5.2f}  "
                  f"{xy_e:6.2f}  {sv_s}")
            last_print = now

        next_tick += cmd_dt
        wait = next_tick - (time.time() - t0)
        if wait > 0:
            time.sleep(wait)
        else:
            next_tick = time.time() - t0   # 落後就不補送，從現在重新排程
    elapsed = time.time() - t0
    if not aborted:
        # 包絡已回到 0：懸停 HOVER_AFTER_S，串流維持 −偏差（rate = 0，韌體停在補償值而不是外插）
        print(f"\n[Step 6] Level hover for {HOVER_AFTER_S:.0f} s (stream {-bias_r:+.1f}°, {-bias_p:+.1f}°)...")
        sample_attitude(HOVER_AFTER_S, stream=(-bias_r, -bias_p))
finally:
    print("  PFA_ATT_SRC → 0, PFA_DES_ROLL/PITCH → 0°")
    att_src_off()
    zero_attitude_params()

print(f"\n  DEBUG_VECT: {n_sent} sent in {elapsed:.1f} s (≈ {n_sent / max(elapsed, 1e-3):.1f} Hz)")


def _rms(x):
    return math.sqrt(sum(v * v for v in x) / len(x)) if x else float('nan')


def _residual_lag(log, axis):
    """某一軸（0 = roll、1 = pitch）實測相對參考軌跡的剩餘延遲 τ (s)：
    使 Σ(ref(t − τ) − meas(t))² 最小，τ ∈ [−1, 1] s。
    τ > 0：仍落後 → 該軸 lead 加大 τ；τ < 0：超前 → 減少。回傳 (τ, 扣掉 τ 後的 RMS°)。"""
    if len(log) < 20:
        return None
    best = None
    for k in range(-100, 101):
        tau = k * 0.01
        e = 0.0
        for t, rm, pm in log:
            e += (attitude_cmd_deg(t - tau)[axis] - (rm, pm)[axis]) ** 2
        if best is None or e < best[1]:
            best = (tau, e)
    return best[0], math.sqrt(best[1] / len(log))


if err_r:
    for _ax, _name, _lead in ((0, 'roll ', CMD_LEAD_ROLL_S), (1, 'pitch', CMD_LEAD_PITCH_S)):
        _lag = _residual_lag(lag_log, _ax)
        if _lag is not None:
            print(f"  {_name} residual lag: {_lag[0]:+.2f} s (RMS {_lag[1]:.1f}° after removing it) "
                  f"→ suggested lead ≈ {max(0.0, _lead + _lag[0]):.2f} s")
    print(f"  Full-amplitude phase (ref − meas): roll RMS {_rms(err_r):.1f}° (max {max(map(abs, err_r)):.1f}°)  "
          f"pitch RMS {_rms(err_p):.1f}° (max {max(map(abs, err_p)):.1f}°)")
    print(f"  Full-amplitude phase (sp − meas):  roll RMS {_rms(err_sr):.1f}° (max {max(map(abs, err_sr)):.1f}°)  "
          f"pitch RMS {_rms(err_sp):.1f}° (max {max(map(abs, err_sp)):.1f}°)")
    print(f"  xy err RMS {_rms(err_xy):.2f} m (max {max(err_xy):.2f} m)")
    print(f"  Total tilt: cmd {min(tilt_cmd):.1f}–{max(tilt_cmd):.1f}°  "
          f"sp {min(tilt_sp):.1f}–{max(tilt_sp):.1f}° (attitude yield)  "
          f"measured mean {sum(tilt_meas) / len(tilt_meas):.1f}° "
          f"(range {min(tilt_meas):.1f}–{max(tilt_meas):.1f}°)")

if aborted:
    # 已被 RC / failsafe 接手：不再切模式，避免搶走飛手的控制
    print("  Aborted – 不切換模式，交由目前模式 / 飛手處理。")
    shutdown(1)

# ─────────────────────────────────────────────────────────────
# 降落（Step 6 的水平懸停已在串流關閉前完成）
# ─────────────────────────────────────────────────────────────
print("\n[Land] Landing (AUTO.LAND)...")
set_mode_land()
# 確認已離開 OFFBOARD 才停止 setpoint，否則會先觸發 offboard lost → Position mode
if not wait_for_mode(4, 5.0):
    print("  WARNING: AUTO.LAND not confirmed, retrying...")
    set_mode_land()
    wait_for_mode(4, 5.0)
_sp_active.clear()   # 停止 setpoint 串流
print("  讓 AUTO.LAND 自行偵測落地後上鎖，請勿在空中切 RC 上鎖開關。")
time.sleep(15)
_running.clear()
print("Done.")
