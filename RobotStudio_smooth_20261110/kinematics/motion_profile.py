import math
import time

# ==========================================
# HỒ SƠ VẬN TỐC: TĂNG / GIẢM TỐC ÊM (không phụ thuộc giao diện)
#   - sync_step: bám đích theo từng chu kỳ cho cả 7 khớp cùng lúc – giới hạn tốc độ và gia tốc từng khớp,
#     các khớp đi theo cùng một tỉ lệ (đường thẳng trong không gian khớp) và không vượt qua đích.
#     Dùng ở luồng gửi lệnh xuống robot thật.
#   - HoldRamp: tốc độ khi nhấn giữ nút (◄ ►, Auto, Home, mũi tên TCP) vào theo đường cong S, thay vì nhảy bậc.
#     Dùng ở trang Move; luồng robot thật nhận các đích vị trí đã làm mượt và tự hãm theo giới hạn gia tốc.
# ==========================================

def stop_speed(dist, accel, dt):
    """Tốc độ lớn nhất mà vẫn phanh dừng được trong quãng dist với gia tốc accel, bước thời gian dt (dạng rời rạc
    của √(2·a·d): tổng các bước v·dt, (v − a·dt)·dt, ... vừa bằng dist)"""
    a_dt = accel * dt
    return a_dt * (math.sqrt(0.25 + 2.0 * dist / (a_dt * dt)) - 0.5)

def sync_step(cmd, vel, target, vmax, amax, dt):
    """
    Một chu kỳ bám đích đồng bộ.
    cmd, vel, target, vmax, amax: {khớp: giá trị} (vị trí, vận tốc hiện tại, đích, tốc độ và gia tốc tối đa)
    Trả về (cmd mới, vel mới, đã tới đích hay chưa).
    Vận tốc mong muốn v = k·(đích − vị trí) với một hệ số k chung cho mọi khớp, chọn lớn nhất sao cho:
      - không vượt tốc độ tối đa của khớp nào:        k·|d_j| ≤ vmax_j
      - vẫn kịp phanh dừng đúng đích:                k·|d_j| ≤ stop_speed(|d_j|)   (≈ √(2·amax_j·|d_j|))
      - không đi quá đích trong 1 chu kỳ:            k ≤ 1/dt
    Sau đó thay đổi vận tốc bị giới hạn gia tốc, co cùng một tỉ lệ cho cả 7 khớp (giữ hướng chuyển động).
    """
    keys = list(target)
    d = {j: target[j] - cmd[j] for j in keys}
    k = 1.0 / dt
    for j in keys:
        a = abs(d[j])
        if a > 1e-12:
            k = min(k, vmax[j] / a, stop_speed(a, amax[j], dt) / a)
    dv = {j: k * d[j] - vel.get(j, 0.0) for j in keys}
    c = 1.0
    for j in keys:
        lim = amax[j] * dt
        if abs(dv[j]) > lim:
            c = min(c, lim / abs(dv[j]))
    new_vel, new_cmd = {}, {}
    for j in keys:
        v = vel.get(j, 0.0) + c * dv[j]
        new_cmd[j], new_vel[j] = cmd[j] + v * dt, v
    done = all(abs(target[j] - new_cmd[j]) < 1e-9 and abs(new_vel[j]) < 1e-9 for j in keys)
    if not done and all(abs(target[j] - new_cmd[j]) <= amax[j] * dt * dt and abs(new_vel[j]) <= amax[j] * dt
                        for j in keys):
        new_cmd, new_vel, done = dict(target), {j: 0.0 for j in keys}, True     # Rất gần, rất chậm -> chốt đúng đích
    return new_cmd, new_vel, done

RAMP_TIME_S = 0.3       # Thời gian tăng tốc theo smoothstep từ 0 tới tốc độ đặt khi bắt đầu nhấn giữ
HOLD_GAP_S = 0.15       # Nghỉ lâu hơn chừng này giữa 2 lần gọi -> coi là lần nhấn mới (tăng tốc lại từ 0)
MAX_DT_FACTOR = 4.0     # Một chu kỳ đến trễ (máy bận) tính tối đa 4 chu kỳ -> không nhảy một bước quá lớn

class HoldRamp:
    """
    Tốc độ của thao tác nhấn giữ (gọi mỗi chu kỳ, danh nghĩa dt): tăng theo smoothstep từ 0 tới v_max trong RAMP_TIME_S;
    nếu biết quãng còn lại thì giới hạn bước để có thể dừng đúng đích.
    Quãng mỗi lần gọi là tích phân vận tốc trên thời gian THỰC kể từ lần gọi trước (giới hạn MAX_DT_FACTOR·dt), nên
    profile ít phụ thuộc nhịp timer Windows hoặc thời gian vẽ 3D.
    Thao tác mới (khoá khác, hoặc nghỉ quá gap_s) -> bắt đầu lại từ 0.
    """
    def __init__(self, dt, ramp_s=RAMP_TIME_S, gap_s=None):
        self.dt = dt
        self.ramp_s = ramp_s
        self.gap_s = gap_s if gap_s is not None else max(3 * dt, HOLD_GAP_S)
        self.key = None
        self.v = 0.0
        self._elapsed = 0.0
        self._last = 0.0
        self.last_dt = dt       # Thời gian (s) mà lần gọi step() gần nhất đã tính

    def reset(self):
        self.key, self.v, self._elapsed = None, 0.0, 0.0

    def step(self, key, v_max, remaining=None, now=None):
        """Quãng đi được trong chu kỳ này (cùng đơn vị với v_max·giây)"""
        now = time.monotonic() if now is None else now
        if key != self.key or now - self._last > self.gap_s:
            self.key, self.v, self._elapsed = key, 0.0, 0.0
            dt = self.dt
        else:
            dt = min(max(now - self._last, 0.0), MAX_DT_FACTOR * self.dt)
        self._last = now
        self.last_dt = dt
        if v_max <= 0:
            self.v = 0.0
            return 0.0
        # Smoothstep vận tốc (0 → v_max): gia tốc không nhảy bậc ở đầu/cuối ramp.
        # Tích phân theo khoảng thời gian thực để bước đi không phụ thuộc chính xác vào nhịp timer GUI.
        ramp = max(self.ramp_s, 1e-6)
        t0 = min(self._elapsed, ramp)
        t1 = min(self._elapsed + dt, ramp)

        def smooth_integral(t):
            x = min(max(t / ramp, 0.0), 1.0)
            return ramp * (x ** 3 - 0.5 * x ** 4)

        accelerated = max(0.0, smooth_integral(t1) - smooth_integral(t0))
        cruise = max(0.0, self._elapsed + dt - max(self._elapsed, ramp))
        step = v_max * (accelerated + cruise)
        self._elapsed += dt
        x = min(self._elapsed / ramp, 1.0)
        self.v = v_max * (3.0 * x * x - 2.0 * x * x * x)
        if remaining is not None:
            # Giảm tốc để dừng trong quãng còn lại; sync_step phía dưới tiếp tục giới hạn gia tốc motor.
            accel = v_max / ramp
            stop_v = math.sqrt(2.0 * accel * max(remaining, 0.0))
            step = min(step, stop_v * dt, max(remaining, 0.0))
        return step
