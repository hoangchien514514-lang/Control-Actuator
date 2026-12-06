import threading
import time
import numpy as np
from PyQt5.QtCore import QObject, QSettings, QTimer, pyqtSignal
from kinematics.control_robot import JOINT_IDS, get_kinematics
from kinematics.robot_model import load_robot_config, load_link_mesh
from core.app_logger import get_logger
from core.i18n import tr

# ==========================================
# KIỂM TRA VA CHẠM & KHÓA CỨNG ĐỘNG CƠ
#   - Mỗi khâu (8 khâu: ray đế, bàn trượt GX, khâu J1..J6) được lấy mẫu thành tập điểm trên bề mặt STL
#     (cách nhau SAMPLE_SPACING mm), dựng KD-tree trong hệ toạ độ riêng của khâu (làm 1 lần khi khởi động)
#   - Mỗi lần robot sắp đi tới tư thế mới: đặt các khâu theo động học thuận, đo khoảng cách nhỏ nhất giữa
#     mọi cặp khâu KHÔNG liền kề và giữa các khâu với sàn. Nhỏ hơn khoảng cách an toàn -> va chạm
#     (lọc nhanh bằng mặt cầu bao, hộp bao rồi lưới chiếm chỗ; chỉ truy vấn KD-tree các điểm thật sự gần;
#     khoảng cách một cặp chỉ phụ thuộc các khớp nằm giữa hai khâu -> các khớp đó không đổi thì dùng lại kết quả)
#   - Cặp vốn sát nhau ngay ở tư thế 0 (do kết cấu) dùng ngưỡng = 1/2 khoảng cách ở tư thế 0 để không báo nhầm
#   - Phát hiện va chạm: KHÓA CỨNG – tư thế va chạm không được áp dụng, robot dừng ở tư thế an toàn cuối
#     (động cơ thật giữ nguyên vị trí, có lực), mọi lệnh di chuyển bị chặn cho tới khi người dùng bấm "Mở khóa"
# ==========================================

SAMPLE_SPACING = 8.0        # Khoảng cách giữa các điểm lấy mẫu trên bề mặt (mm)
FINE_SPACING = 3.0          # Tập điểm dày cho các cặp khâu vốn sát nhau do kết cấu (mm)
CLOSE_PAIR_MM = 20.0        # Cặp khâu cách nhau dưới mức này ở tư thế 0 -> đo bằng tập điểm dày
DEFAULT_MARGIN = 10.0       # Khoảng cách an toàn mặc định giữa 2 khâu / khâu với sàn (mm)
MARGIN_RANGE = (2.0, 50.0)
FLOOR = 0                   # Mã "khâu" của sàn trong kết quả va chạm
RAIL, CARRIAGE = 1, 2       # Ray đế (đứng yên) và bàn trượt GX
PATH_STEP_DEG = 2.0         # Kiểm tra đường đi của robot thật: tư thế trung gian cách nhau ≤ 2° (khớp quay)
PATH_STEP_MM = 5.0          #   và ≤ 5 mm (ray GX)
PATH_MAX_CHECKS = 60        # Bước rất lớn -> giãn bước để không quá 60 lần kiểm tra
GRID_MAX_CUTOFF = 60.0      # Lọc bằng lưới chiếm chỗ khi ngưỡng cắt ≤ mức này (mm); lớn hơn (lúc dựng) chỉ lọc hộp bao
MARGIN_LOG_DELAY_MS = 800   # Sửa khoảng cách an toàn liên tục -> chỉ ghi log giá trị cuối

def surface_points(mesh, spacing, seed=0):
    """Lấy mẫu đều trên bề mặt lưới tam giác rồi lọc theo lưới ô vuông cạnh spacing (mỗi ô giữ 1 điểm)"""
    # STL vốn toàn tam giác: dùng thẳng mảng đỉnh (không chạy bộ lọc VTK trên lưới đang dùng chung với khung 3D,
    # vì hàm này chạy ở luồng nền lúc mở phần mềm)
    tri = mesh if mesh.is_all_triangles else mesh.triangulate()
    faces = tri.faces.reshape(-1, 4)[:, 1:]
    v = np.asarray(tri.points)[faces]
    area = 0.5 * np.linalg.norm(np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0]), axis=1)
    count = np.ceil(area / (spacing * spacing) * 2).astype(int) + 1
    rng = np.random.default_rng(seed)
    idx = np.repeat(np.arange(len(faces)), count)
    r1, r2 = rng.random(len(idx)), rng.random(len(idx))
    s = np.sqrt(r1)
    pts = (1 - s)[:, None] * v[idx, 0] + (s * (1 - r2))[:, None] * v[idx, 1] + (s * r2)[:, None] * v[idx, 2]
    pts = np.vstack([pts, np.asarray(tri.points)])
    # Mỗi ô vuông giữ 1 điểm: gộp chỉ số ô (x, y, z) thành 1 số nguyên để lọc trùng nhanh
    cell = np.floor(pts / spacing).astype(np.int64)
    cell -= cell.min(axis=0)
    size = cell.max(axis=0) + 1
    key = (cell[:, 0] * size[1] + cell[:, 1]) * size[2] + cell[:, 2]
    _, first = np.unique(key, return_index=True)
    return pts[first]

class CollisionChecker:
    """Hình học va chạm của robot (không phụ thuộc giao diện)"""
    def __init__(self, margin=DEFAULT_MARGIN, spacing=SAMPLE_SPACING):
        from scipy.spatial import cKDTree
        self.kin = get_kinematics()
        names = load_robot_config()[2]
        self.pts, self.trees, self.lo, self.hi, self.center, self.radius = {}, {}, {}, {}, {}, {}
        for i in range(1, 9):
            mesh = load_link_mesh(names.get(i, f"Link{i}"))
            if mesh is None:
                continue
            p = surface_points(mesh, spacing)
            self.pts[i], self.trees[i] = p, cKDTree(p)
            self.lo[i], self.hi[i] = p.min(0), p.max(0)
            self.center[i] = (self.lo[i] + self.hi[i]) / 2
            self.radius[i] = float(np.linalg.norm(p - self.center[i], axis=1).max())
        links = sorted(self.pts)
        # Cặp cần kiểm tra: mọi cặp không liền kề trong chuỗi động học (khâu liền kề luôn chạm nhau ở khớp)
        self.pairs = [(i, j) for i in links for j in links if j >= i + 2]
        # Vị trí tương đối khâu i, j (i < j) chỉ phụ thuộc các khớp i+1 … j (khâu k do khớp k dẫn động, ray đế đứng yên)
        self._pair_joints = {(i, j): tuple(k for k in JOINT_IDS if i < k <= j) for (i, j) in self.pairs}
        self._pair_cache = {}       # (i, j) -> ((ngưỡng, giá trị các khớp giữa), khoảng cách)
        self._grids = {}            # (khâu, tập dày?, ngưỡng cắt) -> lưới chiếm chỗ
        self.floor_z = float(self.pts[RAIL][:, 2].min()) if RAIL in self.pts else 0.0
        self.floor_links = [i for i in links if i > CARRIAGE]     # Bàn trượt chạy trên ray, không xét với sàn
        self.floor_enabled = True
        # Cặp vốn sát nhau do kết cấu (ở tư thế 0 cách < CLOSE_PAIR_MM): đo bằng tập điểm dày FINE_SPACING mm,
        # vì sai số của tập điểm thưa (vài mm) lớn hơn khe hở của các cặp này
        M0 = self._matrices({i: 0.0 for i in JOINT_IDS})
        coarse_d0 = {p: self._pair_distance(*p, M0, 200.0) for p in self.pairs}
        self.fine_pairs = {p for p, d in coarse_d0.items() if d < CLOSE_PAIR_MM}
        self.fine_pts, self.fine_trees, self.fine_lo, self.fine_hi = {}, {}, {}, {}
        for i in {k for p in self.fine_pairs for k in p}:
            p = surface_points(load_link_mesh(names.get(i, f"Link{i}")), FINE_SPACING)
            self.fine_pts[i], self.fine_trees[i] = p, cKDTree(p)
            self.fine_lo[i], self.fine_hi[i] = p.min(0), p.max(0)
        self._d0 = {p: (self._pair_distance(*p, M0, 200.0) if p in self.fine_pairs else d) for p, d in coarse_d0.items()}
        self.set_margin(margin)

    def _matrices(self, q):
        M = self.kin.link_matrices(q)
        M[RAIL] = np.eye(4)
        return M

    def _grid(self, i, fine, cutoff):
        """Lưới chiếm chỗ của tập điểm khâu i (trong hệ khâu), ô cạnh h = cutoff, đánh dấu ô có điểm rồi giãn thêm
        1 ô mỗi phía: điểm cách tập điểm ≤ cutoff thì ô của nó lệch ô của điểm gần nhất ≤ 1 theo mỗi trục -> luôn
        rơi vào ô đã đánh dấu. Vì vậy điểm rơi vào ô chưa đánh dấu chắc chắn xa hơn cutoff, bỏ qua không làm sai kết quả"""
        key = (i, fine, cutoff)
        grid = self._grids.get(key)
        if grid is None:
            pts = self.fine_pts[i] if fine else self.pts[i]
            origin = pts.min(0) - 2 * cutoff
            idx = ((pts - origin) / cutoff).astype(np.intp)
            occ = np.zeros(idx.max(0) + 3, dtype=bool)
            occ[idx[:, 0], idx[:, 1], idx[:, 2]] = True
            for ax in range(3):                             # Giãn khối 3x3x3 = giãn lần lượt theo từng trục
                a, b = [slice(None)] * 3, [slice(None)] * 3
                a[ax], b[ax] = slice(1, None), slice(None, -1)
                grown = occ.copy()
                grown[tuple(a)] |= occ[tuple(b)]
                grown[tuple(b)] |= occ[tuple(a)]
                occ = grown
            grid = self._grids[key] = (origin, np.array(occ.shape) - 1, occ)
        return grid

    def _pair_distance(self, i, j, M, cutoff):
        """Khoảng cách nhỏ nhất (mm) giữa bề mặt khâu i và j; > cutoff -> inf (cặp sát nhau dùng tập điểm dày)"""
        fine = (i, j) in getattr(self, "fine_pairs", ())
        pts_j = self.fine_pts[j] if fine else self.pts[j]
        tree_i = self.fine_trees[i] if fine else self.trees[i]
        lo_i, hi_i = (self.fine_lo[i], self.fine_hi[i]) if fine else (self.lo[i], self.hi[i])
        # Khâu j trong hệ khâu i: M_i⁻¹·M_j (nghịch đảo ma trận cứng: Rᵀ, -Rᵀ·p)
        Ri, Rj = M[i][:3, :3], M[j][:3, :3]
        R = Ri.T @ Rj
        pj = pts_j @ R.T + Ri.T @ (M[j][:3, 3] - M[i][:3, 3])
        near = np.all((pj > lo_i - cutoff) & (pj < hi_i + cutoff), axis=1)
        if not near.any():
            return np.inf
        pj = pj[near]
        if cutoff <= GRID_MAX_CUTOFF:
            origin, top, occ = self._grid(i, fine, cutoff)
            idx = np.clip(((pj - origin) / cutoff).astype(np.intp), 0, top)
            keep = occ[idx[:, 0], idx[:, 1], idx[:, 2]]
            if not keep.any():
                return np.inf
            pj = pj[keep]
        d, _ = tree_i.query(pj, k=1, distance_upper_bound=cutoff)
        return float(d.min())

    def set_margin(self, margin):
        """Đổi khoảng cách an toàn; cặp vốn sát nhau ở tư thế 0 dùng ngưỡng = 1/2 khoảng cách ban đầu"""
        self.margin = float(margin)
        self.threshold = {p: (self.margin if d >= 2 * self.margin else max(1.0, d / 2)) for p, d in self._d0.items()}

    def check(self, q):
        """Danh sách va chạm [(khâu a, khâu b, khoảng cách mm)] ở tư thế q (khâu b = FLOOR là sàn); rỗng = an toàn"""
        M = self._matrices(q)
        hits = []
        wc = {i: M[i][:3, :3] @ self.center[i] + M[i][:3, 3] for i in self.pts}
        for (i, j) in self.pairs:
            thr = self.threshold[(i, j)]
            key = (thr, tuple(q[k] for k in self._pair_joints[(i, j)]))
            cached = self._pair_cache.get((i, j))
            if cached is not None and cached[0] == key:
                d = cached[1]                               # Các khớp giữa hai khâu không đổi -> dùng lại
            elif np.linalg.norm(wc[i] - wc[j]) > self.radius[i] + self.radius[j] + thr:
                d = np.inf                                  # Mặt cầu bao còn xa nhau
            else:
                d = self._pair_distance(i, j, M, thr + 1.0)
            self._pair_cache[(i, j)] = (key, d)
            if d < thr:
                hits.append((i, j, d))
        for i in (self.floor_links if self.floor_enabled else ()):
            z = self.pts[i] @ M[i][2, :3] + M[i][2, 3]
            d = float(z.min() - self.floor_z)
            if d < self.margin:
                hits.append((i, FLOOR, max(d, 0.0)))
        return hits

def part_name(k):
    if k == FLOOR:
        return tr("safety.part_floor")
    if k == RAIL:
        return tr("safety.part_rail")
    if k == CARRIAGE:
        return tr("safety.part_carriage")
    return tr("safety.part_link", n=k - 2)

def describe(hits):
    return ", ".join(tr("safety.pair", a=part_name(a), b=part_name(b), d=d) for a, b, d in hits)

class CollisionGuard(QObject):
    """
    Cổng an toàn dùng chung: mọi tư thế mới phải qua allow(); va chạm -> khóa cứng tới khi unlock().
    Cũng khóa vì lý do khác va chạm (lock_reason): dừng khẩn cấp, lệch bám, quá nhiệt của robot thật.
    """
    lock_changed = pyqtSignal(bool)

    def __init__(self):
        super().__init__()
        self.log = get_logger("Safety")
        s = QSettings("TruongXuanDu", "RobotStudio")
        self.enabled = s.value("safety/collision_enabled", True, type=bool)
        margin = s.value("safety/margin_mm", DEFAULT_MARGIN, type=float)
        self.margin = min(max(margin, MARGIN_RANGE[0]), MARGIN_RANGE[1])
        self.floor_enabled = s.value("safety/floor_enabled", True, type=bool)
        self.locked = False
        self.hits = []
        self.reason = None          # (khoá ngôn ngữ, tham số) khi khóa vì lý do khác va chạm
        self.last_check_ms = 0.0
        self._checker = None
        self._build_thread = None
        # Đổi khoảng cách an toàn liên tục (bấm giữ mũi tên ô số) -> áp dụng ngay, chỉ ghi log giá trị cuối
        self._logged_margin = self.margin
        self._margin_log_timer = QTimer(self)
        self._margin_log_timer.setSingleShot(True)
        self._margin_log_timer.setInterval(MARGIN_LOG_DELAY_MS)
        self._margin_log_timer.timeout.connect(self._log_margin)

    def prepare_async(self):
        """Dựng hình học va chạm ở luồng nền ngay khi mở phần mềm (~2 s), để lần di chuyển đầu không bị khựng"""
        if self._checker is None and self._build_thread is None:
            self._build_thread = threading.Thread(target=self._build, daemon=True)
            self._build_thread.start()

    def _build(self):
        try:
            checker = CollisionChecker(self.margin)
            checker.floor_enabled = self.floor_enabled
            self._checker = checker
        except Exception:
            pass        # Lỗi sẽ hiện lại khi dựng đồng bộ trong checker

    @property
    def checker(self):
        if self._checker is None and self._build_thread is not None:
            self._build_thread.join()           # Đang dựng ở nền -> chờ xong
        if self._checker is None:
            self._checker = CollisionChecker(self.margin)
            self._checker.floor_enabled = self.floor_enabled
        return self._checker

    def check(self, q):
        t0 = time.perf_counter()
        hits = self.checker.check(q)
        self.last_check_ms = (time.perf_counter() - t0) * 1000
        return hits

    def path_hits(self, q0, q1):
        """Va chạm trên đường đi thẳng trong không gian khớp từ q0 tới q1 (không xét 2 đầu mút).
        Dùng cho robot thật: các trang chỉ kiểm tra tư thế đích, nhưng khi đích nhảy xa (kéo thanh trượt nhanh,
        nhập số) động cơ thật sẽ đi qua các tư thế trung gian. Tắt kiểm tra va chạm -> luôn rỗng"""
        if not self.enabled:
            return []
        span = max(abs(q1[i] - q0[i]) / (PATH_STEP_MM if i == JOINT_IDS[0] else PATH_STEP_DEG) for i in JOINT_IDS)
        n = min(int(np.ceil(span)), PATH_MAX_CHECKS)
        for k in range(1, n):
            t = k / n
            hits = self.check({i: q0[i] + (q1[i] - q0[i]) * t for i in JOINT_IDS})
            if hits:
                return hits
        return []

    def allow(self, q):
        """True nếu được đi tới tư thế q. Đang khóa, hoặc q va chạm (-> khóa) thì False"""
        if self.locked:
            return False            # Khóa vì dừng khẩn cấp / lệch bám vẫn chặn cả khi tắt kiểm tra va chạm
        if not self.enabled:
            return True
        hits = self.check(q)
        if hits:
            self.lock(hits)
            return False
        return True

    def lock(self, hits):
        self.hits = sorted(hits, key=lambda h: h[2])
        self.reason = None
        self.locked = True
        self.log.warning(tr("log.safety.collision", parts=describe(self.hits)))
        self.lock_changed.emit(True)

    def lock_reason(self, key, **kwargs):
        """Khóa vì lý do khác va chạm (khoá ngôn ngữ mô tả lý do); đang khóa sẵn thì giữ nguyên lý do cũ"""
        if self.locked:
            return
        self.hits = []
        self.reason = (key, kwargs)
        self.locked = True
        self.log.warning(tr("log.safety.stop", reason=tr(key, **kwargs)))
        self.lock_changed.emit(True)

    def lock_text(self):
        """Mô tả lý do đang khóa: các cặp khâu va chạm, hoặc lý do dừng an toàn"""
        if self.hits:
            return describe(self.hits)
        return tr(self.reason[0], **self.reason[1]) if self.reason else ""

    def unlock(self):
        if not self.locked:
            return
        self.locked = False
        self.hits = []
        self.reason = None
        self.log.info(tr("log.safety.unlock"))
        self.lock_changed.emit(False)

    def set_enabled(self, enabled):
        if enabled == self.enabled:
            return
        self.enabled = bool(enabled)
        QSettings("TruongXuanDu", "RobotStudio").setValue("safety/collision_enabled", self.enabled)
        self.log.warning(tr("log.safety.enabled", state=tr("common.on") if enabled else tr("common.off")))
        if not enabled and self.reason is None:
            self.unlock()           # Chỉ bỏ khóa do va chạm; khóa vì dừng khẩn cấp / lệch bám vẫn giữ

    def set_floor_enabled(self, enabled):
        """Bật / tắt kiểm tra va chạm với sàn (mặt bàn ngay dưới đáy ray)"""
        if enabled == self.floor_enabled:
            return
        self.floor_enabled = bool(enabled)
        QSettings("TruongXuanDu", "RobotStudio").setValue("safety/floor_enabled", self.floor_enabled)
        if self._checker is not None:
            self._checker.floor_enabled = self.floor_enabled
        self.log.info(tr("log.safety.floor", state=tr("common.on") if enabled else tr("common.off")))

    def set_margin(self, margin):
        margin = min(max(float(margin), MARGIN_RANGE[0]), MARGIN_RANGE[1])
        if abs(margin - self.margin) < 1e-9:
            return
        self.margin = margin
        QSettings("TruongXuanDu", "RobotStudio").setValue("safety/margin_mm", margin)
        if self._checker is not None:
            self._checker.set_margin(margin)
        self._margin_log_timer.start()

    def _log_margin(self):
        if abs(self.margin - self._logged_margin) > 1e-9:
            self.log.info(tr("log.safety.margin_changed", old=self._logged_margin, mm=self.margin))
            self._logged_margin = self.margin

_guard = None

def collision_guard():
    global _guard
    if _guard is None:
        _guard = CollisionGuard()
    return _guard
