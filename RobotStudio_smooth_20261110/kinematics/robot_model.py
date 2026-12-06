import os
import threading
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from functools import lru_cache
import numpy as np
from core.app_paths import resource_path

# ==========================================
# MÔ HÌNH ROBOT: đọc config/robot_config.xml và mô hình STL (dùng chung cho động học, va chạm, khung 3D)
# ==========================================
ROBOT_CONFIG_FILE = os.path.join("config", "robot_config.xml")
DH_TABLE_FILE = os.path.join("config", "dh_table.xml")
STL_DIR = os.path.join("assets", "STL")
DH_POSE_KEYS = ("x", "y", "z", "rx", "ry", "rz")
DH_JOINT_KEYS = ("theta", "d", "a", "alpha")

# ==========================================
# CÁC HÀM TÍNH TOÁN MA TRẬN ĐỘNG HỌC
# ==========================================
def x_rotation_matrix(angle_degrees):
    theta = np.radians(angle_degrees)
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]])

def y_rotation_matrix(angle_degrees):
    theta = np.radians(angle_degrees)
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]])

def z_rotation_matrix(angle_degrees):
    theta = np.radians(angle_degrees)
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])

def get_rotation_matrix(axis, angle):
    if axis == 'x': return x_rotation_matrix(angle)
    elif axis == 'y': return y_rotation_matrix(angle)
    else: return z_rotation_matrix(angle)

# ==========================================
# ĐỌC CẤU HÌNH & MÔ HÌNH (chỉ đọc đĩa 1 lần, các trang dùng chung)
# ==========================================
def _default_limits(i):
    return (-180, 180) if i != 2 else (-1000, 1000)

@lru_cache(maxsize=None)
def load_robot_config():
    """Trả về (t, axes, link_names, limits) đọc từ config/robot_config.xml"""
    t, axes, link_names, limits = {}, {}, {}, {}
    try:
        root = ET.parse(resource_path(ROBOT_CONFIG_FILE)).getroot()
        pos = {}
        for i in range(1, 9):
            node = root.find(f".//Link[@id='{i}']")
            if node is not None:
                axes[i] = node.get('axis', 'z').lower()
                link_names[i] = node.get('name', f"Link{i}")
                min_val = float(node.get('min', '-180' if i != 2 else '-1000'))
                max_val = float(node.get('max', '180' if i != 2 else '1000'))
                limits[i] = (min_val, max_val)
                pos_node = node.find("AbsolutePosition")
                pos[i] = np.array([float(pos_node.get('x')), float(pos_node.get('y')), float(pos_node.get('z'))])
            else:
                axes[i] = 'z'; link_names[i] = f"Link{i}"; limits[i] = _default_limits(i); pos[i] = np.array([0.0, 0.0, 0.0])
        for i in range(2, 9):
            t[i] = tuple(pos[i] - pos[i-1])
    except Exception:
        for i in range(1, 9):
            axes[i] = 'z'; link_names[i] = f"Link{i}"; limits[i] = _default_limits(i)
        for i in range(2, 9): t[i] = (0.0, 0.0, 0.0)
    return t, axes, link_names, limits

def dh_table_path():
    return resource_path(DH_TABLE_FILE)

def load_dh_table(path=None):
    """
    Đọc bảng DH (config/dh_table.xml) -> {"joints": {id 2..8: (θ°, d mm, a mm, α°)}, "base": (x, y, z, rx, ry, rz),
    "tool": (…), "source_hash": dấu của robot_config.xml lúc lập bảng (None nếu file không ghi)};
    None nếu chưa có file. File sai cấu trúc / thiếu khớp -> ValueError
    """
    path = path or dh_table_path()
    if not os.path.isfile(path):
        return None
    try:
        root = ET.parse(path).getroot()
        def pose(tag):
            node = root.find(tag)
            return tuple(float(node.get(k, 0)) for k in DH_POSE_KEYS) if node is not None else (0.0,) * 6
        joints = {int(n.get("id")): tuple(float(n.get(k, 0)) for k in DH_JOINT_KEYS) for n in root.iter("Joint")}
    except (ET.ParseError, TypeError, ValueError) as e:
        raise ValueError(str(e)) from e
    missing = [i for i in range(2, 9) if i not in joints]
    if missing:
        raise ValueError(f"thiếu <Joint id=…> {missing}")
    return {"joints": joints, "base": pose("Base"), "tool": pose("Tool"), "source_hash": root.get("source_hash")}

_mesh_cache = {}                 # khoá -> lưới đã đọc / đã tính
_mesh_locks = {}                 # khoá -> khoá luồng riêng (các khoá khác nhau vẫn tính song song được)
_mesh_locks_guard = threading.Lock()

def _once(key, build):
    """build() chỉ chạy 1 lần cho mỗi khoá, dùng chung cho mọi luồng: luồng nền dựng va chạm, luồng nạp trước lưới
    và luồng giao diện cùng hỏi 1 khâu thì luồng đến sau chờ kết quả thay vì đọc / tính lại"""
    with _mesh_locks_guard:
        lock = _mesh_locks.setdefault(key, threading.Lock())
    with lock:
        if key not in _mesh_cache:
            _mesh_cache[key] = build()
        return _mesh_cache[key]

def _read_stl(base_name):
    import pyvista as pv     # import tại chỗ: phần động học dùng được cả khi không có thư viện 3D
    for ext in (".STL", ".stl"):
        file_path = resource_path(os.path.join(STL_DIR, f"{base_name}{ext}"))
        if os.path.exists(file_path):
            return pv.read(file_path)
    return None

def load_link_mesh(base_name):
    """Đọc file STL của khâu (đọc 1 lần, các trang và phần kiểm tra va chạm dùng chung)"""
    return _once(("stl", base_name), lambda: _read_stl(base_name))

def load_link_render_mesh(base_name, feature_angle):
    """Lưới để vẽ khâu: STL + pháp tuyến điểm, tách đỉnh ở cạnh sắc hơn feature_angle (°) – đúng phép tính mà
    add_mesh(smooth_shading=True, split_sharp_edges=True) làm cho từng khung 3D. Tính 1 lần, 3 khung 3D (Home, Move,
    Program) dùng chung: lưới đã có pháp tuyến thì add_mesh(smooth_shading=True) dùng thẳng, không tính lại"""
    def build():
        mesh = load_link_mesh(base_name)
        if mesh is None:
            return None
        shaded = mesh.compute_normals(cell_normals=False, split_vertices=True, feature_angle=feature_angle)
        if "pyvistaOriginalPointIds" in shaded.point_data:      # Mảng phụ khi tách đỉnh – add_mesh cũng bỏ đi
            del shaded.point_data["pyvistaOriginalPointIds"]
        return shaded
    return _once(("render", base_name, float(feature_angle)), build)

def preload_link_meshes(names, feature_angle):
    """Đọc STL + tính lưới để vẽ của các khâu song song (VTK nhả khoá GIL khi đọc / tính: ~3 lần nhanh hơn tuần tự)"""
    names = list(names)
    if not names:
        return
    # Khâu đầu đọc ở luồng gọi: pyvista dựng bảng trình đọc file ở lần đọc đầu tiên (không khoá luồng)
    load_link_mesh(names[0])
    with ThreadPoolExecutor(max_workers=max(1, min(len(names), os.cpu_count() or 1))) as ex:
        list(ex.map(lambda n: load_link_render_mesh(n, feature_angle), names))
