import os
import json
from PyQt5.QtCore import QObject, QSettings, pyqtSignal
from core.app_paths import resource_path

# ==========================================
# ĐA NGÔN NGỮ
#   - Mỗi ngôn ngữ là 1 file assets/lang/<mã>.json (vd. vi.json, en.json), chữ được nhóm theo trang:
#       {"_meta": {"name": "Tiếng Việt"}, "move": {"btn_auto": "Auto"}, ...}
#   - Trong code gọi tr("move.btn_auto") hoặc tr("log.program.add_point", name="P1") (có tham số {name})
#   - Thiếu khoá ở ngôn ngữ đang chọn -> dùng tiếng Việt; thiếu cả tiếng Việt -> hiện tên khoá
#   - Đổi ngôn ngữ phát tín hiệu language_changed để các trang đặt lại chữ ngay (không cần khởi động lại)
#   - Ngôn ngữ đã chọn được lưu trong QSettings (khoá ui/language), lần mở sau tự áp dụng lại
# ==========================================

DEFAULT_LANGUAGE = "vi"
LANG_DIR = os.path.join("assets", "lang")
SETTINGS_KEY = "ui/language"

def _flatten(data, prefix=""):
    """{"move": {"btn_auto": "Auto"}} -> {"move.btn_auto": "Auto"} (bỏ qua các khoá bắt đầu bằng _)"""
    out = {}
    for key, value in data.items():
        if key.startswith("_"):
            continue
        if isinstance(value, dict):
            out.update(_flatten(value, f"{prefix}{key}."))
        else:
            out[f"{prefix}{key}"] = str(value)
    return out

class LanguageManager(QObject):
    language_changed = pyqtSignal(str)      # mã ngôn ngữ mới

    def __init__(self):
        super().__init__()
        self.settings = QSettings("TruongXuanDu", "RobotStudio")
        try:
            self._fallback = self._load(DEFAULT_LANGUAGE)[1]
        except (OSError, ValueError):
            self._fallback = {}
        self.code, self._strings = DEFAULT_LANGUAGE, self._fallback
        saved = self.settings.value(SETTINGS_KEY, DEFAULT_LANGUAGE, type=str)
        if saved != DEFAULT_LANGUAGE:
            self.set_language(saved, save=False)

    @staticmethod
    def _path(code):
        return resource_path(os.path.join(LANG_DIR, f"{code}.json"))

    def _load(self, code):
        with open(self._path(code), encoding="utf-8") as f:
            data = json.load(f)
        return data.get("_meta", {}), _flatten(data)

    def available_languages(self):
        """[(mã, tên hiển thị)] của mọi file trong assets/lang/ — quét lại mỗi lần gọi nên thêm file mới không cần sửa code"""
        result = []
        folder = resource_path(LANG_DIR)
        for fname in sorted(os.listdir(folder)) if os.path.isdir(folder) else []:
            if not fname.endswith(".json"):
                continue
            code = fname[:-5]
            try:
                meta, _ = self._load(code)
            except (OSError, ValueError):
                continue
            result.append((code, meta.get("name", code)))
        result.sort(key=lambda item: (item[0] != DEFAULT_LANGUAGE, item[1].lower()))
        return result

    def language_name(self, code=None):
        code = code or self.code
        return dict(self.available_languages()).get(code, code)

    def set_language(self, code, save=True):
        """Đổi ngôn ngữ; trả về False nếu file ngôn ngữ không đọc được (giữ ngôn ngữ cũ)"""
        try:
            strings = self._fallback if code == DEFAULT_LANGUAGE else self._load(code)[1]
        except (OSError, ValueError):
            return False
        changed = code != self.code
        self.code, self._strings = code, strings
        if save:
            self.settings.setValue(SETTINGS_KEY, code)
        if changed:
            self.language_changed.emit(code)
        return True

    def tr(self, key, **kwargs):
        text = self._strings.get(key)
        if text is None:
            text = self._fallback.get(key, key)
        if kwargs:
            try:
                return text.format(**kwargs)
            except (KeyError, IndexError, ValueError):
                return text     # Bản dịch viết sai tham số -> vẫn hiện chữ, không làm hỏng phần mềm
        return text

_manager = None

def language_manager():
    """Khởi tạo 1 lần và dùng chung cho toàn phần mềm"""
    global _manager
    if _manager is None:
        _manager = LanguageManager()
    return _manager

RAIL_JOINT = 2   # Khoá khớp ray trong mảng góc q (khớp quay: khoá 3..8)

def joint_name(idx):
    """Tên khớp hiển thị: ray = GX, khớp quay = J1..J6"""
    return tr("joint.rail") if idx == RAIL_JOINT else tr("joint.label", n=idx - RAIL_JOINT)

def tr(key, **kwargs):
    return language_manager().tr(key, **kwargs)
