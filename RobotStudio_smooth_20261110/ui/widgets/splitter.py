from PyQt5.QtWidgets import QSplitter, QSplitterHandle
from PyQt5.QtCore import Qt, QTimer
from core.app_logger import get_logger
from core.i18n import tr, language_manager
from core.theme import set_role
from core.user_settings import load_layout, save_layout

# ==========================================
# VÙNG CHIA KÉO ĐƯỢC (trang Home, Move, Program)
#   - Kéo đường phân cách giữa 2 vùng để đổi kích thước; không vùng nào thu về 0 (giữ kích thước tối thiểu)
#   - Kích thước được nhớ cho lần mở sau (layout/<tên> trong QSettings); nhấp đúp đường phân cách -> về mặc định
# ==========================================

HANDLE_WIDTH = 10           # Bằng khoảng cách giữa các thẻ, nên bố cục mặc định trông như trước
SAVE_DELAY_MS = 400
PAGE_KEYS = {"home": "nav.home", "move": "nav.move", "program": "nav.program"}   # Tên thanh chia -> trang (ghi log)

class _Handle(QSplitterHandle):
    def mouseDoubleClickEvent(self, event):
        self.splitter().reset_sizes()

class ResizableSplitter(QSplitter):
    def __init__(self, orientation, name, parent=None):
        super().__init__(orientation, parent)
        set_role(self, "splitter")
        self.name = name
        self._ratios = []           # Tỉ lệ mặc định từng vùng; None = vùng giữ kích thước tối thiểu
        self._applied = False
        self.setChildrenCollapsible(False)
        self.setHandleWidth(HANDLE_WIDTH)
        self._save_timer = QTimer(self)
        self._save_timer.setSingleShot(True)
        self._save_timer.setInterval(SAVE_DELAY_MS)
        self._save_timer.timeout.connect(lambda: save_layout(self.name, self.sizes()))
        self.splitterMoved.connect(lambda *_: self._save_timer.start())
        language_manager().language_changed.connect(self._retranslate)

    def createHandle(self):
        handle = _Handle(self.orientation(), self)
        handle.setToolTip(tr("layout.tip_handle"))
        return handle

    def _retranslate(self, *_):
        for i in range(1, self.count()):
            self.handle(i).setToolTip(tr("layout.tip_handle"))

    def add(self, widget, stretch=0, ratio=None):
        """Thêm 1 vùng. stretch: phần được nhận thêm khi cửa sổ to ra; ratio: tỉ lệ kích thước mặc định
        (None: vùng giữ kích thước tối thiểu)"""
        self.addWidget(widget)
        self.setStretchFactor(self.count() - 1, stretch)
        self._ratios.append(ratio)

    def _min_size(self, w):
        horiz = self.orientation() == Qt.Horizontal
        hint, explicit = w.minimumSizeHint(), w.minimumSize()
        return max(hint.width(), explicit.width()) if horiz else max(hint.height(), explicit.height())

    def default_sizes(self):
        total = sum(self.sizes())
        fixed = [0 if r else self._min_size(self.widget(i)) for i, r in enumerate(self._ratios)]
        rest = max(0, total - sum(fixed))
        weight = sum(r for r in self._ratios if r) or 1
        return [f if not r else int(rest * r / weight) for f, r in zip(fixed, self._ratios)]

    def reset_sizes(self):
        self.setSizes(self.default_sizes())
        save_layout(self.name, self.sizes())
        page = tr(PAGE_KEYS.get(self.name.split("_")[0], "nav.home"))
        get_logger("App").info(tr("log.app.layout_reset", page=page))

    def showEvent(self, event):
        super().showEvent(event)
        if not self._applied:
            # Lần hiện đầu tiên: dùng kích thước đã lưu (co giãn theo cửa sổ hiện tại), chưa có thì dùng mặc định
            self._applied = True
            saved = load_layout(self.name)
            self.setSizes(saved if saved and len(saved) == self.count() else self.default_sizes())
