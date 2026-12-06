"""
KIỂM TRA FILE NGÔN NGỮ (chạy ở thư mục dự án: python tools/check_lang.py)
  1. Mọi khoá dùng trong code (tr("move.btn_auto")...) đều có trong assets/lang/vi.json
  2. Mỗi file assets/lang/<mã>.json có đủ khoá như vi.json, không thừa khoá lạ
  3. Các tham số {ten} trong bản dịch trùng với bản tiếng Việt (thiếu tham số -> chữ hiển thị sai)
"""
import os
import re
import ast
import json
import string
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LANG_DIR = os.path.join(ROOT, "assets", "lang")
CODE_DIRS = ("core", "kinematics", "hardware", "ui")     # Các package có code dùng tr()
KEY_PREFIXES = ("app.", "nav.", "sidebar.", "common.", "axis.", "unit.", "joint.", "jog.",
                "home.", "move.", "program.", "settings.", "safety.", "robot.", "log.")
KEY_RE = re.compile(r"^[a-z_]+(\.[a-z0-9_]+)+$")

def flatten(data, prefix=""):
    out = {}
    for key, value in data.items():
        if key.startswith("_"):
            continue
        if isinstance(value, dict):
            out.update(flatten(value, f"{prefix}{key}."))
        else:
            out[f"{prefix}{key}"] = str(value)
    return out

def placeholders(text):
    return {name for _, name, _, _ in string.Formatter().parse(text) if name}

def code_files():
    """robot_studio.py + mọi file .py trong các package"""
    files = [os.path.join(ROOT, f) for f in os.listdir(ROOT) if f.endswith(".py")]
    for folder in CODE_DIRS:
        for base, _, names in os.walk(os.path.join(ROOT, folder)):
            files += [os.path.join(base, n) for n in names if n.endswith(".py")]
    return sorted(files)

def keys_used_in_code():
    """Các chuỗi trong code có dạng khoá ngôn ngữ (vd. "program.btn_run")"""
    used = {}
    for path in code_files():
        fname = os.path.relpath(path, ROOT).replace(os.sep, "/")
        with open(path, encoding="utf-8") as f:
            tree = ast.parse(f.read())
        for node in ast.walk(tree):
            if isinstance(node, ast.Constant) and isinstance(node.value, str) \
                    and KEY_RE.match(node.value) and node.value.startswith(KEY_PREFIXES):
                used.setdefault(node.value, f"{fname}:{node.lineno}")
    return used

def main():
    with open(os.path.join(LANG_DIR, "vi.json"), encoding="utf-8") as f:
        base = flatten(json.load(f))
    problems = 0

    for key, where in sorted(keys_used_in_code().items()):
        if key not in base and not any(k.startswith(key + ".") for k in base):
            print(f"[THIẾU trong vi.json] {key}  (dùng ở {where})")
            problems += 1

    for fname in sorted(os.listdir(LANG_DIR)):
        if not fname.endswith(".json") or fname == "vi.json":
            continue
        with open(os.path.join(LANG_DIR, fname), encoding="utf-8") as f:
            other = flatten(json.load(f))
        for key in sorted(set(base) - set(other)):
            print(f"[{fname}] thiếu khoá: {key}")
            problems += 1
        for key in sorted(set(other) - set(base)):
            print(f"[{fname}] khoá thừa (không có trong vi.json): {key}")
            problems += 1
        for key in sorted(set(base) & set(other)):
            if placeholders(base[key]) != placeholders(other[key]):
                print(f"[{fname}] tham số khác bản gốc ở {key}: {sorted(placeholders(other[key]))} "
                      f"(vi.json: {sorted(placeholders(base[key]))})")
                problems += 1

    langs = [f for f in os.listdir(LANG_DIR) if f.endswith(".json")]
    print(f"Đã kiểm tra {len(base)} khoá, {len(langs)} file ngôn ngữ: "
          + ("KHÔNG CÓ LỖI" if problems == 0 else f"{problems} lỗi"))
    return 1 if problems else 0

if __name__ == "__main__":
    sys.exit(main())
