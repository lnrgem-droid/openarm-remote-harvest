"""Shared folder naming for maturity captures."""
from datetime import datetime
import unicodedata
import uuid


def new_log_id():
    return datetime.now().strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:6]


def log_folder(log_id):
    value = unicodedata.normalize("NFC", log_id.strip())
    if not value:
        raise ValueError("请填写菌棒编号，或点「下一根」自动生成")
    if value.endswith(".") or any(c in '<>:"/\\|?*' or not c.isprintable() for c in value):
        raise ValueError("菌棒编号含有文件名禁用字符，或以句点结尾")
    folder = "菌棒_" + value
    if len(folder.encode("utf-8")) > 255:
        raise ValueError("菌棒编号太长，请缩短后保存")
    return folder
