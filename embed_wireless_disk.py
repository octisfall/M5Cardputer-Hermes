"""Embed the Russian and English file manager as compressed HTTP responses."""

import gzip
from pathlib import Path
import re

Import("env")

project = Path(env.subst("$PROJECT_DIR"))
build = Path(env.subst("$BUILD_DIR"))
source = project / "assets" / "wireless_disk.html"
target = build / "wireless_disk_page.h"

labels = {
    "title": ("Беспроводной диск", "Wireless disk"),
    "current_folder": ("Текущая папка", "Current folder"),
    "up": ("↑ Вверх", "↑ Up"),
    "choose_files": ("Выбрать файлы", "Choose files"),
    "upload": ("Загрузить", "Upload"),
    "files": ("Файлы на microSD", "Files on microSD"),
    "refresh": ("Обновить", "Refresh"),
    "empty": ("Пока здесь пусто.", "This folder is empty."),
    "upload_error": ("Ошибка загрузки", "Upload failed"),
    "disconnected": ("Связь прервалась", "Connection lost"),
    "uploading": ("Загрузка · ", "Uploading · "),
    "complete": ("Загрузка завершена.", "Upload complete."),
}

template = source.read_text(encoding="utf-8")
arrays = []
for index, language in enumerate(("ru", "en")):
    messages = {key: pair[index] for key, pair in labels.items()}
    messages["lang"] = language
    page = re.sub(r"\{\{(\w+)\}\}", lambda match: messages[match[1]], template)
    compressed = gzip.compress(page.encode("utf-8"), compresslevel=9, mtime=0)
    rows = (compressed[start:start + 16] for start in range(0, len(compressed), 16))
    data = "\n".join("    " + ", ".join(f"0x{byte:02x}" for byte in row) + "," for row in rows)
    arrays.append(f"constexpr unsigned char WirelessDiskPage{language.title()}[] = {{\n{data}\n}};")
header = "#pragma once\n\n" + "\n\n".join(arrays) + "\n"

build.mkdir(parents=True, exist_ok=True)
if not target.exists() or target.read_text() != header:
    target.write_text(header)
env.Append(CPPPATH=[str(build)])
