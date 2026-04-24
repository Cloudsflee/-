#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Unify project name across text/docx/pptx files using ASCII-safe unicode escapes.
"""

from __future__ import annotations

import shutil
import zipfile
from pathlib import Path
import xml.etree.ElementTree as ET

NEW_NAME = "\u7eff\u8272\u4f4e\u78b3\uff1a\u673a\u68b0\u81c2\u5b6a\u751f\u7cfb\u7edf"

REPL = [
    "\u673a\u68b0\u81c2\u6570\u5b57\u5b6a\u751f\uff1a\u7cbe\u51c6\u865a\u5b9e\u4ea4\u4e92\u7cfb\u7edf\u8bbe\u8ba1\u8bf4\u660e\u4e66",
    "\u673a\u68b0\u81c2\u6570\u5b57\u5b6a\u751f\uff1a\u7cbe\u51c6\u865a\u5b9e\u4ea4\u4e92\u7cfb\u7edf",
    "\u673a\u68b0\u81c2\u6570\u5b57\u5b6a\u751f\u7cbe\u51c6\u865a\u5b9e\u4ea4\u4e92\u7cfb\u7edf",
    "\u57fa\u4e8e\u6570\u5b57\u5b6a\u751f\u7684\u673a\u68b0\u81c2\u865a\u5b9e\u540c\u6b65\u6559\u5b66\u7cfb\u7edf\u5f00\u53d1",
    "\u57fa\u4e8e\u6570\u5b57\u5b6a\u751f\u7684\u673a\u68b0\u81c2\u865a\u5b9e\u540c\u6b65",
]


def replace_text(content: str) -> tuple[str, int]:
    out = content
    count = 0
    for old in REPL:
        if old in out:
            n = out.count(old)
            out = out.replace(old, NEW_NAME)
            count += n
    return out, count


def local_name(tag: str) -> str:
    return tag.split("}", 1)[1] if "}" in tag else tag


def process_ooxml(path: Path, paragraph_tag: str, text_tag: str, xml_prefix: str) -> int:
    if not path.exists():
        return 0

    total_repl = 0
    backup = path.with_suffix(path.suffix + ".bak_before_name_unify")
    if not backup.exists():
        shutil.copy2(path, backup)

    tmp = path.with_suffix(path.suffix + ".tmp")
    with zipfile.ZipFile(path, "r") as zin, zipfile.ZipFile(tmp, "w", compression=zipfile.ZIP_DEFLATED) as zout:
        for item in zin.infolist():
            data = zin.read(item.filename)
            if item.filename.startswith(xml_prefix) and item.filename.endswith(".xml"):
                try:
                    root = ET.fromstring(data)
                except Exception:
                    zout.writestr(item, data)
                    continue

                # pass 1: in-node replace
                for elem in root.iter():
                    if local_name(elem.tag) == text_tag and elem.text:
                        replaced, c = replace_text(elem.text)
                        if c:
                            elem.text = replaced
                            total_repl += c

                # pass 2: short paragraph merge replace for split runs
                for para in root.iter():
                    if local_name(para.tag) != paragraph_tag:
                        continue
                    ts = [e for e in para.iter() if local_name(e.tag) == text_tag]
                    if not ts:
                        continue
                    full = "".join((e.text or "") for e in ts)
                    if not full:
                        continue
                    replaced, c = replace_text(full)
                    if c and len(full) <= 180:
                        ts[0].text = replaced
                        for e in ts[1:]:
                            e.text = ""
                        total_repl += c

                new_data = ET.tostring(root, encoding="utf-8", xml_declaration=True)
                zout.writestr(item, new_data)
            else:
                zout.writestr(item, data)

    tmp.replace(path)
    return total_repl


def main() -> int:
    changed: list[tuple[str, int]] = []

    text_files = [
        Path("提交材料/字幕.txt"),
        Path("提交材料/字幕v1.0.txt"),
        Path("提交材料_命名与字幕核对建议.md"),
    ]

    for p in text_files:
        if not p.exists():
            continue
        raw = p.read_text(encoding="utf-8")
        new, c = replace_text(raw)
        if c:
            p.write_text(new, encoding="utf-8")
            changed.append((str(p), c))

    docx_files = [
        Path("提交材料/科技类申报书re.docx"),
        Path("提交材料/设计说明书re.docx"),
    ]
    for p in docx_files:
        c = process_ooxml(p, paragraph_tag="p", text_tag="t", xml_prefix="word/")
        if c:
            changed.append((str(p), c))

    pptx = Path("提交材料/机械臂数字孪生精准虚实交互系统.pptx")
    if pptx.exists():
        c = process_ooxml(pptx, paragraph_tag="p", text_tag="t", xml_prefix="ppt/")
        if c:
            changed.append((str(pptx), c))

    print("TARGET_NAME:", NEW_NAME)
    if changed:
        print("CHANGED:")
        for f, c in changed:
            print(f"- {f}: replacements={c}")
    else:
        print("CHANGED: none")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

