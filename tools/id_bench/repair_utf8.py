"""修复被 PowerShell 5.1 二次编码的源文件。

成因：`Get-Content -Raw`（PS 5.1 默认按系统 ANSI 代码页 cp1252 解码）读 UTF-8 文件，
再 `Set-Content -Encoding utf8` 写回，中文就被“UTF-8 → cp1252 → UTF-8”双写了一遍，
每个中文字变成 2~3 个 Latin 字符（如“返回” → “è¿”å›ž”）。

反向：把每个字符按 Windows-1252 映射回原字节，再按 UTF-8 解码。
逐行处理，遇到本来就是中文（码点 > 0xFF）的行原样保留，所以“一半坏一半好”的文件也能修。
"""
import sys

# Windows-1252 里 0x80~0x9F 的特殊映射（其余 0xA0~0xFF 与码点相同）
_W1252 = {
    0x20AC: 0x80, 0x201A: 0x82, 0x0192: 0x83, 0x201E: 0x84, 0x2026: 0x85, 0x2020: 0x86,
    0x2021: 0x87, 0x02C6: 0x88, 0x2030: 0x89, 0x0160: 0x8A, 0x2039: 0x8B, 0x0152: 0x8C,
    0x017D: 0x8E, 0x2018: 0x91, 0x2019: 0x92, 0x201C: 0x93, 0x201D: 0x94, 0x2022: 0x95,
    0x2013: 0x96, 0x2014: 0x97, 0x02DC: 0x98, 0x2122: 0x99, 0x0161: 0x9A, 0x203A: 0x9B,
    0x0153: 0x9C, 0x017E: 0x9E, 0x0178: 0x9F,
}
# 未定义的 0x81/0x8D/0x8F/0x90/0x9D 在 .NET 里被解成同名控制字符，这里按原字节还原
_PASS = set(range(0x00, 0x80)) | set(range(0xA0, 0x100)) | {0x81, 0x8D, 0x8F, 0x90, 0x9D}


def to_cp1252_bytes(s):
    out = bytearray()
    for ch in s:
        o = ord(ch)
        if o in _PASS:
            out.append(o)
        elif o in _W1252:
            out.append(_W1252[o])
        else:
            raise ValueError("U+%04X" % o)
    return bytes(out)


def cjk(s):
    return any("\u4e00" <= ch <= "\u9fff" for ch in s)


def repair_line(line):
    """返回 (新行, 状态)。状态：fixed / kept / mixed。"""
    if not any(ord(c) > 0x7F for c in line):
        return line, "ascii"
    try:
        raw = to_cp1252_bytes(line)
    except ValueError:
        return line, "kept"  # 本来就有真中文，动不得
    try:
        fixed = raw.decode("utf-8")
    except UnicodeDecodeError:
        return line, "kept"
    if fixed == line:
        return line, "kept"
    return fixed, "fixed" if cjk(fixed) else "ascii-ok"


def repair(path):
    raw = open(path, "rb").read()
    bom = raw.startswith(b"\xef\xbb\xbf")
    if bom:
        raw = raw[3:]
    try:
        s = raw.decode("utf-8")
    except UnicodeDecodeError:
        print("%-28s 跳过：不是合法 UTF-8" % path.split("\\")[-1])
        return
    lines = s.split("\n")
    out, n_fixed, n_kept = [], 0, 0
    for line in lines:
        new, st = repair_line(line)
        if st in ("fixed", "ascii-ok"):
            n_fixed += 1
        elif st == "kept":
            n_kept += 1
        out.append(new)
    text = "\n".join(out).replace("\ufeff", "")
    if text != s or bom:
        open(path, "wb").write(text.encode("utf-8"))
    print("%-28s 修复 %3d 行，保留 %3d 行%s" % (path.split("\\")[-1], n_fixed, n_kept, "，去 BOM" if bom else ""))


if __name__ == "__main__":
    for p in sys.argv[1:]:
        repair(p)
