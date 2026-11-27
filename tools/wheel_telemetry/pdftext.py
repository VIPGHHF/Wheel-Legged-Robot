"""极简 PDF 文本提取（纯标准库，用于本机无 PDF 工具链时应急）。

限制：只处理 FlateDecode 文字流 + ToUnicode 映射。
  · 扫描件（图片页）无法提取
  · 复杂排版会丢失顺序
  · 多字体文档可能出现错字（映射冲突）
用途只有一个：让阅读成为可能，不能替代正规 PDF 工具。

用法：
  python tools/pdftext.py <in.pdf> [out.txt]
"""

import re
import sys
import zlib


def extract(path):
    data = open(path, "rb").read()

    streams = []
    for m in re.finditer(rb"stream\r?\n", data):
        s = m.end()
        e = data.find(b"endstream", s)
        if e < 0:
            continue
        raw = data[s:e]
        for fn in (lambda x: zlib.decompress(x),
                   lambda x: zlib.decompressobj().decompress(x)):
            try:
                streams.append(fn(raw))
                break
            except Exception:
                continue

    cmap = {}

    def put(code, ch):
        if ch and not (0xD800 <= ord(ch) <= 0xDFFF):
            cmap[code] = ch

    for st in streams:
        for blk in re.findall(rb"beginbfchar(.*?)endbfchar", st, re.S):
            for a, b in re.findall(rb"<([0-9A-Fa-f]+)>\s*<([0-9A-Fa-f]+)>", blk):
                try:
                    put(int(a, 16), chr(int(b[:4], 16)))
                except Exception:
                    pass
        for blk in re.findall(rb"beginbfrange(.*?)endbfrange", st, re.S):
            for a, b, c in re.findall(
                    rb"<([0-9A-Fa-f]+)>\s*<([0-9A-Fa-f]+)>\s*<([0-9A-Fa-f]+)>", blk):
                lo, hi, base = int(a, 16), int(b, 16), int(c, 16)
                for i in range(min(hi - lo + 1, 512)):
                    try:
                        put(lo + i, chr(base + i))
                    except Exception:
                        pass

    def dec(bs):
        out = []
        if re.fullmatch(rb"[0-9A-Fa-f]+", bs) and len(bs) % 4 == 0:
            for i in range(0, len(bs), 4):
                out.append(cmap.get(int(bs[i:i + 4], 16), ""))
        else:
            for i in range(0, len(bs) - 1, 2):
                out.append(cmap.get((bs[i] << 8) | bs[i + 1], ""))
        return "".join(out)

    parts = []
    for st in streams:
        if b"Tj" not in st and b"TJ" not in st:
            continue
        for m in re.finditer(
                rb"<([0-9A-Fa-f]{4,})>\s*Tj|\(((?:\\.|[^)])*)\)\s*Tj|\[(.*?)\]\s*TJ",
                st, re.S):
            if m.group(1):
                parts.append(dec(m.group(1)))
            elif m.group(2) is not None:
                parts.append(dec(m.group(2)))
            elif m.group(3):
                for h in re.findall(rb"<([0-9A-Fa-f]{4,})>", m.group(3)):
                    parts.append(dec(h))
                for p in re.findall(rb"\(((?:\\.|[^)])*)\)", m.group(3)):
                    parts.append(dec(p))
        parts.append("\n")

    text = re.sub(r"\n{3,}", "\n\n", "".join(parts))
    return text, len(streams), len(cmap)


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    out = sys.argv[2] if len(sys.argv) > 2 else None
    text, ns, nc = extract(sys.argv[1])
    print(f"流 {ns} 个，字体映射 {nc} 条，提取 {len(text)} 字符")
    if out:
        open(out, "w", encoding="utf-8", errors="replace").write(text)
        print(f"已写入 {out}")
    else:
        print(text[:3000])
