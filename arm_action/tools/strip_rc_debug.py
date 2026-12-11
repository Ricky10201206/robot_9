#!/usr/bin/env python3
"""Replace rc_debug(...) with { ostringstream + LOG_DEBUG(\"{}\", _oss.str()); } — no helper template."""
import re
from pathlib import Path

TARGET = Path(__file__).resolve().parents[1] / "src/robot_control/robot_control.cpp"


def split_top_level_commas(s: str) -> list:
    parts = []
    start = 0
    depth = 0
    in_str = False
    quote = None
    i = 0
    n = len(s)
    while i < n:
        c = s[i]
        if in_str:
            if c == "\\" and i + 1 < n:
                i += 2
                continue
            if c == quote:
                in_str = False
            i += 1
            continue
        if c in "\"'":
            in_str = True
            quote = c
            i += 1
            continue
        if c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
        elif c == "," and depth == 0:
            parts.append(s[start:i].strip())
            start = i + 1
        i += 1
    parts.append(s[start:].strip())
    return parts


def replace_rc_debug_lines(text: str) -> str:
    lines = text.splitlines(keepends=True)
    out = []
    for line in lines:
        m = re.match(r"^(\s*)rc_debug\((.*)\)\s*;\s*$", line.rstrip("\n"))
        if not m:
            out.append(line)
            continue
        indent, inner = m.group(1), m.group(2)
        args = split_top_level_commas(inner)
        if not args:
            out.append(line)
            continue
        chain = " << ".join(args)
        block = (
            f"{indent}{{\n"
            f"{indent}  std::ostringstream _oss;\n"
            f"{indent}  _oss << {chain};\n"
            f'{indent}  LOG_DEBUG("{{}}", _oss.str());\n'
            f"{indent}}}\n"
        )
        # restore line ending
        if line.endswith("\r\n"):
            block = block.replace("\n", "\r\n")
        elif line.endswith("\n"):
            pass
        out.append(block)
    return "".join(out)


def remove_rc_debug_namespace(text: str) -> str:
    old = """#include <sstream>
#include <utility>

namespace {
template <typename... Args>
void rc_debug(Args&&... args) {
  std::ostringstream oss;
  (oss << ... << std::forward<Args>(args));
  LOG_DEBUG("{}", oss.str());
}
}  // namespace

"""
    if old in text:
        return text.replace(old, "#include <sstream>\n\n", 1)
    # alternate: only utility block
    old2 = """#include <utility>

namespace {
template <typename... Args>
void rc_debug(Args&&... args) {
  std::ostringstream oss;
  (oss << ... << std::forward<Args>(args));
  LOG_DEBUG("{}", oss.str());
}
}  // namespace

"""
    if old2 in text:
        return text.replace(old2, "", 1)
    return text


def main():
    t = TARGET.read_text(encoding="utf-8")
    t = remove_rc_debug_namespace(t)
    t = replace_rc_debug_lines(t)
    if "rc_debug(" in t:
        raise SystemExit("still contains rc_debug(")
    TARGET.write_text(t, encoding="utf-8")
    print("OK", TARGET)


if __name__ == "__main__":
    main()
