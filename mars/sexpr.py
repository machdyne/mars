"""Minimal S-expression reader/writer for KiCad files.

Lists stay Python lists; bare words become :class:`Sym`; quoted strings
become ``str``; numbers become ``int``/``float``. ``dumps`` writes a tree
back in a layout KiCad accepts (one child list per line, indented).
"""

import re


class Sym(str):
    """A bare (unquoted) KiCad token such as ``segment`` or ``F.Cu``."""
    __slots__ = ()

    def __repr__(self):
        return "Sym(%s)" % str.__repr__(self)


_TOKEN = re.compile(r'\s*(?:(\()|(\))|"((?:[^"\\]|\\.)*)"|([^\s()"]+))', re.S)
_NUM = re.compile(r'^[+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?$')


def loads(text):
    """Parse one S-expression (the first in ``text``)."""
    stack = [[]]
    pos, n = 0, len(text)
    while pos < n:
        m = _TOKEN.match(text, pos)
        if not m:
            if text[pos:].strip() == "":
                break
            raise ValueError("bad s-expression near offset %d" % pos)
        pos = m.end()
        lp, rp, qs, word = m.groups()
        if lp:
            stack.append([])
        elif rp:
            if len(stack) < 2:
                raise ValueError("unbalanced ')' at offset %d" % pos)
            node = stack.pop()
            stack[-1].append(node)
        elif qs is not None:
            stack[-1].append(_unescape(qs))
        elif word is not None:
            if _NUM.match(word):
                stack[-1].append(float(word) if any(c in word for c in ".eE") else int(word))
            else:
                stack[-1].append(Sym(word))
    if len(stack) != 1 or not stack[0]:
        raise ValueError("unbalanced s-expression")
    return stack[0][0]


def _unescape(s):
    return s.replace('\\"', '"').replace("\\\\", "\\") if "\\" in s else s


def _atom(x):
    if isinstance(x, Sym):
        return str(x)
    if isinstance(x, bool):
        return "yes" if x else "no"
    if isinstance(x, int):
        return str(x)
    if isinstance(x, float):
        s = ("%.6f" % x).rstrip("0").rstrip(".")
        return "0" if s in ("-0", "") else s
    s = str(x).replace("\\", "\\\\").replace('"', '\\"')
    return '"%s"' % s


def dumps(node, indent=0):
    """Serialise a tree. Short lists of atoms stay on one line."""
    if not isinstance(node, list):
        return _atom(node)
    if not any(isinstance(c, list) for c in node):
        return "(" + " ".join(_atom(c) for c in node) + ")"
    pad = "  " * (indent + 1)
    head = []
    rest = []
    for c in node:
        if isinstance(c, list) or rest:
            rest.append(c)
        else:
            head.append(c)
    out = "(" + " ".join(_atom(c) for c in head)
    for c in rest:
        out += "\n" + pad + dumps(c, indent + 1)
    return out + "\n" + "  " * indent + ")"


# ---------------------------------------------------------------- helpers
def name(node):
    return str(node[0]) if isinstance(node, list) and node and isinstance(node[0], Sym) else None


def find(node, key):
    """All direct children ``(key ...)``."""
    return [c for c in node if isinstance(c, list) and c and c[0] == key]


def get(node, key, default=None):
    for c in node:
        if isinstance(c, list) and c and c[0] == key:
            return c
    return default


def val(node, key, idx=1, default=None):
    c = get(node, key)
    return c[idx] if c is not None and len(c) > idx else default
