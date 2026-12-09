"""Minimal KiCad-style s-expression parser and serializer."""

from __future__ import annotations

from typing import TypeAlias


class QuotedStr(str):
    """A string atom that was (or must be) written in double quotes."""

    __slots__ = ()


SExpr: TypeAlias = "str | list[SExpr]"

_SPECIAL = set('()"') | set(" \t\r\n")

# KiCad's DSNLEXER decodes these escapes inside quoted strings, and OUTPUTFORMATTER::Quotes
# writes them; any other backslash sequence is kept as literal text.
_DECODE = {"\\": "\\", '"': '"', "n": "\n", "r": "\r", "t": "\t"}
_ENCODE = str.maketrans({"\\": "\\\\", '"': '\\"', "\n": "\\n", "\r": "\\r", "\t": "\\t"})


def _tokenize(text: str) -> list[tuple[str, str]]:
    tokens: list[tuple[str, str]] = []
    i, n = 0, len(text)
    while i < n:
        ch = text[i]
        if ch in " \t\r\n":
            i += 1
        elif ch == "(":
            tokens.append(("(", ch))
            i += 1
        elif ch == ")":
            tokens.append((")", ch))
            i += 1
        elif ch == '"':
            i += 1
            buf: list[str] = []
            while True:
                if i >= n:
                    raise ValueError("unterminated quoted string")
                c = text[i]
                if c == "\\":
                    if i + 1 >= n:
                        raise ValueError("unterminated escape in quoted string")
                    nxt = text[i + 1]
                    if nxt in _DECODE:
                        buf.append(_DECODE[nxt])
                        i += 2
                    else:
                        # Any other backslash sequence is literal text.
                        buf.append(c)
                        i += 1
                elif c == '"':
                    i += 1
                    break
                else:
                    buf.append(c)
                    i += 1
            tokens.append(("q", "".join(buf)))
        else:
            j = i
            while j < n and text[j] not in _SPECIAL:
                j += 1
            tokens.append(("a", text[i:j]))
            i = j
    return tokens


def parse_sexpr(text: str) -> SExpr:
    """Parse exactly one s-expression; raise ``ValueError`` on malformed input."""
    tokens = _tokenize(text)
    if not tokens:
        raise ValueError("empty s-expression")
    stack: list[list[SExpr]] = []
    root: SExpr | None = None
    for kind, value in tokens:
        if root is not None:
            raise ValueError("trailing tokens after s-expression")
        node: SExpr
        if kind == "(":
            stack.append([])
            continue
        if kind == ")":
            if not stack:
                raise ValueError("unbalanced ')'")
            node = stack.pop()
        elif kind == "q":
            node = QuotedStr(value)
        else:
            node = value
        if stack:
            stack[-1].append(node)
        else:
            root = node
    if stack:
        raise ValueError("unbalanced '(': missing ')'")
    assert root is not None
    return root


def _atom_text(atom: str) -> str:
    needs_quote = (
        isinstance(atom, QuotedStr)
        or atom == ""
        or any(c in _SPECIAL for c in atom)
    )
    if not needs_quote:
        return atom
    return f'"{atom.translate(_ENCODE)}"'


def dump_sexpr(node: SExpr, indent: int = 0) -> str:
    """Serialize ``node``; atoms stay on the head line, each child list gets its own line."""
    pad = "  " * indent
    if isinstance(node, str):
        return pad + _atom_text(node)
    # Keep leading atoms inline; child lists (and atoms after them) go on separate lines.
    inline: list[str] = []
    rest_start = 0
    for rest_start, child in enumerate(node):
        if isinstance(child, str):
            inline.append(_atom_text(child))
        else:
            break
    else:
        rest_start = len(node)
    rest = node[rest_start:]
    if not rest:
        return f"{pad}({' '.join(inline)})"
    lines = [f"{pad}({' '.join(inline)}"]
    for child in rest:
        lines.append(dump_sexpr(child, indent + 1))
    lines[-1] += ")"
    return "\n".join(lines)
