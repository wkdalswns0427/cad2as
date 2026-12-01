"""Read AS programs back: syntax checks and a small interpreter.

The interpreter knows nothing about the planner.  It parses the text of the .as file and
runs it on the BA006L model, so what it draws and measures is what the file says.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field

import numpy as np

from .cell import RANGES
from .geom import (T_from_xyzoat, T_inv, arc_point, circle_through, frame_from_points, interp_T,
                   rot_angle, unit)
from .job import RESERVED
from .robot import Arm

NAME = re.compile(r"^[a-z][a-z0-9._]*$")
MOTION = {"JMOVE", "LMOVE", "JAPPRO", "LAPPRO", "JDEPART", "LDEPART", "HOME", "C1MOVE", "C2MOVE", "JWS", "LWS", "LWC",
          "C1WC", "C2WC", "LWE", "C2WE", "HMOVE"}
WELD_START, WELD_GO, WELD_END = {"JWS", "LWS"}, {"LWC", "C1WC", "C2WC"}, {"LWE", "C2WE"}
KEYWORDS = MOTION | {"CALL", "RETURN", "HALT", "PAUSE", "STOP", "BREAK", "POINT", "HERE", "DECOMPOSE", "SPEED", "ACCURACY",
                     "W1SET", "W2SET", "SIGNAL", "SWAIT", "TWAIT", "ARC", "UWRIST", "DWRIST", "ABOVE", "BELOW", "LEFTY",
                     "RIGHTY", "TYPE", "PRINT", "IF", "ELSE", "END", "FOR", "WHILE", "RUNMASK", "TOOL", "BASE", "ACCEL", "DECEL", "CP",
                     "ARCGAS_ON", "ARCGAS_OFF", "INSUL_CHK", "STABLE", "DELAY"}


class ASError(Exception):
    def __init__(self, text, prog="", line=0):
        super().__init__(text)
        self.text, self.prog, self.line = text, prog, line

    def __str__(self):
        return f"{self.prog}:{self.line}: {self.text}" if self.prog else self.text


@dataclass
class Stmt:
    op: str
    args: str
    line: int             # line number inside the program, 1-based
    text: str
    body: list = field(default_factory=list)
    orelse: list = field(default_factory=list)


@dataclass
class Program:
    name: str
    body: list
    flat: list
    first_line: int


@dataclass
class File:
    programs: dict
    trans: dict           # name -> list of values
    joints: dict
    reals: dict
    lines: list


# ---- parsing ----------------------------------------------------------------

def strip_comment(s: str) -> str:
    out, q = [], False
    for ch in s:
        if ch == '"':
            q = not q
        if ch == ";" and not q:
            break
        out.append(ch)
    return "".join(out).strip()


def parse(text: str) -> File:
    f = File({}, {}, {}, {}, text.replace("\r\n", "\n").split("\n"))
    section, cur, body = None, None, []
    for n, raw in enumerate(f.lines, 1):
        s = raw.strip()
        if s.startswith(".") and not (section == "PROGRAM" and re.match(r"^\.[a-z@$]", s)):
            m = re.match(r"^\.([A-Z]+)\b\s*(.*)$", s)
            if not m:
                raise ASError(f"unknown section line: {s}", line=n)
            word, rest = m.groups()
            if word == "PROGRAM":
                if section:
                    raise ASError(".PROGRAM before .END", line=n)
                pm = re.match(r"^([A-Za-z0-9._]+)\s*(\(.*\))?(#\d+)?\s*(;.*)?$", rest)
                if not pm:
                    raise ASError(f"bad program header: {s}", line=n)
                section, cur, body = "PROGRAM", (pm.group(1), n), []
            elif word in ("TRANS", "JOINTS", "REALS", "STRINGS"):
                if section:
                    raise ASError(f".{word} before .END", line=n)
                section = word
            elif word == "END":
                if not section:
                    raise ASError(".END without a section", line=n)
                if section == "PROGRAM":
                    name, at = cur
                    if name.lower() in f.programs:
                        raise ASError(f"program {name} appears twice", line=n)
                    f.programs[name.lower()] = _program(name.lower(), body, at)
                section = None
            else:
                raise ASError(f"unknown section .{word}", line=n)
            continue
        if section == "PROGRAM":
            body.append((n, raw))
        elif section in ("TRANS", "JOINTS"):
            if not s:
                continue
            parts = s.split()
            try:
                vals = [float(x) for x in parts[1:]]
            except ValueError:
                raise ASError(f"bad number in .{section}: {s}", line=n)
            table = f.trans if section == "TRANS" else f.joints
            if parts[0].lower() in table:
                raise ASError(f"{parts[0]} is defined twice", line=n)
            table[parts[0].lower()] = vals
        elif section == "REALS":
            if not s:
                continue
            m = re.match(r"^([A-Za-z][\w.]*(?:\[\d+\])?)\s*=\s*(\S+)$", s)
            if not m:
                raise ASError(f"bad line in .REALS: {s}", line=n)
            f.reals[m.group(1).lower()] = float(m.group(2))
        elif s and not section and not s.startswith(";"):
            raise ASError(f"text outside any section: {s[:40]}", line=n)
    if section:
        raise ASError("the file ends without .END", line=len(f.lines))
    return f


def _program(name, rows, at):
    flat = []
    for n, raw in rows:
        s = strip_comment(raw)
        if not s:
            continue
        m = re.match(r"^([A-Z][A-Z0-9_.]*(?:/[A-Z0-9]+)?)(?=\s|$)\s*(.*)$", s)
        word = m.group(1) if m else ""
        if m and word.split("/")[0] in KEYWORDS and not re.match(r"^=[^=]", m.group(2)):
            flat.append(Stmt(word, m.group(2).strip(), n - at, s))
        elif re.match(r"^[.A-Za-z@$][\w.]*(\[[^\]]*\])?\s*=[^=]", s):
            flat.append(Stmt("LET", s, n - at, s))
        else:
            raise ASError(f"not an instruction I know: {s[:60]}", name, n - at)

    def block(i, end_words):
        out = []
        while i < len(flat):
            st = flat[i]
            if st.op in end_words:
                return out, i
            if st.op == "IF":
                if not st.args.upper().endswith("THEN"):
                    raise ASError("IF without THEN", name, st.line)
                st.body, i = block(i + 1, ("ELSE", "END"))
                if i < len(flat) and flat[i].op == "ELSE":
                    st.orelse, i = block(i + 1, ("END",))
                if i >= len(flat):
                    raise ASError("IF without END", name, st.line)
            elif st.op in ("FOR", "WHILE"):
                if st.op == "WHILE" and not re.search(r"\sDO$", st.args, re.I):
                    raise ASError("WHILE without DO", name, st.line)
                st.body, i = block(i + 1, ("END",))
                if i >= len(flat):
                    raise ASError(f"{st.op} without END", name, st.line)
            elif st.op in ("ELSE", "END"):
                raise ASError(f"{st.op} without IF, FOR or WHILE", name, st.line)
            out.append(st)
            i += 1
        return out, i

    body, i = block(0, ())
    return Program(name, body, flat, at)


# ---- expressions ----------------------------------------------------------------

TOK = re.compile(r"\s*(?:(?P<num>\d+\.?\d*(?:[eE][-+]?\d+)?|\.\d+)|(?P<name>#?\.?[A-Za-z$@][\w.]*)|(?P<op><=|>=|=<|=>|<>|==|[-+*/()\[\],<>=])"
                 r"|(?P<str>\"[^\"]*\"))")


def tokens(s):
    out, i = [], 0
    while i < len(s):
        if s[i:].strip() == "":
            break
        m = TOK.match(s, i)
        if not m:
            raise ASError(f"cannot read '{s[i:i + 20]}'")
        kind = m.lastgroup
        out.append((kind, m.group(kind)))
        i = m.end()
    return out


class Expr:
    """Recursive-descent reader over a token list; evaluates against an environment."""

    def __init__(self, s, env):
        self.t, self.i, self.env = tokens(s), 0, env

    def peek(self, k=0):
        return self.t[self.i + k] if self.i + k < len(self.t) else (None, None)

    def take(self, v=None):
        kind, val = self.peek()
        if kind is None or (v is not None and val.upper() != v):
            raise ASError(f"expected {v or 'more'} near '{val}'")
        self.i += 1
        return val

    def more(self, v):
        if self.peek()[1] == v:
            self.i += 1
            return True
        return False

    def done(self):
        if self.i < len(self.t):
            raise ASError(f"unexpected '{self.peek()[1]}'")

    # -- reals --
    def real(self):
        a = self.conj()
        while (self.peek()[1] or "").upper() == "OR":
            self.i += 1
            b = self.conj()
            a = float(bool(a) or bool(b))
        return a

    def conj(self):
        a = self.cmp()
        while (self.peek()[1] or "").upper() == "AND":
            self.i += 1
            b = self.cmp()
            a = float(bool(a) and bool(b))
        return a

    def cmp(self):
        a = self.sum()
        op = self.peek()[1]
        if op in ("==", "<>", "<", ">", "<=", ">=", "=<", "=>"):
            self.i += 1
            b = self.sum()
            return float({"==": a == b, "<>": a != b, "<": a < b, ">": a > b, "<=": a <= b, "=<": a <= b,
                          ">=": a >= b, "=>": a >= b}[op])
        return a

    def sum(self):
        a = self.prod()
        while self.peek()[1] in ("+", "-"):
            a = a + self.prod() if self.take() == "+" else a - self.prod()
        return a

    def prod(self):
        a = self.unary()
        while self.peek()[1] in ("*", "/"):
            a = a * self.unary() if self.take() == "*" else a / self.unary()
        return a

    def unary(self):
        if self.more("-"):
            return -self.unary()
        if self.more("+"):
            return self.unary()
        return self.atom()

    def atom(self):
        kind, val = self.peek()
        if kind == "num":
            self.i += 1
            return float(val)
        if self.more("("):
            v = self.real()
            self.take(")")
            return v
        if kind == "name":
            self.i += 1
            up = val.upper()
            if self.peek()[1] == "(":
                return self.func(up)
            if up in ("ON", "TRUE"):
                return 1.0
            if up in ("OFF", "FALSE"):
                return 0.0
            return self.env.get_real(self.indexed(val))
        raise ASError(f"expected a number near '{val}'")

    def func(self, up):
        self.take("(")
        if up == "DISTANCE":
            a = self.pose()
            self.take(",")
            b = self.pose()
            self.take(")")
            return float(np.linalg.norm(a[0][:3, 3] - b[0][:3, 3]))
        if up in ("DX", "DY", "DZ"):
            a = self.pose()
            self.take(")")
            return float(a[0]["XYZ".index(up[1]), 3])
        if up == "DEXT":
            a = self.pose()
            self.take(",")
            k = int(self.real())
            self.take(")")
            return float(a[1][k - 7]) if k >= 7 else float("nan")
        args = [self.real()]
        while self.more(","):
            args.append(self.real())
        self.take(")")
        if up == "SIG":
            return float(all((abs(int(x)) in self.env.on) == (x > 0) for x in args))
        if up == "ABS":
            return abs(args[0])
        if up == "SQRT":
            return float(np.sqrt(args[0]))
        raise ASError(f"unknown function {up}")

    def indexed(self, val):
        val = val.lower()
        if self.more("["):
            k = self.real()
            self.take("]")
            if k != int(k) or not 0 <= k <= 9999:
                raise ASError(f"bad index {k} for {val}")
            return f"{val}[{int(k)}]"
        return val

    # -- poses: (T, ext) or joint list --
    def pose(self):
        T, ext = self.pose_term()
        while self.more("+"):
            U, e2 = self.pose_term()
            T, ext = T @ U, e2        # JT7 and up come from the rightmost term
        return T, ext

    def pose_term(self):
        kind, val = self.peek()
        if kind != "name":
            raise ASError(f"expected a pose near '{val}'")
        self.i += 1
        up = val.upper()
        n = self.env.n_ext
        if up == "TRANS" and self.more("("):
            v = self.list_to(")")
            v = v + [0.0] * (6 + n - len(v))
            return T_from_xyzoat(v[:6]), v[6:6 + n]
        if up == "FRAME" and self.more("("):
            p = [self.pose()]
            for _ in range(3):
                self.take(",")
                p.append(self.pose())
            self.take(")")
            try:
                return frame_from_points(*[x[0][:3, 3] for x in p]), [0.0] * n
            except ValueError as e:
                raise ASError(str(e))
        if up == "TOOL":
            return self.env.tool.copy(), [0.0] * n
        if up == "NULL":
            return np.eye(4), [0.0] * n
        if up == "HERE":
            return self.env.here()
        if val.startswith("#"):
            raise ASError(f"{val} is a joint pose; a transformation is needed here")
        return self.env.get_trans(self.indexed(val))

    def list_to(self, end):
        out = []
        while True:
            if self.peek()[1] in (",", end):
                out.append(0.0)
            else:
                out.append(self.real())
            if self.more(end):
                return out
            self.take(",")


# ---- static checks -----------------------------------------------------------------

def lint(text: str, n_ext: int | None = None, taught=()) -> list[str]:
    """Problems that would stop the file loading or running.  Empty list = clean."""
    out = []
    for i, raw in enumerate(text.split("\r\n"), 1):
        if any(ord(c) > 126 or (ord(c) < 32 and c != "\t") for c in raw):
            out.append(f"line {i}: not plain ASCII")
        if len(raw) > 120:
            out.append(f"line {i}: longer than 120 characters")
    if "\n" in text.replace("\r\n", ""):
        out.append("line ends must be CR LF")
    try:
        f = parse(text)
    except ASError as e:
        return out + [str(e)]
    for n in f.programs:
        _name(n, "program", out)
    bases = set()
    for n, v in f.trans.items():
        base = n.split("[")[0]
        bases.add(base)
        _name(base, "pose", out)
        if n_ext is not None and len(v) != 6 + n_ext:
            out.append(f"{n}: {len(v)} values, this robot needs {6 + n_ext}")
        if not all(np.isfinite(v)):
            out.append(f"{n}: value is not a number")
    for p in f.programs.values():
        _lint_program(p, f, out)
    _lint_names(f, set(taught), out)
    return out


def _name(n, what, out):
    if len(n) > 15:
        out.append(f"{what} name {n} is longer than 15 characters")
    if not NAME.match(n):
        out.append(f"{what} name {n} is not valid")
    if n in RESERVED:
        out.append(f"{what} name {n} is a reserved word")


def _lint_program(p: Program, f: File, out):
    say = lambda st, t: out.append(f"{p.name}:{st.line}: {t}")

    def walk(body, state):
        """state: welding, pending C1, moved since BREAK, set of poses changed since the last move"""
        for st in body:
            op = st.op
            if op == "CALL":
                t = st.args.split("(")[0].strip().lower()
                if t not in f.programs:
                    say(st, f"CALL of a program that is not in the file: {t}")
                if state["weld"]:
                    say(st, "CALL inside a weld")
                state["moved"] = False
            elif op in MOTION:
                if state["c1"] and op not in ("C1MOVE", "C2MOVE", "C1WC", "C2WC", "C2WE"):
                    say(st, f"{op} after a circular midpoint; C1 or C2 must follow")
                if op in WELD_START:
                    if state["weld"]:
                        say(st, f"{op} inside a weld")
                    state["weld"] = True
                elif op in WELD_GO | WELD_END:
                    if not state["weld"]:
                        say(st, f"{op} without LWS or JWS")
                    if op in WELD_END:
                        state["weld"] = False
                elif state["weld"]:
                    say(st, f"{op} between weld start and weld end")
                if op in ("C2MOVE", "C2WC", "C2WE") and not state["c1"]:
                    say(st, f"{op} without a C1 midpoint before it")
                state["c1"] = op in ("C1MOVE", "C1WC")
                bad = [v for v in state["changed"] if re.search(rf"(?<![\w.#]){re.escape(v)}(?![\w.])", st.args.lower())]
                if bad and state["moved"]:
                    say(st, f"{bad[0]} was changed after the previous move started; put BREAK before the change")
                state["changed"], state["moved"] = set(), True
                if op in WELD_GO | WELD_END:
                    _weld_numbers(st, op, f, say)
            elif op == "BREAK":
                state["moved"] = False
                if state["weld"]:
                    say(st, "BREAK inside a weld")
            elif op.split("/")[0] in ("POINT", "HERE"):
                m = re.match(r"^\s*(#?\.?[\w.]+)", st.args)
                if m and state["moved"]:
                    state["changed"].add(m.group(1).lower().lstrip("#"))
            elif op == "SPEED":
                if not re.match(r"^[\w.\[\]]+(\s*(MM/S|MM/MIN|S))?(\s+ALWAYS)?$", st.args):
                    say(st, f"cannot read SPEED {st.args}")
            elif op == "ACCURACY":
                m = re.match(r"^([\d.]+)(\s+ALWAYS)?(\s+FINE)?$", st.args)
                if not m:
                    say(st, f"cannot read ACCURACY {st.args}")
                elif float(m.group(1)) < 1:
                    say(st, "ACCURACY below 1 mm")
            elif op in ("W1SET", "W2SET"):
                _weld_set(st, say)
            elif op == "SIGNAL":
                for x in st.args.split(","):
                    if not re.match(r"^\s*-?\d+\s*$", x) or not 1 <= abs(int(x)) <= 2960:
                        say(st, f"bad signal number {x}")
            elif op == "RUNMASK":
                m = re.match(r"^(-?\d+)(?:\s*,\s*(\d+))?$", st.args)
                if not m or not 1 <= abs(int(m.group(1))) <= 2960 or int(m.group(2) or 1) < 1:
                    say(st, f"cannot read RUNMASK {st.args}")
            if op in ("IF", "FOR", "WHILE"):
                s1 = dict(state, changed=set(state["changed"]))
                walk(st.body, s1)
                if op == "IF":
                    s2 = dict(state, changed=set(state["changed"]))
                    walk(st.orelse, s2)
                    if s1["weld"] != s2["weld"]:
                        say(st, "a weld is left open in one branch of IF")
                    s1["moved"] = s1["moved"] or s2["moved"]
                    s1["changed"] |= s2["changed"]
                state.update(s1)
        return state

    st = walk(p.body, {"weld": False, "c1": False, "moved": False, "changed": set()})
    if st["weld"]:
        out.append(f"{p.name}: weld is never ended with LWE or C2WE")
    if st["c1"]:
        out.append(f"{p.name}: circular move is never finished")


def _weld_numbers(st, op, f, say):
    parts = [x.strip() for x in _split(st.args)]
    if len(parts) < 2:
        say(st, f"{op} needs a weld condition number")
        return
    for x, what in list(zip(parts[1:], ("weld", "crater")))[: 2 if op in WELD_END else 1]:
        if not x.isdigit() or not 1 <= int(x) <= 20:
            say(st, f"{what} condition {x} is not 1 to 20")
            continue
        key = "W1SET" if what == "weld" else "W2SET"
        if not any(s.op == key and re.match(rf"^{x}\s*=", s.args) for p in f.programs.values() for s in p.flat):
            say(st, f"{key} {x} is never set")


def _weld_set(st, say):
    m = re.match(r"^(\d+)\s*=\s*(.+)$", st.args)
    if not m:
        say(st, f"cannot read {st.op} {st.args}")
        return
    vals = m.group(2).split(",")
    keys = ("speed", "amps", "volts", "weave_mm", "weave_hz") if st.op == "W1SET" else ("crater_s", "crater_a", "crater_v")
    if not 1 <= int(m.group(1)) <= 20:
        say(st, f"{st.op} number must be 1 to 20")
    if len(vals) < len(keys):
        say(st, f"{st.op} needs {len(keys)} values")
    for k, v in zip(keys, vals):
        lo, hi = RANGES[k]
        try:
            ok = lo <= float(v) <= hi
        except ValueError:
            ok = False
        if not ok:
            say(st, f"{st.op} {k} = {v.strip()} is outside {lo} to {hi}")


def _split(s):
    """Split at commas that are not inside brackets or quotes."""
    out, depth, cur, quoted = [], 0, "", False
    for ch in s:
        if ch == '"':
            quoted = not quoted
        elif not quoted and ch in "([":
            depth += 1
        elif not quoted and ch in ")]":
            depth -= 1
        if ch == "," and depth == 0 and not quoted:
            out.append(cur)
            cur = ""
        else:
            cur += ch
    return out + [cur]


def _lint_names(f: File, taught, out):
    """Every variable used must come from the file, an assignment, or be taught on the robot."""
    known = {n.split("[")[0] for n in f.trans} | {n.split("[")[0] for n in f.reals} | {n.split("[")[0] for n in f.joints}
    for p in f.programs.values():
        for st in p.flat:
            m = None
            if st.op == "LET":
                m = re.match(r"^([.\w@$]+)", st.args)
            elif st.op.split("/")[0] in ("POINT", "HERE", "DECOMPOSE", "FOR"):
                m = re.match(r"^(#?[.\w@$]+)", st.args)
            if m:
                known.add(m.group(1).lower())
    skip = RESERVED | {"always", "fine", "mm", "min", "ext", "then"}
    for p in f.programs.values():
        for st in p.flat:
            if st.op in ("CALL", "TYPE", "PRINT", "SIGNAL", "RUNMASK", "SPEED", "ACCURACY"):
                txt = re.sub(r'"[^"]*"', "", st.args) if st.op in ("TYPE", "PRINT") else ""
            else:
                txt = st.args
            for m in re.finditer(r"(#?\.?[A-Za-z@$][\w.]*)(\s*\()?", txt):
                n = m.group(1).lower()
                if m.group(2) or n in skip or n.lstrip("#") in ("ppoint",):
                    continue
                if n not in known and n not in taught:
                    out.append(f"{p.name}:{st.line}: {m.group(1)} is never defined")
                base = n.lstrip("#.")
                if len(base) > 15:
                    out.append(f"{p.name}:{st.line}: name {base} is longer than 15 characters")


# ---- interpreter ---------------------------------------------------------------------

class Stop(Exception):
    def __init__(self, why):
        self.why = why


class Return(Exception):
    pass


@dataclass
class Sample:
    t: float
    q: np.ndarray
    T: np.ndarray          # tool pose in base coordinates
    kind: str              # J, L, C
    arc: bool
    prog: str
    line: int
    speed: float           # programmed TCP speed, mm/s (0 for joint moves)
    setup: int = 0         # number of the last <job>.chkN that ran


class VM:
    """Runs a parsed AS file on the BA006L model."""

    def __init__(self, f: File, arm: Arm, tool, n_ext=0, home=None, ext=None, arc_signal=0):
        self.f, self.arm, self.tool = f, arm, np.asarray(tool, float).copy()
        self.n_ext = n_ext
        self.q = np.array(home if home is not None else [0, -20, -110, 0, -50, 0], float)
        self.ext = [float(x) for x in (ext or [0.0] * n_ext)]
        self.trans = {k: (T_from_xyzoat(v[:6]), list(v[6:6 + n_ext]) + [0.0] * (n_ext - len(v[6:6 + n_ext])))
                      for k, v in f.trans.items()}
        self.joints = {k.lstrip("#"): list(v) for k, v in f.joints.items()}
        self.reals = dict(f.reals)
        self.locals = [{}]
        self.pct, self.mms = 10.0, None
        self.acc = 1.0
        self.one = {}
        self.wrist = -1 if self.q[4] < 0 else 1
        self.force_wrist = None
        self.w1, self.w2 = {}, {}
        self.arc = False
        self.arc_signal = int(arc_signal or 0)     # output that means "welding" in signal mode
        self.c1 = None
        self.before_c1 = None
        self.t = 0.0
        self.samples: list[Sample] = []
        self.output: list[str] = []
        self.signals: list = []
        self.masked: set = set()                   # outputs that go off when the program stops (RUNMASK)
        self.on: set = set()                       # outputs that are on
        self.pauses: dict = {}
        self.on_pause = None                       # what the operator does at a PAUSE: callable(vm)
        self.ext_log = []
        self.where = ("", 0)
        self.steps = 0
        self.setup = 0
        self._sample("J")

    # -- environment --
    def scope(self, n):
        return self.locals[-1] if n.startswith(".") else None

    def get_real(self, n):
        s = self.scope(n)
        d = s if s is not None else self.reals
        if n not in d:
            raise ASError(f"variable {n} is not defined", *self.where)
        return float(d[n])

    def set_real(self, n, v):
        s = self.scope(n)
        (s if s is not None else self.reals)[n] = float(v)

    def get_trans(self, n):
        s = self.scope(n)
        d = s if s is not None else self.trans
        if n not in d:
            raise ASError(f"pose {n} is not defined (teach it first)", *self.where)
        T, e = d[n]
        return T.copy(), list(e)

    def set_trans(self, n, v):
        s = self.scope(n)
        (s if s is not None else self.trans)[n] = (v[0].copy(), list(v[1]))

    def here(self):
        return self.arm.fk(self.q) @ self.tool, list(self.ext)

    # -- running --
    def run(self, name, max_steps=200000):
        self.max_steps = max_steps
        self.masked.clear()                        # EXECUTE cancels RUNMASK
        self.pauses.clear()
        try:
            self._call(name.lower())
            return "finished"
        except Stop as s:
            return s.why
        finally:
            self.drop_masked()

    def drop_masked(self):
        """Program execution stops: outputs under RUNMASK go off."""
        for x in sorted(self.masked & self.on):
            self._signal(-x)

    def _signal(self, x):
        self.signals.append((self.t, x))
        (self.on.add if x > 0 else self.on.discard)(abs(x))
        if self.arc_signal and abs(x) == self.arc_signal:
            self.arc = x > 0
            self._sample("W")

    def _call(self, name):
        if name not in self.f.programs:
            raise ASError(f"program {name} is not in the file", *self.where)
        m = re.search(r"\.chk(\d+)$", name)
        if m:
            self.setup = int(m.group(1))
        self.locals.append({})
        if len(self.locals) > 20:
            raise ASError("CALL nested too deep", *self.where)
        saved = self.where
        try:
            self._block(self.f.programs[name], self.f.programs[name].body)
        except Return:
            pass
        self.locals.pop()
        self.where = saved

    def _block(self, p, body):
        for st in body:
            self.steps += 1
            if self.steps > self.max_steps:
                raise ASError("program runs too long", p.name, st.line)
            self.where = (p.name, st.line)
            try:
                self._exec(p, st)
            except ASError as e:
                if not e.prog:
                    e.prog, e.line = p.name, st.line
                raise

    def _real(self, s):
        e = Expr(s, self)
        v = e.real()
        e.done()
        return v

    def _pose(self, s):
        e = Expr(s, self)
        v = e.pose()
        e.done()
        return v

    def _target(self, s):
        """('T', pose) or ('J', joints)."""
        s = s.strip()
        if s.startswith("#"):
            m = re.match(r"^#PPOINT\s*\((.*)\)$", s, re.I)
            if m:
                vals = [self._real(x) if x.strip() else 0.0 for x in _split(m.group(1))]
                return "J", vals + [0.0] * (6 + self.n_ext - len(vals))
            n = s[1:].lower()
            if n not in self.joints:
                raise ASError(f"pose #{n} is not defined")
            return "J", self.joints[n]
        return "T", self._pose(s)

    def _exec(self, p, st: Stmt):
        op, a = st.op, st.args
        if op == "CALL":
            self._call(a.split("(")[0].strip().lower())
        elif op == "RETURN":
            raise Return()
        elif op in ("HALT", "STOP"):
            raise Stop("halted at %s line %d" % self.where)
        elif op == "PAUSE":
            self.output.append("(PAUSE, continued)")
            held = self.masked & self.on
            self.drop_masked()
            self.pauses[self.where] = n = self.pauses.get(self.where, 0) + 1
            if n > 20:
                raise Stop("still waiting at PAUSE in %s line %d" % self.where)
            if self.on_pause:
                self.on_pause(self)
            for x in sorted(held):                 # CONTINUE gives them back
                self._signal(x)
        elif op == "BREAK":
            pass
        elif op == "LET":
            m = re.match(r"^([.\w@$]+(?:\[[^\]]*\])?)\s*=\s*(.+)$", a)
            e = Expr(m.group(1), self)
            n = e.indexed(e.take())
            self.set_real(n, self._real(m.group(2)))
        elif op == "IF":
            cond = re.sub(r"\s*THEN$", "", a, flags=re.I)
            self._block(p, st.body if self._real(cond) else st.orelse)
        elif op == "FOR":
            m = re.match(r"^([.\w]+)\s*=\s*(.+?)\s+TO\s+(.+?)(?:\s+STEP\s+(.+))?$", a, re.I)
            if not m:
                raise ASError(f"cannot read FOR {a}")
            v, end = self._real(m.group(2)), self._real(m.group(3))
            step = self._real(m.group(4)) if m.group(4) else 1.0
            while (v <= end) if step > 0 else (v >= end):
                self.set_real(m.group(1).lower(), v)
                self._block(p, st.body)
                v += step
        elif op == "WHILE":
            cond = re.sub(r"\s+DO$", "", a, flags=re.I)
            while self._real(cond):
                self._block(p, st.body)
                self.where = (p.name, st.line)
        elif op == "POINT":
            lhs, rhs = a.split("=", 1)
            lhs = lhs.strip()
            if lhs.startswith("#"):
                self.joints[lhs[1:].lower()] = self._target(rhs)[1]
            else:
                e = Expr(lhs, self)
                self.set_trans(e.indexed(e.take()), self._pose(rhs))
        elif op.startswith("POINT/"):
            part = op.split("/")[1]
            lhs, rhs = a.split("=", 1)
            e = Expr(lhs.strip(), self)
            n = e.indexed(e.take())
            src = self._pose(rhs)
            T, ext = self.get_trans(n) if (n in self.trans or n in self.locals[-1]) else (np.eye(4), [0.0] * self.n_ext)
            if part == "EXT":
                ext = list(src[1])
            elif part.isdigit() and 7 <= int(part) <= 6 + self.n_ext:
                ext[int(part) - 7] = src[1][int(part) - 7]
            elif part in ("X", "Y", "Z"):
                T["XYZ".index(part), 3] = src[0]["XYZ".index(part), 3]
            elif part == "OAT":
                T[:3, :3] = src[0][:3, :3]
            else:
                raise ASError(f"POINT/{part} is not supported here")
            self.set_trans(n, (T, ext))
        elif op == "HERE":
            n = a.strip()
            if n.startswith("#"):
                self.joints[n[1:].lower()] = list(self.q) + list(self.ext)
            elif "+" in n:
                raise ASError("HERE of a compound pose is not supported here")
            else:
                self.set_trans(n.lower(), self.here())
        elif op == "DECOMPOSE":
            m = re.match(r"^([.\w]+)\[(\d+)\]\s*=\s*(.+)$", a)
            if not m:
                raise ASError(f"cannot read DECOMPOSE {a}")
            kind, v = self._target(m.group(3))
            vals = v if kind == "J" else None
            if vals is None:
                from .geom import xyzoat_from_T
                vals = xyzoat_from_T(v[0]) + list(v[1])
            for k, x in enumerate(vals):
                self.set_real(f"{m.group(1).lower()}[{int(m.group(2)) + k}]", x)
        elif op == "TOOL":
            self.tool = np.eye(4) if a.strip().upper() == "NULL" else self._pose(a)[0]
        elif op == "SPEED":
            m = re.match(r"^(\S+?)\s*(MM/S|MM/MIN|S)?(\s+ALWAYS)?$", a, re.I)
            v = self._real(m.group(1))
            unit_ = (m.group(2) or "").upper()
            val = ("mms", v) if unit_ == "MM/S" else ("mms", v / 60) if unit_ == "MM/MIN" else ("pct", v)
            if m.group(3):
                self.pct, self.mms = (val[1], None) if val[0] == "pct" else (self.pct, val[1])
                self.one.pop("speed", None)
            else:
                self.one["speed"] = val
        elif op == "ACCURACY":
            self.acc = float(a.split()[0])
        elif op in ("W1SET", "W2SET"):
            n, rest = a.split("=", 1)
            (self.w1 if op == "W1SET" else self.w2)[int(n)] = [self._real(x) for x in rest.split(",")]
        elif op == "SIGNAL":
            for x in (int(x) for x in a.split(",")):
                self._signal(x)
        elif op == "RUNMASK":
            first, _, count = a.partition(",")
            nums = {abs(int(first)) + k for k in range(int(count or 1))}
            self.masked = self.masked | nums if int(first) > 0 else self.masked - nums
        elif op == "TWAIT":
            self.t += self._real(a)
            self._sample("W")
        elif op in ("UWRIST", "DWRIST"):
            self.force_wrist = 1 if op == "UWRIST" else -1
        elif op in ("TYPE", "PRINT"):
            self.output.append(self._text(a))
        elif op in ("ARC", "CP", "ARCGAS_ON", "ARCGAS_OFF", "INSUL_CHK", "ACCEL", "DECEL", "STABLE", "DELAY",
                    "ABOVE", "BELOW", "SWAIT"):
            pass
        elif op in MOTION:
            self._move(op, a)
        else:
            raise ASError(f"{op} is not supported here")

    def _text(self, a):
        out = []
        for x in _split(a):
            x = x.strip()
            out.append(x[1:-1] if x.startswith('"') else f"{self._real(x):.3f}" if x else "")
        return "".join(out)

    # -- motion --
    def _sample(self, kind, speed=0.0):
        self.samples.append(Sample(self.t, self.q.copy(), self.arm.fk(self.q) @ self.tool, kind, self.arc,
                                   self.where[0], self.where[1], speed, self.setup))

    def _ik(self, T):
        Q, reach = self.arm.ik_batch(T @ T_inv(self.tool), wrist=self.wrist)
        if not reach[0]:
            raise ASError("the robot cannot reach this pose")
        Q = self.arm.unwrap(Q, self.q)
        if Q is None or not self.arm.within(Q)[0]:
            raise ASError("a joint would pass its limit")
        return Q[0]

    def _move_ext(self, ext):
        if any(abs(a - b) > 1e-6 for a, b in zip(ext, self.ext)):
            self.ext_log.append((self.where, list(self.ext), list(ext)))
            self.ext = list(ext)

    def _joint_to(self, q1, ext):
        v = self.one.pop("speed", None)
        pct = v[1] if v and v[0] == "pct" else self.pct
        d = np.abs(q1 - self.q)
        dur = float((d / (np.array(self.arm.vmax) * max(pct, 0.01) / 100)).max())
        n = max(1, int(np.ceil(d.max() / 2.0)))
        q0, t0 = self.q.copy(), self.t
        self._move_ext(ext)
        for k in range(1, n + 1):
            self.q = q0 + (q1 - q0) * k / n
            self.t = t0 + dur * k / n
            self._sample("J")
        self.wrist = -1 if self.q[4] < 0 else 1

    def _speed_l(self):
        v = self.one.pop("speed", None)
        if v:
            return v[1] if v[0] == "mms" else 2000.0 * v[1] / 100
        return self.mms if self.mms is not None else 2000.0 * self.pct / 100

    def _line_to(self, T1, ext, speed):
        T0 = self.arm.fk(self.q) @ self.tool
        d = float(np.linalg.norm(T1[:3, 3] - T0[:3, 3]))
        a = rot_angle(T0[:3, :3], T1[:3, :3])
        n = max(1, int(np.ceil(max(d / 5.0, a / 2.0))))
        dur = max(d / max(speed, 0.1), a / 90.0)
        t0 = self.t
        self._move_ext(ext)
        for k in range(1, n + 1):
            self._to(interp_T(T0, T1, k / n))
            self.t = t0 + dur * k / n
            self._sample("L", speed)

    def _to(self, T):
        q = self._ik(T)
        if np.abs(q - self.q).max() > 60:
            raise ASError("the wrist would flip on a straight move")
        self.q = q

    def _arc(self, P0, Pm, P1, Ta, Tb, from_mid, speed):
        """Half an arc: start to midpoint, or midpoint to end, on the circle through P0 Pm P1."""
        c, n, sweep = circle_through(P0, Pm, P1)
        u = unit(P0 - c)
        v = np.cross(n, u)
        r = float(np.linalg.norm(P0 - c))
        am = float(np.degrees(np.arctan2((Pm - c) @ v, (Pm - c) @ u)) % 360.0)
        a0, a1 = (am, sweep) if from_mid else (0.0, am)
        L = np.radians(abs(a1 - a0)) * r
        m = max(1, int(np.ceil(max(L / 6.0, rot_angle(Ta[:3, :3], Tb[:3, :3]) / 4.0))))
        t0 = self.t
        for k in range(1, m + 1):
            T = interp_T(Ta, Tb, k / m)
            T[:3, 3] = arc_point(P0, c, n, a0 + (a1 - a0) * k / m)
            self._to(T)
            self.t = t0 + L / max(speed, 0.1) * k / m
            self._sample("C", speed)

    def _move(self, op, a):
        parts = [x.strip() for x in _split(a)]
        if op == "HOME":
            raise ASError("HOME is not used: it depends on the controller's own home pose")
        if op in ("LDEPART", "JDEPART"):
            T, _ = self.here()
            T[:3, 3] -= self._real(parts[0]) * T[:3, 2]
            return self._line_to(T, self.ext, self._speed_l()) if op == "LDEPART" else self._joint_to(self._ik(T), self.ext)
        kind, tgt = self._target(parts[0])
        if kind == "J":
            q1, ext = np.array(tgt[:6], float), list(tgt[6:6 + self.n_ext])
            if not self.arm.within(q1)[0]:
                raise ASError("joint pose outside the limits")
            if op != "JMOVE":
                raise ASError(f"{op} to a joint pose is not supported here")
            self.force_wrist = None
            return self._joint_to(q1, ext)
        T, ext = tgt
        if op in ("JAPPRO", "LAPPRO"):
            T = T.copy()
            T[:3, 3] -= self._real(parts[1]) * T[:3, 2]
        if op in ("JMOVE", "JAPPRO", "JWS"):
            if self.force_wrist:
                self.wrist, self.force_wrist = self.force_wrist, None
            self._joint_to(self._ik(T), ext)
            self._weld_flags(op, parts)
            return
        self.force_wrist = None
        if self.c1 is not None and op not in ("C1MOVE", "C2MOVE", "C1WC", "C2WC", "C2WE"):
            raise ASError(f"{op} cannot follow a circular midpoint")
        speed = self._weld_speed(op, parts)
        if op in ("C1MOVE", "C1WC", "C2MOVE", "C2WC", "C2WE"):
            if self.c1 is not None:
                P0, Tm, sp = self.before_c1, self.c1, self.c1_speed
                T0 = self.arm.fk(self.q) @ self.tool
                self._arc(P0, Tm[:3, 3], T[:3, 3], T0, Tm, False, sp)
                if op.startswith("C2"):
                    self._arc(P0, Tm[:3, 3], T[:3, 3], Tm, T, True, speed)
                    self.c1 = None
                else:
                    self.before_c1, self.c1, self.c1_speed = Tm[:3, 3].copy(), T, speed
            elif op.startswith("C1"):
                self.before_c1 = (self.arm.fk(self.q) @ self.tool)[:3, 3].copy()
                self.c1, self.c1_speed = T, speed
            else:
                raise ASError(f"{op} without a midpoint")
        else:
            self._line_to(T, ext, speed)
        self._weld_flags(op, parts)

    def _weld_speed(self, op, parts):
        if op in WELD_GO | WELD_END:
            if not self.arc:
                raise ASError(f"{op} without LWS")
            n = int(self._real(parts[1]))
            if n not in self.w1:
                raise ASError(f"weld condition {n} is not set")
            return self.w1[n][0] * 10 / 60
        return self._speed_l()

    def _weld_flags(self, op, parts):
        if op in WELD_START:
            self.arc = True
            self._sample("W")       # arc on, standing at the weld start
        elif op in WELD_END:
            if len(parts) > 2 and parts[2]:
                n = int(self._real(parts[2]))
                if n not in self.w2:
                    raise ASError(f"crater condition {n} is not set")
                self.t += self.w2[n][0]
            self.arc = False
