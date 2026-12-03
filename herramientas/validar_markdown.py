#!/usr/bin/env python3
"""Valida aspectos estructurales básicos de Markdown y LaTeX del repositorio.

El análisis es estático y deliberadamente conservador. No reproduce todas las
restricciones ni el renderizado matemático de GitHub u Obsidian.
"""

from __future__ import annotations

import argparse
import re
import sys
from dataclasses import dataclass
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
EXCLUDED_DIRS = {".git", ".obsidian", ".cache", "__pycache__", "node_modules"}
BACKUP_SUFFIXES = ("~", ".bak", ".backup", ".orig", ".old", ".tmp")
LINK_RE = re.compile(r"!?\[[^\]]*\]\(([^)]+)\)")
MATH_RE = re.compile(r"\$\$(.*?)\$\$|(?<!\\)\$(?!\$)(.*?)(?<!\\)\$|\\\((.*?)\\\)|\\\[(.*?)\\\]", re.DOTALL)
UNSUPPORTED_MATH_MACRO_RE = re.compile(r"\\(tag\*?|operatorname|label|eqref|ref)(?=\s*\{|\b)")
LEFT_RIGHT_RE = re.compile(r"\\(left|right)\s*(\\[A-Za-z]+|[(){}\[\].|])")


@dataclass
class Issue:
    severity: str
    code: str
    path: Path
    line: int
    message: str
    suggestion: str

    def __str__(self) -> str:
        return (f"{self.path.relative_to(ROOT)}:{self.line}: {self.severity} "
                f"[{self.code}] {self.message}. Sugerencia: {self.suggestion}")


def discover_markdown(root: Path = ROOT) -> list[Path]:
    """Find active Markdown files, including untracked files and excluding backups."""
    found = []
    for path in root.rglob("*"):
        if not path.is_file() or path.suffix.lower() != ".md":
            continue
        rel = path.relative_to(root)
        if any(part in EXCLUDED_DIRS for part in rel.parts):
            continue
        if any(path.name.endswith(suffix) for suffix in BACKUP_SUFFIXES):
            continue
        found.append(path)
    return sorted(found)


def _line_at(text: str, index: int) -> int:
    return text.count("\n", 0, index) + 1


def validate_file(path: Path, root: Path = ROOT) -> list[Issue]:
    text = path.read_text(encoding="utf-8")
    issues: list[Issue] = []

    # Mask fenced code so literal examples are not interpreted as Markdown/LaTeX.
    lines = text.splitlines()
    masked = lines[:]
    fence = None
    fence_start = 0
    for i, line in enumerate(lines):
        match = re.match(r"^\s*(`{3,}|~{3,})", line)
        if match:
            token = match.group(1)
            if fence is None:
                fence, fence_start = token[0], i + 1
                masked[i] = ""
            elif token[0] == fence:
                fence = None
                masked[i] = ""
            else:
                masked[i] = ""
        elif fence is not None:
            masked[i] = ""
    if fence is not None:
        issues.append(Issue("ERROR", "fence-unclosed", path, fence_start,
                            "Bloque de código sin cerrar", "añadir el delimitador de cierre correspondiente"))

    active = "\n".join(masked)
    # Inline code is literal too; preserve offsets/lines while masking its contents.
    active = re.sub(r"(`+)(.+?)\1", lambda m: " " * len(m.group(0)), active)

    # Mermaid's parser is not bundled; catch missing/unknown diagram declarations
    # and unmatched subgraph blocks, which are useful syntax errors to flag early.
    for start in re.finditer(r"(?im)^\s*```mermaid\s*$", text):
        start_line = _line_at(text, start.start())
        body_start = start.end()
        close = re.search(r"(?m)^\s*```\s*$", text[body_start:])
        if not close:
            continue  # The generic code-fence check reports this.
        body = text[body_start:body_start + close.start()]
        meaningful = [line.strip() for line in body.splitlines() if line.strip() and not line.strip().startswith("%%")]
        declarations = ("flowchart ", "graph ", "sequencediagram", "classdiagram", "statediagram",
                        "erdiagram", "gantt", "pie", "mindmap", "timeline", "xychart", "journey")
        if not meaningful or not meaningful[0].lower().startswith(declarations):
            issues.append(Issue("ERROR", "mermaid-syntax", path, start_line + 1,
                                "Diagrama sin una declaración Mermaid reconocida",
                                "iniciar con una declaración como flowchart TD o sequenceDiagram"))
        depth = 0
        for offset, diagram_line in enumerate(body.splitlines(), start_line + 1):
            if re.match(r"^\s*subgraph(?:\s|$)", diagram_line, re.I):
                depth += 1
            if re.match(r"^\s*end\s*$", diagram_line, re.I):
                depth -= 1
                if depth < 0:
                    issues.append(Issue("ERROR", "mermaid-syntax", path, offset,
                                        "end sin subgraph abierto", "emparejar cada end con un subgraph"))
                    depth = 0
        if depth:
            issues.append(Issue("ERROR", "mermaid-syntax", path, start_line,
                                "subgraph sin end", "cerrar el bloque subgraph con end"))
    # Check paired inline/display delimiters and reject legacy escaped forms.
    for opener, closer in ((r"\(", r"\)"), (r"\[", r"\]")):
        if opener in active or closer in active:
            issues.append(Issue("WARNING", "math-delimiter-style", path,
                                _line_at(active, active.find(opener if opener in active else closer)),
                                f"Delimitador matemático {opener}/{closer}",
                                "usar $...$ para inline y $$...$$ en bloque"))
        if active.count(opener) != active.count(closer):
            issues.append(Issue("ERROR", "math-delimiter", path, 1,
                                f"Cantidad desigual de {opener} y {closer}",
                                "emparejar los delimitadores matemáticos"))

    # Count dollar delimiters per line: display blocks can span lines; inline cannot.
    display_open = False
    display_start = 0
    for i, line in enumerate(masked, 1):
        # Remove escaped dollars and inline code spans before counting.
        cleaned = re.sub(r"(?<!\\)`+.*?`+", "", line)
        cleaned = re.sub(r"\\\$", "", cleaned)
        pairs = len(re.findall(r"(?<!\\)\$\$", cleaned))
        if pairs % 2:
            display_open = not display_open
            if display_open:
                display_start = i
        without_display = re.sub(r"(?<!\\)\$\$.*?(?<!\\)\$\$", "", cleaned)
        if not display_open:
            # Ignore display tokens already consumed on this same line.
            without_display = re.sub(r"(?<!\\)\$\$", "", without_display)
        if len(re.findall(r"(?<!\\)\$", without_display)) % 2:
            issues.append(Issue("ERROR", "math-delimiter", path, i,
                                "Delimitador $ sin pareja", "cerrar la expresión inline con $"))
    if display_open:
        issues.append(Issue("ERROR", "math-delimiter", path, display_start,
                            "Bloque $$ sin cerrar", "añadir $$ de cierre"))

    # Environment pairing and brace balance across math text; braces in prose are ignored.
    env_stack: list[tuple[str, int]] = []
    for m in re.finditer(r"\\(begin|end)\{([^{}]+)\}", active):
        action, env = m.group(1), m.group(2)
        if action == "begin":
            env_stack.append((env, _line_at(active, m.start())))
        elif not env_stack or env_stack[-1][0] != env:
            issues.append(Issue("ERROR", "math-environment", path, _line_at(active, m.start()),
                                f"Entorno {env} sin apertura correspondiente", "emparejar begin/end del mismo entorno"))
        else:
            env_stack.pop()
    for env, line in env_stack:
        issues.append(Issue("ERROR", "math-environment", path, line,
                            f"Entorno {env} sin cerrar", "añadir \\end{" + env + "}"))

    # Extract complete math spans first; equations commonly span multiple lines.
    for span_match in MATH_RE.finditer(active):
        group = next(index for index, value in enumerate(span_match.groups(), 1) if value is not None)
        formula = span_match.group(group)
        formula_start = span_match.start(group)
        for macro_match in UNSUPPORTED_MATH_MACRO_RE.finditer(formula):
            macro = "\\" + macro_match.group(1)
            if macro.startswith("\\tag"):
                suggestion = r"usar \qquad\text{(n)} para conservar la numeración"
            elif macro == r"\operatorname":
                suggestion = r"usar \mathrm{nombre} para nombres de función"
            else:
                suggestion = "usar una referencia textual o un enlace Markdown a la ecuación"
            issues.append(Issue("ERROR", "latex-macro", path,
                                _line_at(active, formula_start + macro_match.start()),
                                f"Macro matemática que puede deformarse en GitHub: {macro}", suggestion))

        # Markdown can consume backslashes before punctuation such as { and }.
        # Within math, recommend named delimiter commands that survive Markdown.
        for visible_brace in re.finditer(r"(?<!\\)\\[{}]", formula):
            issues.append(Issue("ERROR", "markdown-latex-escape", path,
                                _line_at(active, formula_start + visible_brace.start()),
                                "Llave visible escapada con \\{ o \\}; Markdown puede consumir la barra",
                                r"usar \lbrace/\rbrace, o \left\lbrace/\right\rbrace para tamaño adaptable"))

        # Validate explicit adaptive delimiters as typed pairs (for example,
        # \left\lbrace ... \right\rbrace), not merely equal command counts.
        expected_right = {
            "(": ")", "[": "]", "{": "}", ".": ".", "|": "|",
            r"\lbrace": r"\rbrace", r"\lvert": r"\rvert", r"\lVert": r"\rVert",
            r"\{": r"\}", r"\Vert": r"\Vert",
        }
        delimiter_stack: list[tuple[str, int]] = []
        for delimiter in LEFT_RIGHT_RE.finditer(formula):
            action, token = delimiter.groups()
            if action == "left":
                delimiter_stack.append((expected_right.get(token, token), delimiter.start()))
            elif not delimiter_stack:
                issues.append(Issue("ERROR", "latex-left-right", path,
                                    _line_at(active, formula_start + delimiter.start()),
                                    r"\right sin un \left correspondiente",
                                    "emparejar delimitadores del mismo tipo"))
            else:
                expected, _ = delimiter_stack.pop()
                if token != expected:
                    issues.append(Issue("ERROR", "latex-left-right", path,
                                        _line_at(active, formula_start + delimiter.start()),
                                        rf"Delimitador \right{token} no corresponde a \left{expected}",
                                        "usar el mismo tipo de apertura y cierre"))
        for _, opening in delimiter_stack:
            issues.append(Issue("ERROR", "latex-left-right", path,
                                _line_at(active, formula_start + opening),
                                r"\left sin un \right correspondiente",
                                "emparejar delimitadores del mismo tipo"))

        # Check named visible braces not already paired by left/right.
        brace_stack: list[int] = []
        for brace in re.finditer(r"\\(lbrace|rbrace)\b", formula):
            before = formula[max(0, brace.start() - 8):brace.start()]
            if before.endswith(r"\left") or before.endswith(r"\right"):
                continue
            if brace.group(1) == "lbrace":
                brace_stack.append(brace.start())
            elif not brace_stack:
                issues.append(Issue("ERROR", "latex-brace-delimiter", path,
                                    _line_at(active, formula_start + brace.start()),
                                    r"\rbrace sin \lbrace correspondiente",
                                    "emparejar los delimitadores visibles de conjunto"))
            else:
                brace_stack.pop()
        for opening in brace_stack:
            issues.append(Issue("ERROR", "latex-brace-delimiter", path,
                                _line_at(active, formula_start + opening),
                                r"\lbrace sin \rbrace correspondiente",
                                "emparejar los delimitadores visibles de conjunto"))

        balance = 0
        for char_index, char in enumerate(formula):
            if char in "{}" and (char_index == 0 or formula[char_index - 1] != "\\"):
                balance += 1 if char == "{" else -1
                if balance < 0:
                    issues.append(Issue("ERROR", "latex-brace", path, _line_at(active, formula_start),
                                        "Llave de cierre sin apertura en expresión matemática",
                                        "revisar el balance de llaves"))
                    balance = 0
        if balance:
            issues.append(Issue("ERROR", "latex-brace", path, _line_at(active, formula_start),
                                "Llaves desbalanceadas en expresión matemática",
                                "revisar las llaves de comandos y subíndices"))

    # Markdown links/images; ignore external URLs and anchors.
    expected_table_pipes = None
    for i, line in enumerate(masked, 1):
        for match in LINK_RE.finditer(line):
            target = match.group(1).strip().split()[0].strip("<>")
            if re.match(r"^[a-zA-Z][a-zA-Z0-9+.-]*:", target) or target.startswith("#"):
                continue
            local = (path.parent / target.split("#", 1)[0]).resolve()
            if target.split("#", 1)[0] and not local.exists():
                issues.append(Issue("ERROR", "link-broken", path, i,
                                    f"Referencia local inexistente: {target}",
                                    "corregir la ruta relativa o documentar el recurso faltante"))
        if re.search(r"(?<!\\)\[\[[^\]]+\]\]", line):
            issues.append(Issue("WARNING", "obsidian-link", path, i,
                                "Enlace wiki exclusivo de Obsidian", "usar un enlace Markdown relativo [texto](ruta)"))

        # Compare pipe counts only inside table blocks. This catches a raw | in math
        # that would add an unintended Markdown column without flagging normal prose.
        pipes = len(re.findall(r"(?<!\\)\|", line))
        if re.match(r"^\s*\|", line) and pipes:
            if "$$" in line:
                issues.append(Issue("WARNING", "table-math", path, i,
                                    "Bloque matemático $$ dentro de una fila de tabla",
                                    "usar una expresión inline completa o mover la ecuación fuera de la tabla"))
            for formula_match in MATH_RE.finditer(line):
                formula_group = next(index for index, value in enumerate(formula_match.groups(), 1)
                                     if value is not None)
                if "|" in formula_match.group(formula_group):
                    issues.append(Issue("WARNING", "table-math", path, i,
                                        "Barra vertical literal dentro de matemáticas puede dividir columnas",
                                        r"usar \lvert/\rvert o \mid"))
                    break
            if re.search(r"^\s*\|\s*:?-{3,}", line):
                expected_table_pipes = pipes
            elif expected_table_pipes is not None and pipes != expected_table_pipes:
                issues.append(Issue("WARNING", "table-structure", path, i,
                                    f"Fila con {pipes} separadores; la tabla espera {expected_table_pipes}",
                                    "escapar las barras literales o usar \\lvert/\\rvert en fórmulas"))
        elif line.strip() and not line.lstrip().startswith("|"):
            expected_table_pipes = None

    return issues


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="*", help="archivos Markdown o directorios; por defecto todo el repositorio")
    args = parser.parse_args(argv)
    if args.paths:
        files = []
        for item in args.paths:
            candidate = (ROOT / item).resolve()
            files.extend([candidate] if candidate.is_file() else discover_markdown(candidate))
        files = sorted(set(files))
    else:
        files = discover_markdown()
    issues = [issue for path in files for issue in validate_file(path)]
    for issue in issues:
        print(issue)
    errors = sum(issue.severity == "ERROR" for issue in issues)
    warnings = len(issues) - errors
    print(f"Archivos revisados: {len(files)}; errores: {errors}; advertencias: {warnings}")
    return 1 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
