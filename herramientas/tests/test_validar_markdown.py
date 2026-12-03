import tempfile
import unittest
from pathlib import Path

from herramientas.validar_markdown import discover_markdown, validate_file


class MarkdownValidatorTests(unittest.TestCase):
    def check(self, content):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "ejemplo.md"
            path.write_text(content, encoding="utf-8")
            return validate_file(path, Path(directory))

    def test_flags_incompatible_macro_but_ignores_code(self):
        issues = self.check("$\\operatorname{sin}(x)$\n\n```tex\n\\operatorname{literal}\n```\n")
        self.assertEqual([issue.code for issue in issues], ["latex-macro"])

    def test_flags_tag_variants_and_equation_references_inside_math(self):
        content = "$$x=1\\tag{2}$$\n$y=2\\tag*{3}$\n$z=\\eqref{eq:z}+\\ref{eq:x}+\\label{eq:z}$\n"
        issues = self.check(content)
        macros = [issue.message.rsplit(": ", 1)[-1] for issue in issues if issue.code == "latex-macro"]
        self.assertEqual(macros, [r"\tag", r"\tag*", r"\eqref", r"\ref", r"\label"])

    def test_does_not_flag_textual_references_or_literal_examples(self):
        content = ("La ecuación \\ref{eq:x} se cita en texto.\n"
                   "`\\tag{4}`\n```tex\n\\label{eq:x} \\eqref{eq:x}\n```\n")
        self.assertFalse([issue for issue in self.check(content) if issue.code == "latex-macro"])

    def test_flags_unclosed_math_and_code_fence(self):
        codes = {issue.code for issue in self.check("$x + 1\n\n```py\nprint(1)\n")}
        self.assertIn("math-delimiter", codes)
        self.assertIn("fence-unclosed", codes)

    def test_multiline_balanced_formula_is_valid(self):
        issues = self.check("$$\n\\frac{a}{b} + \\left\\lbrace x \\right\\rbrace\n$$\n")
        self.assertFalse(issues)

    def test_flags_markdown_sensitive_visible_brace_escapes(self):
        content = "$\\boxed{A\\{x\\}}$\n```tex\nA\\{x\\}\n```\n"
        issues = self.check(content)
        self.assertEqual([issue.code for issue in issues], ["markdown-latex-escape", "markdown-latex-escape"])

    def test_flags_unmatched_named_braces_and_left_right(self):
        codes = {issue.code for issue in self.check("$\\lbrace x$\n$\\left( x \\right]$\n")}
        self.assertIn("latex-brace-delimiter", codes)
        self.assertIn("latex-left-right", codes)

    def test_boxed_set_with_adaptive_braces_is_valid(self):
        issues = self.check("$$\\boxed{\\mathrm{mediana}\\left\\lbrace x_1,x_2\\right\\rbrace}$$\n")
        self.assertFalse(issues)

    def test_flags_raw_pipe_inside_table_math(self):
        content = "| Condición | Nota |\n|---|---|\n| $|x|<1$ | intervalo |\n"
        self.assertIn("table-math", {issue.code for issue in self.check(content)})

    def test_finds_missing_relative_image(self):
        issues = self.check("![imagen](no-existe.png)\n")
        self.assertIn("link-broken", {issue.code for issue in issues})

    def test_discovery_excludes_backup_directories(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "a.md").write_text("ok")
            (root / "a.md.bak").write_text("old")
            (root / ".cache").mkdir()
            (root / ".cache" / "b.md").write_text("old")
            self.assertEqual([p.name for p in discover_markdown(root)], ["a.md"])

    def test_flags_mermaid_without_declaration(self):
        issues = self.check("```mermaid\nA --> B\n```\n")
        self.assertIn("mermaid-syntax", {issue.code for issue in issues})


if __name__ == "__main__":
    unittest.main()
