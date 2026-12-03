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

    def test_flags_unclosed_math_and_code_fence(self):
        codes = {issue.code for issue in self.check("$x + 1\n\n```py\nprint(1)\n")}
        self.assertIn("math-delimiter", codes)
        self.assertIn("fence-unclosed", codes)

    def test_multiline_balanced_formula_is_valid(self):
        issues = self.check("$$\n\\frac{a}{b} + \\left\\{x\\right.\n$$\n")
        self.assertFalse([issue for issue in issues if issue.code == "latex-brace"])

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
