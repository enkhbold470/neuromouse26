#!/usr/bin/env python3
"""Write docs/llms-full.txt: the build guide and FAQ as one markdown file.

docs/llms.txt is the short index (written by hand, see llmstxt.org). This
script converts the build guide article (docs/esp32-micromouse/index.html) and
the home page FAQ (docs/index.html) to markdown, so the full text stays in
step with the pages. Run it after editing either page or llms.txt.

Usage: python3 tools/site/make_llms_full.py
"""
import re
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import urljoin

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / "docs"
SITE = "https://enkhbold470.github.io/neuromouse26/"
VOID = {"br", "img", "source", "meta", "link", "input", "hr"}


class ToMarkdown(HTMLParser):
    """Converts the tags the site's pages use into markdown blocks.

    Only the element matched by `start` is converted. Elements with a class
    in `skip_classes`, plus <nav>, <script> and <svg>, are left out.
    """

    def __init__(self, base_url, start, skip_classes=()):
        super().__init__(convert_charrefs=True)
        self.base, self.start, self.skip_classes = base_url, start, set(skip_classes)
        self.depth = 0          # nesting depth inside the converted element; 0 = outside
        self.skip_at = None     # depth of the element being skipped
        self.blocks = []        # finished markdown blocks
        self.buf = []           # text of the block being built
        self.lists = []         # [kind, counter] for each open <ul>/<ol>
        self.href = None
        self.row = None         # cells of the table row being built
        self.in_pre = False

    def flush(self, prefix=""):
        text = "".join(self.buf)
        self.buf = []
        text = re.sub(r"\s+", " ", text).strip()
        if text:
            self.blocks.append(prefix + text)

    def handle_starttag(self, tag, attrs):
        a = dict(attrs)
        if not self.depth:
            if self.start(tag, a):
                self.depth = 1
            return
        if tag not in VOID:
            self.depth += 1
        if self.skip_at is not None:
            return
        classes = set((a.get("class") or "").split())
        if tag in ("nav", "script", "svg") or classes & self.skip_classes:
            self.skip_at = self.depth
            return

        if tag in ("ul", "ol"):
            self.lists.append([tag, 0])
        elif tag == "pre":
            self.flush()
            self.in_pre = True
        elif tag == "a":
            self.href = urljoin(self.base, a.get("href", ""))
            self.buf.append("[")
        elif tag in ("strong", "b"):
            self.buf.append("**")
        elif tag == "em":
            self.buf.append("*")
        elif tag == "code" and not self.in_pre:
            self.buf.append("`")
        elif tag == "tr":
            self.row = []
        elif tag == "img" and a.get("alt"):
            self.flush()
            self.blocks.append(f"![{a['alt']}]({urljoin(self.base, a.get('src', ''))})")

    def handle_endtag(self, tag):
        # A self-closing void tag (<img ... />) also arrives here; its start
        # never raised the depth, so it must not lower it either.
        if not self.depth or tag in VOID:
            return
        if self.skip_at is not None:
            if self.depth == self.skip_at:
                self.skip_at = None
            self.depth -= 1
            return

        if tag == "a":
            self.buf.append(f"]({self.href})")
        elif tag in ("strong", "b"):
            self.buf.append("**")
        elif tag == "em":
            self.buf.append("*")
        elif tag == "code" and not self.in_pre:
            self.buf.append("`")
        elif tag in ("td", "th"):
            self.row.append(re.sub(r"\s+", " ", "".join(self.buf)).strip())
            self.buf = []
        elif tag == "tr":
            self.blocks.append("| " + " | ".join(self.row) + " |")
            self.row = None
        elif tag == "thead":
            columns = self.blocks[-1].count("|") - 1
            self.blocks.append("|" + "---|" * columns)
        elif tag == "pre":
            self.blocks.append("```\n" + "".join(self.buf).strip("\n") + "\n```")
            self.buf = []
            self.in_pre = False
        elif tag in ("ul", "ol"):
            self.lists.pop()
        elif tag == "li":
            kind = self.lists[-1]
            kind[1] += 1
            self.flush("- " if kind[0] == "ul" else f"{kind[1]}. ")
        elif tag == "h1":
            self.flush("# ")
        elif tag == "h2":
            self.flush("## ")
        elif tag in ("h3", "summary"):
            self.flush("### ")
        elif tag in ("p", "figcaption"):
            self.flush()
        self.depth -= 1

    def handle_data(self, data):
        if self.depth and self.skip_at is None:
            self.buf.append(data)


def convert(path, base, start, skip_classes=()):
    parser = ToMarkdown(base, start, skip_classes)
    parser.feed(path.read_text(encoding="utf-8"))
    text = "\n\n".join(parser.blocks)
    # Keep table rows and list items together instead of one blank line apart.
    text = re.sub(r"(?m)^(\|.*\|)\n\n(?=\|)", r"\1\n", text)
    text = re.sub(r"(?m)^((?:- |\d+\. ).*)\n\n(?=- |\d+\. )", r"\1\n", text)
    return text


def main():
    guide = convert(DOCS / "esp32-micromouse" / "index.html", SITE + "esp32-micromouse/",
                    lambda tag, a: tag == "article",
                    skip_classes={"breadcrumbs", "eyebrow", "star-band"})
    faq = convert(DOCS / "index.html", SITE, lambda tag, a: tag == "div" and a.get("class") == "faq")
    summary = (DOCS / "llms.txt").read_text(encoding="utf-8").split("\n## ", 1)[0].strip()

    out = "\n\n".join([
        summary,
        f"Website: {SITE} · Code: https://github.com/enkhbold470/neuromouse26 · License: MIT",
        "---",
        guide,
        "---",
        "## Frequently asked questions",
        faq,
    ]) + "\n"
    (DOCS / "llms-full.txt").write_text(out, encoding="utf-8")
    print(f"wrote docs/llms-full.txt ({len(out.split())} words)")


if __name__ == "__main__":
    main()
