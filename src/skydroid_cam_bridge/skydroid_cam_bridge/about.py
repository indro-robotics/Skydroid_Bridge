"""The About page renders the workspace README and the package README as one guide at each request."""

import html
import posixpath
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Optional

from .headless import workspace_root

PACKAGE_XML = 'src/skydroid_cam_bridge/package.xml'
# (path under the workspace, intro blocks kept or None for all, sections left out) of each README of the guide.
DOCS = (
    ('README.md', None, ()),
    # The package's tool list and document index name files the browser cannot open; its Logs repeats the workspace's.
    ('src/skydroid_cam_bridge/README.md', 1, ('Logs',)),
)
GUIDE_MARK = '<!-- guide -->'

_HEADING = re.compile(r'^(#{1,6})\s+(.*?)\s*#*\s*$')
_LIST = re.compile(r'^\s*(?:[-*]|\d+\.)\s+(.*)$')
_TABLE_RULE = re.compile(r'^\|?\s*:?-{3,}:?\s*(\|\s*:?-{3,}:?\s*)*\|?\s*$')
_INLINE = re.compile(r'`([^`]+)`|\[([^\]]+)\]\(([^)\s]+)\)')


def slug(text: str) -> str:
    """The anchor a Markdown viewer gives a heading: lower case, punctuation dropped, spaces as hyphens."""
    plain = re.sub(r'`([^`]*)`', r'\1', text).strip().lower()
    return re.sub(r'\s', '-', re.sub(r'[^\w\- ]', '', plain))


def blocks(text: str) -> list:
    """(kind, payload) blocks of a Markdown text: heading, code, table, list, quote and para."""
    lines = text.splitlines()
    out, i = [], 0
    while i < len(lines):
        line = lines[i]
        if not line.strip():
            i += 1
            continue
        if line.startswith('```'):
            j = i + 1
            while j < len(lines) and not lines[j].startswith('```'):
                j += 1
            out.append(('code', '\n'.join(lines[i + 1:j])))
            i = j + 1
            continue
        m = _HEADING.match(line)
        if m:
            out.append(('heading', (len(m.group(1)), m.group(2))))
            i += 1
            continue
        if line.lstrip().startswith('|') and i + 1 < len(lines) and _TABLE_RULE.match(lines[i + 1].strip()):
            j = i + 2
            while j < len(lines) and lines[j].lstrip().startswith('|'):
                j += 1
            out.append(('table', [lines[i]] + lines[i + 2:j]))
            i = j
            continue
        kind = 'list' if _LIST.match(line) else 'quote' if line.startswith('>') else 'para'
        j = i + 1
        while j < len(lines) and lines[j].strip() and not lines[j].startswith('```') \
                and not _HEADING.match(lines[j]) and not lines[j].lstrip().startswith('|') \
                and (kind == 'para') == (not _LIST.match(lines[j]) and not lines[j].startswith('>')):
            j += 1
        out.append((kind, lines[i:j]))
        i = j
    return out


def _cells(row: str) -> list:
    row = row.strip().replace('\\|', '\x00')
    return [c.strip().replace('\x00', '|') for c in row.strip('|').split('|')]


class Guide:
    """The READMEs of DOCS as HTML sections with unique heading ids and a table of contents."""

    def __init__(self, root: Path):
        self.root = Path(root)
        self.ids: set = set()
        self.anchors: dict = {}
        self.parts: list = []
        for rel, intro, skipped in DOCS:
            path = self.root / rel
            try:
                text = path.read_text(encoding='utf-8')
            except OSError:
                self.parts.append((rel, None, []))
                continue
            kept = self._strip(blocks(text), intro, skipped)
            self.parts.append((rel, kept, self._register(rel, kept)))

    @staticmethod
    def _strip(found: list, intro: Optional[int], skipped: tuple) -> list:
        kept, skip, in_intro, count = [], False, True, 0
        for kind, payload in found:
            if kind == 'heading' and payload[0] <= 2:
                skip = payload[0] == 2 and payload[1] in skipped
                in_intro = in_intro and payload[0] == 1
            elif in_intro and kind != 'heading':
                count += 1
                if intro is not None and count > intro:
                    continue
            if not skip:
                kept.append((kind, payload))
        return kept

    def _register(self, rel: str, kept: list) -> list:
        """Unique ids of the doc's headings, in order; the first heading id is also the anchor of the doc."""
        ids = []
        for kind, payload in kept:
            if kind != 'heading':
                continue
            base = slug(payload[1]) or 'section'
            hid, n = base, 1
            while hid in self.ids:
                n += 1
                hid = f'{base}-{n}'
            self.ids.add(hid)
            self.anchors.setdefault((rel, base), hid)
            self.anchors.setdefault((rel, ''), hid)
            ids.append(hid)
        return ids

    def _href(self, rel: str, target: str) -> Optional[str]:
        """The guide anchor or the outside address of a link; None for a repository file the guide does not contain."""
        if re.match(r'^(https?:|mailto:)', target):
            return target
        path, _, frag = target.partition('#')
        doc = posixpath.normpath(posixpath.join(posixpath.dirname(rel), path)) if path else rel
        hid = self.anchors.get((doc, frag)) or (self.anchors.get((doc, '')) if not frag else None)
        return '#' + hid if hid else None

    def inline(self, rel: str, text: str) -> str:
        out, at = [], 0
        for m in _INLINE.finditer(text):
            out.append(html.escape(text[at:m.start()], quote=False))
            if m.group(1) is not None:
                out.append(f'<code>{html.escape(m.group(1), quote=False)}</code>')
            else:
                label = self.inline(rel, m.group(2))
                href = self._href(rel, m.group(3))
                out.append(f'<a href="{html.escape(href)}">{label}</a>' if href else label)
            at = m.end()
        out.append(html.escape(text[at:], quote=False))
        return ''.join(out)

    def _render(self, rel: str, kept: list, ids: list) -> str:
        out, heads = [], iter(ids)
        for kind, payload in kept:
            if kind == 'heading':
                level = min(payload[0] + 1, 6)
                out.append(f'<h{level} id="{next(heads)}">{self.inline(rel, payload[1])}</h{level}>')
            elif kind == 'code':
                out.append(f'<pre><code>{html.escape(payload, quote=False)}</code></pre>')
            elif kind == 'table':
                head, *rows = [_cells(r) for r in payload]
                th = ''.join(f'<th>{self.inline(rel, c)}</th>' for c in head)
                body = ''.join('<tr>' + ''.join(f'<td>{self.inline(rel, c)}</td>' for c in r) + '</tr>' for r in rows)
                out.append(f'<div class="about-table"><table><thead><tr>{th}</tr></thead><tbody>{body}</tbody>'
                           f'</table></div>')
            elif kind == 'list':
                items = ''.join(f'<li>{self.inline(rel, m.group(1))}</li>' for m in map(_LIST.match, payload) if m)
                out.append(f'<ul>{items}</ul>')
            elif kind == 'quote':
                text = ' '.join(x.lstrip('>').strip() for x in payload)
                out.append(f'<blockquote><p>{self.inline(rel, text)}</p></blockquote>')
            else:
                out.append(f'<p>{self.inline(rel, " ".join(x.strip() for x in payload))}</p>')
        return '\n'.join(out)

    def contents(self) -> str:
        """The table of contents: each README's title with its sections under it."""
        items = []
        for rel, kept, ids in self.parts:
            if kept is None:
                continue
            heads = [(p[0], p[1], hid) for (k, p), hid in zip([b for b in kept if b[0] == 'heading'], ids)]
            top = [h for h in heads if h[0] == 1][:1]
            subs = ''.join(f'<li><a href="#{hid}">{self.inline(rel, t)}</a></li>' for lv, t, hid in heads if lv == 2)
            if top:
                items.append(f'<li><a href="#{top[0][2]}">{self.inline(rel, top[0][1])}</a><ol>{subs}</ol></li>')
        return f'<nav class="about-toc panel" aria-label="Contents"><h2>Contents</h2><ol>{"".join(items)}</ol></nav>'

    def html(self) -> str:
        sections = []
        for rel, kept, ids in self.parts:
            if kept is None:
                sections.append(f'<p class="readout refusal">{html.escape(str(self.root / rel))}  not found</p>')
            else:
                sections.append(f'<section class="panel about-doc">\n{self._render(rel, kept, ids)}\n</section>')
        return self.contents() + '\n' + '\n'.join(sections)


def package_facts(root: Path) -> dict:
    """{name, version, maintainer, email} of the package.xml; '' for a field it lacks or a file that cannot be read."""
    facts = {'name': '', 'version': '', 'maintainer': '', 'email': ''}
    try:
        doc = ET.parse(Path(root) / PACKAGE_XML).getroot()
    except (OSError, ET.ParseError):
        return facts
    who = doc.find('maintainer')
    facts.update(name=(doc.findtext('name') or '').strip(), version=(doc.findtext('version') or '').strip(),
                 maintainer=(who.text or '').strip() if who is not None else '',
                 email=who.get('email', '') if who is not None else '')
    return facts


def masthead(facts: dict) -> str:
    """The package, its version and its maintainer, with a mail link."""
    who = html.escape(facts['maintainer'])
    if facts['email']:
        who = f'<a href="mailto:{html.escape(facts["email"])}">{who}</a>'
    return (f'<p class="about-facts readout">{html.escape(facts["name"])} {html.escape(facts["version"])}, '
            f'maintained by {who}</p>')


def page(template: str, root: Optional[Path] = None) -> str:
    """The About page template with the guide in place of GUIDE_MARK."""
    try:
        root = Path(root) if root is not None else workspace_root()
    except FileNotFoundError as e:
        return template.replace(GUIDE_MARK, f'<p class="readout refusal">{html.escape(str(e))}</p>')
    return template.replace(GUIDE_MARK, masthead(package_facts(root)) + '\n' + Guide(root).html())
