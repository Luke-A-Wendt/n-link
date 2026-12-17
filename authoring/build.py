"""Generate the two experiments and a single, cross-linked MathML handbook."""
from collections import Counter
from html import escape
from pathlib import Path
import re
import subprocess
from lxml import html as parser

root = Path(__file__).resolve().parents[1]
src = root / 'authoring'
pages = {
    'index': ('Swing-up stabilizer', 'live', ['live', 'mixer', 'scope']),
    'planner': ('Trajectory planner', 'main', ['plots']),
    'math': ('Mathematics of swing-up', 'math', []),
}
chapters = {
    'mechanics': ('Dynamics', 'From geometry to motion'),
    'planner': ('Trajectory planner', 'Choosing the planning grid'),
    'control': ('Open-loop control', 'Planning a smooth swing'),
    'mpc': ('Predictive control', 'Model predictive control'),
    'live': ('Live control and noise', 'Continuous nonlinear MPC'),
    'ipopt': ('Ipopt', 'Ipopt on the CPU'),
    'admm': ('ADMM', 'ADMM on the GPU'),
}
# Rewrite relative paths in the original, chapter-at-a-time Markdown.
former = set(chapters) - {'planner'}
section_names = {
    'independent-disturbances-in-the-live-controller': 'Gaussian noise by channel',
    'from-the-nonlinear-rollout-to-a-qp': 'From the rollout to a QP',
    'how-the-mpc-horizon-accounts-for-later-motion': 'Riccati terminal cost',
    'energy-momentum-and-the-cost-of-a-slow-swing': 'Work, energy and momentum',
    'noise-scales-and-interpretation': 'Interpreting noise levels',
}

def head(key):
    title, script, sheets = pages[key]
    styles = ['style', *sheets, 'mono'] + (['math'] if key == 'math' else [])
    css = '\n'.join(f'<link rel="stylesheet" href="{x}.css">' for x in styles)
    current = ' aria-current="page"' if key == 'math' else ''
    return f'''<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="color-scheme" content="dark">
<title>{title} · n-link</title>
<meta name="description" content="Swing up and balance a cart with one to seven links. Explore the equations, constrained trajectory planning, measurement noise, feedback and local CPU and GPU solvers.">
<link rel="icon" href="logo.svg" type="image/svg+xml">
<link rel="preload" href="fonts/manrope.woff2" as="font" type="font/woff2" crossorigin>
{css}
<script type="module" src="{script}.js"></script></head>
<body><a class="skip" href="#main">Skip to content</a>
<header class="mast"><div class="wrap top"><a class="brand" href="index.html">n-link</a><a class="mathLink" href="math.html"{current}>MATH</a></div></header>
'''

footer = '''<footer class="wrap"><div><a href="index.html">Live controller</a><a href="planner.html">Planner</a></div><div><a href="https://github.com/Luke-A-Wendt/n-link">GitHub</a><a href="SOURCE.md">Source notes</a><a href="solver/ipopt-runtime/NOTICE.txt">Runtime licenses</a></div></footer>
</body></html>
'''

def anchor(key, section=''):
    return key + ('-' + section if section else '')

def retarget(markup, experiment=False):
    # Keep SVG viewBox, MathML attributes and the exact TeX annotations.
    def rewrite(m):
        before, url = m.groups()
        path, _, section = url.partition('#')
        if experiment:
            if not path.startswith('docs/'):
                return m.group()
            path = path[5:]
        if path.startswith('./'):
            path = path[2:]
        if path.endswith('.html') and path[:-5] in former:
            return before + ('math.html' if experiment else '') + '#' + anchor(path[:-5], section) + '"'
        if path.startswith('../'):
            return before + url[3:] + '"'
        if path == 'mechanics.svg':
            return before + 'docs/mechanics.svg"'
        return m.group()
    return re.sub(r'(\b(?:href|src)=")([^"]*)"', rewrite, markup)

def markdown(key):
    filename = 'planning' if key == 'planner' else key
    md = (src / (filename + '.md')).read_text()
    parts = {
        'live': {'instruments': 'instruments'},
        'mpc': {'observer': 'estimator'},
        'control': {'guide': 'guides/method'},
    }
    for placeholder, name in parts.get(key, {}).items():
        tag = '<!-- ' + placeholder + ' -->'
        if tag not in md:
            raise ValueError('Missing chapter insert: ' + tag)
        md = md.replace(tag, (src / (name + '.md')).read_text())
    if key == 'mechanics':
        md += '\n\n' + (src / 'contact.md').read_text()
    out = subprocess.run(['pandoc', '--mathml', '--from=markdown+raw_html',
                          '--to=html5', '--wrap=none'], input=md, text=True,
                         capture_output=True, check=True)
    if out.stderr:
        raise RuntimeError(key + out.stderr[:800])
    content = retarget(out.stdout)
    if key == 'planner':
        content = content.replace('<!-- grid -->', (src / 'grid.inc').read_text())
    print(key, content.count('<math'), 'equations')
    return content

def section_markup(key, content):
    # One descriptive h1, a chapter h2, then h3 and h4 for the sections.
    content = re.sub(r'(<\/?h)([23])(?=[ >])',
                     lambda m: m[1] + str(int(m[2]) + 1), content)
    return re.sub(r'(<h[34] id=")([^"]+)"',
                  lambda m: m[1] + anchor(key, m[2]) + '"', content)

def toc_row(number, key, name, content):
    headings = parser.fragment_fromstring(content, create_parent='div').xpath('h2')
    parts = []
    for h in headings:
        slug = h.get('id')
        text = escape(section_names.get(slug, h.text_content()))
        parts.append(f'<li><a href="#{anchor(key, slug)}">{text}</a></li>')
    return f'''<li class="chapter-item"><div class="chapter-row">
<a href="#{key}"><span>{number:02d}</span>{name}</a>
<button hidden type="button" aria-label="Sections in {name}" aria-expanded="true" aria-controls="toc-{key}"></button>
</div><ol id="toc-{key}">{''.join(parts)}</ol></li>'''

def legacy_page(key):
    # The tiny external script preserves old section bookmarks on static hosts.
    label = chapters[key][0]
    return f'''<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="robots" content="noindex"><meta name="color-scheme" content="dark">
<title>{label} · n-link</title>
<script defer src="../chapter.js"></script></head>
<body><p><a id="chapter" href="../math.html#{key}">Read {label} in MATH</a></p></body></html>
'''

def book():
    rows, sections = [], []
    for i, (key, (short, title)) in enumerate(chapters.items(), 1):
        content = markdown(key)
        rows.append(toc_row(i, key, short, content))
        sections.append(f'''<section class="chapter" id="{key}" aria-labelledby="title-{key}">
<div class="chapter-no">{i:02d} / {short}</div><h2 id="title-{key}">{title}</h2>
{section_markup(key, content)}</section>''')
    return f'''<main class="wrap reading book" id="main">
<aside><details id="contents" open><summary>Contents</summary><nav aria-label="Mathematics chapters" class="toc">
<a class="intro-link" href="#start">Overview</a>
<ol>{''.join(rows)}</ol>
<div class="book-links"><a href="index.html">Live controller</a><a href="planner.html">Open planner</a></div>
</nav></details></aside>
<article class="prose"><div id="start"><h1>Mathematics of swing-up</h1>
{markdown('primer')}</div>
{''.join(sections)}
<div class="book-end"><a href="#start">Back to overview</a><a href="index.html">Try the live controller</a></div>
</article></main>'''

def build():
    (root / 'docs').mkdir(exist_ok=True)
    output = {key + '.html': head(key) + retarget((src / source).read_text(), True) + ('</body></html>\n' if key == 'index' else footer)
              for key, source in [('index', 'always.inc'), ('planner', 'lab.inc')]}
    output['math.html'] = head('math') + book() + footer
    output.update({f'docs/{key}.html': legacy_page(key) for key in former})
    # Fail fast on stale bookmarks and duplicate MathML or SVG identifiers.
    ids, links = set(), set()
    for path, text in output.items():
        doc = parser.fromstring(text)
        targets = Counter(doc.xpath('//@id'))
        duplicates = [k for k,v in targets.items() if v > 1]
        if duplicates:
            raise ValueError(f'{path} duplicate ids: {duplicates}')
        if path == 'math.html':
            ids.update(targets)
        for url in doc.xpath('//@href'):
            if url.startswith(('math.html#','../math.html#')) or path == 'math.html' and url.startswith('#'):
                links.add(url.split('#')[1])
    if links - ids:
        raise ValueError(f'Missing math sections: {sorted(links - ids)}')
    for name, markup in output.items():
        (root / name).write_text(markup)

if __name__ == '__main__':
    build()
