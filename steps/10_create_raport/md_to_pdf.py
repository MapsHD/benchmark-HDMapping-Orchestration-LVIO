#!/usr/bin/env python3
"""Step 10, second half (in the lvio-raport image): RAPORT.md -> a self-contained RAPORT.pdf.

1. pandoc reads the GitHub-flavoured Markdown (raw HTML kept) and writes HTML.
2. The PDF carries no links to files: a link to a local file is replaced by its text; links inside
   the report (#...) and web links stay. Every local image is embedded, downscaled to what the page
   needs (--max-px for images as wide as the page or a table cell, --px-per-css-px times the width of
   images with a pixel width), flattened onto the background the report gives the image (style
   background: #rrggbb; white otherwise) and stored as PNG, or as JPEG when that is under 2/3 of the
   PNG size (photo-like renders and previews; plots stay PNG). A paragraph ending in ':' stays on the
   page of the image or table it introduces.
3. WeasyPrint lays the HTML out with pdf.css (A4 landscape, page numbers, running header, PDF
   bookmarks from the headings, page numbers in the contents) and writes the PDF.
"""

import argparse
import hashlib
import io
import logging
import os
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from urllib.parse import unquote, urlparse

from bs4 import BeautifulSoup
from PIL import Image

Image.MAX_IMAGE_PIXELS = 300_000_000   # Step 9 renders are up to ~25 Mpx; the mosaics are never embedded
WEB_SCHEMES = ('http', 'https', 'mailto')


def log(msg):
    print(f'[raport-pdf] {msg}', flush=True)


def to_html(md):
    """pandoc: GitHub-flavoured Markdown -> HTML fragment. No automatic heading ids (the report sets its
    own anchors); a wide --columns keeps pandoc from fixing pipe-table column widths."""
    out = subprocess.run(['pandoc', '--from', 'gfm-gfm_auto_identifiers', '--to', 'html5', '--columns', '100000',
                          str(md)], check=True, capture_output=True, text=True)
    return out.stdout


def flatten(im, background):
    """The image on the background (r, g, b): L for a gray image on a gray background, RGB otherwise."""
    gray = im.mode in ('1', 'L', 'LA') and len(set(background)) == 1
    mode = 'L' if gray else 'RGB'
    if 'A' in im.mode or 'transparency' in im.info:
        im = im.convert(mode + 'A')
        base = Image.new(mode, im.size, background[0] if gray else background)
        base.paste(im.convert(mode), mask=im.getchannel('A'))
        return base
    return im if im.mode == mode else im.convert(mode)


def background(img):
    """The (r, g, b) background the report gives an image (style background: #rrggbb), white otherwise."""
    style = img.get('style', '').replace(' ', '')
    if 'background:#' in style:
        value = style.split('background:#', 1)[1].split(';', 1)[0]
        if len(value) == 6:
            try:
                return tuple(int(value[i:i + 2], 16) for i in (0, 2, 4))
            except ValueError:
                pass
    return (255, 255, 255)


def shrink(job):
    """(source, destination stem, width, background, quality) -> (source, file written, original size,
    new size, error)."""
    src, stem, width, bg, quality = job
    try:
        with Image.open(src) as im:
            im.load()
            size = im.size
            im = flatten(im, bg)
            if width < im.width:
                im = im.resize((width, max(1, round(im.height * width / im.width))), Image.LANCZOS)
        png, jpg = io.BytesIO(), io.BytesIO()
        im.save(png, 'PNG', optimize=True)
        im.save(jpg, 'JPEG', quality=quality, optimize=True)
        data, ext = (jpg, '.jpg') if jpg.tell() < png.tell() * 2 / 3 else (png, '.png')
        out = Path(f'{stem}{ext}')
        out.write_bytes(data.getvalue())
        return src, str(out), size, im.size, None
    except Exception as e:   # reported per image, the PDF is still written
        return src, None, None, None, f'{type(e).__name__}: {e}'


def css_width(img):
    """The pixel width the report gives an image (width attribute or style), or None."""
    width = img.get('width', '')
    if width.isdigit():
        return int(width)
    style = img.get('style', '').replace(' ', '')
    if 'width:' in style:
        value = style.split('width:', 1)[1].split(';', 1)[0]
        if value.endswith('px') and value[:-2].isdigit():
            return int(value[:-2])
    return None


def prepare(soup, base, tmp, args):
    """Rewrite the HTML for a self-contained PDF; returns (images embedded, problems)."""
    for a in soup.find_all('a', href=True):
        href = a['href']
        if not href.startswith('#') and urlparse(href).scheme not in WEB_SCHEMES:
            a.unwrap()

    needs, uses = {}, []
    for img in soup.find_all('img'):
        img.attrs.pop('loading', None)
        width = css_width(img)
        if img.has_attr('width'):
            del img['width']
            if width:
                img['style'] = f'width: {width}px; ' + img.get('style', '')
        src = img.get('src', '')
        if urlparse(src).scheme:   # remote or data: not part of a self-contained PDF
            uses.append((img, None))
            continue
        path = (base / unquote(src)).resolve()
        target = min(args.max_px, round(width * args.px_per_css_px)) if width else args.max_px
        key = (path, background(img))
        needs[key] = max(needs.get(key, 0), target)
        uses.append((img, key))

    jobs = [(str(p), str(tmp / hashlib.sha1(f'{p} {bg}'.encode()).hexdigest()), w, bg, args.jpeg_quality)
            for (p, bg), w in needs.items() if p.is_file()]
    log(f'{len(uses)} images in the report, {len(needs)} files; downscaling {len(jobs)} with {args.jobs} processes')
    start = time.monotonic()
    done = {}
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        for job, (src, out, size, new, error) in zip(jobs, pool.map(shrink, jobs, chunksize=4)):
            done[(Path(src), job[3])] = (out, size, new, error)
    total = sum(os.path.getsize(out) for out, *_ in done.values() if out)
    log(f'  done in {time.monotonic() - start:.1f} s, {total / 1e6:.1f} MB of images')

    problems = []
    for img, key in uses:
        out, _size, _new, error = done.get(key, (None, None, None, 'file not found')) if key else \
            (None, None, None, 'not a local file')
        if out:
            img['src'] = Path(out).as_uri()
            continue
        shown = os.path.relpath(key[0], base) if key else img.get('src', '')
        problems.append(f'{shown}: {error}')
        missing = soup.new_tag('span', attrs={'class': 'missing'})
        missing.string = f'[image not embedded: {shown} ({error})]'
        img.replace_with(missing)

    for p in soup.find_all('p'):   # "label:" before the image, table or log it introduces
        nxt = p.find_next_sibling()
        if p.get_text(strip=True).endswith(':') and nxt is not None and \
                (nxt.name in ('table', 'pre') or nxt.name == 'p' and nxt.find('img') is not None):
            p['class'] = p.get('class', []) + ['label']

    anchor = soup.find(id='contents')
    heading = anchor.find_parent(['h1', 'h2', 'h3']) if anchor else None
    toc = heading.find_next_sibling('ul') if heading else None
    if toc is not None:
        toc['class'] = 'toc'
    return len(uses) - len(problems), problems


class Progress(logging.Handler):
    """WeasyPrint's progress steps; of the per-page lines only every 100th page."""
    PAGE = 'Step 5 - Creating layout - Page '

    def emit(self, record):
        msg = record.getMessage()
        if msg.startswith(self.PAGE):
            page = msg[len(self.PAGE):].strip()
            if not (page.isdigit() and int(page) % 100 == 0):
                return
        log(f'  weasyprint: {msg}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--input', required=True, help='RAPORT.md')
    ap.add_argument('--output', required=True, help='the PDF to write')
    ap.add_argument('--css', required=True, help='pdf.css')
    ap.add_argument('--jobs', type=int, default=os.cpu_count() or 1, help='image processes (default: all CPUs)')
    ap.add_argument('--max-px', type=int, default=1600,
                    help='width of page-wide and table-cell images [px] (default: 1600)')
    ap.add_argument('--px-per-css-px', type=float, default=3.0,
                    help='pixels kept per CSS pixel of images with a pixel width (default: 3)')
    ap.add_argument('--jpeg-quality', type=int, default=85, help='JPEG quality (default: 85)')
    args = ap.parse_args()

    md, out, css = Path(args.input).resolve(), Path(args.output).resolve(), Path(args.css).resolve()
    if not md.is_file():
        log(f'ERROR: no report {md} (run the first half of Step 10)')
        return 1
    start = time.monotonic()
    log(f'{md} -> HTML (pandoc)')
    soup = BeautifulSoup(to_html(md), 'html.parser')
    h1 = soup.find('h1')
    title = h1.get_text(strip=True) if h1 else md.stem

    from weasyprint import CSS, HTML   # imported late: its import takes a few seconds
    logging.getLogger('weasyprint').setLevel(logging.ERROR)
    logging.getLogger('weasyprint').addHandler(logging.StreamHandler(sys.stdout))
    progress = logging.getLogger('weasyprint.progress')
    progress.setLevel(logging.INFO)
    progress.propagate = False
    progress.addHandler(Progress())

    with tempfile.TemporaryDirectory(prefix='raport-images-') as tmp:
        embedded, problems = prepare(soup, md.parent, Path(tmp), args)
        doc = (f'<!DOCTYPE html>\n<html lang="en"><head><meta charset="utf-8"><title>{title}</title>'
               f'<meta name="generator" content="steps/10_create_raport/md_to_pdf.py"></head>\n'
               f'<body>\n{soup}\n</body></html>\n')
        log('HTML -> PDF (WeasyPrint)')
        partial = out.with_name(out.name + '.partial')
        HTML(string=doc, base_url=str(md.parent)).write_pdf(partial, stylesheets=[CSS(filename=str(css))])
        os.replace(partial, out)
    log(f'wrote {out} ({os.path.getsize(out) / 1e6:.1f} MB, {embedded} images embedded) in '
        f'{time.monotonic() - start:.0f} s')
    for problem in problems:
        log(f'ERROR: image not embedded: {problem}')
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
