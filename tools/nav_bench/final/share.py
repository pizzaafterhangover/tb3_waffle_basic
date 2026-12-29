"""Puts REPORT.md, its pictures and its data tables into one file to pass on, Nav2_보고서.pdf, and the guide for the real robot
into a second one, Nav2_실물시험_안내서.pdf. Run in nav_bench: python3 final/share.py"""
import re
import subprocess
import tempfile
from pathlib import Path

OUT = Path(__file__).resolve().parent
GUIDE = 'Nav2_실물시험_안내서.pdf'
APPENDIX = {  # file: title
    'settings.md': '부록 A. 시도한 값 전부', 'statistics.md': '부록 B. 주요 후보의 통계', 'amcl_replay_s22.txt': '부록 C. AMCL 비교 원본, 녹화 1',
    'amcl_replay_s27.txt': '부록 D. AMCL 비교 원본, 녹화 2', 'blocked.txt': '부록 E. 방향 오차와 막힌 길 계산', '../race/results.txt': '부록 F. 목표를 받고 멈추는 문제의 재현'}
CSS = '''body{font-family:"Noto Sans CJK KR",sans-serif;line-height:1.55;word-break:keep-all;overflow-wrap:break-word;color:#1f1f1f;font-size:10.5pt;margin:0;max-width:none;padding:0}
@page{size:A4;margin:12mm 11mm}img{max-width:100%;max-height:235mm;height:auto;display:block;margin:4px auto}
table{width:100%;border-collapse:collapse;font-size:8.6pt;margin:10px 0}td,th{border:1px solid #ddd;padding:3px 5px;text-align:left;vertical-align:top}th{background:#f4f4f4}
code{font-size:.92em;overflow-wrap:anywhere}pre{background:#f7f7f7;padding:8px;white-space:pre-wrap;font-size:7.6pt}thead{display:table-header-group}
h1{font-size:18pt}h2{font-size:14.5pt}h3{font-size:11.5pt}h1,h2,h3,p:has(+table),p:has(+p>img),p:has(+div.sourceCode){break-after:avoid}tr,img,pre{break-inside:avoid}h2.new{break-before:page}
table:has(th:nth-child(8)){font-size:7.4pt}table:has(th:nth-child(8)) td:first-child{white-space:nowrap}table:has(th:nth-child(8)) td:first-child code{overflow-wrap:normal}a{color:#1f5fae;text-decoration:none}'''


def anchor(title):
    return re.sub(r'[^\w\- ]', '', title).strip().replace(' ', '-').lower()


def share(text, pictures, pdf, title):
    left = [link for link in re.findall(r'(?<!!)\[[^\]]*\]\(([^)]+)\)', text) if not link.startswith(('#', 'http'))]
    assert not left, f'links to files that the reader will not have: {left}'
    with tempfile.TemporaryDirectory() as folder:
        page = Path(folder) / 'report.html'
        css = Path(folder) / 'style.html'
        css.write_text(f'<style>{CSS}</style>')
        subprocess.run(['pandoc', '-f', 'gfm', '-t', 'html', '--standalone', '--embed-resources', '--resource-path', str(pictures), '-H', str(css),
                        '--metadata', f'pagetitle={title}', '-o', str(page)], input=text, text=True, check=True)
        html = re.sub(r'<colgroup>.*?</colgroup>', '', page.read_text(), flags=re.S)  # pandoc makes all columns of a long table equally wide
        missing = [a for a in re.findall(r'href="#([^"]+)"', html) if f'id="{a}"' not in html]
        assert not missing, f'links that lead nowhere: {missing}'
        assert html.count('<img') == html.count('src="data:image/png'), 'a picture is not inside the file'
        page.write_text(html.replace('<h2 id="부록', '<h2 class="new" id="부록', 1))
        subprocess.run(['google-chrome', '--headless=new', '--disable-gpu', f'--user-data-dir={folder}/chrome', '--no-pdf-header-footer', f'--print-to-pdf={pdf}', page.as_uri()],
                       check=True, capture_output=True, timeout=60)
        print(f'{pdf.name}: {pdf.stat().st_size / 1e6:.1f} MB, {html.count("<img")} pictures')


text = (OUT / 'REPORT.md').read_text()
for file, title in APPENDIX.items():
    text = re.sub(r'\[[^\]]*\]\(' + re.escape(file) + r'\)', f'[{title.split(".")[0]}](#{anchor(title)})', text)
    body = (OUT / file).read_text().strip()
    text += f'\n\n## {title}\n\n' + (body if file.endswith('.md') else f'```\n{body}\n```')
share(re.sub(r'\[([^\]]*)\]\(\.\./real/HANDOFF\.md\)', rf'**\1**(따로 보내는 파일 `{GUIDE}`)', text), OUT, OUT / 'Nav2_보고서.pdf', 'Nav2 성능 최적화 보고서')
share((OUT.parent / 'real/HANDOFF.md').read_text(), OUT.parent / 'real', OUT / GUIDE, 'Nav2 실물 로봇 시험 안내서')
