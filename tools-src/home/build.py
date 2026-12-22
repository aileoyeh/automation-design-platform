"""把首頁樣式、程式與設備圖寫進 index.html。用法：python tools-src/home/build.py"""
import base64, json, pathlib
here = pathlib.Path(__file__).resolve().parent; page = here.parents[1] / 'index.html'
s = page.read_text(encoding='utf8')
b64 = lambda f, t: f'data:image/{t};base64,' + base64.b64encode((here / f).read_bytes()).decode()
css = '/*HOME-CSS*/\n' + (here / 'home.css').read_text(encoding='utf8') + '/*END-HOME-CSS*/\n'
js = '/*HOME-JS*/\nconst IDS=' + json.dumps(json.loads((here / 'ids.json').read_text())) + ',IMG_MACHINE="' + b64('machine.webp', 'webp') + '",IMG_ID="' + b64('id.png', 'png') + '";\n' + (here / 'home.js').read_text(encoding='utf8') + '/*END-HOME-JS*/\n'
def put(s, tag, new, first):
    a, b = f'/*{tag}*/', f'/*END-{tag}*/\n'
    if a in s:
        i = s.index(a); j = s.index(b) + len(b); return s[:i] + new + s[j:]
    return first(s, new)
def first_js(s, n):
    i = s.index('const ASM="'); j = s.index('async function go(id){'); return s[:i] + n + s[j:]
s = put(s, 'HOME-CSS', css, lambda s, n: s.replace('</style></head>', n + '</style></head>', 1))
s = put(s, 'HOME-JS', js, first_js)
page.write_text(s, encoding='utf8'); print(f'{len(s)/1e6:.2f} MB')
