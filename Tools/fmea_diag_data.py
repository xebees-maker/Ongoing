"""FMEA 마크다운 → 앱 문제 진단용 데이터(JS)를 HTML 안 표시 자리에 넣음(2026-12-01).

사용: python Tools/fmea_diag_data.py <FMEA.md> <HTML 파일>
- HTML의 /*@FMEA@*/ ... /*@FMEA_END@*/ 사이를 `var FMEA = {...};`로 바꿈(없으면 실패).
- 읽는 것은 검토 도구와 같은 파서(fmea_review_data.v2): 15장과 17장의 문제, 원인, 연결, 대책.
- 원인의 출처(src)는 넣지 않음(농부 화면에 안 씀). 연결 근거에 "주원인"이 있으면 main=1(진단 동점 순서).
- 지금은 시안(Docs/시안_영농일지_뼈대_*.html)에 씀. 실제 웹 앱은 build_web.py가 같은 방식으로 넣을 예정.
FMEA를 고치면 이 스크립트를 다시 돌린다.
"""
import json, os, re, sys, tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fmea_review_data import v2   # noqa: E402

def build(md):
    tmp = os.path.join(tempfile.mkdtemp(), 'v2.json')
    v2(md, tmp)
    d = json.load(open(tmp, encoding='utf-8'))
    fm = [{'id': f['id'], 'sym': f['symptom'], 'when': f['when'], 's': f['s'], 'grp': f['group'], 'where': f['where'],
           'ea': f.get('ea', [])} for f in d['fms']]
    c = {x['id']: {'t': x['text'], 'meas': x['meas'], 'rec': x['rec'], 'cond': x['cond'], 'hyp': x.get('hyp', '')} for x in d['causes']}
    ln = [[l['fm'], l['cause'], l['strength'], 1 if '주원인' in l['basis'] else 0] for l in d['links']]
    ea = {}
    fmids = {f['id'] for f in d['fms']}
    for e in d['eas']:
        if e['cause'] in fmids:
            continue                      # 문제에 바로 붙는 대책은 fm[].ea에 이미 있음
        ea.setdefault(e['cause'], []).append([e['kind'], e['text']])
    # 17.2 판정 규칙(12-01): | 원인 | 자료 | 계산 | 기간 | 맞음 | 아님 | 묶음 | 근거 |. 한 원인에 줄이 여럿이면 묶음(또는/그리고)대로 합침
    full = open(md, encoding='utf-8').read()
    rule, k = {}, full.find('### 17.2')
    if k >= 0:
        sec = full[k:full.find('\n## ', k)]
        for line in sec.split('\n'):
            if not line.startswith('| ') or line.startswith('| 원인 |'):
                continue
            x = [v.strip() for v in line.strip().strip('|').split('|')]
            if len(x) >= 6 and x[0] in c:
                rule.setdefault(x[0], []).append({'data': x[1], 'calc': x[2], 'per': x[3], 'yes': x[4], 'no': x[5],
                                                  'comb': (x[6] if len(x) > 7 else '') or '또는'})
    return {'fm': fm, 'c': c, 'ln': ln, 'ea': ea, 'rule': rule}

def inject(md, html):
    data = json.dumps(build(md), ensure_ascii=False, separators=(',', ':')).replace('<', '\\u003c')
    t = open(html, encoding='utf-8').read()
    pat = re.compile(r'/\*@FMEA@\*/.*?/\*@FMEA_END@\*/', re.S)
    assert pat.search(t), '표시 자리(/*@FMEA@*/ ... /*@FMEA_END@*/)가 없음'
    t = pat.sub(lambda m: '/*@FMEA@*/ var FMEA = ' + data + '; /*@FMEA_END@*/', t, count=1)
    open(html, 'w', encoding='utf-8').write(t)
    print('FMEA ->', html, len(data), 'bytes')

if __name__ == '__main__':
    inject(sys.argv[1], sys.argv[2])
