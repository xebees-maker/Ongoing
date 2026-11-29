"""FMEA 마크다운 → 검토 아티팩트용 fmea.json

사용: python Tools/fmea_review_data.py <FMEA.md> <출력 fmea.json>
- 표의 한 줄 = 한 항목: | ID | 문제 | 영향 | 원인 | 예방 → 어떻게 | 검출 | S | O | D | AP |
- hash: 내용(문제~검출, S, O, D)의 지문. 검토한 뒤 내용이 바뀌면 아티팩트가 "다시 봐야 함"으로 돌린다.
- AP는 원본의 값을 그대로 옮김("*" = 원표 확인 필요한 칸).
FMEA를 고칠 때마다 이 스크립트를 돌리고 아티팩트를 다시 올린다(2026-11-29).
"""
import hashlib, json, re, sys

def main(src, dst):
    sec = ''
    items = []
    for line in open(src, encoding='utf-8').read().split('\n'):
        m = re.match(r'^## (.+)$', line)
        if m:
            sec = m.group(1).strip()
            continue
        if not re.match(r'^\| [A-Z]\d+ \|', line):
            continue
        cells = [c.strip() for c in line.strip().strip('|').split('|')]
        if len(cells) != 10 or not cells[6].isdigit():
            continue
        iid, prob, eff, cause, prev, det, s, o, d, ap = cells
        star = ap.endswith('*')
        ap = {'높음': 'H', '중간': 'M', '낮음': 'L'}[ap.rstrip('*')]
        body = '␟'.join([prob, eff, cause, prev, det, s, o, d])
        items.append({
            'id': iid, 'sec': sec, 'problem': prob, 'effect': eff, 'cause': cause,
            'prevent': prev, 'detect': det, 's': int(s), 'o': int(o), 'd': int(d),
            'ap': ap, 'apCheck': star,
            'hash': hashlib.sha1(body.encode('utf-8')).hexdigest()[:12],
        })
    ids = [x['id'] for x in items]
    assert len(ids) == len(set(ids)), 'ID 중복'
    with open(dst, 'w', encoding='utf-8') as f:
        f.write('[\n' + ',\n'.join(json.dumps(x, ensure_ascii=False) for x in items) + '\n]\n')
    print(len(items), 'items ->', dst)
    v2(src, re.sub(r'fmea\.json$', 'fmea_v2.json', dst))

def h(*parts):
    return hashlib.sha1('␟'.join(map(str, parts)).encode('utf-8')).hexdigest()[:12]

def v2(src, dst):
    """15장(새 구조: 문제 → 원인 → 대책) → fmea_v2.json"""
    t = open(src, encoding='utf-8').read()
    i = t.find('## 15.')
    if i < 0:
        return
    t = t[i:t.find('\n## ', i + 5)]
    fms, causes, links, eas, qs, ans, mode = [], [], [], [], [], [], ''
    for line in t.split('\n'):
        if line.startswith('| FM | 증상'): mode = 'fm'; continue
        if line.startswith('| 원인 | 내용'): mode = 'cause'; continue
        if line.startswith('| FM | 원인 | 강도'): mode = 'link'; continue
        if line.startswith('| 원인 | 종류'): mode = 'ea'; continue
        if line.startswith('| 고른 문제'): mode = 'case'; continue
        if line.startswith('### 15.5'): mode = 'q'; continue
        if line.startswith('### 15.6'): mode = 'a'; continue
        if line.startswith('### '): mode = ''; continue
        if not line.startswith('|'):
            m = re.match(r'^(\d+)\. (.+)$', line)
            if mode == 'q' and m:
                qs.append({'id': 'Q' + m.group(1), 'text': m.group(2)})
            elif mode == 'a' and m:
                ans.append(m.group(2))
            elif mode == 'a' and line.startswith('   ') and ans:
                ans[-1] += ' ' + line.strip()
            elif line.strip() == '' or line.startswith('#'):
                pass
            continue
        if line.startswith('|---'): continue
        c = [x.strip() for x in line.strip().strip('|').split('|')]
        if mode == 'fm':
            fms.append({'id': c[0], 'symptom': c[1], 'when': c[2], 'check': c[3], 's': int(c[4])})
        elif mode == 'cause':
            causes.append({'id': c[0], 'text': c[1], 'up': c[2], 'signal': c[3], 'o': int(c[4]), 'd': int(c[5]), 'odBasis': c[6] if len(c) > 6 else ''})
        elif mode == 'link':
            links.append({'fm': c[0].split()[0], 'cause': c[1].split()[0], 'strength': c[2], 'basis': c[3]})
        elif mode == 'ea':
            eas.append({'cause': c[0], 'kind': c[1], 'text': c[2]})
    # 16장: 문제 목록 초안(| FM | 증상 | 보이는 때 | 원인 후보 | 근거 |)과 16.1 질문
    full = open(src, encoding='utf-8').read()
    drafts = []
    k = full.find('## 16.')
    if k >= 0:
        s16 = full[k:full.find('\n## ', k + 5)]
        qmode, group = False, ''
        for line in s16.split('\n'):
            if line.startswith('### 16.1'): qmode = True; continue
            if line.startswith('#### '): group = re.sub(r'\(.*\)$', '', line[5:]).strip(); continue
            m = re.match(r'^(\d+)\. (.+)$', line)
            if qmode and m:
                qs.append({'id': 'Q' + m.group(1), 'text': m.group(2)})
                continue
            if re.match(r'^\| F\d+ \|', line):
                c = [x.strip() for x in line.strip().strip('|').split('|')]
                if len(c) == 5:
                    drafts.append({'id': c[0], 'group': group, 'symptom': c[1], 'when': c[2], 'causes': c[3], 'basis': c[4], 'hash': h(*c[1:])})
    for f in fms:
        f['hash'] = h(f['symptom'], f['when'], f['check'], f['s'], *[(l['cause'], l['strength'], l['basis']) for l in links if l['fm'] == f['id']])
    for c in causes:
        c['hash'] = h(c['text'], c['up'], c['signal'], c['o'], c['d'], c['odBasis'], *[(e['kind'], e['text']) for e in eas if e['cause'] == c['id']])
    for q in qs:
        q['hash'] = h(q['text'])
    out = {'fms': fms, 'causes': causes, 'links': links, 'eas': eas, 'questions': qs, 'answered': ans, 'drafts': drafts}
    with open(dst, 'w', encoding='utf-8') as f:
        json.dump(out, f, ensure_ascii=False, indent=0)
    print(len(fms), 'fms', len(causes), 'causes', len(links), 'links', len(eas), 'eas', len(qs), 'questions ->', dst)

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
