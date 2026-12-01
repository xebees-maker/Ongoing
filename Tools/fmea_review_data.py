"""FMEA 마크다운 → 검토 아티팩트용 fmea_v2.json

사용: python Tools/fmea_review_data.py <FMEA.md> <출력 fmea_v2.json>
- 15장과 17장(문제 → 원인 → 대책)을 읽는다. 1-14장(옛 구조)은 읽지 않는다.
- hash: 내용의 지문. 검토한 뒤 내용이 바뀌면 아티팩트가 "다시 봐야 함"으로 돌린다.
- 12-01: O, D, AP를 없앰(FMEA 머리말 6). 원인 표는 | 원인 | 내용 | 계측 자료 | 사용자 기록 | 적용 조건 | 출처 |(12-01).
FMEA를 고칠 때마다 이 스크립트를 돌리고 아티팩트를 다시 올린다(2026-11-29).
"""
import hashlib, json, re, sys

def h(*parts):
    return hashlib.sha1('␟'.join(map(str, parts)).encode('utf-8')).hexdigest()[:12]

def v2(src, dst):
    """15장과 17장(새 구조: 문제 → 원인 → 대책) → fmea_v2.json. 17장은 15장에 없는 문제·원인만 담는다(11-30)."""
    full = open(src, encoding='utf-8').read()
    i = full.find('## 15.')
    if i < 0:
        return
    t = full[i:full.find('\n## ', i + 5)]
    k = full.find('## 17.')
    if k >= 0:
        t += '\n' + full[k:full.find('\n## ', k + 5)]
    fms, causes, links, eas, qs, ans, mode = [], [], [], [], [], [], ''
    for line in t.split('\n'):
        if line.startswith('| FM | 증상'): mode = 'fm'; continue
        if line.startswith('| 원인 | 내용'): mode = 'cause'; continue
        if line.startswith('| FM | 원인 | 강도'): mode = 'link'; continue
        if line.startswith('| 원인 | 종류'): mode = 'ea'; continue
        if line.startswith('| 고른 문제'): mode = 'case'; continue
        if line.startswith('### 15.5') or line.startswith('### 17.1'): mode = 'q'; continue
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
            fms.append({'id': c[0], 'symptom': c[1], 'when': c[2], 'check': c[3], 's': int(c[4]), 'group': c[5] if len(c) > 5 else '작물',
                        'where': c[6] if len(c) > 6 else '재배사'})   # 묻는 곳(12-01): 재배사 / 농장 / 설비 위치. hash에는 넣지 않음
        elif mode == 'cause':
            causes.append({'id': c[0], 'text': c[1], 'meas': c[2], 'rec': c[3], 'cond': c[4], 'src': c[5],
                           'hyp': c[6] if len(c) > 6 else ''})   # 가정문(12-01): 판정 규칙이 없을 때 앱에 보임. hash에는 넣지 않음
        elif mode == 'link':
            links.append({'fm': c[0].split()[0], 'cause': c[1].split()[0], 'strength': c[2], 'basis': c[3]})
        elif mode == 'ea':
            eas.append({'cause': c[0], 'kind': c[1], 'text': c[2]})
    # 16장: 문제 목록 초안(| FM | 증상 | 보이는 때 | 원인 후보 | 근거 |)과 16.1 질문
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
    ids = [c['id'] for c in causes]
    assert len(ids) == len(set(ids)), '원인 ID 중복'
    for l in links:
        assert l['cause'] in ids and any(f['id'] == l['fm'] for f in fms), l
    # 원인 칸에 문제 ID가 적힌 대책 = 그 문제에 바로 붙는 대응
    for f in fms:
        f['ea'] = [[e['kind'], e['text']] for e in eas if e['cause'] == f['id']]
        f['hash'] = h(f['symptom'], f['when'], f['check'], f['s'], *[(l['cause'], l['strength'], l['basis']) for l in links if l['fm'] == f['id']], *map(tuple, f['ea']))
    for c in causes:
        c['hash'] = h(c['text'], c['meas'], c['rec'], c['cond'], c['src'], *[(e['kind'], e['text']) for e in eas if e['cause'] == c['id']])
    for q in qs:
        q['hash'] = h(q['text'])
    # 17.2.1 Claude가 정한 판정 기준(12-01): "N. [원인, 원인] 문장" → 검토 페이지 "판정 기준"(키 T-<번호>)
    thr, k = [], full.find('#### 17.2.1')
    if k >= 0:
        for line in full[k:full.find('\n## ', k)].split('\n'):
            m = re.match(r'^(\d+)\. \[([^\]]+)\] (.+)$', line)
            if m:
                thr.append({'id': 'T' + m.group(1), 'causes': m.group(2), 'text': m.group(3), 'hash': h(m.group(2), m.group(3))})
    out = {'fms': fms, 'causes': causes, 'links': links, 'eas': eas, 'questions': qs, 'answered': ans, 'drafts': drafts, 'thresholds': thr}
    with open(dst, 'w', encoding='utf-8') as f:
        json.dump(out, f, ensure_ascii=False, indent=0)
    print(len(fms), 'fms', len(causes), 'causes', len(links), 'links', len(eas), 'eas', len(qs), 'questions ->', dst)

if __name__ == '__main__':
    v2(sys.argv[1], sys.argv[2])
