/* 영농일지 2 모델 시험(2026-12-01) — app.html의 /*@DM_BEGIN@*\/ ~ /*@DM_END@*\/ 를 잘라 node에서 돌림.
 * 사용: node Cntl/web/test_diary_model.js   (실패하면 0이 아닌 값으로 끝남) */
'use strict';
const fs = require('fs'), path = require('path'), assert = require('assert');
const src = fs.readFileSync(path.join(__dirname, 'app.html'), 'utf8');
const a = src.indexOf('/*@DM_BEGIN@*/'), b = src.indexOf('/*@DM_END@*/');
assert(a > 0 && b > a, '표시 줄 없음');
const names = ['DM_V', 'DM_CROPS', 'DM_EQUIP', 'dmNewFarm', 'dmNewFac', 'dmFac', 'dmGrowFacs', 'dmEquip', 'dmMethod', 'dmSetMethod', 'dmTarget',
  'dmNewCycle', 'dmStageDates', 'dmBuildTasks', 'dmFillTasks', 'dmSyncTasks', 'dmItems', 'dmOverdue', 'dmDone', 'dmUndo', 'dmNextCycle', 'dmTaskDate', 'dmRegisterCycle', 'dmStageKeys', 'dmNormEquip', 'dmAddCycle', 'dmEndCycle', 'dmRetireFac', 'dmMigrateFarm', 'dmMigrateCycle', 'dmCheck', 'dmLoad', 'dmSave', 'dmActiveCycleRef'];
const M = new Function(src.slice(a, b) + '\nreturn {' + names.join(',') + '};')();
let n = 0; const t = (name, fn) => { fn(); n++; console.log('ok ', name); };

t('새 농장 기본', () => {
  const f = M.dmNewFarm();
  assert.strictEqual(f.v, 2); assert.deepStrictEqual(f.crops, ['mushroom']); assert.strictEqual(f.equip.base.humid.has, true);
  assert.deepStrictEqual(M.dmCheck(f), []);
});
t('값 읽는 순서: 템플릿 → 농장 → 재배사 → 이번만', () => {
  const f = M.dmNewFarm(), h1 = M.dmNewFac(f, 'grow', '1동'), h2 = M.dmNewFac(f, 'grow', '2동');
  const c = M.dmNewCycle(f, h1.id, 'mushroom', '2026-12-01', { mat: 'rice', state: 1, ton: 10, tiers: 7 });
  assert.deepStrictEqual(M.dmMethod(f, 'mushroom', h1.id, c, 'judge.tMargin'), { v: 2, from: 'tpl' });
  assert.deepStrictEqual(M.dmSetMethod(f, 'mushroom', h1.id, c, 'farm', 'judge.tMargin', 3), ['farm']);
  assert.deepStrictEqual(M.dmMethod(f, 'mushroom', h1.id, c, 'judge.tMargin'), { v: 3, from: 'farm' });
  M.dmSetMethod(f, 'mushroom', h1.id, c, 'fac', 'judge.tMargin', 2.5);
  assert.deepStrictEqual(M.dmMethod(f, 'mushroom', h1.id, c, 'judge.tMargin'), { v: 2.5, from: 'fac' });
  assert.deepStrictEqual(M.dmMethod(f, 'mushroom', h2.id, null, 'judge.tMargin'), { v: 3, from: 'farm' }, '다른 재배사는 농장 기본');
  assert.deepStrictEqual(M.dmSetMethod(f, 'mushroom', h1.id, c, 'once', 'judge.tMargin', 4), [c.id]);
  assert.deepStrictEqual(M.dmMethod(f, 'mushroom', h1.id, c, 'judge.tMargin'), { v: 4, from: 'once' });
  M.dmSetMethod(f, 'mushroom', h1.id, c, 'once', 'judge.tMargin', undefined);   // 되돌리기
  assert.deepStrictEqual(M.dmMethod(f, 'mushroom', h1.id, c, 'judge.tMargin'), { v: 2.5, from: 'fac' });
  assert.strictEqual(M.DM_CROPS.mushroom.method.judge.tMargin, 2, '템플릿은 그대로');
});
t('단계 목표: 양송이 발이 전 23-25, 신령버섯 생육 23-26', () => {
  const f = M.dmNewFarm(), h = M.dmNewFac(f, 'grow', '1동');
  const c = M.dmNewCycle(f, h.id, 'mushroom', '2026-12-01', { state: 1 });
  assert.deepStrictEqual(M.dmTarget(f, c, 'case').media, [23, 25]);
  assert.deepStrictEqual(M.dmTarget(f, c, 'post').media, [58, 62]);
  const s = M.dmNewCycle(f, h.id, 'sinryeong', '2026-12-01', { state: 1 });
  assert.deepStrictEqual(M.dmTarget(f, s, 'f2').media, [23, 26]);
});
t('작기 단계: 도입 형태별 순서, 신령버섯도 후토 있음(개발자 12-01)', () => {
  const f = M.dmNewFarm(), h = M.dmNewFac(f, 'grow', '1동');
  assert.deepStrictEqual(M.dmNewCycle(f, h.id, 'mushroom', '2026-12-01', { state: 3 }).stages.map(s => s.k), ['load', 'case', 'recase', 'f1', 'f2', 'f3', 'end']);
  assert(M.dmNewCycle(f, h.id, 'sinryeong', '2026-12-01', { state: 1 }).stages.some(s => s.k === 'recase'));
});
t('신령버섯 일정(개발자 12-01): 접종 3주, 후토 7일, 첫 후토에서 24일 첫 핀, 주기 42일', () => {
  const f = M.dmNewFarm(); f.crops.push('sinryeong'); const h = M.dmNewFac(f, 'grow', '1동');
  const c = M.dmNewCycle(f, h.id, 'sinryeong', '2026-01-01', { state: 1 }), d = M.dmStageDates(c);
  assert.deepStrictEqual(c.stages.map(s => s.k), ['load', 'post', 'spawn', 'case', 'recase', 'f1', 'f2', 'f3', 'end']);
  assert.strictEqual(d.spawn.d, '2026-01-10'); assert.strictEqual(d.case.d, '2026-01-31'); assert.strictEqual(d.recase.d, '2026-02-07');
  assert.strictEqual(d.f1.d, '2026-03-03'); assert.strictEqual(d.f2.d, '2026-04-14'); assert.strictEqual(d.end.d, '2026-07-07');
});
t('후토 3회: 1주일 간격, 첫 핀은 첫 후토 기준 그대로', () => {
  const f = M.dmNewFarm(); f.crops.push('sinryeong'); const h = M.dmNewFac(f, 'grow', '1동');
  M.dmSetMethod(f, 'sinryeong', h.id, null, 'farm', 'recase.count', 3);
  const c = M.dmNewCycle(f, h.id, 'sinryeong', '2026-01-01', { state: 1 }), d = M.dmStageDates(c);
  assert.deepStrictEqual(c.stages.map(s => s.k), ['load', 'post', 'spawn', 'case', 'recase', 'recase2', 'recase3', 'f1', 'f2', 'f3', 'end']);
  assert.strictEqual(d.recase2.d, '2026-02-14'); assert.strictEqual(d.recase3.d, '2026-02-21'); assert.strictEqual(d.f1.d, '2026-03-03');
  const m = M.dmNewCycle(f, h.id, 'mushroom', '2026-01-01', { state: 1 });
  assert.strictEqual(m.stages.filter(s => /^recase/.test(s.k)).length, 1, '양송이는 농장 기본을 따로(1회)');
});
t('실제 날짜를 넣으면 뒤가 다시 계산', () => {
  const f = M.dmNewFarm(), h = M.dmNewFac(f, 'grow', '1동'), c = M.dmNewCycle(f, h.id, 'mushroom', '2026-01-01', { state: 1 });
  c.stages.filter(s => s.k === 'case')[0].act = '2026-01-30';
  const d = M.dmStageDates(c); assert.strictEqual(d.case.how, 'act'); assert.strictEqual(d.recase.d, '2026-02-06'); assert.strictEqual(d.spawn.how, 'plan');
});
t('진행 중 등록: 지금 단계와 그 단계 날짜 → 입상일 거꾸로', () => {
  const f = M.dmNewFarm(), h = M.dmNewFac(f, 'grow', '1동');
  const c = M.dmRegisterCycle(f, h.id, 'mushroom', 'case', '2026-11-25', { state: 1 }), d = M.dmStageDates(c);
  assert.strictEqual(d.case.d, '2026-11-25'); assert.strictEqual(d.case.how, 'act'); assert.strictEqual(c.start, '2026-11-02');   // 9 + 14 = 23일 전
  assert.strictEqual(d.recase.d, '2026-12-02'); assert.deepStrictEqual(c.reg, { stage: 'case', d: '2026-11-25' });
  assert.deepStrictEqual(M.dmStageKeys(f, h.id, 'mushroom', 3), ['load', 'case', 'recase', 'f1', 'f2', 'f3']);
  const s = M.dmRegisterCycle(f, h.id, 'sinryeong', 'f1', '2026-11-30', { state: 1 }), sd = M.dmStageDates(s);
  assert.strictEqual(sd.f1.d, '2026-11-30'); assert.strictEqual(sd.recase.d, '2026-11-06'); assert.strictEqual(sd.f2.d, '2027-01-11');
});
t('옛 설비 모양 → 환기 팬 하나, 대수 없음(12-01)', () => {
  const e = M.dmNormEquip({ sup: { has: true, count: 1, mode: 'int' }, exh: { has: true, count: 2, mode: 'int' }, circ: { has: true, count: 2, mode: 'manual' }, boiler: { type: 'fixed', count: 2, mode: 'manual' } });
  assert.deepStrictEqual(e.fan, { has: true, mode: 'int' }); assert(!e.sup && !e.exh); assert.strictEqual(e.circ.count, undefined); assert.strictEqual(e.boiler.count, undefined);
  assert.deepStrictEqual(M.dmNormEquip({ sup: { has: false }, exh: { has: false } }).fan.has, false);
});
t('할 일: 양송이 기본, 설비 조건(가습기, 수동 환기구)', () => {
  const f = M.dmNewFarm(), h = M.dmNewFac(f, 'grow', '1동'), c = M.dmFillTasks(f, M.dmNewCycle(f, h.id, 'mushroom', '2026-01-01', { state: 1 }));
  const ks = c.tasks.map(t => t.k);
  assert(ks.includes('HUMID_SET') && !ks.includes('MIST'), '가습기 있으면 물 뿌리기 없음');
  assert(ks.includes('VENT_CLOSE') && ks.includes('VENT_OPEN'), '환기구 수동이면 닫기·열기');
  const vo = c.tasks.find(t => t.k === 'VENT_OPEN'); assert.strictEqual(vo.st, 'f1', '환기구는 발이 때 연다');
  assert.strictEqual(c.tasks.filter(t => t.k === 'HARV').length, 3, '주기마다 수확'); assert(c.tasks.find(t => t.k === 'RUFFLE').opt, '양송이 균긁기는 선택');
  f.equip.base.vent.mode = 'int'; f.equip.base.humid.has = false;
  const c2 = M.dmFillTasks(f, M.dmNewCycle(f, h.id, 'mushroom', '2026-01-01', { state: 1 })), k2 = c2.tasks.map(t => t.k);
  assert(!k2.includes('VENT_CLOSE') && k2.includes('MIST'));
});
t('할 일: 신령버섯 — 첫 후토 뒤 균긁기·관수 3회, 후토 2회, 손질 필수', () => {
  const f = M.dmNewFarm(); f.crops.push('sinryeong'); const h = M.dmNewFac(f, 'grow', '1동');
  M.dmSetMethod(f, 'sinryeong', h.id, null, 'farm', 'recase.count', 2);
  const c = M.dmFillTasks(f, M.dmNewCycle(f, h.id, 'sinryeong', '2026-01-01', { state: 1 }));
  const r = c.tasks.find(t => t.k === 'RUFFLE'); assert(!r.opt && r.st === 'recase');
  const w = c.tasks.find(t => t.k === 'WATER_R'); assert.deepStrictEqual([w.st, w.off, w.rep], ['recase', 1, ['recase', 3]]);
  assert.strictEqual(c.tasks.filter(t => t.k === 'RECASE').length, 2); assert(c.tasks.find(t => t.k === 'SR_PREP').must);
  const days = M.dmItems([c], '2026-02-07', '2026-02-11').filter(x => x.t.k === 'WATER_R').map(x => x.d);
  assert.deepStrictEqual(days, ['2026-02-08', '2026-02-09', '2026-02-10'], '후토(2/7) 다음 날부터 3일');
});
t('할 일: 완료하면 단계 실제 날짜, 되돌리면 지움, 뒤 날짜가 따라 움직임', () => {
  const f = M.dmNewFarm(), h = M.dmNewFac(f, 'grow', '1동'), c = M.dmFillTasks(f, M.dmNewCycle(f, h.id, 'mushroom', '2026-01-01', { state: 1 }));
  const cs = c.tasks.find(t => t.k === 'CASE'); M.dmDone(c, cs, '2026-01-26');
  assert.strictEqual(M.dmStageDates(c).case.d, '2026-01-26'); assert.strictEqual(M.dmTaskDate(c, c.tasks.find(t => t.k === 'RECASE')), '2026-02-02');
  M.dmUndo(c, cs); assert.strictEqual(M.dmStageDates(c).case.d, '2026-01-24');
  const call = c.tasks.find(t => t.k === 'SPAWN_CALL'); M.dmDone(c, call, '2026-01-03', { date: '2026-01-12' });
  assert.strictEqual(M.dmStageDates(c).spawn.how, 'fix'); assert.strictEqual(M.dmStageDates(c).spawn.d, '2026-01-12');
  const w = c.tasks.find(t => t.k === 'WATER'); M.dmDone(c, w, '2026-01-28', { l: 600 }, '2026-01-28'); assert.deepStrictEqual(w.dd['2026-01-28'], { v: { l: 600 } });
});
t('할 일: 진행 중 등록이면 그 전 일은 등록 전 완료, 밀린 일에 안 나옴', () => {
  const f = M.dmNewFarm(), h = M.dmNewFac(f, 'grow', '1동');
  const c = M.dmFillTasks(f, M.dmRegisterCycle(f, h.id, 'mushroom', 'case', '2026-11-25', { state: 1 }));
  assert(c.tasks.find(t => t.k === 'SPAWN').done.pre); assert(!c.tasks.find(t => t.k === 'RECASE').done);
  const od = M.dmOverdue([c], '2026-12-01').map(x => x.t.k); assert(!od.includes('SPAWN') && !od.includes('LOAD'));
  assert(!od.includes('CASE'), '등록한 단계를 연 일(복토)은 이미 한 것');
  const s = M.dmFillTasks(f, M.dmRegisterCycle(f, h.id, 'mushroom', 'f1', '2026-11-28', { state: 1 }));
  assert(s.tasks.find(t => t.k === 'VENT_OPEN').done, '1주기로 등록하면 그날의 환기구 열기도 한 것'); assert.strictEqual(c.tasks.find(t => t.k === 'CASE').done.d, '2026-11-25');
});
t('할 일: 설비가 바뀌면 안 한 일만 맞춤(가습기 뺌 → 물 뿌리기 생김)', () => {
  const f = M.dmNewFarm(), h = M.dmNewFac(f, 'grow', '1동'), c = M.dmFillTasks(f, M.dmNewCycle(f, h.id, 'mushroom', '2026-01-01', { state: 1 }));
  M.dmDone(c, c.tasks.find(t => t.k === 'HUMID_SET'), '2026-01-01');
  f.equip.base.humid.has = false; M.dmSyncTasks(f, c);
  assert(c.tasks.some(t => t.k === 'MIST')); assert(c.tasks.find(t => t.k === 'HUMID_SET').done, '한 일은 남김');
  assert.strictEqual(new Set(c.tasks.map(t => t.id)).size, c.tasks.length, 'id 겹침 없음');
});
t('다음 작기: 배지 예약 → 폐상 때 같은 재배사에 새 작기', () => {
  const f = M.dmNewFarm(); f.crops.push('sinryeong'); const h = M.dmNewFac(f, 'grow', '1동');
  const c = M.dmFillTasks(f, M.dmNewCycle(f, h.id, 'mushroom', '2026-01-01', { state: 1 })); M.dmAddCycle(f, c);
  M.dmDone(c, c.tasks.find(t => t.k === 'NEXT_MEDIA'), '2026-02-20', { start: '2026-04-20', crop: 'sinryeong', mat: 'rice', state: 1, ton: 8, tiers: 6 });
  M.dmEndCycle(f, c, 'done', '2026-04-10'); const n = M.dmNextCycle(f, c); M.dmAddCycle(f, n);
  assert.strictEqual(n.crop, 'sinryeong'); assert.strictEqual(n.start, '2026-04-20'); assert(n.tasks.length > 20); assert.deepStrictEqual(M.dmCheck(f), []);
});
t('한 재배사에 진행 중인 작기는 하나', () => {
  const f = M.dmNewFarm(), h = M.dmNewFac(f, 'grow', '1동');
  const c1 = M.dmNewCycle(f, h.id, 'mushroom', '2026-12-01', { state: 1 }); M.dmAddCycle(f, c1);
  assert.throws(() => M.dmAddCycle(f, M.dmNewCycle(f, h.id, 'mushroom', '2026-12-02', { state: 1 })));
  M.dmEndCycle(f, c1, 'done', '2027-02-01');
  M.dmAddCycle(f, M.dmNewCycle(f, h.id, 'sinryeong', '2027-02-08', { state: 1 }));   // 번갈아 재배
  assert.deepStrictEqual(M.dmCheck(f), []);
});
t('재배사 사용 안 함: 지우지 않고 작기 중단', () => {
  const f = M.dmNewFarm(), h = M.dmNewFac(f, 'grow', '1동'), c = M.dmNewCycle(f, h.id, 'mushroom', '2026-12-01', { state: 1 });
  M.dmAddCycle(f, c);
  const got = M.dmRetireFac(f, h.id, 'merge', id => id === c.id ? c : null);
  assert.strictEqual(got, c); assert.strictEqual(c.end.reason, 'merge'); assert.strictEqual(M.dmGrowFacs(f).length, 0); assert.strictEqual(M.dmGrowFacs(f, true).length, 1);
});
t('설비: 재배사마다 다른 것만', () => {
  const f = M.dmNewFarm(), h = M.dmNewFac(f, 'grow', '1동');
  f.equip.byFac[h.id] = { humid: { has: false } };
  assert.strictEqual(M.dmEquip(f, h.id).humid.has, false); assert.strictEqual(M.dmEquip(f, 'x').humid.has, true);
  assert.strictEqual(f.equip.base.humid.has, true, '기본은 그대로');
});
t('1단계 파일 바꾸기(v:1 → 2)', () => {
  const old = { v: 1, farm: { crop: 'mushroom', area: 60, humid: false, boiler: { type: 'fixed', count: 2 }, media: 2 },
                houses: [{ id: 'h-a', name: '1동' }, { id: 'h-b', name: '2동' }], cycles: [{ id: 'c-x', house: 'h-a', start: '2026-11-20', active: true }] };
  const f = M.dmMigrateFarm(old);
  assert.strictEqual(f.v, 2); assert.deepStrictEqual(f.fac.map(x => x.name), ['1동', '2동']); assert.strictEqual(f.equip.base.humid.has, false);
  assert.deepStrictEqual(f.equip.base.boiler, { type: 'fixed', mode: 'manual' }); assert.strictEqual(f.byCrop.mushroom.media.state, 2);
  assert.deepStrictEqual(f.cycles, [{ id: 'c-x', fac: 'h-a', crop: 'mushroom', start: '2026-11-20', active: true }]);
  const c = M.dmMigrateCycle({ v: 1, id: 'c-x', house: 'h-a', media: 2, start: '2026-11-20', stages: [{ k: 'load' }], tasks: [{ id: 't1' }] });
  assert.strictEqual(c.fac, 'h-a'); assert.deepStrictEqual(c.media, { mat: 'rice', state: 2, ton: null, tiers: null }); assert.strictEqual(c.tasks.length, 1);
  assert.deepStrictEqual(M.dmCheck(f), []);
});
(async () => {
  const store = { farm: { v: 1, farm: { humid: true, media: 1 }, houses: [{ id: 'h-a', name: '1동' }], cycles: [{ id: 'c-x', house: 'h-a', start: '2026-11-20', active: true }] },
                  'c-x': { v: 1, id: 'c-x', house: 'h-a', media: 1, start: '2026-11-20', stages: [], tasks: [] } };
  const get = k => Promise.resolve(store[k] ? JSON.parse(JSON.stringify(store[k])) : null);
  const order = [], save = (k, v) => { order.push(k); store[k] = JSON.parse(JSON.stringify(v)); return Promise.resolve(); };
  const r = await M.dmLoad(get);
  assert.deepStrictEqual(r.changed.sort(), ['c-x', 'farm']); assert.strictEqual(r.cyc['c-x'].fac, 'h-a'); assert.strictEqual(r.fresh, false);
  const prog = []; await M.dmSave(save, r.farm, [r.cyc['c-x']], (d, n) => prog.push(d + '/' + n));
  assert.deepStrictEqual(order, ['c-x', 'farm'], '작기 먼저, 농장 나중'); assert.strictEqual(store.farm.v, 2);
  assert.deepStrictEqual(prog, ['0/2', '1/2', '2/2'], '진행 표시');
  const order2 = [], slow = (k, v) => new Promise(r => setTimeout(() => { order2.push(k); r(); }, k === 'c-1' ? 30 : 5));
  await M.dmSave(slow, { v: 2 }, [{ id: 'c-1' }, { id: 'c-2' }]);
  assert.deepStrictEqual(order2, ['c-2', 'c-1', 'farm'], '작기는 동시에, 농장은 모두 끝난 뒤');
  const r2 = await M.dmLoad(get); assert.deepStrictEqual(r2.changed, []);
  const empty = await M.dmLoad(() => Promise.resolve(null)); assert.strictEqual(empty.fresh, true); assert.strictEqual(empty.farm.v, 2);
  console.log('ok  읽기·저장(가짜 저장소)'); n++;
  console.log('\n' + n + '개 통과');
})().catch(e => { console.error('FAIL', e); process.exit(1); });
