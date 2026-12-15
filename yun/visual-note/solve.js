/* =========================================================
   Step-by-step self-check ("직접 풀기" mode)
   - expression parser (numbers, symbols c1, s23, L1 …, sin/cos in degrees)
   - check specs attached to practice / exam steps
   ========================================================= */
(function () {
  'use strict';
  const { mul, rx, ry, rz, tr, inv, app, R3, p3, rotK, unit, norm, atan2d, D } = M;
  const K = window.KIN;

  /* ---------------- expression parser ---------------- */
  const FUNCS = { sin: x => Math.sin(x * D), cos: x => Math.cos(x * D), tan: x => Math.tan(x * D), sqrt: Math.sqrt, abs: Math.abs };
  function normalize(s) {
    return String(s).replace(/[−–—]/g, '-').replace(/[·×]/g, '*').replace(/÷/g, '/').replace(/²/g, '^2').replace(/³/g, '^3')
      .replace(/√/g, 'sqrt').replace(/π/g, 'pi').replace(/°/g, '').replace(/,/g, '.').trim();
  }
  function tokenize(src, names) {
    const s = normalize(src), out = [];
    let i = 0;
    const known = names.slice().sort((a, b) => b.length - a.length);
    while (i < s.length) {
      const ch = s[i];
      if (/\s/.test(ch)) { i++; continue; }
      const mNum = s.slice(i).match(/^(\d+\.?\d*|\.\d+)(e[+-]?\d+)?/i);
      if (mNum) { out.push({ t: 'num', v: parseFloat(mNum[0]) }); i += mNum[0].length; continue; }
      if (/[A-Za-z_]/.test(ch)) {
        const word = s.slice(i).match(/^[A-Za-z_][A-Za-z0-9_]*/)[0];
        let w = word;
        while (w.length) {
          const hit = known.find(n => w.startsWith(n));
          if (!hit) throw new Error(`알 수 없는 기호 '${w}'`);
          out.push(FUNCS[hit] ? { t: 'fn', v: hit } : { t: 'id', v: hit });
          w = w.slice(hit.length);
        }
        i += word.length; continue;
      }
      if ('+-*/^()'.includes(ch)) { out.push({ t: ch }); i++; continue; }
      throw new Error(`알 수 없는 문자 '${ch}'`);
    }
    return out;
  }
  function parse(src, vars) {
    const names = Object.keys(FUNCS).concat(['pi'], vars || []);
    const tk = tokenize(src, names);
    if (!tk.length) throw new Error('비어 있음');
    let p = 0;
    const peek = () => tk[p], eat = t => { if (!tk[p] || tk[p].t !== t) throw new Error('식 형식 오류'); p++; };
    const startsPrimary = x => x && (x.t === 'num' || x.t === 'id' || x.t === 'fn' || x.t === '(');
    function expr() { let f = term(); while (peek() && (peek().t === '+' || peek().t === '-')) { const op = tk[p++].t, a = f, b = term(); f = op === '+' ? e => a(e) + b(e) : e => a(e) - b(e); } return f; }
    function term() {
      let f = unary();
      for (;;) {
        const x = peek();
        if (x && (x.t === '*' || x.t === '/')) { p++; const a = f, b = unary(); f = x.t === '*' ? e => a(e) * b(e) : e => a(e) / b(e); }
        else if (startsPrimary(x)) { const a = f, b = power(); f = e => a(e) * b(e); }
        else return f;
      }
    }
    function unary() { const x = peek(); if (x && (x.t === '-' || x.t === '+')) { p++; const a = unary(); return x.t === '-' ? e => -a(e) : a; } return power(); }
    function power() { const b = primary(); if (peek() && peek().t === '^') { p++; const ex = unary(); return e => Math.pow(b(e), ex(e)); } return b; }
    function primary() {
      const x = tk[p++];
      if (!x) throw new Error('식이 끝나지 않음');
      if (x.t === 'num') return () => x.v;
      if (x.t === 'id') return x.v === 'pi' ? () => Math.PI : e => { if (!(x.v in e)) throw new Error(`'${x.v}'는 이 칸에서 쓸 수 없음`); return e[x.v]; };
      if (x.t === 'fn') { eat('('); const a = expr(); eat(')'); const fn = FUNCS[x.v]; return e => fn(a(e)); }
      if (x.t === '(') { const a = expr(); eat(')'); return a; }
      throw new Error('식 형식 오류');
    }
    const f = expr();
    if (p !== tk.length) throw new Error('식 형식 오류');
    return f;
  }

  /* ---------------- symbol environments ---------------- */
  const rnd = (a, b) => a + Math.random() * (b - a);
  // angle symbols: c1, s1, …, c12, s12, c23, c123, …
  function angleEnv(n, extra) {
    const t = []; for (let i = 1; i <= n; i++) t[i] = rnd(-170, 170);
    const e = Object.assign({}, extra || {});
    e._t = t;
    const C = x => Math.cos(x * D), S = x => Math.sin(x * D);
    for (let i = 1; i <= n; i++) { e['c' + i] = C(t[i]); e['s' + i] = S(t[i]); e['t' + i] = t[i]; }
    for (let i = 1; i <= n; i++) for (let j = i + 1; j <= n; j++) {
      let sum = 0, key = ''; for (let k = i; k <= j; k++) { sum += t[k]; key += k; }
      e['c' + key] = C(sum); e['s' + key] = S(sum);
    }
    return e;
  }
  const angVars = n => { const v = []; for (let i = 1; i <= n; i++) v.push('c' + i, 's' + i, 't' + i); for (let i = 1; i <= n; i++) for (let j = i + 1; j <= n; j++) { let key = ''; for (let k = i; k <= j; k++) key += k; v.push('c' + key, 's' + key); } return v; };

  /* ---------------- spec helpers ---------------- */
  const num = (label, val, o) => Object.assign({ type: 'num', label, val, tol: 0.01 }, o || {});
  const ang = (label, val, o) => Object.assign({ type: 'num', label, val, tol: 0.3, unit: '°', mod: 360 }, o || {});
  const mat = (label, A, o) => Object.assign({ type: 'mat', label, val: A, tol: 0.005 }, o || {});
  const vec3 = (label, v, o) => mat(label, v.map(x => [x]), o);
  const set = (label, vals, o) => Object.assign({ type: 'set', label, val: vals, tol: 0.3, unit: '°', mod: 360 }, o || {});
  // symbolic matrix: fn(env) → numeric matrix ; env from sampler
  const sym = (label, rows, cols, fn, sampler, vars, o) => Object.assign({ type: 'sym', label, rows, cols, fn, sampler, vars }, o || {});
  const self = () => ({ self: true, prompt: '이 단계는 직접 작성(표·그림)하는 단계입니다. 종이에 작성한 뒤 <b>풀이 보기</b>로 비교하세요.', items: [] });
  const ck = (prompt, ...items) => ({ prompt, items });
  const sub = (T, a, b) => mul(inv(T[a]), T[b]);

  // generic D-H symbolic chain check: rows with fixed lengths; prismatic d from env
  function dhSampler(nRev, extra) { return () => angleEnv(nRev, typeof extra === 'function' ? extra() : extra); }
  function dhChain(rows, env, map) {
    // map: i → {th: env angle index | null, d: env key | null}
    const q = rows.map((r, i) => (r.type === 'P' ? env[map[i]] : env._t[map[i]]));
    return K.chainT(rows, q).Ts;
  }
  const r4 = T => T.map(r => r.slice());

  /* ---------------- hooks ---------------- */
  const byId = {}; window.COURSE.chapters.forEach(c => c.sections.forEach(s => byId[s.id] = s));
  function hook(id, fn) {
    const s = byId[id]; if (!s) return;
    const orig = s.build;
    s.build = P => { const b = orig(P); try { const m = fn(b, P); Object.keys(m).forEach(i => { if (b.steps[i]) b.steps[i].check = m[i]; }); } catch (e) { console.warn('solve hook', id, e); } return b; };
    s.solvable = true;
  }
  const symHint = list => `기호: ${list}. 곱은 * 또는 붙여 쓰기(예: c1c2, L1*c1). 관절각은 t1, t2 …로 cos(t1+t2-t4)처럼 써도 됩니다(도 단위).`;

  /* ===== Ch1 practice ===== */
  hook('c1-hw-cyl', (b, P) => {
    const al = atan2d(P.y, P.x), r = Math.hypot(P.x, P.y), l = P.z;
    const smp = () => { const a = rnd(-170, 170); return { r: rnd(1, 9), l: rnd(1, 9), ca: Math.cos(a * D), sa: Math.sin(a * D), _a: a }; };
    const V = ['r', 'l', 'ca', 'sa'], H = symHint('r, l, ca (= cos α), sa (= sin α)');
    const T = mul(tr(0, 0, l), rz(al), tr(r, 0, 0));
    return {
      1: ck('T₁ = Trans(x̂, r)를 4×4 행렬로 쓰시오.', sym('T₁', 4, 4, e => tr(e.r, 0, 0), smp, V, { hint: H })),
      2: ck('T₂ = Rot(ẑ, α)와 T₂T₁을 쓰시오.', sym('T₂', 4, 4, e => rz(e._a), smp, V, { hint: H }), sym('T₂T₁', 4, 4, e => mul(rz(e._a), tr(e.r, 0, 0)), smp, V, { hint: H })),
      3: ck('전체 변환 T = T₃T₂T₁을 쓰시오.', sym('T', 4, 4, e => mul(tr(0, 0, e.l), rz(e._a), tr(e.r, 0, 0)), smp, V, { hint: H })),
      4: ck('손 원점을 목표 위치에 놓는 관절 변수를 구하시오 (r > 0).', ang('α', al), num('r', r), num('l', l)),
      5: ck('관절 변수를 넣은 T를 숫자로 쓰시오.', mat('T', r4(T))),
      6: ck('방향을 원래 좌표계와 같게 만든 최종 T를 쓰시오.', mat('T_final', r4(mul(T, rz(-al)))))
    };
  });
  hook('c1-hw-rpy', (b, P) => {
    const r = P.R, cb = Math.hypot(r[0][0], r[1][0]);
    return {
      1: ck('β를 구하시오 (−90° < β < 90°).', ang('β', atan2d(-r[2][0], cb))),
      2: ck('α를 구하시오.', ang('α', atan2d(r[1][0], r[0][0]))),
      3: ck('γ를 구하시오.', ang('γ', atan2d(r[2][1], r[2][2])))
    };
  });
  hook('c1-hw-chain', (b, P) => {
    const TEH = inv(P.THE), TH5 = inv(P.T5H), TEO = mul(TEH, TH5, P.T5C, P.TCO);
    return {
      1: self(),
      2: ck('필요한 역변환 두 개를 구하시오.', mat('ᴱ_HT', r4(TEH)), mat('ᴴ_5T', r4(TH5))),
      3: ck('ᴱ_OT를 구하시오.', mat('ᴱ_OT', r4(TEO)))
    };
  });
  hook('c1-hw-screw', (b, P) => {
    const k = P.k, kh = unit(k), th = P.adv / P.lead * 360;
    return {
      1: ck('보조각 α, β를 구하시오.', ang('α', atan2d(k[1], k[0])), ang('β', atan2d(Math.hypot(k[0], k[1]), k[2]))),
      2: ck('단위벡터 k̂를 구하시오.', vec3('k̂', kh)),
      3: ck('회전각 θ를 구하시오.', ang('θ', th)),
      4: ck('회전행렬 R_k,θ를 구하시오.', mat('R', R3(rotK(kh, th))))
    };
  });

  /* ===== Ch2 practice ===== */
  hook('c2-hw-3dof', (b, P) => {
    const L1 = 0.35, L2 = 0.25, Dd = 0.05;
    const rows = [{ al: 0, a: 0, d: 0, th: 0, type: 'R' }, { al: 90, a: L1, d: Dd, th: 0, type: 'R' }, { al: 0, a: L2, d: 0, th: 0, type: 'R' }];
    const env = () => angleEnv(3, { L1, L2, D: Dd });
    const V = angVars(3).concat(['L1', 'L2', 'D']), H = symHint('c1, s1, c2, s2, c3, s3, c23, s23, L1, L2, D');
    const Tq = e => dhChain(rows, e, [1, 2, 3]);
    const cd = b.calcData;
    return {
      2: self(),
      3: ck('⁰₁T를 쓰시오.', sym('⁰₁T', 4, 4, e => Tq(e)[1], env, V, { hint: H })),
      4: ck('¹₂T를 쓰시오.', sym('¹₂T', 4, 4, e => sub(Tq(e), 1, 2), env, V, { hint: H })),
      5: ck('²₃T를 쓰시오.', sym('²₃T', 4, 4, e => sub(Tq(e), 2, 3), env, V, { hint: H })),
      6: ck('⁰₂T = ⁰₁T ¹₂T를 쓰시오.', sym('⁰₂T', 4, 4, e => Tq(e)[2], env, V, { hint: H })),
      7: ck('⁰₃T를 쓰시오.', sym('⁰₃T', 4, 4, e => Tq(e)[3], env, V, { hint: H })),
      8: ck('θ₂를 구하시오 (c₂ > 0).', ang('θ₂', cd.t2)),
      9: ck('θ₁을 구하시오.', ang('θ₁', cd.t1n)),
      10: ck('θ₃을 구하시오.', ang('θ₃', cd.t3))
    };
  });
  hook('c2-hw-scara', (b, P) => {
    const L1 = 0.6, L2 = 0.5;
    const rows = [{ al: 0, a: 0, d: 0, th: 0, type: 'R' }, { al: 0, a: L1, d: 0, th: 0, type: 'R' }, { al: 180, a: L2, d: 0, th: 0, type: 'P' }, { al: 0, a: 0, d: 0, th: 0, type: 'R' }];
    const env = () => { const e = angleEnv(4, { L1, L2, d3: rnd(0.05, 0.5) }); return e; };
    const V = angVars(4).concat(['L1', 'L2', 'd3']), H = symHint('c1, s1, c2, s2, c12, s12, c4, s4, L1, L2, d3');
    const Tq = e => dhChain(rows, e, [1, 2, 'd3', 4]);
    const Tn = K.chainT(rows, [P.t1, P.t2, P.d3, P.t4]).Ts;
    return {
      1: self(),
      2: ck('⁰₁T를 쓰시오.', sym('⁰₁T', 4, 4, e => Tq(e)[1], env, V, { hint: H })),
      3: ck('¹₂T를 쓰시오.', sym('¹₂T', 4, 4, e => sub(Tq(e), 1, 2), env, V, { hint: H })),
      4: ck('²₃T를 쓰시오.', sym('²₃T', 4, 4, e => sub(Tq(e), 2, 3), env, V, { hint: H })),
      5: ck('³₄T를 쓰시오.', sym('³₄T', 4, 4, e => sub(Tq(e), 3, 4), env, V, { hint: H })),
      6: ck('⁰₂T와 ⁰₃T를 쓰시오.', sym('⁰₂T', 4, 4, e => Tq(e)[2], env, V, { hint: H }), sym('⁰₃T', 4, 4, e => Tq(e)[3], env, V, { hint: H })),
      7: ck('주어진 관절값에서 ⁰₄T를 숫자로 쓰시오.', mat('⁰₄T', r4(Tn[4])))
    };
  });

  /* ===== Ch3 practice ===== */
  hook('c3-hw-pieper', (b, P) => {
    const { Pt, sol, g } = b.calcData;
    return {
      1: ck('r과 a, b, c를 구하고, θ₃ 후보 두 개를 구하시오 (순서 무관).', num('r', sol.rr, { tol: 0.001 }), num('a', sol.A, { tol: 0.001 }), num('b', sol.B, { tol: 0.001 }), num('c', sol.C, { tol: 0.001 }), set('θ₃ 후보', [sol.cands[0].t3, sol.cands[1].t3])),
      2: ck('θ₁을 구하시오.', ang('θ₁', g.t1)),
      3: ck('조건을 만족하는 θ₂를 구하시오.', ang('θ₂', g.t2)),
      4: ck('⁰₃R과 ³₆R을 구하시오.', mat('⁰₃R', g.R03), mat('³₆R', g.R36)),
      5: ck('θ₄, θ₅, θ₆을 구하시오.', ang('θ₄', g.t4), ang('θ₅', g.t5), ang('θ₆', g.t6))
    };
  });
  hook('c3-hw-3r', (b, P) => {
    const l1 = 1.2, l2 = 1.0, c2 = (P.x * P.x + P.y * P.y - l1 * l1 - l2 * l2) / (2 * l1 * l2), s2 = Math.sqrt(Math.max(0, 1 - c2 * c2));
    const t2 = atan2d(s2, c2), t1 = atan2d(P.y, P.x) - atan2d(l2 * s2, l1 + l2 * c2), t3 = P.phi - t1 - t2;
    return {
      1: ck('c₂와 θ₂를 구하시오 (θ₂ > 0).', num('c₂', c2, { tol: 0.002 }), ang('θ₂', t2)),
      2: ck('θ₁을 구하시오.', ang('θ₁', t1)),
      3: ck('θ₃을 구하시오.', ang('θ₃', t3))
    };
  });

  /* ===== Ch4 practice (HW3) ===== */
  hook('c4-hw-rp', (b, P) => {
    const env = () => angleEnv(1, { d2: rnd(0.1, 1), td1: rnd(-1, 1), dd2: rnd(-1, 1) });
    const V = angVars(1).concat(['d2', 'td1', 'dd2']), H = symHint('c1, s1, d2, td1 (= θ̇₁), dd2 (= ḋ₂)');
    const v0 = e => [[-e.d2 * e.s1 * e.td1 + e.c1 * e.dd2], [e.d2 * e.c1 * e.td1 + e.s1 * e.dd2]];
    const { r, sp } = b.calcData;
    return {
      1: ck('¹₂R(숫자)과 ¹P₂(기호)를 쓰시오.', mat('¹₂R', [[0, 0, 1], [1, 0, 0], [0, 1, 0]]), sym('¹P₂', 3, 1, e => [[e.d2], [0], [0]], env, V, { hint: H })),
      2: ck('¹ω₁과 ¹v₁을 쓰시오.', sym('¹ω₁', 3, 1, e => [[0], [0], [e.td1]], env, V, { hint: H }), sym('¹v₁', 3, 1, () => [[0], [0], [0]], env, V, { hint: H })),
      3: ck('²ω₂와 ²v₂를 쓰시오.', sym('²ω₂', 3, 1, e => [[0], [e.td1], [0]], env, V, { hint: H }), sym('²v₂', 3, 1, e => [[e.d2 * e.td1], [0], [e.dd2]], env, V, { hint: H })),
      4: ck('⁰v₂의 x, y 성분과 ⁰J를 쓰시오.', sym('⁰v₂', 2, 1, v0, env, V, { hint: H }), sym('⁰J', 2, 2, e => [[-e.d2 * e.s1, e.c1], [e.d2 * e.c1, e.s1]], env, V, { hint: H })),
      5: ck('⁰P₂의 x, y 성분을 쓰고, 편미분으로 ⁰J를 만드시오.', sym('⁰P₂', 2, 1, e => [[e.d2 * e.c1], [e.d2 * e.s1]], env, V, { hint: H }), sym('⁰J = ∂P/∂(θ₁, d₂)', 2, 2, e => [[-e.d2 * e.s1, e.c1], [e.d2 * e.c1, e.s1]], env, V, { hint: H })),
      6: ck('⁰v₂(숫자)와 크기를 구하시오.', mat('⁰v₂', r.v0.map(x => [x]), { tol: 0.0006 }), num('|⁰v₂|', sp, { tol: 0.0006 }))
    };
  });
  hook('c4-hw-3r', (b, P) => {
    const env = () => angleEnv(3, { L1: 0.4, L2: 0.3, L3: 0.1, td1: rnd(-1, 1), td2: rnd(-1, 1), td3: rnd(-1, 1), fx: rnd(-5, 5), fy: rnd(-5, 5), nz: rnd(-2, 2) });
    const V = angVars(3).concat(['L1', 'L2', 'L3', 'td1', 'td2', 'td3', 'fx', 'fy', 'nz']);
    const H = symHint('c2, s2, c3, s3, c23, s23, L1, L2, L3, td1 td2 td3 (= θ̇ᵢ), fx, fy, nz');
    const J = e => [[e.L1 * e.s23 + e.L2 * e.s3, e.L2 * e.s3, 0], [e.L1 * e.c23 + e.L2 * e.c3 + e.L3, e.L2 * e.c3 + e.L3, e.L3], [1, 1, 1]];
    const Jt = e => { const A = J(e); return [0, 1, 2].map(i => [0, 1, 2].map(j => A[j][i])); };
    const t12 = e => e.td1 + e.td2, t123 = e => e.td1 + e.td2 + e.td3;
    const tau = e => { const A = Jt(e); return A.map(r => r[0] * e.fx + r[1] * e.fy + r[2] * e.nz); };
    const { rates } = b.calcData;
    const rm = (w, i) => mat(`Θ̇ (θ₂ = ${P.ths[i]}°)`, w.map(x => [x]), { tol: Math.max(0.005, Math.max(...w.map(Math.abs)) * 0.003) });
    return {
      1: ck('²ω₂와 ²v₂를 쓰시오.', sym('²ω₂', 3, 1, e => [[0], [0], [t12(e)]], env, V, { hint: H }), sym('²v₂', 3, 1, e => [[e.L1 * e.s2 * e.td1], [e.L1 * e.c2 * e.td1], [0]], env, V, { hint: H })),
      2: ck('³ω₃와 ³v₃를 쓰시오.', sym('³ω₃', 3, 1, e => [[0], [0], [t123(e)]], env, V, { hint: H }), sym('³v₃', 3, 1, e => [[e.L1 * e.s23 * e.td1 + e.L2 * e.s3 * t12(e)], [e.L1 * e.c23 * e.td1 + e.L2 * e.c3 * t12(e)], [0]], env, V, { hint: H })),
      3: ck('ᵀJ(Θ)를 쓰시오 (행: vx, vy, ωz).', sym('ᵀJ', 3, 3, J, env, V, { hint: H })),
      4: ck('τ₃를 쓰시오.', sym('τ₃', 1, 1, e => [[tau(e)[2]]], env, V, { hint: H })),
      5: ck('τ₂를 쓰시오.', sym('τ₂', 1, 1, e => [[tau(e)[1]]], env, V, { hint: H })),
      6: ck('τ₁과 행렬 A(Θ)를 쓰시오.', sym('τ₁', 1, 1, e => [[tau(e)[0]]], env, V, { hint: H }), sym('A', 3, 3, Jt, env, V, { hint: H })),
      7: self(),
      8: ck('det ᵀJ를 간단히 쓰고, 특이점이 되는 θ₂를 모두 구하시오.', sym('det J', 1, 1, e => [[e.L1 * e.L2 * e.s2]], env, V, { hint: H }), set('θ₂', [0, 180])),
      9: ck('각 θ₂에서 Θ̇ = J⁻¹v를 구하시오.', ...rates.map(rm))
    };
  });
  hook('c4-hw-sensor', (b, P) => {
    const { Pv, tN, Tf } = b.calcData;
    const T4 = [[1, 0, 0, Pv[0]], [0, 1, 0, Pv[1]], [0, 0, 1, Pv[2]], [0, 0, 0, 1]];
    return {
      1: ck('ᵀ_ST를 구하시오.', mat('ᵀ_ST', T4)),
      2: ck('ᵀ_ST_f (6×6)를 쓰시오.', mat('T_f', Tf)),
      3: ck('ᵀF와 ᵀN을 구하시오.', vec3('ᵀF', P.F, { tol: 0.002 }), vec3('ᵀN', tN, { tol: 0.002 })),
      4: self()
    };
  });

  /* ===== Ch5 practice ===== */
  hook('c5-hw-cubic', (b, P) => {
    const { a, v } = b.calcData, cb = window.TRAJ.cubic(P.t0, P.tf, P.T);
    return {
      1: ck('a₀, a₁, a₂, a₃를 구하시오.', num('a₀', a[0]), num('a₁', a[1]), num('a₂', a[2], { tol: 0.002 }), num('a₃', a[3], { tol: 0.002 })),
      2: ck(`t = ${P.tq} s에서 θ, θ̇, θ̈를 구하시오.`, num('θ', v[0], { tol: 0.02 }), num('θ̇', v[1], { tol: 0.02 }), num('θ̈', v[2], { tol: 0.02 })),
      3: ck('최대 속도의 시각, 최대 속도, 시작 가속도를 구하시오.', num('t', P.T / 2, { tol: 0.002 }), num('θ̇max', cb.ev(P.T / 2)[1], { tol: 0.02 }), num('θ̈(0)', 2 * a[2], { tol: 0.02 }))
    };
  });
  hook('c5-hw-lpb', (b, P) => {
    const { lp, vq } = b.calcData;
    return {
      1: ck('최소 가속도를 구하시오.', num('θ̈min', lp.Amin, { tol: 0.02 })),
      2: ck('t_b를 구하시오.', num('t_b', lp.tb, { tol: 0.002 })),
      3: ck('θ_b와 직선 속도를 구하시오.', num('θ_b', lp.thb, { tol: 0.02 }), num('θ̇lin', lp.V, { tol: 0.02 })),
      4: ck('그 시각의 θ를 구하시오.', num('θ', vq[0], { tol: 0.02 }))
    };
  });
  hook('c5-hw-via', (b, P) => {
    const { r } = b.calcData, t = { tol: 0.002 }, w = { tol: 0.02 };
    return {
      1: ck('θ̈₁, t₁, θ̇₁₂를 구하시오.', num('θ̈₁', r.acc[0]), num('t₁', r.tb[0], t), num('θ̇₁₂', r.vel[0], w)),
      2: ck('θ̇₂₃를 구하시오.', num('θ̇₂₃', r.vel[1], w)),
      3: ck('θ̈₄, t₄, θ̇₃₄를 구하시오.', num('θ̈₄', r.acc[3]), num('t₄', r.tb[3], t), num('θ̇₃₄', r.vel[2], w)),
      4: ck('θ̈₂, t₂, θ̈₃, t₃를 구하시오.', num('θ̈₂', r.acc[1]), num('t₂', r.tb[1], t), num('θ̈₃', r.acc[2]), num('t₃', r.tb[2], t)),
      5: ck('t₁₂, t₂₃, t₃₄를 구하시오.', num('t₁₂', r.lin[0], t), num('t₂₃', r.lin[1], t), num('t₃₄', r.lin[2], t))
    };
  });


  /* ===== HW2 official & expected exam problems ===== */
  const think = q => ({ self: true, prompt: q + '<br><span class="sv-hint">종이에 직접 써 본 뒤 <b>풀이 보기</b>로 비교하세요.</span>', items: [] });
  const deg = { unit: '°', tol: 0.2 };
  hook('c2-hw2-p2', () => ({
    1: think('프레임 {0}~{3}을 붙이고 D-H 표를 작성하시오.'),
    2: think('⁰₁T, ¹₂T, ²₃T를 쓰시오.'),
    3: think('⁰₃T를 계산하고, θ₃가 위치에 나타나지 않는 이유를 설명하시오.'),
    4: ck('θ₁을 구하시오.', num('θ₁', 30.01, deg)),
    5: ck('θ₂를 구하시오.', num('θ₂', 60.07, { unit: '°', tol: 0.3 })),
    6: ck('θ₃를 구하시오 (θ₂ = 60°로 계산).', num('θ₃', -20, deg))
  }));
  hook('c3-hw2-p3', () => ({
    1: ck('θ₃의 후보를 모두 구하시오.', set('θ₃', [0, 36.87])),
    2: ck('제한을 만족하는 θ₂를 구하시오.', num('θ₂', 0, deg)),
    3: ck('θ₁을 구하시오.', num('θ₁', 30, deg)),
    4: ck('³₆R을 구하시오.', mat('³₆R', [[0.8660, 0.5, 0], [0, 0, -1], [-0.5, 0.8660, 0]], { tol: 0.002 })),
    5: ck('θ₄, θ₅, θ₆을 구하시오.', num('θ₄', -90, deg), num('θ₅', 90, deg), num('θ₆', 60, deg))
  }));
  hook('e-hw1-1', () => ({
    1: ck('r, α, l을 구하시오.', num('r', 0.6, { unit: 'm', tol: 0.002 }), num('α', 120, deg), num('l', 0.8, { unit: 'm', tol: 0.002 })),
    2: think('세 관절 변수가 각각 공구 위치의 어떤 양을 정하는지 쓰고, "원통형"인 이유를 설명하시오.'),
    3: ck('회전을 먼저 하면 공구 위치 (x, y, z)는? 순서가 왜 중요한지도 생각해 보세요.', vec3('위치', [0.6, 0, 0.8], { tol: 0.002 }))
  }));
  hook('e-hw1-2', () => ({
    1: ck('θ = 30°일 때 ᴬ_BR의 첫째 열을 구하고, 열이 무엇을 뜻하는지 생각해 보세요.', vec3('1열', [0.866, 0.5, 0], { tol: 0.002 })),
    2: ck('ᴬv̂를 구하시오.', vec3('ᴬv̂', [0.866, 0.5, 0], { tol: 0.002 })),
    3: think('열의 의미만으로 RᵀR = I임을 설명하시오.')
  }));
  hook('e-hw1-3', () => ({
    1: ck('γ, β, α를 구하시오.', num('γ', 20, deg), num('β', 30, deg), num('α', 60, deg)),
    2: think('같은 행렬이 Z-Y-X 오일러각이기도 한 이유를 설명하시오.'),
    3: think('β = 90°에서 γ, α를 따로 구할 수 없음을 보이고, 물리적 의미를 설명하시오.')
  }));
  hook('e-hw1-4', () => ({
    1: ck('ᴬ_CT를 구하시오.', mat('ᴬ_CT', [[0, 0, 1, 1], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1]], { tol: 0.002 })),
    2: ck('ᴬ_CT에서 {C} 원점 위치와 Ẑ_C 방향을 읽으시오.', vec3('P_CORG', [1, 0, 0]), vec3('Ẑ_C', [1, 0, 0])),
    3: ck('ᴬQ를 구하시오.', vec3('ᴬQ', [2, 0, 0]))
  }));
  hook('e-hw1-5', () => ({
    1: ck('⁵P와 ᴱP를 구하시오.', vec3('⁵P', [0, 0.02, 0.45], { tol: 0.002 }), vec3('ᴱP', [0, 0.02, 0.3], { tol: 0.002 })),
    2: ck('전진 거리와 옆 오차를 구하시오.', num('전진', 0.3, { unit: 'm', tol: 0.002 }), num('옆 오차', 0.02, { unit: 'm', tol: 0.002 })),
    3: think('이 계산에 관절각이 필요 없는 이유를 설명하시오.')
  }));
  hook('e-hw1-6', () => ({
    1: think('조이려면 +θ와 −θ 중 무엇인지 오른손 법칙으로 설명하시오.'),
    2: ck('120° 회전행렬과 그 트레이스를 구하시오.', mat('R', [[0.1667, -0.2440, 0.9553], [0.9107, -0.3333, -0.2440], [0.3780, 0.9107, 0.1667]], { tol: 0.002 }), num('trace', 0, { tol: 0.002 })),
    3: ck('2.5바퀴 후 변위 (mm)를 구하시오.', vec3('Δ', [2.5, 1.25, 2.5], { tol: 0.01 }))
  }));
  hook('e-hw2-1', () => ({
    1: think('a₂, d₃, d₄가 각각 무엇을 재는지 관절축 기준으로 쓰시오.'),
    2: think('각 관절에서 변수인 파라미터와 상수인 파라미터를 구분하고 이유를 쓰시오.'),
    3: ck('Θ = 0에서 손목점 ⁰P₄를 구하시오. d₃ = 0이면 무엇이 달라지는지도 생각해 보세요.', vec3('⁰P₄', [0.4521, 0.15, -0.4318], { tol: 0.002 }))
  }));
  hook('e-hw2-2', () => ({
    1: ck('θ₁, θ₂를 구하시오. 해가 하나뿐인 이유도 생각해 보세요.', num('θ₁', 60, deg), num('θ₂', 30, deg)),
    2: ck('P₂에 대해 (r − L₁)² + z²를 계산하시오 (도달 가능하면 0.09).', num('값', 0.1092, { tol: 0.001 })),
    3: think('θ₃의 역할과 P₂에 도움이 안 되는 이유를 설명하시오.')
  }));
  hook('e-hw2-3', () => ({
    1: think('손목 축이 한 점에서 만나면 위치만으로 θ₁~θ₃를 풀 수 있는 이유를 설명하시오.'),
    2: ck('새 θ₄, θ₅, θ₆을 구하시오.', num('θ₄', -90, deg), num('θ₅', 90, deg), num('θ₆', 150, deg)),
    3: think('θ₅ = 0이면 θ₄, θ₆을 따로 정할 수 없는 이유를 설명하시오.')
  }));
  hook('e-hw3-1', () => ({
    1: ck('θ₁ = 30°, d₂ = 0.5에서 ⁰J를 숫자로 쓰고, 각 열의 의미를 생각해 보세요.', mat('⁰J', [[-0.25, 0.866], [0.433, 0.5]], { tol: 0.002 })),
    2: ck('det J를 구하시오 (θ₁ = 30°, d₂ = 0.5).', num('det J', -0.5, { tol: 0.002 })),
    3: ck('θ̇₁, ḋ₂를 구하시오.', num('θ̇₁', 0.3464, { unit: 'rad/s', tol: 0.002 }), num('ḋ₂', 0.1, { unit: 'm/s', tol: 0.002 }))
  }));
  hook('e-hw3-2', () => ({
    1: ck('τ를 구하시오.', vec3('τ', [7.598, 3.598, 1.0], { tol: 0.01 })),
    2: think('각 τᵢ가 힘 × 지렛대 팔임을 보이고 가장 힘든 관절을 설명하시오.'),
    3: ck('Θ = 0, 팔 방향 힘일 때 τ를 구하시오.', vec3('τ', [0, 0, 0], { tol: 0.01 }))
  }));
  hook('e-hw3-3', () => ({
    1: ck('ᵀF, ᵀN을 구하시오.', vec3('ᵀF', [-8, 0, 0], { tol: 0.01 }), vec3('ᵀN', [0, 0, 0], { tol: 0.01 })),
    2: think('힘 성분은 바뀌고 모멘트는 사라진 이유를 설명하시오.'),
    3: ck('접촉 위치 h를 구하시오.', num('h', 0.15, { unit: 'm', tol: 0.002 }))
  }));
  hook('e-ch6-1', () => ({
    1: ck('관절 기준 I_zz를 구하시오.', num('I_zz', 0.24, { unit: 'kg·m²', tol: 0.002 })),
    2: ck('전체 관성과 필요한 토크를 구하시오.', num('I_tot', 0.6, { unit: 'kg·m²', tol: 0.002 }), num('τ', 3, { unit: 'N·m', tol: 0.01 })),
    3: think('베이스 쪽 모터가 더 커야 하는 이유를 설명하시오.')
  }));
  hook('e-ch6-2', () => ({
    1: ck('V, G, τ를 구하시오.', vec3('V', [0, 0.8], { tol: 0.01 }), vec3('G', [29.43, 0], { tol: 0.02 }), vec3('τ', [29.43, 0.8], { tol: 0.02 })),
    2: ck('θ̇₁이 2배가 되면 τ₂는? 원인도 설명해 보세요.', num('τ₂', 3.2, { unit: 'N·m', tol: 0.01 })),
    3: think('원심력 항과 코리올리 항을 구분하고, G₁이 큰 이유를 설명하시오.')
  }));
  hook('e-ch6-3', () => ({
    1: think('k₂, u₂를 쓰고 라그랑주 방정식으로 f₂를 유도하시오.'),
    2: ck('θ₁ = 0°일 때 f₂를 구하시오. 부호의 의미도 생각해 보세요.', num('f₂', -2, { unit: 'N', tol: 0.01 })),
    3: ck('θ₁ = 90°일 때 f₂를 구하시오.', num('f₂', 7.81, { unit: 'N', tol: 0.01 })),
    4: think('d₂를 늘이면 관절 1을 가속하기 어려워지는 이유를 τ₁에서 설명하시오.')
  }));


  /* ===== 기말 대비 ===== */
  const v2 = (label, v, tol) => vec3(label, v, { tol: tol || 0.005 });
  hook('x-hw4-1', () => ({
    1: ck('t = 2 s의 Θ, Θ̇ (rad, rad/s)를 구하시오.', v2('Θ', [Math.PI / 4, Math.PI / 2], 0.002), v2('Θ̇', [Math.PI / 16, Math.PI / 8], 0.002)),
    2: ck('t = 2 s의 ⁰J와 ⁰v를 구하시오.', mat('⁰J', [[-2.1213, -1.4142], [-0.7071, -1.4142]], { tol: 0.003 }), v2('⁰v', [-0.9719, -0.6942], 0.003)),
    3: think('궤적이 특이점을 지나는지 판정하고 근거를 쓰시오.'),
    4: ck('필요한 토크를 구하시오.', v2('τ_F', [3, 2], 0.01), v2('G', [6.937, -13.873], 0.02), v2('τ', [9.937, -11.873], 0.02))
  }));
  hook('x-hw4-2', () => ({
    1: think('바깥쪽 반복으로 ¹v̇_C1, ²v̇₂, ²v̇_C2를 기호로 쓰시오.'),
    2: think('안쪽 반복으로 τ₁, τ₂의 닫힌 식을 쓰시오.'),
    3: ck('정지 자세 유지에 필요한 토크를 구하시오.', num('τ₁', 100.33, { unit: 'N·m', tol: 0.05 }), num('τ₂', 48.22, { unit: 'N·m', tol: 0.05 })),
    4: ck('t = 2 s의 θ̇₁, θ̈₁을 구하시오.', num('θ̇₁', -0.9093, { tol: 0.002 }), num('θ̈₁', 0.4161, { tol: 0.002 })),
    5: ck('¹v̇_C1과 ²v̇_C2를 구하시오.', v2('¹v̇_C1', [-4.792, 9.389, 0], 0.01), v2('²v̇_C2', [10.515, 1.283, 0], 0.01)),
    6: ck('τ₁, τ₂를 구하시오.', num('τ₁', 30.37, { unit: 'N·m', tol: 0.03 }), num('τ₂', 2.566, { unit: 'N·m', tol: 0.02 }))
  }));
  hook('x-ne-drill', b => {
    const { r, c } = b.calcData;
    return {
      1: ck('¹v̇_C1과 ¹F₁을 구하시오.', v2('¹v̇_C1', r.vc1, 0.01), v2('¹F₁', r.F1, 0.02)),
      2: ck('²v̇₂와 ²v̇_C2를 구하시오.', v2('²v̇₂', r.vd2, 0.01), v2('²v̇_C2', r.vc2, 0.01)),
      3: ck('τ₂, τ₁을 구하시오.', num('τ₂', r.tau[1], { tol: 0.02 }), num('τ₁', r.tau[0], { tol: 0.03 })),
      4: ck('닫힌 식의 세 성분(τ₁ 기준)을 구하시오.', num('θ̈ 항', c.Ma[0], { tol: 0.02 }), num('θ̇ 항', c.V[0], { tol: 0.02 }), num('g 항', c.G[0], { tol: 0.02 }))
    };
  });
  hook('f-1', b => {
    const { q, qd, qdd, r, c, cH } = b.calcData;
    return {
      1: ck('t = 0.5 s의 Θ, Θ̇, Θ̈와 θ₁+θ₂를 구하시오. 링크 2에 무슨 일이 일어나는지도 쓰세요.', v2('Θ', q, 0.002), v2('Θ̇', qd, 0.002), v2('Θ̈', qdd, 0.002), num('θ₁+θ₂', Math.PI / 2, { tol: 0.002 })),
      2: ck('²ω₂의 z 성분과 ²v̇_C2를 구하시오.', num('ω₂,z', 0, { tol: 0.002 }), v2('²v̇_C2', r.vc2, 0.01)),
      3: ck('τ₂, τ₁을 구하시오.', num('τ₂', r.tau[1], { unit: 'N·m', tol: 0.02 }), num('τ₁', r.tau[0], { unit: 'N·m', tol: 0.03 })),
      4: ck('τ₁의 세 성분과 t_f = 1 s일 때의 τ₁을 구하시오. 무엇이 몇 배 되는지 설명해 보세요.', num('θ̈ 항', c.Ma[0], { tol: 0.02 }), num('θ̇ 항', c.V[0], { tol: 0.02 }), num('g 항', c.G[0], { tol: 0.02 }), num('τ₁ (t_f = 1)', cH.tau[0], { tol: 0.05 }))
    };
  });
  hook('f-2', b => {
    const { q, qd, Jm, v, G } = b.calcData;
    return {
      1: ck('t = 1 s의 Θ, Θ̇와 det J를 구하시오.', v2('Θ', q, 0.002), v2('Θ̇', qd, 0.002), num('det J', 0, { tol: 0.002 })),
      2: ck('⁰J와 ⁰v를 구하시오. 왜 팔에 수직인지 설명해 보세요.', mat('⁰J', Jm, { tol: 0.003 }), v2('⁰v', v, 0.003)),
      3: think('관절 공간 궤적은 문제없이 지나가는데 직교 공간 직선 명령은 왜 문제인지 설명하시오.'),
      4: ck('(i), (ii)의 토크를 구하시오.', v2('τ (i)', G, 0.02), v2('τ (ii)', [G[0] + 20, G[1] + 10], 0.02))
    };
  });
  hook('f-3', b => {
    const { r0, r1, rFast } = b.calcData;
    return {
      1: ck('m₁′, m₂′와 t = 0의 θ̈₁, t = 1의 θ̇₁을 구하시오.', num("m₁′", 2.5, { tol: 0.01 }), num("m₂′", 2.5, { tol: 0.01 }), num('θ̈₁(0)', 2.3562, { tol: 0.002 }), num('θ̇₁(1)', 1.1781, { tol: 0.002 })),
      2: ck('t = 0의 τ₁, τ₂를 구하시오.', num('τ₁', r0.tau[0], { unit: 'N·m', tol: 0.05 }), num('τ₂', r0.tau[1], { unit: 'N·m', tol: 0.03 })),
      3: ck('t = 1 s의 τ₂와 그중 원심 항을 구하시오.', num('원심 항', r1.V[1], { tol: 0.01 }), num('τ₂', r1.tau[1], { unit: 'N·m', tol: 0.03 })),
      4: ck('t_f = 1 s일 때 출발 순간 τ₁을 구하고, 모터 판정을 설명하시오.', num('τ₁', rFast.tau[0], { unit: 'N·m', tol: 0.05 }))
    };
  });

  hook('m-1', b => {
    const { Jm, det, qd, tau, Pj } = b.calcData;
    return {
      1: ck('⁰J의 네 성분과 det J를 구하시오.', num('J₁₁', Jm[0][0]), num('J₁₂', Jm[0][1]), num('J₂₁', Jm[1][0]), num('J₂₂', Jm[1][1]), num('det J', det)),
      2: ck('끝점이 아래로 0.2 m/s 움직이는 관절 속도를 구하시오.', num('θ̇₁', qd[0], { unit: 'rad/s', tol: 0.002 }), num('θ̇₂', qd[1], { unit: 'rad/s', tol: 0.002 })),
      3: ck('20 N으로 누를 때의 관절 토크를 구하시오.', num('τ₁', tau[0], { unit: 'N·m', tol: 0.02 }), num('τ₂', tau[1], { unit: 'N·m', tol: 0.02 })),
      4: ck('관절 일률 τᵀΘ̇를 구하시오.', num('τᵀΘ̇', Pj, { unit: 'W', tol: 0.02 }))
    };
  });
  hook('m-2', b => {
    const { cu, lp, tCu, tLp } = b.calcData;
    return {
      1: ck('a₂, a₃와 최대 속도·가속도를 구하시오.', num('a₂', cu.a[2]), num('a₃', cu.a[3]), num('θ̇max', 30, { unit: '°/s', tol: 0.05 }), num('|θ̈|max', 40, { unit: '°/s²', tol: 0.05 })),
      2: ck('LPB의 t_b, θ_b, 직선 속도를 구하시오.', num('t_b', lp.tb, { unit: 's', tol: 0.002 }), num('θ_b', lp.thb, { unit: '°', tol: 0.02 }), num('θ̇lin', lp.V, { unit: '°/s', tol: 0.02 })),
      3: ck('t = 0.5 s에서 두 궤적의 θ를 구하시오.', num('θ (3차식)', cu.ev(0.5)[0], { unit: '°', tol: 0.01 }), num('θ (LPB)', lp.ev(0.5)[0], { unit: '°', tol: 0.01 })),
      4: ck('두 궤적의 최단 t_f를 구하시오.', num('t_f (3차식)', tCu, { unit: 's', tol: 0.005 }), num('t_f (LPB)', tLp, { unit: 's', tol: 0.005 }))
    };
  });
  hook('m-3', b => {
    const { qd, r, rs, tfc } = b.calcData;
    return {
      1: ck('t = 1 s의 θ̇₂, θ̈₂를 구하시오.', num('θ̇₂', qd[1], { unit: 'rad/s', tol: 0.002 }), num('θ̈₂', 0, { unit: 'rad/s²', tol: 0.002 })),
      2: ck('¹v̇_C1, ²v̇_C2의 성분을 구하시오.', num('¹v̇_C1,y', r.vc1[1], { tol: 0.01 }), num('²v̇_C2,x', r.vc2[0], { tol: 0.01 }), num('²v̇_C2,y', r.vc2[1], { tol: 0.01 })),
      3: ck('τ₂와 τ₁을 구하시오.', num('τ₂', r.tau[1], { unit: 'N·m', tol: 0.02 }), num('τ₁', r.tau[0], { unit: 'N·m', tol: 0.02 })),
      4: ck('정지 유지 토크와, 관절 2에 힘이 0이 되는 t_f를 구하시오.', num('τ₁ 정지', rs.tau[0], { unit: 'N·m', tol: 0.02 }), num('t_f*', tfc, { unit: 's', tol: 0.005 }))
    };
  });

  hook('n-1', b => {
    const { J, det, tau, F1, tau1 } = b.calcData;
    return {
      1: ck('θ₁ = 30°, d₂ = 0.5에서 ⁰J 성분과 det J를 구하시오.', num('J₁₁', J[0][0]), num('J₁₂', J[0][1]), num('J₂₁', J[1][0]), num('J₂₂', J[1][1]), num('det J', det)),
      2: ck('관절 몫 τ = (τ₁, f₂)를 구하시오.', num('τ₁', tau[0], { unit: 'N·m', tol: 0.02 }), num('f₂', tau[1], { unit: 'N', tol: 0.02 })),
      3: ck('¹𝓕와 ¹Jᵀ¹𝓕를 구하시오.', num('¹𝓕ₓ', F1[0], { tol: 0.02 }), num('¹𝓕ᵧ', F1[1], { tol: 0.02 }), num('τ₁', tau1[0], { unit: 'N·m', tol: 0.02 }), num('f₂', tau1[1], { unit: 'N', tol: 0.02 })),
      4: think('τ₁ = 0이 되는 힘의 방향과, d₂ → 0일 때 접선 힘에 대한 τ₁을 설명해 보세요.')
    };
  });
  hook('n-2', b => {
    const { vh, vc, h1, h2 } = b.calcData;
    return {
      1: ck('휴리스틱 경유점 속도를 구하시오.', num('θ̇_v', vh, { unit: '°/s', tol: 0.01 })),
      2: ck('두 구간의 a₂, a₃를 구하시오.', num('구간 1 a₂', h1.a[2]), num('구간 1 a₃', h1.a[3]), num('구간 2 a₂', h2.a[2]), num('구간 2 a₃', h2.a[3])),
      3: ck('경유점 가속도(양쪽)와 가속도 연속 속도를 구하시오.', num('구간 1 끝 θ̈', 0, { unit: '°/s²', tol: 0.01 }), num('구간 2 시작 θ̈', 45, { unit: '°/s²', tol: 0.01 }), num('연속 θ̇_v', vc, { unit: '°/s', tol: 0.01 }), num('그때 θ̈_v', 22.5, { unit: '°/s²', tol: 0.01 })),
      4: think('가속도 점프가 왜 나쁜지, 없애는 대가가 무엇인지 설명해 보세요.')
    };
  });
  hook('n-3', b => {
    const { L, ra, rl, Ieff } = b.calcData;
    return {
      1: ck('t_b와 직선 속도를 구하시오.', num('t_b', L.tb, { unit: 's', tol: 0.002 }), num('θ̇_lin', L.V, { unit: 'rad/s', tol: 0.002 })),
      2: ck('t = 0.25 s의 τ₂, τ₁을 구하시오.', num('τ₂', ra.tau[1], { unit: 'N·m', tol: 0.03 }), num('τ₁', ra.tau[0], { unit: 'N·m', tol: 0.03 })),
      3: ck('t = 1 s의 τ₂, τ₁을 구하시오.', num('τ₂', rl.tau[1], { unit: 'N·m', tol: 0.03 }), num('τ₁', rl.tau[0], { unit: 'N·m', tol: 0.03 })),
      4: ck('관성 몫과 t_b에서의 토크 변화를 구하시오.', num('관성 몫', 2 * Ieff, { unit: 'N·m', tol: 0.03 }), num('Δτ₁', -2 * Ieff, { unit: 'N·m', tol: 0.03 }))
    };
  });

  hook('s-1', b => {
    const { J3, v3, tau, f1, Pj } = b.calcData;
    return {
      1: ck('³J의 성분을 구하시오.', num('J₁₁', J3[0][0]), num('J₂₁', J3[1][0]), num('J₂₂', J3[1][1])),
      2: ck('³v₃를 구하시오.', num('v_x', v3[0], { unit: 'm/s', tol: 0.002 }), num('v_y', v3[1], { unit: 'm/s', tol: 0.002 })),
      3: ck('¹f₁과 τ를 구하시오.', num('¹f₁,x', f1[0], { tol: 0.02 }), num('¹f₁,y', f1[1], { tol: 0.02 }), num('τ₁', tau[0], { unit: 'N·m', tol: 0.02 }), num('τ₂', tau[1], { unit: 'N·m', tol: 0.02 })),
      4: ck('관절 일률을 구하시오.', num('τᵀΘ̇', Pj, { unit: 'W', tol: 0.01 }))
    };
  });
  hook('s-2', b => {
    const { qn, vq, ta, aq, Tq, Tc } = b.calcData;
    return {
      1: ck('a₃, a₄, a₅를 구하시오.', num('a₃', qn.a[3]), num('a₄', qn.a[4]), num('a₅', qn.a[5])),
      2: ck('최대 속도, 최대 가속도와 그 시점을 구하시오.', num('θ̇max', vq, { unit: '°/s', tol: 0.02 }), num('t (가속도 최대)', ta, { unit: 's', tol: 0.003 }), num('|θ̈|max', aq, { unit: '°/s²', tol: 0.05 })),
      3: think('5차식이 3차식보다 얻는 것과 치르는 것을 설명해 보세요.'),
      4: ck('두 다항식의 최단 T를 구하시오.', num('T (5차)', Tq, { unit: 's', tol: 0.005 }), num('T (3차)', Tc, { unit: 's', tol: 0.005 }))
    };
  });
  hook('s-3', b => {
    const { r, rC, rT, Ij } = b.calcData;
    return {
      1: ck('C₂ 기준 I_zz와 관절 2 기준 I_zz를 구하시오.', num('I_zz (C₂)', 0.1, { unit: 'kg·m²', tol: 0.002 }), num('I_zz (관절 2)', Ij, { unit: 'kg·m²', tol: 0.002 })),
      2: ck('¹v̇_C1과 ²v̇_C2를 구하시오.', num('¹v̇_C1,x', r.vc1[0], { tol: 0.01 }), num('²v̇_C2,x', r.vc2[0], { tol: 0.01 }), num('²v̇_C2,y', r.vc2[1], { tol: 0.01 })),
      3: ck('N₂, τ₂, τ₁을 구하시오.', num('N₂', r.N2, { unit: 'N·m', tol: 0.005 }), num('τ₂', r.tau[1], { unit: 'N·m', tol: 0.02 }), num('τ₁', r.tau[0], { unit: 'N·m', tol: 0.02 })),
      4: ck('두 점질량 모델의 τ₂를 구하시오.', num('(i) C₂', rC.tau[1], { unit: 'N·m', tol: 0.02 }), num('(ii) 끝', rT.tau[1], { unit: 'N·m', tol: 0.02 }))
    };
  });

  /* ===== Mock exam ===== */
  const AX = { x: rx, y: ry, z: rz };
  hook('x-p1', (b, P) => {
    const { p, a1, a2, t1, t2, d } = P;
    const R1 = AX[a1](t1), R2 = AX[a2](t2), Tt = tr(...d);
    return {
      1: self(),
      2: ck(`(a) 첫 회전 후 점의 좌표를 구하시오.`, vec3('p', app(R1, p), { tol: 0.01 })),
      3: ck(`(a) 두 번째 회전 후 점의 좌표를 구하시오.`, vec3('p', app(mul(R2, R1), p), { tol: 0.01 })),
      4: ck('(a) p_xyz를 구하시오.', vec3('p_xyz', app(mul(Tt, R2, R1), p), { tol: 0.01 })),
      5: self(),
      6: ck('(b) p_xyz를 구하시오.', vec3('p_xyz', app(mul(R1, Tt, R2), p), { tol: 0.01 }))
    };
  });
  hook('x-p2', (b, P) => {
    const T = mul(tr(...P.p), rz(P.th)), Ti = inv(T);
    return {
      1: ck('(a) ᴬ_BT를 쓰시오.', mat('ᴬ_BT', r4(T))),
      2: ck('(b) ᴬP를 구하시오.', vec3('ᴬP', app(T, P.bp), { tol: 0.01 })),
      3: ck('(c) ᴮ_AT를 쓰시오.', mat('ᴮ_AT', r4(Ti), { tol: 0.01 }))
    };
  });
  hook('x-p3', (b, P) => {
    const r = R3(mul(rz(P.a), ry(P.b), rx(P.g))).map(row => row.map(v => M.round(v, 4)));
    const cb = Math.hypot(r[0][0], r[1][0]);
    return {
      1: self(),
      2: ck('β를 구하시오.', ang('β', atan2d(-r[2][0], cb))),
      3: ck('α를 구하시오.', ang('α', atan2d(r[1][0], r[0][0]))),
      4: ck('γ를 구하시오.', ang('γ', atan2d(r[2][1], r[2][2])))
    };
  });
  hook('x-p4', (b, P) => {
    const kh = unit(P.k), c = Math.cos(P.th * D), s = Math.sin(P.th * D);
    return {
      1: ck('(a) 단위벡터 K̂를 구하시오.', vec3('K̂', kh)),
      2: ck('공식에 쓸 c, s, v를 구하시오.', num('c', c, { tol: 0.002 }), num('s', s, { tol: 0.002 }), num('v', 1 - c, { tol: 0.002 })),
      3: ck('(b) R_K(θ) 전체를 구하시오.', mat('R_K(θ)', R3(rotK(kh, P.th))))
    };
  });
  hook('x-p5', (b, P) => {
    const al = atan2d(P.y, P.x);
    const smp = () => { const a = rnd(-170, 170); return { r: rnd(1, 9), l: rnd(1, 9), ca: Math.cos(a * D), sa: Math.sin(a * D), _a: a }; };
    return {
      1: ck('(a) ⁰_HT를 r, α, l로 쓰시오.', sym('⁰_HT', 4, 4, e => mul(tr(0, 0, e.l), rz(e._a), tr(e.r, 0, 0)), smp, ['r', 'l', 'ca', 'sa'], { hint: symHint('r, l, ca (= cos α), sa (= sin α)') })),
      2: ck('(b) α, r, l을 구하시오.', ang('α', al), num('r', Math.hypot(P.x, P.y)), num('l', P.z))
    };
  });
  hook('x-p6', (b, P) => {
    const tp = window.EXAM.TEMPL[P.kind], rows = tp.rows(P.L), n = rows.length;
    const nR = rows.filter(r => r.type === 'R').length;
    const map = []; let ri = 0; rows.forEach(r => { map.push(r.type === 'P' ? 'd3' : ++ri); });
    const consts = {}; if (P.kind === 'scara') { consts.L1 = P.L[0]; consts.L2 = P.L[1]; } if (P.kind === 'rrr') { consts.L2 = P.L[0]; consts.L3 = P.L[1]; }
    const env = () => angleEnv(nR, Object.assign({ d3: rnd(0.1, 0.6) }, consts));
    // map angle symbols to joint numbers (θ₁, θ₂, θ₄ for SCARA): rename indices so c4 means θ₄
    const jointIdx = rows.map((r, i) => i + 1).filter((j, i) => rows[i].type === 'R');
    const env2 = () => { const e0 = env(); const t = []; jointIdx.forEach((j, i) => { t[j] = e0._t[i + 1]; }); const e = angleEnv(0, Object.assign({}, consts, { d3: e0.d3 })); e._t = t; const C = x => Math.cos(x * D), S = x => Math.sin(x * D); jointIdx.forEach(j => { e['c' + j] = C(t[j]); e['s' + j] = S(t[j]); e['t' + j] = t[j]; }); for (let i = 0; i < jointIdx.length; i++) for (let k = i + 1; k < jointIdx.length; k++) { const js = jointIdx.slice(i, k + 1), key = js.join(''); const sum = js.reduce((a, j) => a + t[j], 0); e['c' + key] = C(sum); e['s' + key] = S(sum); } return e; };
    const vars = []; jointIdx.forEach(j => vars.push('c' + j, 's' + j, 't' + j)); for (let i = 0; i < jointIdx.length; i++) for (let k = i + 1; k < jointIdx.length; k++) { const key = jointIdx.slice(i, k + 1).join(''); vars.push('c' + key, 's' + key); }
    vars.push(...Object.keys(consts), 'd3');
    const Tq = e => K.chainT(rows, rows.map((r, i) => (r.type === 'P' ? e.d3 : e._t[i + 1]))).Ts[n];
    const pos = app(K.chainT(rows, P.q).Ts[n], [tp.tipX ? tp.tipX(P.L) : 0, 0, 0]);
    return {
      1: self(),
      2: ck(`(b) ⁰_${n}T를 쓰시오.`, sym(`⁰_${n}T`, 4, 4, Tq, env2, vars, { hint: symHint(vars.slice(0, 8).join(', ') + (vars.length > 8 ? ' …' : '')) })),
      3: ck('(c) 위치를 구하시오.', num('x', pos[0], { tol: 0.005, unit: 'm' }), num('y', pos[1], { tol: 0.005, unit: 'm' }), num('z', pos[2], { tol: 0.005, unit: 'm' }))
    };
  });
  hook('x-p7', (b, P) => {
    const { L1, L2 } = P;
    const rows = [{ al: 0, a: 0, d: 0, th: 0, type: 'R' }, { al: 90, a: L1, d: 0, th: 0, type: 'R' }, { al: 0, a: L2, d: 0, th: 0, type: 'R' }];
    const env = () => angleEnv(3, { L1, L2 });
    const V = angVars(3).concat(['L1', 'L2']);
    const ans = b.answers.map(a => a.val);
    return {
      1: ck('(b) ⁰₃T를 쓰시오.', sym('⁰₃T', 4, 4, e => dhChain(rows, e, [1, 2, 3])[3], env, V, { hint: symHint('c1, s1, c2, s2, c23, s23, L1, L2') })),
      2: ck('(c) θ₂, θ₁을 구하시오.', ang('θ₂', ans[1], { tol: 0.4 }), ang('θ₁', ans[0], { tol: 0.4 })),
      3: ck('(d) θ₃을 구하시오.', ang('θ₃', ans[2], { tol: 0.4 }))
    };
  });
  hook('x-p8', (b, P) => {
    const c = P.c, k = window.EXAM.pFK(c, P.q);
    const Pt = k.W.map(v => M.round(v, 4)), Rt = k.R06.map(r => r.map(v => M.round(v, 4)));
    const s = window.EXAM.pIK(c, Pt, Rt);
    const gi = s.cands.findIndex(z => z.t2 >= -0.3 && z.t2 <= 90.3 && z.t1 >= -90 && z.t1 <= 90);
    const g = s.cands[gi < 0 ? 0 : gi];
    return {
      2: ck('r과 a, b, c를 구하시오 (a cos θ₃ + b sin θ₃ = c).', num('r', s.rr, { tol: 0.001 }), num('a', s.A, { tol: 0.001 }), num('b', s.B, { tol: 0.001 }), num('c', s.C, { tol: 0.001 })),
      3: ck('θ₃ 후보 두 개를 구하시오 (순서 무관).', set('θ₃ 후보', [s.cands[0].t3, s.cands[1].t3], { tol: 0.5 })),
      4: ck('θ₁을 구하시오.', ang('θ₁', g.t1, { tol: 0.5 })),
      5: ck('조건을 만족하는 θ₂를 구하시오.', ang('θ₂', g.t2, { tol: 0.5 })),
      6: ck('⁰₃R을 구하시오.', mat('⁰₃R', g.R03, { tol: 0.006 })),
      7: ck('³₆R을 구하시오.', mat('³₆R', g.R36, { tol: 0.006 })),
      8: ck('θ₄, θ₅, θ₆을 구하시오.', ang('θ₄', g.t4, { tol: 0.5 }), ang('θ₅', g.t5, { tol: 0.5 }), ang('θ₆', g.t6, { tol: 0.5 }))
    };
  });

  /* ---------------- grading ---------------- */
  const angDiff = (a, b, mod) => mod ? Math.abs(((a - b) % mod + mod * 1.5) % mod - mod / 2) : Math.abs(a - b);
  function evalNum(str) { const fn = parse(str, []); const v = fn({}); if (!isFinite(v)) throw new Error('값이 아님'); return v; }
  // returns array of {ok, msg} per cell (matrices flattened row-major) for an item given raw strings
  function gradeItem(it, raw) {
    if (it.type === 'num') {
      try { const v = evalNum(raw[0]); return [{ ok: angDiff(v, it.val, it.mod) <= it.tol }]; } catch (e) { return [{ ok: false, err: e.message }]; }
    }
    if (it.type === 'set') {
      const vals = raw.map(r => { try { return evalNum(r); } catch (e) { return NaN; } });
      const used = new Set();
      return vals.map(v => { if (isNaN(v)) return { ok: false, err: '숫자를 입력' }; const j = it.val.findIndex((t, i) => !used.has(i) && angDiff(v, t, it.mod) <= it.tol); if (j >= 0) { used.add(j); return { ok: true }; } return { ok: false }; });
    }
    if (it.type === 'mat') {
      const flat = it.val.flat();
      return raw.map((r, i) => { try { const v = evalNum(r); return { ok: Math.abs(v - flat[i]) <= it.tol }; } catch (e) { return { ok: false, err: e.message }; } });
    }
    if (it.type === 'sym') {
      const envs = []; for (let k = 0; k < 5; k++) envs.push(it.sampler());
      const exp = envs.map(e => it.fn(e).slice(0, it.rows).map(r => r.slice(0, it.cols)).flat());
      return raw.map((r, i) => {
        let fn; try { fn = parse(r, it.vars); } catch (e) { return { ok: false, err: e.message }; }
        try { return { ok: envs.every((e, k) => Math.abs(fn(e) - exp[k][i]) <= 1e-6 * (1 + Math.abs(exp[k][i]))) }; } catch (e) { return { ok: false, err: e.message }; }
      });
    }
    return [];
  }
  const cellsOf = it => it.type === 'num' ? 1 : it.type === 'set' ? it.val.length : it.type === 'sym' ? it.rows * it.cols : it.val.length * it.val[0].length;
  const shapeOf = it => it.type === 'sym' ? [it.rows, it.cols] : it.type === 'mat' ? [it.val.length, it.val[0].length] : [1, cellsOf(it)];
  window.SOLVE = { parse, gradeItem, cellsOf, shapeOf };
})();
