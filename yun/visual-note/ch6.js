/* =========================================================
   Chapter 6 — Manipulator Dynamics (Lecture 6)
   ========================================================= */
(function () {
  'use strict';
  const R = String.raw;
  const { I, mul, rx, rz, tr, app, R3, p3, fromRp, add, sub, scl, norm, cross, mv3, unit, f, D } = M;
  const { robot, fr, pt, vec, ln, arc, body, drop } = window.KIN;
  const X = [1, 0, 0], Z = [0, 0, 1], O = [0, 0, 0];
  const c = a => Math.cos(a * D), s = a => Math.sin(a * D);
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const base = rx(90);
  const wipe = S => { ['frames', 'pts', 'vecs', 'lines', 'arcs', 'bodies'].forEach(k => drop(S, k)); S.watch = null; };
  const row = a => ({ al: 0, a, d: 0, th: 0, type: 'R' });
  const ls = items => `<ul class="ls">${items.map(x => `<li>${x}</li>`).join('')}</ul>`;
  const bm = (A, n) => R`\begin{bmatrix}${A.map(r => r.map(x => typeof x === 'number' ? f(x, n == null ? 3 : n) : x).join('&')).join(R`\\`)}\end{bmatrix}`;
  const cv = (v, n) => bm(v.map(x => [x]), n);
  const t3 = (v, n) => `(${v.map(x => f(x, n == null ? 3 : n)).join(', ')})`;
  const vcard = (title, rows) => `<div class="vh">${title}</div>` + rows.filter(Boolean).map(r => `<div class="vr${r.on ? ' on' : ''}"><b>${r.s}</b>${r.v != null ? ' = ' + r.v : ''}${r.n ? ` <span class="vn">${r.n}</span>` : ''}</div>`).join('');
  const arw = (S, id, at, v, k, o) => { if (norm(v) * k < 0.025) return; vec(S, id, at, add(at, scl(v, k)), o); };
  const uParam = { id: 'u', label: R`\(t\)`, min: 0, max: 100, step: 0.5, val: 0, unit: '%' };
  const player = dur => (el, p, refresh) => {
    const b = document.createElement('button'); b.className = 'btn sm'; b.textContent = '▶ 재생 (실제 시간)'; b.style.marginTop = '4px'; el.appendChild(b);
    let raf = 0;
    b.onclick = () => {
      if (raf) { cancelAnimationFrame(raf); raf = 0; b.textContent = '▶ 이어서 재생'; return; }
      const T = Math.max(0.5, typeof dur === 'function' ? dur(p) : dur), t0 = performance.now(), u0 = p.u >= 99.9 ? 0 : p.u;
      b.textContent = '■ 멈춤';
      const tick = now => { if (!b.isConnected) return; p.u = Math.min(100, u0 + (now - t0) / (T * 1000) * 100); refresh(); if (p.u < 100) raf = requestAnimationFrame(tick); else { raf = 0; b.textContent = '▶ 처음부터 다시'; } };
      raf = requestAnimationFrame(tick);
    };
  };

  /* ---------- small SVG line plot: panels of series over t ---------- */
  function plot(panels, T, t, title) {
    const W = 330, H = 58, G = 18, ML = 38, MR = 6, N = 160, HT = panels.length * (H + G) + 10, Xs = tt => ML + (W - ML - MR) * tt / T;
    let g = `<svg width="${W}" height="${HT}" viewBox="0 0 ${W} ${HT}" style="display:block;max-width:100%" font-family="var(--f-mono)">`;
    panels.forEach((pn, k) => {
      const ts = []; for (let i = 0; i <= N; i++) ts.push(T * i / N);
      const vals = pn.series.map(sr => ts.map(sr.f));
      let lo = Math.min(0, ...vals.flat()), hi = Math.max(0, ...vals.flat()); if (hi - lo < 1e-6) { hi += 1; lo -= 1; }
      const pad = (hi - lo) * 0.1, y0 = k * (H + G) + G - 3, Y = v => y0 + H - (v - (lo - pad)) / (hi - lo + 2 * pad) * H;
      g += `<rect x="${ML}" y="${y0}" width="${W - ML - MR}" height="${H}" fill="none" stroke="var(--line)"/>`;
      g += `<line x1="${ML}" x2="${W - MR}" y1="${Y(0).toFixed(1)}" y2="${Y(0).toFixed(1)}" stroke="var(--grid2)" stroke-dasharray="2 2"/>`;
      pn.series.forEach((sr, j) => { g += `<path d="${ts.map((tt, i) => `${i ? 'L' : 'M'}${Xs(tt).toFixed(1)},${Y(vals[j][i]).toFixed(1)}`).join('')}" fill="none" stroke="${sr.c}" stroke-width="${sr.w || 1.4}" ${sr.dash ? 'stroke-dasharray="4 3"' : ''}/>`; });
      g += `<text x="${ML - 4}" y="${y0 + 8}" text-anchor="end" font-size="9" fill="var(--mute)">${f(hi, 1)}</text><text x="${ML - 4}" y="${y0 + H}" text-anchor="end" font-size="9" fill="var(--mute)">${f(lo, 1)}</text>`;
      g += `<text x="${ML + 2}" y="${y0 - 4}" font-size="10" fill="var(--ink)">${pn.title}  ${pn.series.map(sr => `<tspan fill="${sr.c}">■${sr.n}</tspan>`).join(' ')}</text>`;
      const xc = Xs(clamp(t, 0, T)).toFixed(1);
      g += `<line x1="${xc}" x2="${xc}" y1="${y0}" y2="${y0 + H}" stroke="var(--ink)" stroke-opacity=".45"/>`;
    });
    g += `<text x="${W - MR}" y="${HT - 2}" text-anchor="end" font-size="9.5" fill="var(--mute)">t = ${f(t, 2)} / ${f(T, 2)} s</text>`;
    return `<div class="vh">${title}</div>${g}</svg>`;
  }

  const sections = [];
  const sec = o => sections.push(o);

  /* ================= 6.1 Inertia tensor ================= */
  {
    const tensor = (p, corner) => {
      const { m, l, w, h } = p;
      if (!corner) return [[m / 12 * (w * w + h * h), 0, 0], [0, m / 12 * (l * l + h * h), 0], [0, 0, m / 12 * (l * l + w * w)]];
      return [[m / 3 * (w * w + h * h), -m / 4 * l * w, -m / 4 * l * h], [-m / 4 * l * w, m / 3 * (l * l + h * h), -m / 4 * w * h], [-m / 4 * l * h, -m / 4 * w * h, m / 3 * (l * l + w * w)]];
    };
    const SC = 1.2;
    const scene = (S, p, corner) => {
      wipe(S);
      const half = [p.l * SC / 2, p.w * SC / 2, p.h * SC / 2];
      const To = corner ? I() : tr(half[0], half[1], half[2]);
      fr(S, 'W', I(), { hidden: true });
      body(S, 'bx', 'W', 'box', [p.l * SC, p.w * SC, p.h * SC], half, { c: 'body', op: 0.45 });
      fr(S, 'A', To, { label: corner ? 'A' : 'C', size: 0.7 });
      pt(S, 'cm', half, '질량 중심', { c: 'pt' });
      if (corner) vec(S, 'pc', O, half, { c: 'mute', label: 'P<sub>C</sub>', w: 0.6 });
    };
    const v0 = { m: 2, l: 1, w: 0.6, h: 0.4, k: 1 };
    sec({
      id: 'c6-inertia', group: 'lecture', ref: '슬라이드 3–11', title: '6.1 뉴턴·오일러와 관성 텐서',
      view: { pos: [3.2, -2.6, 2.2], target: [0.6, 0.3, 0.25] }, grid: [3, 0.5], scale: 0.6, fsize: 1,
      build() {
        return {
          init(S) { scene(S, v0, true); },
          steps: [
            {
              t: '움직임을 만드는 힘: 동역학의 두 문제',
              tex: R`\textbf{①}\ \Theta(t),\dot\Theta(t),\ddot\Theta(t)\ \text{주어짐}\ \Rightarrow\ \tau(t)\ \text{구하기 (제어)}\qquad \textbf{②}\ \tau(t)\ \text{주어짐}\ \Rightarrow\ \Theta(t)\ \text{구하기 (시뮬레이션)}`,
              html: R`<p>Ch4까지는 정지 상태(정역학)였습니다. 이제 링크를 <b>가속·감속</b>시키는 데 필요한 힘을 다룹니다.</p>
              ${ls([R`① 궤적(Ch5)을 따라가려면 각 모터가 매 순간 얼마의 토크를 내야 하는가 → 로봇 <b>제어</b>`, R`② 모터 토크를 주면 로봇이 어떻게 움직이는가 → <b>시뮬레이션</b>·설계`])}`
            },
            {
              t: '병진은 F = ma, 회전은 오일러 방정식',
              tex: R`F = m\dot v_C,\qquad N = {}^CI\,\dot\omega + \omega\times{}^CI\,\omega\qquad\left(L = I\omega,\ \ N = \frac{dL}{dt}\right)`,
              html: R`<p>회전에서 질량 \(m\)에 해당하는 것이 <b>관성(inertia) \(I\)</b>, 운동량에 해당하는 것이 <b>각운동량 \(L = I\omega\)</b>입니다.</p>
              ${ls([R`외부 토크가 없으면 각운동량은 보존 (\(dL/dt = 0\))`, R`외부 토크가 있으면 \(N = dL/dt\)`, R`도는 좌표계에서 미분하면 \(\omega\times L\) 항이 더 생김 → 오일러 방정식의 둘째 항 \(\omega\times I\omega\)`])}`
            },
            {
              t: '관성 텐서: 질량이 어떻게 퍼져 있는가',
              do(S) { scene(S, v0, true); },
              tex: R`{}^AI = \begin{bmatrix}I_{xx} & -I_{xy} & -I_{xz}\\ -I_{xy} & I_{yy} & -I_{yz}\\ -I_{xz} & -I_{yz} & I_{zz}\end{bmatrix},\quad I_{xx} = \iiint (y^2+z^2)\rho\,dV,\quad I_{xy} = \iiint xy\,\rho\,dV`,
              html: R`<p>3차원에서는 관성이 숫자 하나가 아니라 3×3 행렬(<b>관성 텐서</b>)입니다.</p>
              ${ls([R`대각 성분 \(I_{xx}, I_{yy}, I_{zz}\): 각 축으로 돌리기 어려운 정도 (관성 모멘트). 축에서 먼 질량일수록 크게 기여 (\(y^2+z^2\) = x축까지 거리²)`, R`비대각 성분 \(I_{xy}\) 등: <b>관성 곱(product of inertia)</b>. 한 축으로 돌릴 때 다른 축 방향으로도 토크가 필요해지는 결합 정도`, R`축을 잘 고르면 관성 곱이 모두 0 → <b>주축(principal axes)</b>`])}`
            },
            {
              t: '평행축 정리: 기준점을 옮기면',
              do(S) { scene(S, v0, true); },
              tex: R`{}^AI_{zz} = {}^CI_{zz} + m(x_c^2 + y_c^2),\qquad {}^AI_{xy} = {}^CI_{xy} + m\,x_cy_c`,
              html: R`<p>{C}는 질량 중심, {A}는 평행 이동한 다른 좌표계이고 \((x_c, y_c, z_c)\)는 {A}에서 본 질량 중심 위치입니다.</p>
              ${ls([R`\({}^CI\): 링크가 정해지면 변하지 않는 값`, R`\({}^AI\): 기준점이 어디냐(로봇 자세)에 따라 달라지는 값`, R`기준점이 질량 중심에서 멀어질수록 관성이 커짐 (\(m\cdot\)거리²)`])}`
            },
            {
              t: '직육면체의 관성 텐서 — 직접 바꿔 보기',
              live: {
                params: [
                  { id: 'm', label: R`\(m\)`, min: 0.5, max: 5, step: 0.1, val: v0.m, unit: 'kg' },
                  { id: 'l', label: R`\(l\ (x)\)`, min: 0.2, max: 1.6, step: 0.05, val: v0.l, unit: 'm' },
                  { id: 'w', label: R`\(w\ (y)\)`, min: 0.2, max: 1.6, step: 0.05, val: v0.w, unit: 'm' },
                  { id: 'h', label: R`\(h\ (z)\)`, min: 0.2, max: 1.6, step: 0.05, val: v0.h, unit: 'm' },
                  { id: 'k', label: '원점', min: 0, max: 1, step: 1, val: 1 }
                ],
                apply(S, p) { scene(S, p, p.k === 1); },
                tex(p) { const T = tensor(p, p.k === 1); return R`${p.k === 1 ? R`{}^AI\ (\text{모서리})` : R`{}^CI\ (\text{질량 중심})`} = ${bm(T, 4)}\ \text{kg·m}^2`; },
                vpInfo(p) { return vcard(p.k === 1 ? '원점 = 모서리 {A}' : '원점 = 질량 중심 {C}', p.k === 1 ? [{ s: 'I<sub>xx</sub>', v: 'm(w²+h²)/3' }, { s: 'I<sub>xy</sub>', v: 'm·l·w/4', n: '(텐서에는 −부호)' }] : [{ s: 'I<sub>xx</sub>', v: 'm(w²+h²)/12' }, { s: '관성 곱', v: '0', n: '대칭이라 주축', on: true }]); },
                html: () => R`<p>‘원점’ 슬라이더: 1 = 모서리 {A}, 0 = 질량 중심 {C}.</p>
                ${ls([R`질량 중심에서는 대칭 때문에 관성 곱이 모두 0`, R`모서리로 옮기면 대각 성분이 커지고(평행축 정리) 관성 곱이 생김`, R`\(w, h\)를 키우면 \(I_{xx}\)가 제곱으로 커짐: 축에서 먼 질량이 돌리기 어렵게 만듦`])}`
              }
            }
          ]
        };
      }
    });
  }

  /* ================= 6.2 Accelerations ================= */
  {
    const scene = (S, p, lv) => {
      wipe(S);
      const th = p.th, RB = rz(th), Qb = [p.q, 0.0, 0], QW = app(RB, Qb);
      fr(S, 'A', I(), { label: 'A', size: 0.8 });
      fr(S, 'B', RB, { label: 'B', size: 0.55, cols: ['j2', 'j2', 'j2'] });
      body(S, 'rail', 'B', 'box', [1.9, 0.05, 0.05], [0.95, 0, 0], { c: 'body', op: 0.5 });
      pt(S, 'Q', QW, 'Q', { c: 'pt' });
      if (lv < 1) return;
      const w = [0, 0, p.w], wd = [0, 0, p.wd], vQ = mv3(R3(RB), [p.vq, 0, 0]);
      const t3c = scl(cross(w, vQ), 2), t4 = cross(wd, QW), t5 = cross(w, cross(w, QW));
      vec(S, 'om', O, [0, 0, p.w * 0.5], { c: 'k', label: 'Ω', w: 1.1 });
      const K = 0.35;
      arw(S, 'a3', QW, t3c, K, { c: 'j1', label: '③ 코리올리', w: 0.9, lt: 1.1 });
      arw(S, 'a4', QW, t4, K, { c: 'j2', label: '④ Ω̇ × Q', w: 0.9, lt: 1.1 });
      arw(S, 'a5', QW, t5, K, { c: 'acc', label: '⑤ 구심', w: 0.9, lt: 1.12 });
      arw(S, 'vq', QW, vQ, 0.6, { c: 'mute', label: 'R ᴮV<sub>Q</sub>', w: 0.6, lt: 1.12 });
      return { t3c, t4, t5 };
    };
    const v0 = { th: 30, q: 1.2, w: 1.2, wd: 0.6, vq: 0.5 };
    sec({
      id: 'c6-accel', group: 'lecture', ref: '슬라이드 12–15', title: '6.2 회전하는 좌표계에서 본 가속도',
      view: { pos: [1.6, -3.0, 3.6], target: [0.5, 0.4, 0] }, grid: [3, 0.5], scale: 0.6, fsize: 1,
      build() {
        return {
          init(S) { scene(S, v0, 0); },
          steps: [
            {
              t: '속도 식을 한 번 더 미분',
              tex: R`{}^AV_Q = {}^A_BR\,{}^BV_Q + {}^A\Omega_B\times{}^A_BR\,{}^BQ\ \xrightarrow{\ d/dt\ }\ {}^A\dot V_Q = \frac{d}{dt}\left({}^A_BR\,{}^BV_Q\right) + {}^A\dot\Omega_B\times{}^A_BR\,{}^BQ + {}^A\Omega_B\times\frac{d}{dt}\left({}^A_BR\,{}^BQ\right)`,
              html: R`<p>Ch4 4.1절의 속도 식(두 원점이 같을 때)을 시간으로 한 번 더 미분합니다.</p>
              <p>각 괄호 안의 미분에 다시 같은 속도 식(\(\frac{d}{dt}(R\,\cdot) = R\,\dot{(\cdot)} + \Omega\times R\,(\cdot)\))을 쓰면 항이 다섯 개로 정리됩니다.</p>`
            },
            {
              t: '다섯 개의 가속도 항',
              do(S) { scene(S, v0, 1); },
              tex: R`{}^A\dot V_Q = \underbrace{{}^A\dot V_{BORG}}_{①} + \underbrace{{}^A_BR\,{}^B\dot V_Q}_{②} + \underbrace{2\,{}^A\Omega_B\times{}^A_BR\,{}^BV_Q}_{③} + \underbrace{{}^A\dot\Omega_B\times{}^A_BR\,{}^BQ}_{④} + \underbrace{{}^A\Omega_B\times\left({}^A\Omega_B\times{}^A_BR\,{}^BQ\right)}_{⑤}`,
              html: R`${ls([R`① {B} 원점 자체의 가속도`, R`② {B} 안에서 잰 Q의 가속도 (축만 {A}로)`, R`③ <b>코리올리(Coriolis) 가속도</b>: 도는 좌표계 안에서 Q가 움직일 때 생김 (청록)`, R`④ 각가속도 때문에 생기는 접선 가속도 (분홍)`, R`⑤ <b>구심(centripetal) 가속도</b>: 회전축을 향함 (파랑)`])}
              <p>동역학 과목의 \(a = a_{rel} + 2\omega\times v_{rel} + \omega\times(\omega\times r)\)과 같은 식입니다.</p>`
            },
            {
              t: '회전 관절이면 간단해진다',
              tex: R`{}^BV_Q = {}^B\dot V_Q = 0\ (\text{링크 길이 고정})\ \Rightarrow\ {}^A\dot V_Q = {}^A\dot V_{BORG} + {}^A\dot\Omega_B\times{}^A_BR\,{}^BQ + {}^A\Omega_B\times\left({}^A\Omega_B\times{}^A_BR\,{}^BQ\right),\qquad {}^A\dot\Omega_C = {}^A\dot\Omega_B + {}^A_BR\,{}^B\dot\Omega_C + {}^A\Omega_B\times{}^A_BR\,{}^B\Omega_C`,
              html: R`<p>회전 관절로 이어진 링크에서 점 Q가 링크에 고정되어 있으면 ②, ③이 사라집니다.</p>
              <p>각가속도도 같은 방법으로 미분하면 오른쪽 식이 됩니다. 이 두 식이 Newton–Euler 알고리즘의 재료입니다.</p>`
            },
            {
              t: '각 항을 직접 켜고 끄기',
              live: {
                params: [
                  { id: 'th', label: R`\(\theta\)`, min: -180, max: 180, step: 1, val: v0.th, unit: '°' },
                  { id: 'q', label: R`|{}^BQ|`, min: 0.2, max: 1.8, step: 0.05, val: v0.q, unit: 'm' },
                  { id: 'w', label: R`\(\Omega\)`, min: -2, max: 2, step: 0.05, val: v0.w, unit: 'rad/s' },
                  { id: 'wd', label: R`\(\dot\Omega\)`, min: -2, max: 2, step: 0.05, val: v0.wd, unit: 'rad/s²' },
                  { id: 'vq', label: R`{}^BV_Q`, min: -1, max: 1, step: 0.05, val: v0.vq, unit: 'm/s' }
                ],
                apply(S, p) { scene(S, p, 1); },
                vpInfo(p) { const r = scene({ frames: {}, pts: {}, vecs: {}, lines: {}, arcs: {}, bodies: {} }, p, 1); return vcard('Q의 가속도 성분 (m/s²)', [{ s: '③ 2Ω×v', v: t3(r.t3c, 2) }, { s: '④ Ω̇×Q', v: t3(r.t4, 2) }, { s: '⑤ Ω×(Ω×Q)', v: t3(r.t5, 2) }]); },
                html: () => R`<p>Q는 {B}의 \(\hat X_B\) 레일 위에 있고, {B}는 \(\hat Z\)축으로 돕니다.</p>
                ${ls([R`\({}^BV_Q = 0\)이면 코리올리(③)가 사라짐`, R`\(\Omega\)가 커지면 구심(⑤)이 \(\Omega^2\)으로 커짐`, R`\(\dot\Omega\)의 부호를 바꾸면 ④의 방향이 뒤집힘`])}`
              }
            }
          ]
        };
      }
    });
  }

  /* ================= 2-link planar dynamics (point masses at link ends) ================= */
  const P2 = { m1: 2, m2: 1, l1: 1, l2: 0.8, g: 9.81 };
  function dyn2(q, qd, qdd, p) {
    p = p || P2;
    const { m1, m2, l1, l2, g } = p, c2 = c(q[1]), s2 = s(q[1]), c1 = c(q[0]), c12 = c(q[0] + q[1]);
    const Mm = [[(m1 + m2) * l1 * l1 + m2 * l2 * l2 + 2 * m2 * l1 * l2 * c2, m2 * l2 * l2 + m2 * l1 * l2 * c2], [m2 * l2 * l2 + m2 * l1 * l2 * c2, m2 * l2 * l2]];
    const V = [-m2 * l1 * l2 * s2 * qd[1] ** 2 - 2 * m2 * l1 * l2 * s2 * qd[0] * qd[1], m2 * l1 * l2 * s2 * qd[0] ** 2];
    const Gv = [m2 * l2 * g * c12 + (m1 + m2) * l1 * g * c1, m2 * l2 * g * c12];
    const Ma = [Mm[0][0] * qdd[0] + Mm[0][1] * qdd[1], Mm[1][0] * qdd[0] + Mm[1][1] * qdd[1]];
    return { M: Mm, V, G: Gv, Ma, tau: [Ma[0] + V[0] + Gv[0], Ma[1] + V[1] + Gv[1]] };
  }
  const cubicJ = (a, b, T) => t => { const d = b - a, a2 = 3 * d / T / T, a3 = -2 * d / T ** 3; return [a + a2 * t * t + a3 * t ** 3, (2 * a2 * t + 3 * a3 * t * t) * D, (2 * a2 + 6 * a3 * t) * D]; };
  const L2u = [P2.l1, P2.l2];
  function arm2(S, q, o) {
    o = o || {};
    const r = robot(S, [row(0), row(L2u[0])], q, Object.assign({ base, tool: L2u[1], fs: 0.3, w: 0.05, jr: 0.08, jh: 0.14, noDrag: true, frameOpt: { 0: { size: 0.45 } } }, o));
    const Tt = mul(r.Ts[2], tr(L2u[1], 0, 0));
    body(S, 'm1', 'F2', 'sph', [0.13], [0, 0, 0], { c: 'j1' });
    fr(S, 'F3', Tt, { hidden: true });
    body(S, 'm2', 'F3', 'sph', [0.1], [0, 0, 0], { c: 'j2' });
    return r.Ts.concat([Tt]);
  }
  const tq = (S, id, fid, tau, k, o) => { const ang = clamp(tau * k, -330, 330); if (Math.abs(ang) < 2) return; arc(S, id, Object.assign({ f: fid, c: [0, 0, 0.02], n: Z, u: X, ang, r: 0.3 }, o)); };


  /* ---------- shared force/torque visualisation for the planar 2-link (point masses) ---------- */
  const crs = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const ads = (...vs) => vs.reduce((acc, v) => acc.map((x, i) => x + v[i]), [0, 0, 0]);
  const Rzv = (a, v) => [Math.cos(a) * v[0] - Math.sin(a) * v[1], Math.sin(a) * v[0] + Math.cos(a) * v[1], v[2]];
  // q, qd, qdd in rad; gravity −Y0 via v̇0 = gŶ0; F3 = force the tip exerts on the environment (in {3} = {2} axes)
  function ne2(q, qd, qdd, p, F3) {
    const { m1, m2, l1, l2 } = p, g = p.g == null ? 9.81 : p.g;
    const w1 = [0, 0, qd[0]], wd1 = [0, 0, qdd[0]], vd1 = Rzv(-q[0], [0, g, 0]);
    const vc1 = ads(crs(wd1, [l1, 0, 0]), crs(w1, crs(w1, [l1, 0, 0])), vd1), F1 = scl(vc1, m1);
    const w2 = [0, 0, qd[0] + qd[1]], wd2 = [0, 0, qdd[0] + qdd[1]], vd2 = Rzv(-q[1], vc1);
    const vc2 = ads(crs(wd2, [l2, 0, 0]), crs(w2, crs(w2, [l2, 0, 0])), vd2), F2 = scl(vc2, m2);
    const f3 = F3 || [0, 0, 0], f2 = ads(f3, F2), n2 = ads(crs([l2, 0, 0], F2), crs([l2, 0, 0], f3));
    const Rf2 = Rzv(q[1], f2), f1 = ads(Rf2, F1), n1 = ads(crs([l1, 0, 0], F1), Rzv(q[1], n2), crs([l1, 0, 0], Rf2));
    return { vd1, vc1, F1, vd2, vc2, F2, f3, f2, n2, Rf2, f1, n1, tau: [n1[2], n2[2]] };
  }
  /* Draws where forces and torques act, using frames F1, F2 (joints), J1, J2 (torque arcs) and the mass frames.
     o.k: display length per newton, o.kt: arc degrees per N·m, o.show: subset of ['w','F','f','tau','ext'] */
  function forceViz(S, r, p, o) {
    o = o || {};
    const k = o.k || 0.02, kt = o.kt || 8, show = o.show || ['w', 'F', 'f', 'tau'], g = p.g == null ? 9.81 : p.g;
    const Fr = S.frames, c1 = p3(Fr.F2.T), c2 = p3(Fr[o.c2 || 'F3'].T), j1 = p3(Fr.F1.T);
    const W = (fid, v) => mv3(R3(Fr[fid].T), v);
    const ar = (id, at, v, opt) => { if (norm(v) * k < 0.03) return; vec(S, id, at, add(at, scl(v, k)), Object.assign({ w: 1 }, opt)); };
    const up = [0, 0, 1];
    if (show.includes('w')) { ar('fw1', c1, scl(up, -p.m1 * g), { c: 'mute', label: 'm₁g', lt: 1.08 }); ar('fw2', c2, scl(up, -p.m2 * g), { c: 'mute', label: 'm₂g', lt: 1.08 }); }
    if (show.includes('F')) { ar('fF1', c1, W('F1', r.F1), { c: 'j1', label: 'F₁ = m₁v̇<sub>C1</sub>', lt: 1.08 }); ar('fF2', c2, W('F2', r.F2), { c: 'j2', label: 'F₂ = m₂v̇<sub>C2</sub>', lt: 1.08 }); }
    if (show.includes('f')) { ar('ff1', j1, W('F1', r.f1), { c: 'warn', label: 'f₁ (베이스→링크1)', lt: 1.1 }); ar('ff2', c1, W('F2', r.f2), { c: 'warn', label: 'f₂ (링크1→링크2)', lt: 1.1 }); }
    if (show.includes('ext') && r.f3 && norm(r.f3) > 1e-6) { const ke = o.ke || k, v = W('F2', r.f3); vec(S, 'fext', c2, add(c2, scl(v, ke)), { c: 'k', label: '손끝이 미는 힘 f₃', lt: 1.1, w: 1.1 }); }
    if (show.includes('tau')) {
      [0, 1].forEach(i => { const t = r.tau[i], ang = clamp(t * kt, -330, 330); if (Math.abs(ang) < 2) return; arc(S, 'ftq' + i, { f: 'J' + (i + 1), c: [0, 0, 0.02], n: Z, u: X, ang, r: [0.34, 0.27][i] * (o.rs || 1), col: 'j' + (i + 1), label: `τ${'₁₂'[i]} = ${f(t, 2)} N·m` }); });
    }
  }
  /* ---------- term-by-term view: every term of the inward iteration drawn where it acts ----------
     L = 2: ²f₂ = ²F₂ + ²f₃, τ₂ = l₂F₂ᵧ + l₂f₃ᵧ      L = 1: ¹f₁ = ¹F₁ + ¹₂R²f₂, τ₁ = l₁F₁ᵧ + τ₂ + l₁(¹₂R²f₂)ᵧ
     o.q (rad) is needed to split F into m·a and the weight share; o.k, o.kt, o.ke, o.rs, o.c2 as in forceViz */
  const FVIDS = { vecs: ['fw1', 'fw2', 'fF1', 'fF2', 'ff1', 'ff2', 'fext'], arcs: ['ftq0', 'ftq1'] };
  const gShare = (p, L, q) => { const g = p.g == null ? 9.81 : p.g, a = L === 1 ? q[0] : q[0] + q[1]; return scl(Rzv(-a, [0, g, 0]), L === 1 ? p.m1 : p.m2); };
  function termViz(S, r, p, L, o) {
    o = o || {};
    FVIDS.vecs.forEach(id => delete S.vecs[id]); FVIDS.arcs.forEach(id => delete S.arcs[id]);
    const kt = o.kt || 8, g = p.g == null ? 9.81 : p.g, Fr = S.frames, f3 = r.f3 || [0, 0, 0];
    // one link at a time: scale so the largest force of that link is about 0.55 long
    const fmax = Math.max(...(L === 2 ? [r.F2, r.f2] : [r.F1, r.Rf2, r.f1]).map(norm), (L === 2 ? p.m2 : p.m1) * g);
    const k = 0.55 * (p.vs || 1) / fmax;
    const P = id => p3(Fr[id].T), W = (fid, v) => mv3(R3(Fr[fid].T), v);
    const j1 = P('F1'), j2 = P('F2'), tip = P(o.c2 || 'F3'), up = [0, 0, g];
    const ar = (id, at, v, opt, kk) => { kk = kk || k; if (norm(v) * kk < 0.03) return null; const e = add(at, scl(v, kk)); vec(S, id, at, e, Object.assign({ w: 1 }, opt)); return e; };
    const big = L === 2 ? Math.max(Math.abs(r.tau[1]), Math.abs(p.l2 * r.F2[1])) : Math.max(Math.abs(r.tau[0]), Math.abs(p.l1 * r.F1[1]), Math.abs(p.l1 * r.Rf2[1]), Math.abs(r.n2[2]));
    const ks = Math.min(kt, 300 / Math.max(big, 1e-6));
    const tqa = (id, J, val, r0, col, label) => { const ang = clamp(val * ks, -330, 330); if (Math.abs(ang) < 2) return; arc(S, id, { f: J, c: [0, 0, 0.02], n: Z, u: X, ang, r: r0 * (o.rs || 1), col, label }); };
    if (L === 2) {
      ln(S, 'tvP', j2, tip, { c: 'ink', label: '²P<sub>C₂</sub> (지렛대 l₂)', lo: [0, 0, -0.14] });
      const Fw = W('F2', r.F2), mg = scl(up, p.m2), e1 = ar('tvma', tip, sub(Fw, mg), { c: 'acc', w: 0.7, label: 'm₂a', lt: 0.5, lo: [-0.22, 0, 0] });
      ar('tvmg', e1 || tip, mg, { c: 'mute', w: 0.7, label: 'm₂g 몫', lt: 0.5, lo: [-0.26, 0, 0] });
      ar('tvF', tip, Fw, { c: 'j2', w: 1.25, label: '²F₂ (C₂에 작용)', lt: 1.1 });
      ar('tvFy', tip, W('F2', [0, r.F2[1], 0]), { c: 'j2', w: 0.55, label: 'F₂ᵧ', lt: 0.6, lo: [0.14, 0, 0] });
      if (norm(f3) > 1e-6) ar('tvf3', tip, W('F2', f3), { c: 'k', label: '²f₃ (손끝이 미는 힘)', lt: 1.08 }, o.ke);
      ar('tvf', j2, W('F2', r.f2), { c: 'warn', w: 1.1, label: '²f₂ (링크 1 → 링크 2)', lt: 1.1 });
      const a = p.l2 * r.F2[1], b = p.l2 * f3[1];
      if (Math.abs(b) > 1e-6) { tqa('tvA', 'J2', a, 0.18, 'j2', 'l₂F₂ᵧ'); tqa('tvB', 'J2', b, 0.27, 'k', 'l₂f₃ᵧ'); }
      tqa('tvT', 'J2', r.tau[1], 0.38, 'warn', `τ₂ = ${f(r.tau[1], 2)} N·m`);
    } else if (L === 1) {
      ln(S, 'tvP', j1, j2, { c: 'ink', label: '¹P<sub>C₁</sub> = ¹P₂ (지렛대 l₁)', lo: [0, 0, -0.14] });
      const Fw = W('F1', r.F1), mg = scl(up, p.m1), e1 = ar('tvma', j2, sub(Fw, mg), { c: 'acc', w: 0.7, label: 'm₁a', lt: 0.5, lo: [-0.22, 0, 0] });
      ar('tvmg', e1 || j2, mg, { c: 'mute', w: 0.7, label: 'm₁g 몫', lt: 0.5, lo: [-0.26, 0, 0] });
      const eF = ar('tvF', j2, Fw, { c: 'j1', w: 1.25, label: '¹F₁ (C₁에 작용)', lt: 1.1 });
      const Rw = W('F1', r.Rf2);
      ar('tvR', j2, Rw, { c: 'j2', w: 1, label: '¹₂R²f₂', lt: 1.1, lo: [0.2, 0, 0] });
      if (eF) { const e = add(eF, scl(Rw, k)); ln(S, 'tvR2', eF, e, { c: 'j2' }); ln(S, 'tvS', j2, e, { c: 'warn' }); }
      ar('tvf', j1, W('F1', r.f1), { c: 'warn', w: 1.1, label: '¹f₁ (베이스 → 링크 1)', lt: 1.1 });
      const a = p.l1 * r.F1[1], b = p.l1 * r.Rf2[1], c2 = r.n2[2];
      tqa('tvA', 'J1', a, 0.18, 'j1', 'l₁F₁ᵧ');
      tqa('tvB', 'J1', b, 0.27, 'j2', 'l₁(Rf₂)ᵧ');
      tqa('tvC', 'J1', c2, 0.36, 'acc', 'τ₂');
      tqa('tvT', 'J1', r.tau[0], 0.5, 'warn', `τ₁ = ${f(r.tau[0], 2)} N·m`);
    }
  }
  const c2v = (v, n) => R`(${f(v[0], n)},\ ${f(v[1], n)})`;
  function termTex(r, p, L, o) {
    const n = 2, f3 = r.f3 || [0, 0, 0];
    if (L === 2) {
      const mg = gShare(p, 2, o.q), ma = sub(r.F2, mg), ext = norm(f3) > 1e-6;
      return R`\begin{aligned}{}^2F_2 &= m_2\,{}^2\dot v_{C_2} = \underbrace{m_2\,{}^2a_{C_2}}_{\text{실제 가속}} + \underbrace{m_2\,{}^2_0R\,g\hat Y_0}_{\text{무게 몫}}\\ &= ${c2v(ma, n)} + ${c2v(mg, n)} = ${c2v(r.F2, n)}\\
      {}^2f_2 &= {}^2F_2 + {}^2f_3 = ${c2v(r.F2, n)} + ${c2v(f3, n)} = ${c2v(r.f2, n)}\\
      \tau_2 &= n_{2,z} = \underbrace{N_{2,z}}_{0} + \underbrace{l_2F_{2,y}}_{({}^2P_{C_2}\times{}^2F_2)_z}${ext ? R` + \underbrace{l_2f_{3,y}}_{({}^2P_3\times{}^2f_3)_z}` : ''}\\ &= ${f(p.l2, 2)}(${f(r.F2[1], n)})${ext ? R` + ${f(p.l2, 2)}(${f(f3[1], n)})` : ''} = ${f(r.tau[1], n)}\ \text{N·m}\end{aligned}`;
    }
    const mg = gShare(p, 1, o.q), ma = sub(r.F1, mg);
    return R`\begin{aligned}{}^1F_1 &= \underbrace{m_1\,{}^1a_{C_1}}_{\text{실제 가속}} + \underbrace{m_1\,{}^1_0R\,g\hat Y_0}_{\text{무게 몫}}\\ &= ${c2v(ma, n)} + ${c2v(mg, n)} = ${c2v(r.F1, n)}\\
    {}^1_2R\,{}^2f_2 &= R_Z(\theta_2)\,${c2v(r.f2, n)} = ${c2v(r.Rf2, n)}\\
    {}^1f_1 &= {}^1F_1 + {}^1_2R\,{}^2f_2 = ${c2v(r.F1, n)} + ${c2v(r.Rf2, n)} = ${c2v(r.f1, n)}\\
    \tau_1 &= n_{1,z} = \underbrace{N_{1,z}}_{0} + \underbrace{l_1F_{1,y}}_{({}^1P_{C_1}\times{}^1F_1)_z} + \underbrace{n_{2,z}}_{({}^1_2R\,{}^2n_2)_z} + \underbrace{l_1({}^1_2R\,{}^2f_2)_y}_{({}^1P_2\times{}^1_2R\,{}^2f_2)_z}\\ &= ${f(p.l1 * r.F1[1], n)} + (${f(r.n2[2], n)}) + (${f(p.l1 * r.Rf2[1], n)}) = ${f(r.tau[0], n)}\ \text{N·m}\end{aligned}`;
  }
  function termHtml(L, r) {
    const ext = r && r.f3 && norm(r.f3) > 1e-6;
    if (L === 2) return R`<p><b>링크 2만 떼어 놓고</b> 식의 각 항이 3D의 어느 화살표인지 봅니다. 위 식의 괄호는 {2} 기준 \((x, y)\) 성분입니다 (\(z\) = 0).</p>
    ${ls([R`<b style="color:var(--j2)">²F₂ (분홍 굵은 화살표)</b>: 질량 중심 \(C_2\)에 작용합니다. 점질량이라 \(C_2\)는 링크 2 끝입니다.`,
      R`\(F_2\)는 <b style="color:var(--acc)">실제 가속에 드는 힘 \(m_2a\)</b>와 <b style="color:var(--mute)">무게를 버티는 몫 \(m_2g\)</b>를 이어 붙인 합입니다. 중력 트릭(\({}^0\dot v_0 = g\hat Y_0\)) 때문에 무게 몫이 \(F\) 안에 들어 있습니다.`,
      R`<b style="color:var(--warn)">²f₂ (빨강)</b>: 관절 2에서 링크 1이 링크 2에 가하는 힘입니다. 링크 2에 작용하는 힘은 이것${ext ? '과 손끝 반작용' : '뿐'}이므로 \(F_2\)를 만들어 내려면 \(f_2 = F_2${ext ? ' + f_3' : ''}\)이어야 합니다.`,
      R`토크는 관절 2를 중심으로 지렛대 \({}^2P_{C_2}\) (검은 점선)에 \(F_2\)가 걸린 모멘트입니다. 링크 방향 성분은 관절을 지나 토크가 0이고, <b>수직 성분 \(F_{2,y}\)</b>(분홍 얇은 화살표)만 남아 \(\tau_2 = l_2F_{2,y}\)${ext ? R` (+ 손끝 외력의 \(l_2f_{3,y}\))` : ''}입니다.`,
      R`점질량이라 \(I_{C_2} = 0\) → \(N_2 = 0\) (회전 관성 모멘트 항 없음).`])}`;
    return R`<p><b>링크 1만 떼어 놓고</b> 봅니다 (괄호는 {1} 기준 \((x, y)\) 성분). 링크 2에서 구한 \(f_2, n_2\)가 여기서 "넘겨줘야 할 힘·모멘트"로 들어옵니다.</p>
    ${ls([R`<b style="color:var(--j1)">¹F₁ (청록 굵은 화살표)</b>: 질량 중심 \(C_1\)(링크 1 끝)에 작용. 링크 2와 같이 <b style="color:var(--acc)">\(m_1a\)</b> + <b style="color:var(--mute)">\(m_1g\) 몫</b>입니다.`,
      R`<b style="color:var(--j2)">¹₂R ²f₂ (분홍)</b>: 관절 2에서 링크 1이 링크 2를 받쳐 주는 힘. 링크 2에서 구한 \(f_2\)를 {1} 축으로 돌린 것입니다. 점질량이 관절 2 위에 있어 \(C_1\)과 같은 점에서 출발합니다.`,
      R`두 힘을 꼬리-머리로 이으면(점선) 합이 됩니다. 그 합이 관절 1에서 베이스가 링크 1에 가해야 하는 <b style="color:var(--warn)">¹f₁ (빨강)</b>입니다.`,
      R`관절 1의 토크(호)는 네 조각의 합: 청록 \(l_1F_{1,y}\) (자기 질량), 분홍 \(l_1({}^1_2R\,{}^2f_2)_y\) (링크 2를 받치는 힘의 지렛대), 파랑 \(n_{2,z} = \tau_2\) (관절 2에서 넘어온 모멘트), \(N_1 = 0\). 빨간 호가 최종 \(\tau_1\)입니다.`])}`;
  }
  function termCard(r, p, L) {
    const t = v => `(${f(v[0], 2)}, ${f(v[1], 2)})`;
    if (L === 2) return vcard('링크 2의 항 (N, N·m)', [{ s: 'F₂ @C₂', v: t(r.F2) }, { s: 'f₂ @관절 2', v: t(r.f2) }, { s: 'l₂F₂ᵧ', v: f(p.l2 * r.F2[1], 2) }, { s: 'τ₂', v: f(r.tau[1], 2), on: true }]);
    return vcard('링크 1의 항 (N, N·m)', [{ s: 'F₁ @C₁', v: t(r.F1) }, { s: '¹₂R²f₂ @관절 2', v: t(r.Rf2) }, { s: 'f₁ @관절 1', v: t(r.f1) }, { s: 'l₁F₁ᵧ', v: f(p.l1 * r.F1[1], 2) }, { s: 'τ₂ 전달', v: f(r.n2[2], 2) }, { s: 'l₁(Rf₂)ᵧ', v: f(p.l1 * r.Rf2[1], 2) }, { s: 'τ₁', v: f(r.tau[0], 2), on: true }]);
  }
  /* adds term-by-term buttons to a step that already draws the whole arm with forceViz; o.q (rad) required */
  function withTerms(st, r, p, o) {
    const T0 = st.tex, H0 = st.html, V0 = st.vpInfo, ev = x => typeof x === 'function' ? x() : x;
    const LB = [[0, '전체 보기'], [2, '② 링크 2 항별로'], [1, '① 링크 1 항별로']];
    st.live = {
      params: [],
      hint: '버튼을 눌러 링크마다 각 항이 어디에 작용하는지 나눠 보세요 (안쪽 반복은 링크 2 → 링크 1 순서)',
      apply(S, P) { if (P.L) termViz(S, r, p, P.L, o); },
      tex: P => P.L ? termTex(r, p, P.L, o) : T0,
      html: P => P.L ? termHtml(P.L, r) : (ev(H0) || ''),
      vpInfo: P => P.L ? termCard(r, p, P.L) : ev(V0),
      custom(el, P, refresh) {
        el.innerHTML = '';
        const w = document.createElement('div'); w.className = 'tv-btns';
        LB.forEach(([v, txt]) => { const b = document.createElement('button'); b.className = 'btn sm' + ((P.L || 0) === v ? ' on' : ''); b.textContent = txt; b.onclick = () => { P.L = v; [...w.children].forEach((x, i) => x.classList.toggle('on', LB[i][0] === v)); refresh(); }; w.appendChild(b); });
        el.appendChild(w);
      },
      reset(P) { P.L = 0; }
    };
    return st;
  }

  /* generic free-body diagram of one link: centre of mass C_i in the middle, all six loads where they act */
  function genFBD(S, mode) {
    wipe(S);
    const T = mul(base, rz(25)), Lk = 1.6, C = [0.7, 0, 0];
    fr(S, 'Li', T, { label: 'i', size: 0.4 });
    fr(S, 'Li1', mul(T, tr(Lk, 0, 0)), { label: 'i+1', size: 0.4 });
    body(S, 'lk', 'Li', 'box', [Lk, 0.16, 0.16], [Lk / 2, 0, 0], { c: 'body', op: 0.4 });
    pt(S, 'C', app(T, C), 'C<sub>i</sub> (질량 중심)', { c: 'pt' });
    const at = p => ({ f: 'Li', p });
    ln(S, 'lPc', at([0, 0, 0]), at(C), { c: 'ink', label: 'ⁱP<sub>Cᵢ</sub>', lo: [0, 0, -0.16] });
    const fi = [0.3, 0.75, 0], fn = [0.15, -0.35, 0], Fi = add(fi, fn);
    vec(S, 'gF', at(C), at(add(C, Fi)), { c: 'acc', w: 1.3, label: 'ⁱF<sub>i</sub> = m<sub>i</sub> v̇<sub>Cᵢ</sub>', lt: 1.1 });
    arc(S, 'gN', { f: 'Li', c: [C[0], 0, 0.03], n: Z, u: X, ang: 100, r: 0.2, col: 'acc', label: 'ⁱN<sub>i</sub> = I ω̇ + ω×Iω' });
    if (mode === 'F') return;
    ln(S, 'lP1', at(C), at([Lk, 0, 0]), { c: 'ink', label: 'ⁱP<sub>i+1</sub> − ⁱP<sub>Cᵢ</sub>', lo: [0, 0, -0.16] });
    vec(S, 'gfi', at([0, 0, 0]), at(fi), { c: 'warn', w: 1.1, label: 'ⁱf<sub>i</sub> (링크 i−1이 가함)', lt: 1.1 });
    vec(S, 'gfn', at([Lk, 0, 0]), at(add([Lk, 0, 0], fn)), { c: 'j2', w: 1.1, label: '−ⁱf<sub>i+1</sub> (링크 i+1의 반작용)', lt: 1.15 });
    arc(S, 'gni', { f: 'Li', c: [0, 0, 0.03], n: Z, u: X, ang: 120, r: 0.3, col: 'warn', label: 'ⁱn<sub>i</sub>' });
    arc(S, 'gnn', { f: 'Li1', c: [0, 0, 0.03], n: Z, u: X, ang: -80, r: 0.25, col: 'j2', label: '−ⁱn<sub>i+1</sub>' });
  }

  window.DYNVIZ = { ne2, forceViz, termViz, withTerms };

  /* ================= 6.3 Newton–Euler ================= */
  sec({
    id: 'c6-ne', group: 'lecture', ref: '슬라이드 16–21', title: '6.3 반복 Newton–Euler 알고리즘',
    view: { pos: [1.2, -5.0, 1.4], target: [0.6, 0, 0.6] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
    build() {
      const q = [30, 45];
      const outward = S => { arm2(S, q); vec(S, 'g0', [-0.5, 0, 0], [-0.5, 0, 0.6], { c: 'warn', label: '⁰v̇₀ = −g (위로)', w: 1 }); };
      return {
        init(S) { wipe(S); arm2(S, q); },
        steps: [
          {
            t: '링크 하나의 자유물체도',
            do(S) { genFBD(S); },
            tex: R`{}^iF_i = {}^if_i - {}^i_{i+1}R\,{}^{i+1}f_{i+1},\qquad {}^iN_i = {}^in_i - {}^in_{i+1} + (-{}^iP_{C_i})\times{}^if_i - ({}^iP_{i+1} - {}^iP_{C_i})\times{}^if_{i+1}`,
            html: R`<p>Ch4 4.6절의 정역학과 같은 그림이지만, 이제 합력·합모멘트가 0이 아닙니다.</p>
            <p class="note">3D: 링크 \(i\) 하나를 떼어 낸 자유물체도입니다. 각 힘을 실제로 작용하는 점에 그렸습니다.</p>
            <ul class="ls"><li><b style="color:var(--acc)">\(F_i\), \(N_i\) (파랑)</b>: 질량 중심 \(C_i\)</li><li><b style="color:var(--warn)">\(f_i\), \(n_i\) (빨강)</b>: 관절 \(i\) ({i} 원점)</li><li><b style="color:var(--j2)">\(-f_{i+1}\), \(-n_{i+1}\) (분홍)</b>: 관절 \(i+1\) ({i+1} 원점). 링크 \(i\)가 다음 링크를 미는 힘의 반작용</li><li>검은 점선: 모멘트 식에 들어가는 지렛대 \({}^iP_{C_i}\), \({}^iP_{i+1} - {}^iP_{C_i}\)</li></ul>
            <p>빨강과 분홍 두 힘의 합이 파랑 \(F_i\)입니다. 모멘트 식의 \((-P_{C_i})\times f_i\)는 "\(C_i\)에서 관절 \(i\)까지의 지렛대 × \(f_i\)"를 뜻합니다.</p>
            ${ls([R`\(F_i, N_i\): 링크 \(i\)의 질량 중심 \(C_i\)에 작용하는 <b>관성력·관성 모멘트</b> (링크를 가속시키는 데 쓰인 힘)`, R`\(f_i, n_i\): 링크 \(i-1\)이 링크 \(i\)에 가하는 힘·모멘트`, R`\({}^iP_{C_i}\): {i} 원점에서 질량 중심까지의 벡터`])}`
          },
          {
            t: '각 링크의 관성력: 뉴턴 + 오일러',
            do(S) { genFBD(S, 'F'); },
            tex: R`{}^iF_i = m_i\,{}^i\dot v_{C_i},\qquad {}^iN_i = {}^{C_i}I_i\,{}^i\dot\omega_i + {}^i\omega_i\times{}^{C_i}I_i\,{}^i\omega_i`,
            html: R`<p>그래서 힘을 구하려면 먼저 각 링크의 <b>각속도, 각가속도, 질량 중심의 선가속도</b>가 필요합니다.</p>
            <p class="note">3D: \(F_i\)와 \(N_i\)는 관절이 아니라 <b>질량 중심 \(C_i\)</b>에 작용합니다. 그래서 \(\dot v\)도 관절이 아닌 \(C_i\)의 가속도 \(\dot v_{C_i}\)를 씁니다.</p>`
          },
          {
            t: '바깥쪽 반복: 속도·가속도 전파 (베이스 → 끝)',
            do(S) { wipe(S); outward(S); },
            tex: R`\begin{aligned}{}^{i+1}\omega_{i+1} &= {}^{i+1}_{\ \ i}R\,{}^i\omega_i + \dot\theta_{i+1}\hat Z\\ {}^{i+1}\dot\omega_{i+1} &= {}^{i+1}_{\ \ i}R\,{}^i\dot\omega_i + {}^{i+1}_{\ \ i}R\,{}^i\omega_i\times\dot\theta_{i+1}\hat Z + \ddot\theta_{i+1}\hat Z\\ {}^{i+1}\dot v_{i+1} &= {}^{i+1}_{\ \ i}R\left({}^i\dot\omega_i\times{}^iP_{i+1} + {}^i\omega_i\times({}^i\omega_i\times{}^iP_{i+1}) + {}^i\dot v_i\right)\\ {}^{i+1}\dot v_{C_{i+1}} &= {}^{i+1}\dot\omega_{i+1}\times{}^{i+1}P_{C_{i+1}} + {}^{i+1}\omega_{i+1}\times({}^{i+1}\omega_{i+1}\times{}^{i+1}P_{C_{i+1}}) + {}^{i+1}\dot v_{i+1}\end{aligned}`,
            html: R`<p>6.2절의 가속도 식(회전 관절이라 ②, ③ 없음)을 링크마다 적용합니다. 그다음 \(F_i = m\dot v_C\), \(N_i = I\dot\omega + \omega\times I\omega\)를 계산합니다.</p>
            <p class="note"><b>중력 처리 요령</b>: 베이스가 위로 \(g\)만큼 가속한다고 놓으면(\({}^0\dot v_0 = -{}^0g\), 빨간 화살표) 모든 링크에 중력이 자동으로 들어갑니다. 엘리베이터가 위로 가속할 때 무거워지는 것과 같은 원리입니다.</p>`
          },
          withTerms({
            t: '안쪽 반복: 힘·토크 전파 (끝 → 베이스)',
            do(S) { wipe(S); arm2(S, q); forceViz(S, ne2(q.map(x => x * D), [0.8, -0.6], [1.5, 1], P2), P2, { k: 0.025, kt: 6 }); },
            tex: R`{}^if_i = {}^i_{i+1}R\,{}^{i+1}f_{i+1} + {}^iF_i,\qquad {}^in_i = {}^iN_i + {}^i_{i+1}R\,{}^{i+1}n_{i+1} + {}^iP_{C_i}\times{}^iF_i + {}^iP_{i+1}\times{}^i_{i+1}R\,{}^{i+1}f_{i+1},\qquad \tau_i = {}^in_i^{\,T}\,{}^i\hat Z_i`,
            html: R`<p>Ch4 정역학 전파 식에 관성력 \(F_i\)와 관성 모멘트 \(N_i\) 항이 더해진 모양입니다.</p>
            <p class="note">3D: 움직이는 중(\(\dot\Theta = (0.8, -0.6)\), \(\ddot\Theta = (1.5, 1)\))의 관성력 \(F_i\)(청록·분홍, 중력 포함), 관절 힘 \(f_i\)(빨강), 토크 \(\tau_i\)(호)입니다. \(F_i\)는 질량 위치에, \(f_i\)는 관절 위치에 작용합니다.</p>
            ${ls([R`바깥쪽 반복(베이스→끝): 운동 계산`, R`안쪽 반복(끝→베이스): 힘 계산`, R`정지(\(\dot\Theta = \ddot\Theta = 0\))이면 \(F_i = N_i = 0\)이 되어 Ch4의 정역학으로 돌아감`])}`
          }, ne2(q.map(x => x * D), [0.8, -0.6], [1.5, 1], P2), P2, { q: q.map(x => x * D), k: 0.025, kt: 6 })
        ]
      };
    }
  });

  /* ================= 6.4 2-link example & M, V, G ================= */
  {
    const traj = p => { const a = cubicJ(p.a1, p.b1, p.T), b = cubicJ(p.a2, p.b2, p.T); return t => { const A = a(t), B = b(t); return { q: [A[0], B[0]], qd: [A[1], B[1]], qdd: [A[2], B[2]] }; }; };
    const v0 = { a1: -60, b1: 60, a2: 90, b2: 0, T: 2, u: 35 };
    const draw = (S, st) => { wipe(S); arm2(S, st.q); const d = dyn2(st.q, st.qd, st.qdd); forceViz(S, ne2(st.q.map(x => x * D), st.qd, st.qdd, P2), P2, { show: ['F', 'f', 'tau'], k: 0.025, kt: 5 }); return d; };
    const plotOf = p => { const tj = traj(p), part = (k, key) => t => { const st = tj(t), d = dyn2(st.q, st.qd, st.qdd); return key === 'tau' ? d.tau[k] : key === 'M' ? d.Ma[k] : d[key][k]; }; return plot([0, 1].map(k => ({ title: `τ${k ? '₂' : '₁'} (N·m)`, series: [{ n: '합', f: part(k, 'tau'), c: 'var(--ink)', w: 2 }, { n: 'MΘ̈', f: part(k, 'M'), c: 'var(--j1)' }, { n: 'V', f: part(k, 'V'), c: 'var(--j2)' }, { n: 'G', f: part(k, 'G'), c: 'var(--acc)', dash: true }] })), p.T, p.u / 100 * p.T, '토크와 세 성분'); };
    sec({
      id: 'c6-2link', group: 'lecture', ref: '슬라이드 22–24', title: '6.4 예제: 2링크 팔과 M·V·G 구조 (M·V·G 정리는 범위 밖)',
      view: { pos: [0.3, -5.6, 1.0], target: [0.3, 0, 0.5] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        const st0 = traj(v0)(v0.u / 100 * v0.T);
        return {
          init(S) { draw(S, st0); },
          steps: [
            {
              t: '가정: 질량이 링크 끝에 점으로',
              tex: R`m_1:\ \text{링크 1 끝},\quad m_2:\ \text{링크 2 끝},\quad {}^{C_i}I_i = 0,\quad {}^0\dot v_0 = g\hat Y_0\ (\text{중력은 }-\hat Y_0)`,
              html: R`<p>Craig의 예제처럼 질량이 각 링크 끝(청록·분홍 공)에 모여 있다고 가정해 관성 텐서를 0으로 둡니다. 그러면 Newton–Euler를 손으로 끝까지 풀 수 있습니다.</p>`
            },
            {
              t: '닫힌 형태의 운동 방정식',
              tex: R`\begin{aligned}\tau_1 &= m_2l_2^2(\ddot\theta_1+\ddot\theta_2) + m_2l_1l_2c_2(2\ddot\theta_1+\ddot\theta_2) + (m_1+m_2)l_1^2\ddot\theta_1 - m_2l_1l_2s_2\dot\theta_2^2 - 2m_2l_1l_2s_2\dot\theta_1\dot\theta_2 + m_2l_2gc_{12} + (m_1+m_2)l_1gc_1\\ \tau_2 &= m_2l_1l_2c_2\ddot\theta_1 + m_2l_1l_2s_2\dot\theta_1^2 + m_2l_2gc_{12} + m_2l_2^2(\ddot\theta_1+\ddot\theta_2)\end{aligned}`,
              html: R`<p>바깥쪽 반복으로 가속도를, 안쪽 반복으로 힘을 구해 정리한 결과입니다. 길어 보이지만 항은 세 종류뿐입니다.</p>
              ${ls([R`\(\ddot\theta\)가 곱해진 항: 가속시키는 데 드는 토크`, R`\(\dot\theta^2\), \(\dot\theta_1\dot\theta_2\)가 곱해진 항: 움직이는 중이라 생기는 토크`, R`\(g\)가 곱해진 항: 중력을 버티는 토크`])}`
            },
            {
              t: '구조로 묶기: τ = M(Θ)Θ̈ + V(Θ,Θ̇) + G(Θ)',
              do(S) { draw(S, st0); },
              tex: R`M = \begin{bmatrix}(m_1+m_2)l_1^2 + m_2l_2^2 + 2m_2l_1l_2c_2 & m_2l_2^2 + m_2l_1l_2c_2\\ m_2l_2^2 + m_2l_1l_2c_2 & m_2l_2^2\end{bmatrix},\ V = \begin{bmatrix}-m_2l_1l_2s_2\dot\theta_2^2 - 2m_2l_1l_2s_2\dot\theta_1\dot\theta_2\\ m_2l_1l_2s_2\dot\theta_1^2\end{bmatrix},\ G = \begin{bmatrix}m_2l_2gc_{12} + (m_1+m_2)l_1gc_1\\ m_2l_2gc_{12}\end{bmatrix}`,
              html: R`${ls([R`<b>질량 행렬 \(M(\Theta)\)</b> (n×n): 자세에 따라 변하는 "관성". 대칭이고, \(c_2\)가 들어 있어 팔을 접으면(\(\theta_2\to180^\circ\)) 관절 1이 가벼워짐`, R`<b>\(V(\Theta,\dot\Theta)\)</b>: \(\dot\theta_i^2\) 항은 <b>원심력(centrifugal)</b>, \(\dot\theta_i\dot\theta_j\) 항은 <b>코리올리(Coriolis)</b> 힘`, R`<b>\(G(\Theta)\)</b>: 중력 항. 속도와 무관하고 자세만으로 결정`])}`
            },
            {
              t: '궤적을 따라갈 때 토크 — 재생해 보기',
              live: {
                params: [uParam, { id: 'a1', label: R`\(\theta_1\) 시작`, min: -90, max: 180, step: 5, val: v0.a1, unit: '°' }, { id: 'b1', label: R`\(\theta_1\) 끝`, min: -90, max: 180, step: 5, val: v0.b1, unit: '°' }, { id: 'a2', label: R`\(\theta_2\) 시작`, min: -150, max: 150, step: 5, val: v0.a2, unit: '°' }, { id: 'b2', label: R`\(\theta_2\) 끝`, min: -150, max: 150, step: 5, val: v0.b2, unit: '°' }, { id: 'T', label: R`\(t_f\)`, min: 0.5, max: 4, step: 0.1, val: v0.T, unit: 's' }],
                custom: player(p => p.T),
                apply(S, p) { draw(S, traj(p)(p.u / 100 * p.T)); },
                vpInfo(p) { return plotOf(p); },
                tex(p) { const st = traj(p)(p.u / 100 * p.T), d = dyn2(st.q, st.qd, st.qdd); return R`\tau = \underbrace{${cv(d.Ma, 2)}}_{M\ddot\Theta} + \underbrace{${cv(d.V, 2)}}_{V} + \underbrace{${cv(d.G, 2)}}_{G} = ${cv(d.tau, 2)}\ \text{N·m}`; },
                html: () => R`<p>각 관절이 Ch5의 3차 다항식(정지→정지)으로 움직일 때 필요한 토크입니다 (\(m_1 = ${P2.m1}\), \(m_2 = ${P2.m2}\) kg, \(l_1 = ${P2.l1}\), \(l_2 = ${P2.l2}\) m).</p>
                <p class="note">3D: 질량에 작용하는 관성력 \(F_i\)(중력 포함), 관절에서 전달되는 힘 \(f_i\)(빨강), 관절 토크 \(\tau_i\)(호)가 재생하는 동안 함께 변합니다.</p>
                ${ls([R`\(t_f\)를 줄이면 \(M\ddot\Theta\)(청록)는 \(1/t_f^2\), \(V\)(분홍)도 \(1/t_f^2\)로 커짐`, R`천천히 움직이면 토크는 거의 \(G\)(중력, 점선)뿐`, R`시작·끝에서 가속도가 뚝 끊기므로(Ch5) 토크도 계단처럼 튐`])}`
              }
            }
          ]
        };
      }
    });
  }

  /* ================= 6.5 Lagrangian (RP example) ================= */
  {
    const RP = { m1: 1.5, m2: 1, l1: 0.3, I1: 0.02, I2: 0.05, g: 9.81 };
    const DS = 2.2;
    const scene = (S, t1, d2) => {
      wipe(S);
      const T1 = mul(base, rz(t1));
      fr(S, 'F0', base, { label: '0', size: 0.6 });
      fr(S, 'F1', T1, { label: '1', size: 0.4, cols: ['j1', 'j1', 'j1'] });
      body(S, 'hub', 'F1', 'cyl', [0.1, 0.18], [0, 0, 0], { c: 'j1' });
      body(S, 'l1', 'F1', 'box', [0.75, 0.15, 0.15], [0.37, 0, 0], { c: 'j1', op: 0.8 });
      body(S, 'rod', 'F1', 'box', [d2 * DS + 0.3, 0.07, 0.07], [(d2 * DS + 0.3) / 2 - 0.3, 0, 0], { c: 'j2' });
      body(S, 'c1', 'F1', 'sph', [0.07], [RP.l1 * DS, 0, 0], { c: 'ink' });
      body(S, 'c2', 'F1', 'sph', [0.09], [d2 * DS, 0, 0], { c: 'warn' });
      pt(S, 'lc1', app(T1, [RP.l1 * DS, 0, 0.0]), 'C₁ (l₁)', { c: 'ink', r: 0.01 });
      pt(S, 'lc2', app(T1, [d2 * DS, 0, 0]), 'C₂ (d₂)', { c: 'warn', r: 0.01 });
      arc(S, 'a1', { f: 'F0', c: O, n: Z, u: X, ang: t1, r: 0.6, col: 'j1', label: 'θ₁' });
    };
    const eom = p => { const { m1, m2, l1, I1, I2, g } = RP, d = p.d2; return { M: [[m1 * l1 * l1 + I1 + I2 + m2 * d * d, 0], [0, m2]], V: [2 * m2 * d * p.dd * p.w, -m2 * d * p.w * p.w], G: [(m1 * l1 + m2 * d) * g * c(p.t1), m2 * g * s(p.t1)] }; };
    sec({
      id: 'c6-lagrange', group: 'lecture', ref: '슬라이드 25–28', title: '6.5 라그랑주 방법 (시험 범위 아님)',
      view: { pos: [0.6, -5.0, 1.2], target: [0.6, 0, 0.6] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          init(S) { scene(S, 35, 0.4); },
          steps: [
            {
              t: '힘 대신 에너지로',
              tex: R`L(\Theta,\dot\Theta) = K(\Theta,\dot\Theta) - U(\Theta),\qquad \frac{d}{dt}\frac{\partial L}{\partial\dot\Theta} - \frac{\partial L}{\partial\Theta} = \tau\ \ \Longrightarrow\ \ \frac{d}{dt}\frac{\partial K}{\partial\dot\Theta} - \frac{\partial K}{\partial\Theta} + \frac{\partial U}{\partial\Theta} = \tau`,
              html: R`<p>Newton–Euler는 <b>힘의 평형</b>, 라그랑주는 <b>에너지</b>에서 출발합니다. 같은 로봇이면 결과 식은 같습니다.</p>
              ${ls([R`① 일반화 좌표: \(q_i = \theta_i\) (또는 \(d_i\))`, R`② 운동 에너지 \(K = \sum\left(\tfrac12m_iv_{C_i}^Tv_{C_i} + \tfrac12\omega_i^T I_i\omega_i\right)\)`, R`③ 위치 에너지 \(U = \sum(-m_i\,{}^0g^T\,{}^0P_{C_i} + u_{ref})\)`, R`④ \(L = K - U\), ⑤ 라그랑주 방정식에 대입 (\(U\)는 \(\dot\Theta\)와 무관)`])}`
            },
            {
              t: '예제: RP 팔의 에너지',
              do(S) { scene(S, 35, 0.4); },
              tex: R`\begin{aligned}k_1 &= \tfrac12m_1l_1^2\dot\theta_1^2 + \tfrac12I_{zz1}\dot\theta_1^2,\qquad k_2 = \tfrac12m_2\left(d_2^2\dot\theta_1^2 + \dot d_2^2\right) + \tfrac12I_{zz2}\dot\theta_1^2\\ u_1 &= m_1l_1g\,s_1 + m_1l_1g,\qquad u_2 = m_2g\,d_2s_1 + m_2g\,d_{2,max}\end{aligned}`,
              html: R`<p>링크 1의 질량 중심은 관절에서 \(l_1\), 링크 2는 \(d_2\)(관절 변수)만큼 떨어져 있습니다.</p>
              ${ls([R`\(k_2\)의 \(d_2^2\dot\theta_1^2\): 팔이 돌 때 질량 중심의 접선 속도 \(d_2\dot\theta_1\)`, R`\(\dot d_2^2\): 팔이 늘어나는 속도`, R`높이 \(= (\text{거리})\cdot s_1\)이라 위치 에너지에 \(s_1\)이 들어감 (상수항은 최솟값을 0으로 맞추는 \(u_{ref}\))`])}`
            },
            {
              t: '라그랑주 방정식 적용',
              tex: R`\begin{aligned}\tau_1 &= \left(m_1l_1^2 + I_{zz1} + I_{zz2} + m_2d_2^2\right)\ddot\theta_1 + 2m_2d_2\dot d_2\dot\theta_1 + (m_1l_1 + m_2d_2)g\,c_1\\ f_2 &= m_2\ddot d_2 - m_2d_2\dot\theta_1^2 + m_2g\,s_1\end{aligned}`,
              html: R`<p>\(\theta_1\)에 대해: \(\partial K/\partial\dot\theta_1 = (m_1l_1^2 + I_1 + I_2 + m_2d_2^2)\dot\theta_1\)을 시간 미분하면 \(d_2\)도 변하므로 \(2m_2d_2\dot d_2\dot\theta_1\)이 생깁니다.</p>
              <p>\(d_2\)에 대해: \(\partial K/\partial d_2 = m_2d_2\dot\theta_1^2\)이 빠지면서 원심력 항 \(-m_2d_2\dot\theta_1^2\)이 됩니다.</p>`
            },
            {
              t: '상태 공간 형태로 — 직접 바꿔 보기',
              live: {
                params: [
                  { id: 't1', label: R`\(\theta_1\)`, min: -90, max: 180, step: 1, val: 35, unit: '°' },
                  { id: 'd2', label: R`\(d_2\)`, min: 0.1, max: 0.8, step: 0.01, val: 0.4, unit: 'm' },
                  { id: 'w', label: R`\(\dot\theta_1\)`, min: -3, max: 3, step: 0.1, val: 1, unit: 'rad/s' },
                  { id: 'dd', label: R`\(\dot d_2\)`, min: -1, max: 1, step: 0.05, val: 0.2, unit: 'm/s' }
                ],
                apply(S, p) { scene(S, p.t1, p.d2); const e = eom(p), tau1 = e.V[0] + e.G[0], f2 = e.V[1] + e.G[1]; if (Math.abs(f2) > 0.05) vec(S, 'ff2', { f: 'F1', p: [p.d2 * DS, 0, 0] }, { f: 'F1', p: [p.d2 * DS + f2 * 0.06, 0, 0] }, { c: 'warn', label: `f₂ = ${f(f2, 2)} N`, w: 1.1 }); if (Math.abs(tau1) > 0.05) arc(S, 'tt1', { f: 'F1', c: [0, 0, 0.02], n: Z, u: X, ang: clamp(tau1 * 25, -330, 330), r: 0.32, col: 'j1', label: `τ₁ = ${f(tau1, 2)} N·m` }); },
                tex(p) { const e = eom(p); return R`M = ${bm(e.M, 3)},\quad V = \begin{bmatrix}2m_2d_2\dot d_2\dot\theta_1\\ -m_2d_2\dot\theta_1^2\end{bmatrix} = ${cv(e.V, 3)},\quad G = \begin{bmatrix}(m_1l_1+m_2d_2)gc_1\\ m_2gs_1\end{bmatrix} = ${cv(e.G, 3)}`; },
                vpInfo(p) { const e = eom(p); return vcard('RP 팔의 M·V·G', [{ s: 'M₁₁', v: f(e.M[0][0], 3) + ' kg·m²', n: '← d₂가 길수록 돌리기 무거움', on: true }, { s: 'V₂', v: f(e.V[1], 3) + ' N', n: '원심력: 바깥으로 밀어냄' }, { s: 'V₁', v: f(e.V[0], 3) + ' N·m', n: '코리올리' }]); },
                html: () => R`<p>값: \(m_1 = ${RP.m1}\), \(m_2 = ${RP.m2}\) kg, \(l_1 = ${RP.l1}\) m, \(I_{zz1} = ${RP.I1}\), \(I_{zz2} = ${RP.I2}\) kg·m².</p>
                ${ls([R`\(d_2\)를 늘리면 \(M_{11}\)이 \(d_2^2\)로 커짐: 피겨 선수가 팔을 펴면 느려지는 것과 같음`, R`\(\dot\theta_1\)이 크면 \(V_2\)(원심력)가 막대를 바깥으로 밀어 \(f_2\)가 이를 붙잡아야 함`])}`
              }
            }
          ]
        };
      }
    });
  }

  /* ================= 6.6 Cartesian-space dynamics ================= */
  {
    const Jof = q => { const [l1, l2] = L2u; return [[l1 * s(q[1]), 0], [l1 * c(q[1]) + l2, l2]]; };
    const inv2 = A => { const d = A[0][0] * A[1][1] - A[0][1] * A[1][0]; return [[A[1][1] / d, -A[0][1] / d], [-A[1][0] / d, A[0][0] / d]]; };
    const mm = (A, B) => A.map(r => B[0].map((_, j) => r.reduce((sm, x, k) => sm + x * B[k][j], 0)));
    const Tt = A => [[A[0][0], A[1][0]], [A[0][1], A[1][1]]];
    const Mx = q => { const Ji = inv2(Jof(q)); return mm(mm(Tt(Ji), dyn2(q, [0, 0], [0, 0]).M), Ji); };
    sec({
      id: 'c6-cart', group: 'lecture', ref: '슬라이드 29–31', title: '6.6 직교 공간의 동역학 (시험 범위 아님)',
      view: { pos: [0.3, -5.6, 1.0], target: [0.3, 0, 0.5] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          init(S) { wipe(S); arm2(S, [30, 60]); },
          steps: [
            {
              t: '관절 공간 식을 끝점 기준으로',
              tex: R`\tau = J^T\mathcal F\ \Rightarrow\ \mathcal F = J^{-T}\tau = J^{-T}M\ddot\Theta + J^{-T}V + J^{-T}G,\qquad \dot{\mathcal X} = J\dot\Theta\ \Rightarrow\ \ddot\Theta = J^{-1}\ddot{\mathcal X} - J^{-1}\dot J\dot\Theta`,
              html: R`<p>지금까지의 운동 방정식은 관절 공간(\(\tau, \Theta\))이었습니다. 끝점을 직접 제어하려면 끝점 힘 \(\mathcal F\)와 끝점 가속도 \(\ddot{\mathcal X}\)의 관계가 필요합니다.</p>
              ${ls([R`힘: Ch4의 \(\tau = J^T\mathcal F\)를 뒤집어 사용`, R`가속도: \(\dot{\mathcal X} = J\dot\Theta\)를 한 번 더 미분 (\(J\)도 시간에 따라 변하므로 \(\dot J\dot\Theta\) 항이 생김)`])}`
            },
            {
              t: '직교 공간 운동 방정식',
              tex: R`\mathcal F = M_x(\Theta)\ddot{\mathcal X} + V_x(\Theta,\dot\Theta) + G_x(\Theta),\quad M_x = J^{-T}MJ^{-1},\quad V_x = J^{-T}\left(V - MJ^{-1}\dot J\dot\Theta\right),\quad G_x = J^{-T}G`,
              html: R`<p>대입해 정리하면 관절 공간과 같은 모양(질량·속도·중력 항)이 끝점 기준으로 나옵니다.</p>
              <p class="note">특이점 근처에서는 \(J^{-1}\)이 커지므로 \(M_x\) 등이 무한대로 커집니다. 그 방향으로 끝점을 가속시키는 것은 사실상 불가능합니다(Ch4 4.5절과 같은 이야기).</p>`
            },
            {
              t: '2링크 예제: J, J⁻¹, J̇',
              tex: R`J = \begin{bmatrix}l_1s_2 & 0\\ l_1c_2+l_2 & l_2\end{bmatrix},\quad J^{-1} = \frac{1}{l_1l_2s_2}\begin{bmatrix}l_2 & 0\\ -l_1c_2-l_2 & l_1s_2\end{bmatrix},\quad \dot J = \begin{bmatrix}l_1c_2\dot\theta_2 & 0\\ -l_1s_2\dot\theta_2 & 0\end{bmatrix}`,
              html: R`<p>{3}(링크 2 끝) 기준 자코비안입니다. \(J^{-1}\)의 분모에 \(\det J = l_1l_2s_2\)가 있어 \(\theta_2 \to 0\)에서 발산합니다.</p>`
            },
            {
              t: '끝점이 "느끼는 질량" — 특이점에 다가가 보기',
              live: {
                params: [{ id: 'q1', label: R`\(\theta_1\)`, min: -90, max: 180, step: 1, val: 30, unit: '°' }, { id: 'q2', label: R`\(\theta_2\)`, min: 1, max: 175, step: 0.5, val: 60, unit: '°' }],
                apply(S, p) { wipe(S); arm2(S, [p.q1, p.q2]); },
                tex(p) { return R`M_x = J^{-T}MJ^{-1} = ${bm(Mx([p.q1, p.q2]), 2)}\ \text{kg}\quad(\{3\}\ \text{기준})`; },
                vpInfo(p) { const m = Mx([p.q1, p.q2]); return vcard('끝점에서 본 질량 (kg)', [{ s: 'x₃ 방향 (팔 방향)', v: f(m[0][0], 2), on: m[0][0] > 30 }, { s: 'y₃ 방향 (팔에 수직)', v: f(m[1][1], 2) }]); },
                html: () => R`<p>\(\theta_2\)를 1°에 가깝게 줄여 보세요. 팔 방향(\(\hat X_3\))으로 끝점을 가속시킬 때 "느끼는 질량" \(M_{x,11}\)이 폭발적으로 커집니다.</p>`
              }
            }
          ]
        };
      }
    });
  }

  /* ================= 6.7 Friction & computation ================= */
  {
    const fr_ = (w, p) => p.c * Math.sign(w) + p.v * w;
    const fplot = p => { const W = 330, H = 120, ML = 30, xs = w => ML + (W - ML - 8) * (w + 2) / 4, lim = Math.max(1, p.c + 2 * p.v) * 1.1, ys = v => 8 + (H - 16) * (1 - (v + lim) / (2 * lim)); let pth = ''; for (let i = 0; i <= 200; i++) { const w = -2 + 4 * i / 200; pth += `${i ? 'L' : 'M'}${xs(w).toFixed(1)},${ys(fr_(w === 0 ? 1e-9 : w, p)).toFixed(1)}`; } return `<div class="vh">마찰 토크 τ<sub>friction</sub> vs 관절 속도 θ̇</div><svg width="${W}" height="${H}" viewBox="0 0 ${W} ${H}" style="display:block;max-width:100%" font-family="var(--f-mono)"><line x1="${ML}" x2="${W - 8}" y1="${ys(0)}" y2="${ys(0)}" stroke="var(--grid2)"/><line x1="${xs(0)}" x2="${xs(0)}" y1="8" y2="${H - 8}" stroke="var(--grid2)"/><path d="${pth}" fill="none" stroke="var(--acc)" stroke-width="2"/><text x="${W - 8}" y="${ys(0) - 4}" text-anchor="end" font-size="9" fill="var(--mute)">θ̇</text></svg>`; };
    sec({
      id: 'c6-friction', group: 'lecture', ref: '슬라이드 32–33', title: '6.7 마찰과 계산량 (시험 범위 아님)',
      view: { pos: [0.3, -5.6, 1.0], target: [0.3, 0, 0.5] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          init(S) { wipe(S); arm2(S, [30, 60]); },
          steps: [
            {
              t: '강체 모델에 빠진 것: 마찰',
              tex: R`\tau = M(\Theta)\ddot\Theta + V(\Theta,\dot\Theta) + G(\Theta) + F(\Theta,\dot\Theta),\qquad \tau_{friction} = \underbrace{v\dot\theta}_{\text{점성}} + \underbrace{c\,\text{sgn}(\dot\theta)}_{\text{쿨롱}}\ (+\,f(\theta))`,
              html: R`<p>지금까지의 식은 강체만 다루므로 실제와 차이가 납니다. 가장 큰 원인은 감속기(gear)의 <b>마찰</b>입니다.</p>
              ${ls([R`점성 마찰(viscous): 속도에 비례`, R`쿨롱 마찰(Coulomb): 크기 일정, 방향은 움직임 반대 (속도 0에서 뚝 끊김)`, R`위치에 따른 기어 마찰 \(f(\theta)\)도 있을 수 있음`])}`
            },
            {
              t: '마찰 모델 모양 — 바꿔 보기',
              live: {
                params: [{ id: 'c', label: R`\(c\) (쿨롱)`, min: 0, max: 2, step: 0.05, val: 0.6, unit: 'N·m' }, { id: 'v', label: R`\(v\) (점성)`, min: 0, max: 1.5, step: 0.05, val: 0.4, unit: 'N·m·s' }],
                apply(S) { wipe(S); arm2(S, [30, 60]); },
                vpInfo(p) { return fplot(p); },
                tex(p) { return R`\tau_{friction} = ${f(p.v, 2)}\,\dot\theta + ${f(p.c, 2)}\,\text{sgn}(\dot\theta)`; },
                html: () => R`<p>\(c\)만 있으면 계단, \(v\)만 있으면 직선입니다. 속도 0 근처에서 방향이 갑자기 바뀌는 것이 모델링과 제어를 어렵게 만듭니다.</p>`
              }
            },
            {
              t: '같은 답, 다른 계산량',
              tex: R`\text{Newton–Euler: } 126n - 99\ \text{곱셈}\ (n = 6:\ 657),\qquad \text{Lagrange: } 32n^4 + 86n^3 + 191n^2 + 53n - 128\ (n = 6:\ 67{,}114)`,
              html: R`<p>두 방법은 같은 운동 방정식을 주지만 계산 구조가 다릅니다.</p>
              ${ls([R`Newton–Euler: 링크마다 앞뒤로 한 번씩 반복 → 관절 수 \(n\)에 비례`, R`Lagrange(일반형): 기호 미분이 많아 \(n^4\)으로 증가`, R`6축 로봇에서 약 100배 차이 → 실시간 제어에는 반복 Newton–Euler`])}`
            }
          ]
        };
      }
    });
  }

  window.COURSE.chapters.push({ id: 'ch6', title: 'Lecture 6 · Manipulator Dynamics', short: 'Ch6 동역학', sections });
})();
