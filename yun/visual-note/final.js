/* =========================================================
   기말 대비 — key concepts, practice examples (incl. HW4), final-exam problems
   Scope: Ch4 Jacobian/statics, Ch5 trajectories, Ch6 up to slide 22 (iterative Newton–Euler, 2-link example)
   ========================================================= */
(function () {
  'use strict';
  const R = String.raw;
  const { I, mul, rx, rz, tr, app, R3, p3, fromRp, f, D, add, scl } = M;
  const { robot, fr, pt, vec, ln, arc, body, drop } = window.KIN;
  const PI = Math.PI, O = [0, 0, 0], Z = [0, 0, 1], X = [1, 0, 0];
  const base = rx(90);
  const wipe = S => { ['frames', 'pts', 'vecs', 'lines', 'arcs', 'bodies'].forEach(k => drop(S, k)); S.watch = null; };
  const ls = items => `<ul class="ls">${items.map(x => `<li>${x}</li>`).join('')}</ul>`;
  const bm = (A, n) => R`\begin{bmatrix}${A.map(r => r.map(x => typeof x === 'number' ? f(x, n == null ? 3 : n) : x).join('&')).join(R`\\`)}\end{bmatrix}`;
  const cv = (v, n) => bm(v.map(x => [x]), n);
  const head = (n, pts, body) => `<div class="exam-q"><div class="exam-h">Problem ${n} <span>(${pts} points)</span></div>${body}</div>`;
  const card = (title, rows) => `<div class="vh">${title}</div>` + rows.map(r => `<div class="vr${r.on ? ' on' : ''}"><b>${r.s}</b> = ${r.v}</div>`).join('');
  const row = a => ({ al: 0, a, d: 0, th: 0, type: 'R' });
  const pick = (a, b) => a + Math.floor(Math.random() * (b - a + 1));
  const n3 = v => `(${v.map(x => f(x, 3)).join(', ')})`;

  /* ---------- math ---------- */
  const cr = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const ad = (...vs) => vs.reduce((s, v) => s.map((x, i) => x + v[i]), [0, 0, 0]);
  const sc = (v, k) => v.map(x => x * k);
  const Rv = (a, v) => [Math.cos(a) * v[0] - Math.sin(a) * v[1], Math.sin(a) * v[0] + Math.cos(a) * v[1], v[2]];   // R_Z(a) v
  const RTv = (a, v) => Rv(-a, v);                                                                                  // R_Z(a)^T v
  function cubic(a, b, T) { const d = b - a, a2 = 3 * d / T / T, a3 = -2 * d / T ** 3; return { a: [a, 0, a2, a3], ev: t => [a + a2 * t * t + a3 * t ** 3, 2 * a2 * t + 3 * a3 * t * t, 2 * a2 + 6 * a3 * t] }; }
  // iterative Newton–Euler for the planar 2-link with point masses at the distal ends (slide 21–22); gravity −Y0 via v̇0 = gŶ0
  function ne2(q, qd, qdd, p, F3) {
    const { m1, m2, l1, l2 } = p, g = p.g == null ? 9.81 : p.g;
    const w1 = [0, 0, qd[0]], wd1 = [0, 0, qdd[0]], vd1 = RTv(q[0], [0, g, 0]);
    const vc1 = ad(cr(wd1, [l1, 0, 0]), cr(w1, cr(w1, [l1, 0, 0])), vd1), F1 = sc(vc1, m1);
    const w2 = [0, 0, qd[0] + qd[1]], wd2 = [0, 0, qdd[0] + qdd[1]];
    const vd2 = RTv(q[1], ad(cr(wd1, [l1, 0, 0]), cr(w1, cr(w1, [l1, 0, 0])), vd1));
    const vc2 = ad(cr(wd2, [l2, 0, 0]), cr(w2, cr(w2, [l2, 0, 0])), vd2), F2 = sc(vc2, m2);
    const f3 = F3 || [0, 0, 0];
    const f2 = ad(f3, F2), n2 = ad(cr([l2, 0, 0], F2), cr([l2, 0, 0], f3));
    const Rf2 = Rv(q[1], f2), f1 = ad(Rf2, F1), n1 = ad(cr([l1, 0, 0], F1), Rv(q[1], n2), cr([l1, 0, 0], Rf2));
    return { w1, wd1, vd1, vc1, F1, w2, wd2, vd2, vc2, F2, f3, f2, n2, Rf2, f1, n1, tau: [n1[2], n2[2]] };
  }
  function mvg(q, qd, qdd, p) {
    const { m1, m2, l1, l2 } = p, g = p.g == null ? 9.81 : p.g, c2 = Math.cos(q[1]), s2 = Math.sin(q[1]), c1 = Math.cos(q[0]), c12 = Math.cos(q[0] + q[1]);
    const Mm = [[(m1 + m2) * l1 * l1 + m2 * l2 * l2 + 2 * m2 * l1 * l2 * c2, m2 * l2 * l2 + m2 * l1 * l2 * c2], [m2 * l2 * l2 + m2 * l1 * l2 * c2, m2 * l2 * l2]];
    const Ma = [Mm[0][0] * qdd[0] + Mm[0][1] * qdd[1], Mm[1][0] * qdd[0] + Mm[1][1] * qdd[1]];
    const V = [-m2 * l1 * l2 * s2 * qd[1] ** 2 - 2 * m2 * l1 * l2 * s2 * qd[0] * qd[1], m2 * l1 * l2 * s2 * qd[0] ** 2];
    const G = [m2 * l2 * g * c12 + (m1 + m2) * l1 * g * c1, m2 * l2 * g * c12];
    return { M: Mm, Ma, V, G, tau: [Ma[0] + V[0] + G[0], Ma[1] + V[1] + G[1]] };
  }
  const J0 = (q, p) => { const { l1, l2 } = p, s1 = Math.sin(q[0]), c1 = Math.cos(q[0]), s12 = Math.sin(q[0] + q[1]), c12 = Math.cos(q[0] + q[1]); return [[-l1 * s1 - l2 * s12, -l2 * s12], [l1 * c1 + l2 * c12, l2 * c12]]; };
  const mv = (A, v) => [A[0][0] * v[0] + A[0][1] * v[1], A[1][0] * v[0] + A[1][1] * v[1]];

  /* ---------- scene: 2-link with point masses ---------- */
  const DEG = 180 / PI;
  function arm(S, q, p, o) {
    o = o || {};
    const k = p.vs || 1, L = [p.l1 * k, p.l2 * k];
    wipe(S);
    const r = robot(S, [row(0), row(L[0])], [q[0] * DEG, q[1] * DEG], { base, tool: L[1], fs: 0.3 * k, w: 0.05 * k, jr: 0.08 * k, jh: 0.14 * k, noDrag: true, frameOpt: { 0: { size: 0.45 * k } } });
    const Tt = mul(r.Ts[2], tr(L[1], 0, 0));
    fr(S, 'F3', Tt, { label: '3', size: 0.28 * k, hidden: !o.f3 });
    body(S, 'pm1', 'F2', 'sph', [0.12 * k], O, { c: 'j1' });
    body(S, 'pm2', 'F3', 'sph', [0.1 * k], O, { c: 'j2' });
    if (o.g) vec(S, 'gg', [-0.6 * k, 0, 0.9 * k], [-0.6 * k, 0, 0.3 * k], { c: 'mute', label: 'g', w: 0.8 });
    return r.Ts.concat([Tt]);
  }
  const avec = (S, id, fid, v, k, o) => { if (Math.hypot(...v) * k < 0.03) return; vec(S, id, { f: fid, p: O }, { f: fid, p: sc(v, k) }, o); };
  const tq = (S, id, fid, tau, k, o) => { const ang = Math.max(-330, Math.min(330, tau * k)); if (Math.abs(ang) < 2) return; arc(S, id, Object.assign({ f: fid, c: [0, 0, 0.02], n: Z, u: X, ang, r: 0.3 }, o)); };

  const FV = (S, r, p, o) => window.DYNVIZ.forceViz(S, r, p, o);
  const WT = (st, r, p, o) => window.DYNVIZ.withTerms(st, r, p, o);
  const FVNOTE = R`<p class="note">3D: 관성력 \(F_i\)(청록·분홍, 중력 포함)는 질량 위치에, 관절 힘 \(f_i\)(빨강)는 관절 위치에 작용하고, 호는 관절 토크 \(\tau_i\)입니다.</p>`;

  /* ---------- helpers for "general formula → substitution → result" solutions ---------- */
  const pn = (x, n) => { const t = f(x, n == null ? 3 : n); return x < 0 ? `(${t})` : t; };
  const v2 = (v, n) => R`(${f(v[0], n == null ? 3 : n)},\ ${f(v[1], n == null ? 3 : n)})`;
  const AL = (...lines) => R`\begin{aligned}` + lines.flat().join(R`\\[2pt]`) + R`\end{aligned}`;
  const HD = t => R`&\textbf{${t}}`;
  const TX = {
    cubic: R`&\theta(t) = a_0 + a_1t + a_2t^2 + a_3t^3,\quad a_0 = \theta_0,\ \ a_1 = 0,\ \ a_2 = \frac{3(\theta_f-\theta_0)}{t_f^2},\ \ a_3 = -\frac{2(\theta_f-\theta_0)}{t_f^3}`,
    cubicD: R`&\dot\theta(t) = 2a_2t + 3a_3t^2,\qquad \ddot\theta(t) = 2a_2 + 6a_3t`,
    out: [
      R`&{}^{i+1}\omega_{i+1} = {}^{i+1}_iR\,{}^i\omega_i + \dot\theta_{i+1}\,{}^{i+1}\hat Z_{i+1}`,
      R`&{}^{i+1}\dot\omega_{i+1} = {}^{i+1}_iR\,{}^i\dot\omega_i + {}^{i+1}_iR\,{}^i\omega_i\times\dot\theta_{i+1}\,{}^{i+1}\hat Z_{i+1} + \ddot\theta_{i+1}\,{}^{i+1}\hat Z_{i+1}`,
      R`&{}^{i+1}\dot v_{i+1} = {}^{i+1}_iR\big({}^i\dot\omega_i\times{}^iP_{i+1} + {}^i\omega_i\times({}^i\omega_i\times{}^iP_{i+1}) + {}^i\dot v_i\big)`,
      R`&{}^{i+1}\dot v_{C_{i+1}} = {}^{i+1}\dot\omega_{i+1}\times{}^{i+1}P_{C_{i+1}}`,
      R`&\phantom{{}^{i+1}\dot v_{C_{i+1}} =} + {}^{i+1}\omega_{i+1}\times({}^{i+1}\omega_{i+1}\times{}^{i+1}P_{C_{i+1}}) + {}^{i+1}\dot v_{i+1}`],
    inw: [
      R`&{}^iF_i = m_i\,{}^i\dot v_{C_i}`,
      R`&{}^iN_i = {}^{C_i}I_i\,{}^i\dot\omega_i + {}^i\omega_i\times{}^{C_i}I_i\,{}^i\omega_i = 0\quad \text{(점질량은 관성 텐서가 0)}`,
      R`&{}^if_i = {}^i_{i+1}R\,{}^{i+1}f_{i+1} + {}^iF_i`,
      R`&{}^in_i = {}^iN_i + {}^i_{i+1}R\,{}^{i+1}n_{i+1} + {}^iP_{C_i}\times{}^iF_i + {}^iP_{i+1}\times{}^i_{i+1}R\,{}^{i+1}f_{i+1},\qquad \tau_i = {}^in_i^T\,{}^i\hat Z_i`],
    mvg: m => [
      R`&\tau = M(\Theta)\ddot\Theta + V(\Theta,\dot\Theta) + G(\Theta)`,
      R`&M = \begin{bmatrix}(m_1${m}+m_2${m})l_1^2 + m_2${m}l_2^2 + 2m_2${m}l_1l_2c_2 & m_2${m}l_2^2 + m_2${m}l_1l_2c_2\\ m_2${m}l_2^2 + m_2${m}l_1l_2c_2 & m_2${m}l_2^2\end{bmatrix}`,
      R`&V = \begin{bmatrix}-m_2${m}l_1l_2s_2\dot\theta_2^2 - 2m_2${m}l_1l_2s_2\dot\theta_1\dot\theta_2\\ m_2${m}l_1l_2s_2\dot\theta_1^2\end{bmatrix},\qquad G = \begin{bmatrix}m_2${m}l_2gc_{12} + (m_1${m}+m_2${m})l_1gc_1\\ m_2${m}l_2gc_{12}\end{bmatrix}`]
  };
  const sections = [];
  const sec = o => sections.push(o);
  const V2 = { pos: [0.6, -6.2, 1.4], target: [0.4, 0, 0.9] };

  /* =================================================================
     ① 핵심 개념 정리
     ================================================================= */
  sec({
    id: 'k-map', group: 'concept', ref: '먼저 읽기', title: '기말 범위와 공부 순서',
    view: V2, grid: [3, 0.5], scale: 0.7, fsize: 1,
    build() {
      const p = { m1: 2, m1x: 0, m2: 1, l1: 1, l2: 1 };
      return {
        init(S) { arm(S, [PI / 4, PI / 3], p, { g: true }); },
        steps: [
          {
            t: '기말 문제의 흐름: 궤적 → 동역학 → 어느 시점의 값',
            tex: R`\underbrace{\theta(t) = a_0 + a_1t + a_2t^2 + a_3t^3}_{\text{Ch5: 궤적}}\ \xrightarrow{\ t = t^*\ }\ (\Theta, \dot\Theta, \ddot\Theta)\ \xrightarrow{\ \text{Ch6: Newton–Euler}\ }\ \tau(t^*)\qquad(+\ \text{Ch4: } J,\ \tau = J^TF)`,
            html: R`<p>교수님이 강조하신 기말 유형입니다.</p>
            ${ls([R`① 궤적 식을 세우고, 원하는 시점 \(t^*\)의 \(\Theta, \dot\Theta, \ddot\Theta\)를 구함`, R`② 그 값을 반복 Newton–Euler(슬라이드 21)에 넣어 손으로 \(\omega, \dot\omega, \dot v_C, F\) → \(f, n\) → \(\tau\)`, R`③ 결과를 해석: 어떤 항(가속·원심/코리올리·중력)이 토크를 만드는가`])}
            <p><b>시험 범위</b>: Ch4(자코비안·특이점·정역학), Ch5(궤적), Ch6 슬라이드 22 예제까지. 슬라이드 23 이후(M·V·G 상태공간 정리, 라그랑주, 직교 공간 동역학, 마찰)는 범위 밖입니다.</p>`
          },
          {
            t: '공부 순서: 개념 → 연습 예제 → 실전',
            tex: R`\text{개념 K1–K4}\ \rightarrow\ \text{예제 X1–X4 (과제 4 포함)}\ \rightarrow\ \text{실전 F1–F3}`,
            html: R`${ls([R`<b>K1 궤적</b> → 예제 X1(과제 4-1 A·B), 실전 F1(a), F2(a), F3(a)`, R`<b>K2 자코비안·특이점·정역학</b> → 예제 X1(C·D·E), 실전 F2`, R`<b>K3 Newton–Euler 바깥쪽 반복</b> → 예제 X2(과제 4-2), X3(손계산 반복 연습), 실전 F1(b)`, R`<b>K4 Newton–Euler 안쪽 반복과 해석</b> → 예제 X2, X3, 실전 F1(c)·(d), F3`])}
            <p>각 실전 문제는 왼쪽 목록의 ③에 있고, "직접 풀고 답 확인하기"를 켜면 단계마다 풀이가 가려집니다.</p>`
          }
        ]
      };
    }
  });

  sec({
    id: 'k-traj', group: 'concept', ref: 'Ch5 · 슬라이드 9–11', title: 'K1 · 3차 궤적과 한 시점의 값',
    view: V2, grid: [3, 0.5], scale: 0.7, fsize: 1,
    build() {
      return {
        init(S) { arm(S, [PI / 6, PI / 3], { m1: 2, m2: 1, l1: 1, l2: 1 }); },
        steps: [
          {
            t: '공식 (t₀ = 0, 정지 → 정지)',
            tex: R`a_0 = \theta_0,\quad a_1 = 0,\quad a_2 = \frac{3\Delta\theta}{t_f^2},\quad a_3 = -\frac{2\Delta\theta}{t_f^3}\qquad \dot\theta = 2a_2t + 3a_3t^2,\quad \ddot\theta = 2a_2 + 6a_3t`,
            html: R`<p>관절마다 따로 세웁니다. 두 관절이 같은 \(t_f\)를 쓰면 동시에 출발·도착합니다.</p>
            <p class="note">과제 4는 일반 \(t_0\)로 유도시켰습니다(\(T = t_f - t_0\)): \(a_3 = -2\Delta\theta/T^3\), \(a_2 = 3(t_0+t_f)\Delta\theta/T^3\), \(a_1 = -6t_0t_f\Delta\theta/T^3\). \(t_0 = 0\)이면 위 식이 됩니다.</p>`
          },
          {
            t: '외워 두면 빠른 성질',
            tex: R`t = \tfrac{t_f}{2}:\ \ \theta = \tfrac{\theta_0+\theta_f}{2},\ \ \dot\theta_{max} = \tfrac{3}{2}\tfrac{\Delta\theta}{t_f},\ \ \ddot\theta = 0\qquad t = 0:\ \ \ddot\theta = \tfrac{6\Delta\theta}{t_f^2}\ (\text{최대})`,
            html: R`${ls([R`가운데 시점: 속도 최대, 가속도 0 → 그 순간 토크에는 \(M\ddot\Theta\) 기여가 없음`, R`출발 순간: 속도 0, 가속도 최대 → 원심·코리올리 없음, 가속 토크 최대`, R`\(t_f\)를 절반으로 줄이면 속도 2배, 가속도 4배 → 원심력(속도²)과 가속 토크 모두 4배, 중력 토크는 그대로`])}`
          },
          {
            t: '자주 하는 실수',
            tex: R`\theta\ [\text{rad}],\ \ \dot\theta\ [\text{rad/s}],\ \ \ddot\theta\ [\text{rad/s}^2]\quad\text{(동역학 식에는 반드시 rad)}`,
            html: R`${ls([R`도(°)로 세운 궤적을 그대로 동역학에 넣음 → \(\dot\theta^2\), \(\ddot\theta\)가 엉터리. 계산기는 sin/cos에서만 DEG, 속도·가속도는 rad`, R`\(\Delta\theta\)의 부호를 빼먹음 (내려가는 관절은 \(a_2 < 0\))`, R`과제 4-2C처럼 \(\theta(t)\)가 함수로 주어지면 다항식이 아니라 그 함수를 직접 미분`])}`
          }
        ]
      };
    }
  });

  sec({
    id: 'k-jac', group: 'concept', ref: 'Ch4 · 슬라이드 15–31', title: 'K2 · 자코비안, 특이점, 버티는 토크',
    view: V2, grid: [3, 0.5], scale: 0.7, fsize: 1,
    build() {
      const p = { m1: 2, m2: 1, l1: 1, l2: 1 };
      return {
        init(S) { arm(S, [PI / 4, PI / 2], p, { f3: true }); },
        steps: [
          {
            t: '속도 전파로 자코비안 만들기',
            tex: R`{}^3J = \begin{bmatrix}l_1s_2 & 0\\ l_1c_2 + l_2 & l_2\end{bmatrix},\qquad {}^0J = {}^0_3R\,{}^3J = \begin{bmatrix}-l_1s_1 - l_2s_{12} & -l_2s_{12}\\ l_1c_1 + l_2c_{12} & l_2c_{12}\end{bmatrix}`,
            html: R`<p>과제 4-1C, 실전 F2에서 그대로 씁니다. 열 하나 = 그 관절만 움직일 때의 끝점 속도.</p>`
          },
          {
            t: '특이점 판정',
            tex: R`\det J = l_1l_2s_2 = 0\ \Leftrightarrow\ \theta_2 = 0\ (\text{쭉 폄}),\ \pi\ (\text{접힘})`,
            html: R`${ls([R`궤적이 특이점을 지나는지: \(\theta_2(t)\)가 구간 안에서 \(0\)이나 \(\pi\)를 지나는지 확인 (단조 증가/감소면 양 끝값만 보면 됨)`, R`특이점에서는 팔 방향 속도를 낼 수 없음 → 그 순간 \(J\)의 두 열이 평행`, R`관절 공간 궤적은 특이점을 지나도 문제없이 움직임. 문제는 직교 공간에서 \(J^{-1}\)을 쓸 때`])}`
          },
          {
            t: '정지 상태에서 필요한 토크',
            tex: R`\tau = \underbrace{J^T\mathcal F}_{\text{외력을 버팀}} + \underbrace{G(\Theta)}_{\text{자기 무게를 버팀}},\qquad G = \begin{bmatrix}m_2l_2gc_{12} + (m_1+m_2)l_1gc_1\\ m_2l_2gc_{12}\end{bmatrix}`,
            html: R`${ls([R`\(J\)와 \(\mathcal F\)는 같은 프레임 (힘이 {3}에서 주어지면 \({}^3J\))`, R`\(\mathcal F\)는 손끝이 환경에 가하는 힘 (Craig 관례)`, R`중력 토크 = (질량) × \(g\) × (관절에서 질량까지의 <b>수평</b> 거리)`, R`모터·짐이 붙으면 같은 점의 질량을 더해서 \(m_1', m_2'\)로 (과제 4-2B)`])}`
          }
        ]
      };
    }
  });

  sec({
    id: 'k-ne-out', group: 'concept', ref: 'Ch6 · 슬라이드 16–21', title: 'K3 · Newton–Euler 바깥쪽 반복 (손계산 핵심)',
    view: V2, grid: [3, 0.5], scale: 0.7, fsize: 1,
    build() {
      const p = { m1: 2, m2: 1, l1: 1, l2: 1 }, q = [PI / 4, PI / 3], r = ne2(q, [1, 0.5], [0.5, 0.2], p);
      return {
        init(S) { arm(S, q, p, { g: true }); },
        steps: [
          {
            t: '평면 2링크·점질량이면 식이 이렇게 줄어든다',
            tex: R`{}^1\omega_1 = \begin{bmatrix}0\\0\\ \dot\theta_1\end{bmatrix},\ {}^1\dot\omega_1 = \begin{bmatrix}0\\0\\ \ddot\theta_1\end{bmatrix},\ {}^2\omega_2 = \begin{bmatrix}0\\0\\ \dot\theta_1+\dot\theta_2\end{bmatrix},\ {}^2\dot\omega_2 = \begin{bmatrix}0\\0\\ \ddot\theta_1+\ddot\theta_2\end{bmatrix},\quad N_i = 0\ (I_{C_i} = 0)`,
            html: R`<p>모든 축이 평행(\(\hat Z\))이라 \({}^i\omega_i\times\dot\theta\hat Z = 0\)이고 각속도·각가속도는 그냥 더하기입니다. 점질량이라 오일러 식 \(N = I\dot\omega + \omega\times I\omega\)도 0입니다.</p>`
          },
          {
            t: '중력 트릭과 링크 1',
            do(S) { arm(S, q, p, { g: true }); avec(S, 'vd1', 'F1', r.vd1, 0.06, { c: 'mute', label: '¹v̇₁ (중력)', w: 0.8 }); avec(S, 'vc1', 'F2', r.vc1, 0.06, { c: 'j1', label: '¹v̇<sub>C1</sub>', w: 1 }); },
            tex: R`{}^0\dot v_0 = \begin{bmatrix}0\\ g\\ 0\end{bmatrix},\quad {}^1\dot v_1 = {}^1_0R\,{}^0\dot v_0 = \begin{bmatrix}gs_1\\ gc_1\\ 0\end{bmatrix},\quad {}^1\dot v_{C_1} = \underbrace{\begin{bmatrix}0\\ l_1\ddot\theta_1\\ 0\end{bmatrix}}_{\dot\omega\times P}+\underbrace{\begin{bmatrix}-l_1\dot\theta_1^2\\ 0\\ 0\end{bmatrix}}_{\omega\times(\omega\times P)}+{}^1\dot v_1`,
            html: R`${ls([R`베이스가 위로 \(g\)만큼 가속한다고 놓으면 모든 질량에 중력이 자동으로 포함됨`, R`\({}^1_0R = R_Z(\theta_1)^T\): \([0, g, 0]\)을 \(-\theta_1\)만큼 돌린 것 → \((gs_1, gc_1, 0)\)`, R`\(\dot\omega\times P\): 링크 방향에 수직 (접선 가속도)`, R`\(\omega\times(\omega\times P)\): 관절을 향함 (구심 가속도, 음의 \(x\))`])}`
          },
          {
            t: '링크 2: 링크 1 끝의 가속도를 물려받는다',
            do(S) { arm(S, q, p, { g: true }); avec(S, 'vd2', 'F2', r.vd2, 0.06, { c: 'mute', label: '²v̇₂', w: 0.8 }); avec(S, 'vc2', 'F3', r.vc2, 0.06, { c: 'j2', label: '²v̇<sub>C2</sub>', w: 1 }); },
            tex: R`{}^2\dot v_2 = {}^2_1R\left({}^1\dot\omega_1\times{}^1P_2 + {}^1\omega_1\times({}^1\omega_1\times{}^1P_2) + {}^1\dot v_1\right) = {}^2_1R\,{}^1\dot v_{C_1},\qquad {}^2\dot v_{C_2} = {}^2\dot\omega_2\times{}^2P_{C_2} + {}^2\omega_2\times({}^2\omega_2\times{}^2P_{C_2}) + {}^2\dot v_2`,
            html: R`<p>점질량이 링크 끝에 있으면 \({}^1P_2 = {}^1P_{C_1} = (l_1, 0, 0)\)이라 <b>\({}^2\dot v_2\)는 \({}^1\dot v_{C_1}\)을 \(-\theta_2\) 돌린 것</b>입니다. 손계산이 훨씬 빨라집니다.</p>
            <p class="note">자주 하는 실수: \({}^2_1R = R_Z(\theta_2)^T\) (역방향 회전), 링크 2의 각속도는 \(\dot\theta_1+\dot\theta_2\) (둘 다 합침), 구심 항은 \(-l\,\omega^2\) (부호 −).</p>`
          }
        ]
      };
    }
  });

  sec({
    id: 'k-ne-in', group: 'concept', ref: 'Ch6 · 슬라이드 21–22', title: 'K4 · 안쪽 반복과 결과 해석',
    view: V2, grid: [3, 0.5], scale: 0.7, fsize: 1,
    build() {
      const p = { m1: 2, m2: 1, l1: 1, l2: 1 }, q = [PI / 4, PI / 3];
      return {
        init(S) { arm(S, q, p); },
        steps: [
          WT({
            t: '끝에서 베이스로: f, n, τ',
            do(S) { arm(S, q, p); FV(S, ne2(q, [1, 0.5], [0.5, 0.2], p), p, { k: 0.03, kt: 8 }); },
            tex: R`{}^2f_2 = {}^2F_2 + {}^2f_3,\quad {}^2n_2 = {}^2P_{C_2}\times{}^2F_2 + {}^2P_3\times{}^2f_3,\quad \tau_2 = n_{2,z} = l_2F_{2,y}\ (f_3 = 0)\\ {}^1f_1 = {}^1_2R\,{}^2f_2 + {}^1F_1,\quad {}^1n_1 = {}^1P_{C_1}\times{}^1F_1 + {}^1_2R\,{}^2n_2 + {}^1P_2\times{}^1_2R\,{}^2f_2,\quad \tau_1 = n_{1,z}`,
            html: R`${FVNOTE}
            ${ls([R`\(P\times F\)에서 \(P = (l, 0, 0)\)이면 \(z\) 성분은 \(l\cdot F_y\) 하나 → 토크 = 링크 길이 × 링크에 수직인 힘 성분`, R`\(\tau_1 = l_1F_{1,y} + \tau_2 + l_1({}^1_2R\,{}^2f_2)_y\)로 쓰면 계산이 짧음 (과제 4-2A 정답의 형태)`, R`손끝에 외력이 있으면 \({}^2f_3\)를 넣음 (\(f_3\)는 손끝이 환경에 가하는 힘)`])}`
          }, ne2(q, [1, 0.5], [0.5, 0.2], p), p, { q, k: 0.03, kt: 8 }),
          {
            t: '닫힌 식 (슬라이드 22 예제의 결과)',
            tex: R`\begin{aligned}\tau_1 &= m_2l_2^2(\ddot\theta_1+\ddot\theta_2) + m_2l_1l_2c_2(2\ddot\theta_1+\ddot\theta_2) + (m_1+m_2)l_1^2\ddot\theta_1 - m_2l_1l_2s_2\dot\theta_2^2 - 2m_2l_1l_2s_2\dot\theta_1\dot\theta_2 + m_2l_2gc_{12} + (m_1+m_2)l_1gc_1\\ \tau_2 &= m_2l_1l_2c_2\ddot\theta_1 + m_2l_1l_2s_2\dot\theta_1^2 + m_2l_2gc_{12} + m_2l_2^2(\ddot\theta_1+\ddot\theta_2)\end{aligned}`,
            html: R`<p>반복 계산 결과를 검산할 때 씁니다. 숫자 하나만 틀려도 두 결과가 달라지므로, 시험에서는 <b>반복 계산 → 닫힌 식으로 검산</b> 순서를 추천합니다.</p>`
          },
          {
            t: '결과를 말로 해석하기',
            do(S) { arm(S, q, p, { g: true }); FV(S, ne2(q, [1, 0.5], [0.5, 0.2], p), p, { show: ['w', 'F', 'tau'], k: 0.03, kt: 8 }); },
            tex: R`\tau = \underbrace{(\ddot\theta\text{ 항})}_{\text{가속}} + \underbrace{(\dot\theta^2,\ \dot\theta_1\dot\theta_2\text{ 항})}_{\text{원심·코리올리}} + \underbrace{(g\text{ 항})}_{\text{중력}}`,
            html: R`<p>"의미를 묻는" 문항에서 쓸 수 있는 관점입니다.</p>
            ${ls([R`어느 항이 가장 큰가? 느린 동작·수평 자세면 중력, 출발·정지 순간이면 가속 항, 빠른 회전이면 원심 항`, R`그 관절이 멈춰 있어도 토크가 필요한 이유: 다른 관절이 만든 원심력·가속을 붙잡아야 함 (\(\tau_2\)의 \(m_2l_1l_2s_2\dot\theta_1^2\))`, R`시간을 바꾸면: \(t_f\)가 절반 → 가속·원심 항 4배, 중력 항 그대로`, R`자세를 바꾸면: \(c_1, c_{12}\)가 0이 되는 자세(링크가 수직)에서 중력 토크 0`])}`
          }
        ]
      };
    }
  });

  /* =================================================================
     ② 연습 예제
     ================================================================= */
  const P4 = { m1: 2, m2: 1, l1: 1, l2: 2, vs: 0.7 };
  /* ---------- X1: HW4 Problem 1 ---------- */
  {
    const c1 = cubic(PI / 6, PI / 3, 4), c2 = cubic(PI / 3, 2 * PI / 3, 4);
    const at = t => { const a = c1.ev(t), b = c2.ev(t); return { q: [a[0], b[0]], qd: [a[1], b[1]], qdd: [a[2], b[2]] }; };
    const s2 = at(2), Jm = J0(s2.q, P4), v0 = mv(Jm, s2.qd), G = mvg(s2.q, [0, 0], [0, 0], P4).G;
    const J3 = [[P4.l1 * Math.sin(s2.q[1]), 0], [P4.l1 * Math.cos(s2.q[1]) + P4.l2, P4.l2]], tF = [J3[0][0] * 1 + J3[1][0] * 1, J3[0][1] * 1 + J3[1][1] * 1];
    sec({
      id: 'x-hw4-1', group: 'example', ref: '과제 4 · 문제 1 (정답 풀이)', title: 'X1 · 과제 4-1: 궤적 → 자코비안 → 특이점 → 버티는 토크',
      view: { pos: [0.3, -6.4, 1.3], target: [0.1, 0, 1.0] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          answers: [{ label: R`\({}^0v_x(2)\)`, val: v0[0], unit: 'm/s', tol: 0.003, dp: 3 }, { label: R`\({}^0v_y(2)\)`, val: v0[1], unit: 'm/s', tol: 0.003, dp: 3 }, { label: R`\(\tau_1\ (E)\)`, val: tF[0] + G[0], unit: 'N·m', tol: 0.02, dp: 2 }, { label: R`\(\tau_2\ (E)\)`, val: tF[1] + G[1], unit: 'N·m', tol: 0.02, dp: 2 }],
          init(S) { arm(S, [PI / 6, PI / 3], P4); },
          steps: [
            {
              t: '문제',
              tex: R`m_1 = 2,\ m_2 = 1\ \text{kg},\quad l_1 = 1,\ l_2 = 2\ \text{m},\qquad \theta_1: \tfrac{\pi}{6}\to\tfrac{\pi}{3},\quad \theta_2: \tfrac{\pi}{3}\to\tfrac{2\pi}{3},\quad t_f = 4\ \text{s}`,
              html: R`<p>점질량 2링크 평면 팔(슬라이드 22와 같은 모델)로 집어서 옮기는 작업입니다.</p>
              <ol class="ls"><li>(A) 일반 \(t_0, t_f\)에 대한 3차식 계수 유도</li><li>(B) \(t_0 = 0, t_f = 4\)인 두 관절 궤적</li><li>(C) 속도 전파로 \({}^0J\)와 \(t = 2\) s의 끝점 속도</li><li>(D) 궤적이 특이점을 지나는지</li><li>(E) \(t = 2\) s 자세에서 정지해 \({}^3F_3 = [1\ 1\ 0]^T\) N을 버티는 토크</li></ol>`
            },
            {
              t: '(A)·(B) 궤적',
              do(S) { arm(S, s2.q, P4); },
              tex: R`a_0 = \theta_0,\ a_1 = 0,\ a_2 = \tfrac{3\Delta\theta}{16},\ a_3 = -\tfrac{\Delta\theta}{32}:\quad \theta_1 = \tfrac{\pi}{6} + \tfrac{\pi}{32}t^2 - \tfrac{\pi}{192}t^3,\quad \theta_2 = \tfrac{\pi}{3} + \tfrac{\pi}{16}t^2 - \tfrac{\pi}{96}t^3\\ t = 2:\ \Theta = \left(\tfrac{\pi}{4}, \tfrac{\pi}{2}\right),\quad \dot\Theta = \left(\tfrac{\pi}{16}, \tfrac{\pi}{8}\right)\ \text{rad/s},\quad \ddot\Theta = 0`,
              html: R`<p>\(t = 2\)는 가운데 시점이라 위치는 정확히 중간값, 속도는 최대(\(1.5\Delta\theta/t_f\)), 가속도는 0입니다(K1). 일반 \(t_0\) 유도는 K1의 메모 식과 같습니다.</p>`
            },
            {
              t: '(C) 자코비안과 끝점 속도',
              do(S) { arm(S, s2.q, P4); fr(S, 'G0', fromRp(R3(base), p3(S.frames.F3.T)), { hidden: true }); vec(S, 'v', { f: 'G0', p: O }, { f: 'G0', p: [v0[0] * 0.7, v0[1] * 0.7, 0] }, { c: 'pt', label: '⁰v', w: 1.2 }); },
              tex: R`{}^0J = \begin{bmatrix}-s_1 - 2s_{12} & -2s_{12}\\ c_1 + 2c_{12} & 2c_{12}\end{bmatrix} = ${bm(Jm, 3)},\qquad {}^0v = {}^0J\begin{bmatrix}\pi/16\\ \pi/8\end{bmatrix} = ${cv(v0, 3)}\ \text{m/s},\ \ |v| = ${f(Math.hypot(...v0), 3)}`,
              html: R`<p>속도 전파: \({}^3v_3 = (l_1s_2\dot\theta_1,\ l_1c_2\dot\theta_1 + l_2(\dot\theta_1+\dot\theta_2))\)를 \({}^0_3R = R_Z(\theta_1+\theta_2)\)로 돌리면 \({}^0J\)가 나옵니다(K2). 정확한 값: \({}^0v = (-7\sqrt2\pi/32,\ -5\sqrt2\pi/32)\).</p>`
            },
            {
              t: '(D) 특이점을 지나는가',
              tex: R`\det{}^0J = l_1l_2s_2 = 2s_2,\qquad \dot\theta_2(t) = \tfrac{\pi}{32}t(4-t) \ge 0\ \Rightarrow\ \tfrac{\pi}{3}\le\theta_2\le\tfrac{2\pi}{3}\ \Rightarrow\ \det J \ge \sqrt3 > 0`,
              html: R`<p>\(\theta_2\)가 단조 증가하므로 양 끝값만 보면 됩니다. \(s_2\)가 0이 되는 \(0, \pi\)를 지나지 않으므로 특이점이 없고, \(\theta_2 = \pi/2\)인 \(t = 2\)에서 \(\det J\)가 최대(=2)입니다.</p>`
            },
            WT({
              t: '(E) 외력 + 자기 무게를 버티는 토크',
              do(S) { arm(S, s2.q, P4, { f3: true }); FV(S, ne2(s2.q, [0, 0], [0, 0], P4, [1, 1, 0]), P4, { show: ['w', 'ext', 'tau'], k: 0.03, ke: 0.6, kt: 10 }); },
              tex: R`{}^3J = \begin{bmatrix}l_1s_2 & 0\\ l_1c_2+l_2 & l_2\end{bmatrix} = \begin{bmatrix}1&0\\2&2\end{bmatrix},\ \ \tau_F = {}^3J^T\,{}^3F = ${cv(tF, 0)},\ \ G = ${cv(G, 2)},\ \ \tau = \tau_F + G = ${cv([tF[0] + G[0], tF[1] + G[1]], 2)}\ \text{N·m}`,
              html: R`${ls([R`힘이 {3}에서 주어졌으므로 \({}^3J\)를 씀 (프레임 맞추기)`, R`\(\tau_2 < 0\): 링크 2가 \(3\pi/4\) 방향(왼쪽 위)으로 기울어 있어 중력이 반시계 반대 방향으로 끌어내림 → 시계 방향 토크로는 부족하고 반대로 잡아야 함`, R`정답 풀이도 외력 부분과 중력 부분을 더해 \((9.94, -11.87)\) N·m`])}`
            }, ne2(s2.q, [0, 0], [0, 0], P4, [1, 1, 0]), P4, { q: s2.q, k: 0.03, ke: 0.6, kt: 10 })
          ]
        };
      }
    });
  }

  /* ---------- X2: HW4 Problem 2 ---------- */
  {
    const t = 2, q = [Math.cos(t), t], qd = [-Math.sin(t), 1], qdd = [-Math.cos(t), 0];
    const r = ne2(q, qd, qdd, P4), mv2 = mvg(q, qd, qdd, P4);
    const PB = { m1: 2.5, m2: 3, l1: 1, l2: 2 }, qB = [15 / DEG, 20 / DEG], GB = mvg(qB, [0, 0], [0, 0], PB).G;
    sec({
      id: 'x-hw4-2', group: 'example', ref: '과제 4 · 문제 2 (정답 풀이)', title: 'X2 · 과제 4-2: Newton–Euler 손계산',
      view: { pos: [0.3, -6.4, 1.3], target: [0.1, 0, 1.0] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          answers: [{ label: R`\(\tau_1\ (B)\)`, val: GB[0], unit: 'N·m', tol: 0.05, dp: 2 }, { label: R`\(\tau_2\ (B)\)`, val: GB[1], unit: 'N·m', tol: 0.05, dp: 2 }, { label: R`\(\tau_1\ (C)\)`, val: r.tau[0], unit: 'N·m', tol: 0.03, dp: 2 }, { label: R`\(\tau_2\ (C)\)`, val: r.tau[1], unit: 'N·m', tol: 0.02, dp: 2 }],
          init(S) { arm(S, q, P4, { g: true }); },
          steps: [
            {
              t: '문제',
              tex: R`m_1 = 2,\ m_2 = 1\ \text{kg},\ l_1 = 1,\ l_2 = 2\ \text{m},\ g = 9.81:\quad \text{(B) } \Theta = (15^\circ, 20^\circ)\ \text{정지},\quad \text{(C) } \theta_1 = \cos t,\ \theta_2 = t\ \text{(rad)},\ t = 2\ \text{s}`,
              html: R`<ol class="ls"><li>(A) 반복 Newton–Euler로 토크 식을 <b>손으로</b> 유도</li><li>(B) 관절 2 축에 0.5 kg 모터, 링크 2 끝에 2 kg 엔드이펙터를 달고 정지 자세 유지 → 필요한 연속 토크</li><li>(C) 주어진 시간 함수로 움직일 때 \(t = 2\) s의 토크</li></ol>`
            },
            {
              t: '(A) 바깥쪽 반복',
              tex: R`\begin{aligned}{}^1\dot v_{C_1} &= \begin{bmatrix}-l_1\dot\theta_1^2 + gs_1\\ l_1\ddot\theta_1 + gc_1\\ 0\end{bmatrix},\qquad {}^2\dot v_2 = {}^2_1R\,{}^1\dot v_{C_1} = \begin{bmatrix}l_1s_2\ddot\theta_1 - l_1c_2\dot\theta_1^2 + gs_{12}\\ l_1c_2\ddot\theta_1 + l_1s_2\dot\theta_1^2 + gc_{12}\\ 0\end{bmatrix}\\ {}^2\dot v_{C_2} &= \begin{bmatrix}l_1s_2\ddot\theta_1 - l_1c_2\dot\theta_1^2 - l_2(\dot\theta_1+\dot\theta_2)^2 + gs_{12}\\ l_1c_2\ddot\theta_1 + l_1s_2\dot\theta_1^2 + l_2(\ddot\theta_1+\ddot\theta_2) + gc_{12}\\ 0\end{bmatrix},\qquad F_i = m_i\dot v_{C_i},\ N_i = 0\end{aligned}`,
              html: R`<p>K3의 순서 그대로입니다. \({}^2_1R = R_Z(\theta_2)^T\)를 곱할 때 \(\cos, \sin\) 합 공식으로 \(s_{12}, c_{12}\)가 나옵니다.</p>`
            },
            {
              t: '(A) 안쪽 반복과 닫힌 식',
              tex: R`\tau_2 = l_2F_{2,y},\qquad \tau_1 = l_1F_{1,y} + \tau_2 + l_1({}^1_2R\,{}^2f_2)_y\ \ \Rightarrow\ \ \begin{aligned}\tau_1 &= (7+4c_2)\ddot\theta_1 + (4+2c_2)\ddot\theta_2 - 2s_2\dot\theta_2^2 - 4s_2\dot\theta_1\dot\theta_2 + 2gc_{12} + 3gc_1\\ \tau_2 &= (4+2c_2)\ddot\theta_1 + 4\ddot\theta_2 + 2s_2\dot\theta_1^2 + 2gc_{12}\end{aligned}`,
              html: R`<p>슬라이드 22 예제의 닫힌 식에 \(m_1 = 2, m_2 = 1, l_1 = 1, l_2 = 2\)를 넣은 것과 같습니다(K4).</p>`
            },
            {
              t: '(B) 모터·짐이 붙은 정지 자세',
              do(S) { arm(S, qB, P4); FV(S, ne2(qB, [0, 0], [0, 0], PB), PB, { show: ['w', 'f', 'tau'], k: 0.012, kt: 2.5 }); },
              tex: R`m_1' = 2 + 0.5 = 2.5,\ \ m_2' = 1 + 2 = 3:\quad \tau_2 = m_2'l_2gc_{12} = ${f(GB[1], 2)},\quad \tau_1 = m_2'l_2gc_{12} + (m_1'+m_2')l_1gc_1 = ${f(GB[0], 2)}\ \text{N·m}`,
              html: R`${ls([R`관절 1 모터는 회전축 위에 있어 관절 1에 지렛대가 없음 → 토크에 기여 없음`, R`관절 2 모터는 링크 1 끝 = \(m_1\)과 같은 점 → \(m_1\)에 더함`, R`엔드이펙터는 링크 2 끝 = \(m_2\)와 같은 점 → \(m_2\)에 더함`, R`정지 상태라 \(\tau = G\)만 남음. "연속 토크"는 이 값을 계속 내야 한다는 뜻 (모터 선정 기준)`])}`
            },
            {
              t: '(C) t = 2 s의 상태',
              do(S) { arm(S, q, P4, { g: true }); },
              tex: R`\theta = (\cos2,\ 2) = (${f(q[0], 4)},\ 2),\quad \dot\theta = (-\sin2,\ 1) = (${f(qd[0], 4)},\ 1),\quad \ddot\theta = (-\cos2,\ 0) = (${f(qdd[0], 4)},\ 0)`,
              html: R`<p>시간 함수를 직접 미분합니다(K1의 실수 주의). 각도는 rad 그대로 씁니다.</p>`
            },
            {
              t: '(C) 바깥쪽 반복의 숫자',
              do(S) { arm(S, q, P4, { g: true }); avec(S, 'a1', 'F2', r.vc1, 0.05, { c: 'j1', label: '¹v̇<sub>C1</sub>', w: 1 }); avec(S, 'a2', 'F3', r.vc2, 0.05, { c: 'j2', label: '²v̇<sub>C2</sub>', w: 1 }); },
              tex: R`{}^1\dot v_{C_1} = ${cv(r.vc1, 3)},\quad {}^2\dot v_{C_2} = ${cv(r.vc2, 3)},\qquad {}^1F_1 = ${cv(r.F1, 3)},\quad {}^2F_2 = ${cv(r.F2, 3)}\ \text{N}`,
              html: R`<p>화살표는 각 질량의 가속도(중력 트릭 포함)입니다. 링크 1의 질량은 거의 위쪽(중력을 버티는 방향)으로, 링크 2의 질량은 링크 2 방향으로 크게 가속됩니다.</p>`
            },
            WT({
              t: '(C) 안쪽 반복과 해석',
              do(S) { arm(S, q, P4); FV(S, r, P4, { k: 0.025, kt: 6 }); },
              tex: R`\tau_2 = l_2F_{2,y} = 2(${f(r.F2[1], 3)}) = ${f(r.tau[1], 2)},\quad {}^1f_1 = ${cv(r.f1, 3)},\quad \tau_1 = ${f(r.tau[0], 2)}\ \text{N·m}\\ \text{검산: } \tau_1 = \underbrace{${f(mv2.Ma[0], 3)}}_{\ddot\theta} + \underbrace{${f(mv2.V[0], 3)}}_{\dot\theta^2} + \underbrace{${f(mv2.G[0], 3)}}_{g},\quad \tau_2 = ${f(mv2.Ma[1], 3)} + ${f(mv2.V[1], 3)} + (${f(mv2.G[1], 3)})`,
              html: R`<p>\(\tau_1\)의 대부분은 중력입니다. 링크 1이 거의 수평(\(c_1 \approx 0.91\))이라 두 질량의 지렛대가 길기 때문입니다. 링크 2는 거의 수직(\(c_{12} \approx -0.01\))이라 중력 토크가 거의 없습니다.</p>`
            }, r, P4, { q, k: 0.025, kt: 6 })
          ]
        };
      }
    });
  }

  /* ---------- X3: repeatable hand-calculation drill (slide 21) ---------- */
  sec({
    id: 'x-ne-drill', group: 'example', ref: '슬라이드 21 · 손계산 반복 연습', title: 'X3 · Newton–Euler 손계산 드릴 (숫자 바꾸기)',
    view: V2, grid: [3, 0.5], scale: 0.7, fsize: 1,
    params: {
      orig: { m1: 2, m2: 1, l1: 1, l2: 1, q1: 30, q2: 60, w1: 1, w2: 0.5, a1: 0.5, a2: -1 }, origLabel: '기본 숫자',
      rand() { return { m1: pick(1, 4), m2: pick(1, 3), l1: pick(5, 12) / 10, l2: pick(5, 12) / 10, q1: pick(-6, 12) * 15, q2: pick(1, 10) * 15, w1: pick(-4, 4) / 2, w2: pick(-4, 4) / 2, a1: pick(-4, 4) / 2, a2: pick(-4, 4) / 2 }; }
    },
    build(P) {
      const p = { m1: P.m1, m2: P.m2, l1: P.l1, l2: P.l2 }, q = [P.q1 / DEG, P.q2 / DEG], qd = [P.w1, P.w2], qdd = [P.a1, P.a2];
      const r = ne2(q, qd, qdd, p), c = mvg(q, qd, qdd, p);
      return {
        calcData: { r, c },
        answers: [{ label: R`\(\tau_1\)`, val: r.tau[0], unit: 'N·m', tol: 0.03, dp: 3 }, { label: R`\(\tau_2\)`, val: r.tau[1], unit: 'N·m', tol: 0.02, dp: 3 }],
        init(S) { arm(S, q, p, { g: true }); },
        steps: [
          {
            t: '문제',
            tex: R`m = (${P.m1}, ${P.m2})\ \text{kg},\ l = (${P.l1}, ${P.l2})\ \text{m},\ \Theta = (${P.q1}^\circ, ${P.q2}^\circ),\ \dot\Theta = (${P.w1}, ${P.w2})\ \text{rad/s},\ \ddot\Theta = (${P.a1}, ${P.a2})\ \text{rad/s}^2`,
            html: R`<p>슬라이드 22의 점질량 2링크 팔입니다. 슬라이드 21의 반복 알고리즘을 <b>한 줄씩 손으로</b> 계산하고 닫힌 식으로 검산하세요. 위의 "새 숫자"로 몇 번이든 다시 연습할 수 있습니다.</p>`
          },
          {
            t: '① 링크 1: ¹v̇₁, ¹v̇_C1, ¹F₁',
            do(S) { arm(S, q, p, { g: true }); avec(S, 'a1', 'F2', r.vc1, 0.05, { c: 'j1', label: '¹v̇<sub>C1</sub>', w: 1 }); },
            tex: R`{}^1\dot v_1 = \begin{bmatrix}gs_1\\ gc_1\\ 0\end{bmatrix} = ${cv(r.vd1, 3)},\quad {}^1\dot v_{C_1} = \begin{bmatrix}-l_1\dot\theta_1^2 + gs_1\\ l_1\ddot\theta_1 + gc_1\\ 0\end{bmatrix} = ${cv(r.vc1, 3)},\quad {}^1F_1 = m_1{}^1\dot v_{C_1} = ${cv(r.F1, 3)}`,
            html: R`<p>\({}^1\omega_1 = (0, 0, ${P.w1})\), \({}^1\dot\omega_1 = (0, 0, ${P.a1})\).</p>`
          },
          {
            t: '② 링크 2: ²v̇₂, ²v̇_C2, ²F₂',
            do(S) { arm(S, q, p, { g: true }); avec(S, 'a2', 'F3', r.vc2, 0.05, { c: 'j2', label: '²v̇<sub>C2</sub>', w: 1 }); },
            tex: R`{}^2\dot v_2 = R_Z(\theta_2)^T\,{}^1\dot v_{C_1} = ${cv(r.vd2, 3)},\quad {}^2\dot v_{C_2} = \begin{bmatrix}-l_2(\dot\theta_1+\dot\theta_2)^2\\ l_2(\ddot\theta_1+\ddot\theta_2)\\ 0\end{bmatrix} + {}^2\dot v_2 = ${cv(r.vc2, 3)},\quad {}^2F_2 = ${cv(r.F2, 3)}`,
            html: R`<p>\({}^2\omega_2 = (0, 0, ${f(P.w1 + P.w2, 2)})\), \({}^2\dot\omega_2 = (0, 0, ${f(P.a1 + P.a2, 2)})\).</p>`
          },
          WT({
            t: '③ 안쪽: τ₂, ¹f₁, τ₁',
            do(S) { arm(S, q, p); FV(S, r, p, { k: 0.025, kt: 8 }); },
            tex: R`\tau_2 = l_2F_{2,y} = ${f(r.tau[1], 3)},\quad {}^1_2R\,{}^2f_2 = ${cv(r.Rf2, 3)},\quad \tau_1 = l_1F_{1,y} + \tau_2 + l_1({}^1_2R\,{}^2f_2)_y = ${f(r.tau[0], 3)}\ \text{N·m}`,
            html: R`<p>점질량이고 외력이 없으므로 \({}^2f_2 = {}^2F_2\)입니다.</p>${FVNOTE}`
          }, r, p, { q, k: 0.025, kt: 8 }),
          {
            t: '④ 닫힌 식으로 검산하고 해석하기',
            tex: R`\tau = \underbrace{${cv(c.Ma, 3)}}_{\ddot\theta\ \text{항}} + \underbrace{${cv(c.V, 3)}}_{\dot\theta\ \text{항}} + \underbrace{${cv(c.G, 3)}}_{g\ \text{항}} = ${cv(c.tau, 3)}`,
            html: R`<p>반복 계산과 같으면 성공입니다. 그다음 "어느 항이 가장 큰가, 왜 그런가"를 한 문장으로 써 보세요(K4).</p>`
          }
        ]
      };
    }
  });

  /* =================================================================
     ③ 실전 기말 문제
     ================================================================= */
  /* ---------- F1: trajectory → NE → τ at an instant ---------- */
  {
    const p = { m1: 2, m2: 1, l1: 1, l2: 1 }, T = 2, ts = 0.5;
    const c1 = cubic(0, PI / 2, T), c2 = cubic(PI / 2, 0, T), A = c1.ev(ts), B = c2.ev(ts);
    const q = [A[0], B[0]], qd = [A[1], B[1]], qdd = [A[2], B[2]], r = ne2(q, qd, qdd, p), c = mvg(q, qd, qdd, p);
    const s1 = Math.sin(q[0]), k1 = Math.cos(q[0]), s2 = Math.sin(q[1]), k2 = Math.cos(q[1]), k12 = Math.cos(q[0] + q[1]);
    const ch = cubic(0, PI / 2, 1).ev(0.25), chb = cubic(PI / 2, 0, 1).ev(0.25), cH = mvg([ch[0], chb[0]], [ch[1], chb[1]], [ch[2], chb[2]], p);
    sec({
      id: 'f-1', group: 'practice', ref: '실전 · Trajectory → Dynamics → τ(t*)', title: 'F1 · 들어 올리는 동안 모터가 내는 토크',
      view: V2, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          calcData: { q, qd, qdd, r, c, cH },
          answers: [{ label: R`\(\tau_1(0.5)\)`, val: r.tau[0], unit: 'N·m', tol: 0.03, dp: 2 }, { label: R`\(\tau_2(0.5)\)`, val: r.tau[1], unit: 'N·m', tol: 0.02, dp: 3 }],
          init(S) { arm(S, [0, PI / 2], p, { g: true }); },
          steps: [
            {
              t: '문제',
              html: head(1, 35, R`<p>The two-link planar arm of slide 22 (point masses at the distal ends, \(m_1 = 2\), \(m_2 = 1\) kg, \(l_1 = l_2 = 1\) m, \(g = 9.81\) m/s² along \(-\hat Y_0\)) moves from \(\Theta = (0, \pi/2)\) to \(\Theta = (\pi/2, 0)\) in \(t_f = 2\) s. Each joint follows a cubic polynomial that starts and ends at rest.</p>
              <p>(a) Find \(\theta_i(t)\) and the joint positions, velocities and accelerations at \(t = 0.5\) s. Show that \(\theta_1 + \theta_2\) stays constant during the motion and explain what this means for link 2.</p>
              <p>(b) Using the outward Newton–Euler iteration, find \({}^2\omega_2\), \({}^2\dot\omega_2\) and \({}^2\dot v_{C_2}\) at \(t = 0.5\) s. Explain why \({}^2\omega_2 = 0\) even though both joints are moving.</p>
              <p>(c) Using the inward iteration, find \(\tau_1\) and \(\tau_2\) at \(t = 0.5\) s.</p>
              <p>(d) Which effect (acceleration, velocity, gravity) dominates \(\tau_1\) at this instant? If the same motion had to be done in \(t_f = 1\) s, which parts of the torque at the corresponding instant would change, and by how much?</p>`)
            },
            {
              t: '(a) 궤적과 t = 0.5 s의 상태',
              do(S) { arm(S, q, p, { g: true }); },
              tex: AL(HD('① 일반식: 정지 → 정지 3차 다항식'), TX.cubic, TX.cubicD,
                HD('② 계수 구하기 (tf = 2)'),
                R`&\text{관절 1: } \theta_0 = 0,\ \theta_f = \tfrac{\pi}{2}\ \Rightarrow\ a_2 = \frac{3(\pi/2 - 0)}{2^2} = \frac{3\pi}{8} = ${f(c1.a[2], 4)},\ \ a_3 = -\frac{2(\pi/2 - 0)}{2^3} = -\frac{\pi}{8} = ${f(c1.a[3], 4)}`,
                R`&\text{관절 2: } \theta_0 = \tfrac{\pi}{2},\ \theta_f = 0\ \Rightarrow\ a_2 = \frac{3(0 - \pi/2)}{2^2} = -\frac{3\pi}{8} = ${f(c2.a[2], 4)},\ \ a_3 = -\frac{2(0 - \pi/2)}{2^3} = \frac{\pi}{8} = ${f(c2.a[3], 4)}`,
                HD('③ t = 0.5 대입'),
                R`&\theta_1 = \tfrac{3\pi}{8}(0.5)^2 - \tfrac{\pi}{8}(0.5)^3 = ${f(q[0], 4)},\quad \dot\theta_1 = 2\cdot\tfrac{3\pi}{8}(0.5) + 3\left(-\tfrac{\pi}{8}\right)(0.5)^2 = ${f(qd[0], 4)},\quad \ddot\theta_1 = 2\cdot\tfrac{3\pi}{8} + 6\left(-\tfrac{\pi}{8}\right)(0.5) = ${f(qdd[0], 4)}`,
                R`&\theta_2 = \tfrac{\pi}{2} - \tfrac{3\pi}{8}(0.5)^2 + \tfrac{\pi}{8}(0.5)^3 = ${f(q[1], 4)},\quad \dot\theta_2 = 2\left(-\tfrac{3\pi}{8}\right)(0.5) + 3\cdot\tfrac{\pi}{8}(0.5)^2 = ${f(qd[1], 4)},\quad \ddot\theta_2 = 2\left(-\tfrac{3\pi}{8}\right) + 6\cdot\tfrac{\pi}{8}(0.5) = ${f(qdd[1], 4)}`,
                HD('④ 합'), R`&\theta_1 + \theta_2 = \tfrac{\pi}{2} + \left(\tfrac{3\pi}{8} - \tfrac{3\pi}{8}\right)t^2 + \left(-\tfrac{\pi}{8} + \tfrac{\pi}{8}\right)t^3 = \tfrac{\pi}{2}\ \ (\text{모든 } t)`),
              html: R`<p>\(\Delta\theta_1 = +\pi/2\), \(\Delta\theta_2 = -\pi/2\)이고 시간이 같으므로 \(\theta_2(t) = \pi/2 - \theta_1(t)\), 즉 <b>\(\theta_1+\theta_2 = \pi/2\)로 항상 일정</b>합니다.</p>
              <p>의미: 링크 2의 절대 방향은 \(\theta_1+\theta_2\)이므로 링크 2는 계속 <b>수직으로 선 채</b> 회전 없이 평행 이동만 합니다(화면의 분홍 링크).</p>`
            },
            {
              t: '(b) 바깥쪽 반복',
              do(S) { arm(S, q, p, { g: true }); avec(S, 'a1', 'F2', r.vc1, 0.05, { c: 'j1', label: '¹v̇<sub>C1</sub>', w: 1 }); avec(S, 'a2', 'F3', r.vc2, 0.05, { c: 'j2', label: '²v̇<sub>C2</sub>', w: 1 }); },
              tex: AL(HD('① 일반식: 바깥쪽 반복 (회전 관절)'), TX.out,
                HD('② 이 팔에 맞추기'),
                R`&\text{평면 팔이라 } \omega,\ \dot\omega \text{는 } z \text{ 성분만},\quad {}^1P_2 = {}^1P_{C_1} = (l_1, 0, 0),\ \ {}^2P_{C_2} = (l_2, 0, 0),\quad \text{중력 트릭 } {}^0\dot v_0 = g\hat Y_0`,
                R`&(0,0,\dot\omega)\times(l,0,0) = (0,\ l\dot\omega,\ 0),\qquad (0,0,\omega)\times\big((0,0,\omega)\times(l,0,0)\big) = (-l\omega^2,\ 0,\ 0)`,
                HD('③ 링크 1'),
                R`&{}^1\omega_1 = \dot\theta_1 = ${f(qd[0], 4)},\qquad {}^1\dot\omega_1 = \ddot\theta_1 = ${f(qdd[0], 4)}`,
                R`&\theta_1 = ${f(q[0], 4)}\ \text{rad} = ${f(q[0] * DEG, 2)}^\circ\ \ ((\text{a})\text{에서 구한 값})\ \Rightarrow\ s_1 = \sin\theta_1 = ${f(s1, 4)},\ \ c_1 = \cos\theta_1 = ${f(k1, 4)}`,
                R`&{}^1\dot v_1 = {}^1_0R\,(0,\ g,\ 0) = (g\sin\theta_1,\ g\cos\theta_1)`,
                R`&\phantom{{}^1\dot v_1} = \big(9.81\sin(${f(q[0], 4)}),\ 9.81\cos(${f(q[0], 4)})\big) = \big(9.81(${f(s1, 4)}),\ 9.81(${f(k1, 4)})\big) = ${v2(r.vd1)}`,
                R`&{}^1\dot v_{C_1} = (-l_1\dot\theta_1^2 + g s_1,\ \ l_1\ddot\theta_1 + g c_1) = \big(-1(${f(qd[0], 4)})^2 + ${pn(r.vd1[0])},\ \ 1(${f(qdd[0], 4)}) + ${pn(r.vd1[1])}\big) = ${v2(r.vc1)}`,
                HD('④ 링크 2'),
                R`&{}^2\omega_2 = \dot\theta_1 + \dot\theta_2 = ${f(qd[0], 4)} + ${pn(qd[1], 4)} = 0,\qquad {}^2\dot\omega_2 = \ddot\theta_1 + \ddot\theta_2 = ${f(qdd[0], 4)} + ${pn(qdd[1], 4)} = 0`,
                R`&{}^2\dot v_2 = {}^2_1R\big({}^1\dot\omega_1\times{}^1P_2 + {}^1\omega_1\times({}^1\omega_1\times{}^1P_2) + {}^1\dot v_1\big) = R_Z(\theta_2)^T\,{}^1\dot v_{C_1}\quad (\because {}^1P_2 = {}^1P_{C_1})`,
                R`&c_2 = \cos(${f(q[1], 4)}) = ${f(k2, 4)},\ \ s_2 = \sin(${f(q[1], 4)}) = ${f(s2, 4)}\quad (\theta_2 = ${f(q[1] * DEG, 2)}^\circ)`,
                R`&\phantom{{}^2\dot v_2} = (c_2x + s_2y,\ -s_2x + c_2y) = \big(${f(k2, 4)}(${f(r.vc1[0])}) + ${f(s2, 4)}(${f(r.vc1[1])}),\ -${f(s2, 4)}(${f(r.vc1[0])}) + ${f(k2, 4)}(${f(r.vc1[1])})\big) = ${v2(r.vd2)}`,
                R`&{}^2\dot v_{C_2} = 0\times{}^2P_{C_2} + 0\times(0\times{}^2P_{C_2}) + {}^2\dot v_2 = ${v2(r.vc2)}`),
              html: R`<p>\(\dot\theta_1 + \dot\theta_2 = 0\)이라 링크 2의 각속도·각가속도가 0입니다(a에서 본 평행 이동). 그래서 \({}^2\dot v_{C_2}\)에는 링크 2 자신의 접선·구심 항이 없고, 링크 1 끝에서 물려받은 가속도(\({}^2\dot v_2\))만 남습니다.</p>`
            },
            WT({
              t: '(c) 안쪽 반복',
              do(S) { arm(S, q, p); FV(S, r, p, { k: 0.025, kt: 8 }); },
              tex: AL(HD('① 일반식: 안쪽 반복'), TX.inw,
                R`&(l,0,0)\times(F_x,F_y,0) = (0,\ 0,\ lF_y)\ \ \Rightarrow\ \ \text{토크에는 링크에 수직인 성분 } F_y \text{만 들어감}`,
                HD('② 링크 2 (손끝 외력 없음: ³f₃ = ³n₃ = 0)'),
                R`&{}^2F_2 = m_2\,{}^2\dot v_{C_2} = 1\cdot${v2(r.vc2)} = ${v2(r.F2)}`,
                R`&{}^2f_2 = {}^2_3R\cdot 0 + {}^2F_2 = ${v2(r.f2)}`,
                R`&\tau_2 = \big(0 + 0 + {}^2P_{C_2}\times{}^2F_2 + {}^2P_3\times 0\big)_z = l_2F_{2,y} = 1(${f(r.F2[1])}) = ${f(r.tau[1])}\ \text{N·m}`,
                HD('③ 링크 1'),
                R`&{}^1F_1 = m_1\,{}^1\dot v_{C_1} = 2\cdot${v2(r.vc1)} = ${v2(r.F1)}`,
                R`&{}^1_2R\,{}^2f_2 = (c_2f_{2,x} - s_2f_{2,y},\ s_2f_{2,x} + c_2f_{2,y}) = \big(${f(k2, 4)}(${f(r.f2[0])}) - ${f(s2, 4)}(${f(r.f2[1])}),\ ${f(s2, 4)}(${f(r.f2[0])}) + ${f(k2, 4)}(${f(r.f2[1])})\big) = ${v2(r.Rf2)}`,
                R`&{}^1f_1 = {}^1_2R\,{}^2f_2 + {}^1F_1 = ${v2(r.Rf2)} + ${v2(r.F1)} = ${v2(r.f1)}`,
                R`&\tau_1 = \big({}^1P_{C_1}\times{}^1F_1\big)_z + \big({}^1_2R\,{}^2n_2\big)_z + \big({}^1P_2\times{}^1_2R\,{}^2f_2\big)_z = l_1F_{1,y} + \tau_2 + l_1({}^1_2R\,{}^2f_2)_y`,
                R`&\phantom{\tau_1} = 1(${f(r.F1[1])}) + ${pn(r.tau[1])} + 1(${f(r.Rf2[1])}) = ${f(r.tau[0])}\ \text{N·m}`),
              html: R`${FVNOTE}<p>링크 2는 수직이라 중력 토크가 0인데도 \(\tau_2 \ne 0\)입니다. 링크 1이 질량 \(m_2\)를 옆으로 가속시키므로, 링크 2를 세운 채로 유지하려면 관절 2가 그만큼 버텨야 합니다.</p>`
            }, r, p, { q, k: 0.025, kt: 8 }),
            {
              t: '(d) 무엇이 지배하나, 시간을 줄이면 · M·V·G 사용 (범위 밖 방법)',
              do(S) { arm(S, q, p); FV(S, r, p, { show: ['w', 'F', 'tau'], k: 0.025, kt: 8 }); },
              tex: AL(HD('① 일반식: 닫힌 꼴 (항을 나눠 보기 위해)'), TX.mvg(''),
                HD('② t = 0.5 값 대입 (m₁ = 2, m₂ = 1, l₁ = l₂ = 1)'),
                R`&c_1 = \cos(${f(q[0], 4)}) = ${f(k1, 4)},\ \ c_2 = \cos(${f(q[1], 4)}) = ${f(k2, 4)},\ \ s_2 = \sin(${f(q[1], 4)}) = ${f(s2, 4)},\ \ c_{12} = \cos(\theta_1 + \theta_2) = \cos\tfrac{\pi}{2} = 0`,
                R`&M_{11} = (2+1)(1)^2 + 1(1)^2 + 2(1)(1)(1)(${f(k2, 4)}) = ${f(c.M[0][0], 4)},\qquad M_{12} = 1(1)^2 + 1(1)(1)(${f(k2, 4)}) = ${f(c.M[0][1], 4)}`,
                R`&(M\ddot\Theta)_1 = M_{11}\ddot\theta_1 + M_{12}\ddot\theta_2 = ${f(c.M[0][0], 4)}(${f(qdd[0], 4)}) + ${f(c.M[0][1], 4)}(${f(qdd[1], 4)}) = ${f(c.Ma[0])}`,
                R`&V_1 = -(1)(1)(1)(${f(s2, 4)})(${f(qd[1], 4)})^2 - 2(1)(1)(1)(${f(s2, 4)})(${f(qd[0], 4)})(${f(qd[1], 4)}) = ${f(c.V[0])}`,
                R`&G_1 = 1(1)(9.81)(0) + (2+1)(1)(9.81)(${f(k1, 4)}) = ${f(c.G[0])}`,
                R`&\tau_1 = \underbrace{${f(c.Ma[0], 2)}}_{\ddot\theta} + \underbrace{${pn(c.V[0], 2)}}_{\dot\theta} + \underbrace{${f(c.G[0], 2)}}_{g} = ${f(c.tau[0], 2)}\ \text{N·m}`,
                HD('③ tf = 1 s, 같은 진행 시점 t = 0.25 s'),
                R`&a_2 \propto \tfrac{1}{t_f^2},\ a_3 \propto \tfrac{1}{t_f^3}\ \Rightarrow\ \dot\theta \times 2,\ \ \ddot\theta \times 4,\ \ \Theta \text{ 그대로}\ \Rightarrow\ M\ddot\Theta \times 4,\ \ V\ (\propto\dot\theta^2) \times 4,\ \ G \text{ 그대로}`,
                R`&\tau_1 = 4(${f(c.Ma[0], 2)}) + 4(${f(c.V[0], 2)}) + ${f(c.G[0], 2)} = ${f(cH.Ma[0], 2)} + ${pn(cH.V[0], 2)} + ${f(cH.G[0], 2)} = ${f(cH.tau[0], 2)}\ \text{N·m}`),
              html: R`${ls([R`이 순간 \(\tau_1\)의 대부분은 중력: 링크 1이 아직 낮아(\(\theta_1 \approx 14^\circ\)) 두 질량의 수평 지렛대가 김`, R`\(t_f\)를 절반으로 하면 같은 진행 시점에서 \(\dot\theta\)는 2배, \(\ddot\theta\)는 4배 → 가속 항과 속도 항이 모두 정확히 4배`, R`자세가 같으므로 중력 항은 그대로 → 빠른 작업일수록 동적 토크의 비중이 커져 모터를 더 크게 골라야 함`])}`
            }
          ]
        };
      }
    });
  }

  /* ---------- F2: trajectory → Jacobian → singularity → statics ---------- */
  {
    const p = { m1: 2, m2: 1, l1: 1, l2: 1 }, T = 2;
    const c1 = cubic(PI / 6, PI / 2, T), c2 = cubic(-PI / 3, PI / 3, T), A = c1.ev(1), B = c2.ev(1);
    const q = [A[0], B[0]], qd = [A[1], B[1]], Jm = J0(q, p), v = mv(Jm, qd), G = mvg(q, [0, 0], [0, 0], p).G;
    sec({
      id: 'f-2', group: 'practice', ref: '실전 · Trajectory → Jacobian → Statics', title: 'F2 · 궤적이 특이점을 지날 때 생기는 일',
      view: V2, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          calcData: { q, qd, Jm, v, G },
          answers: [{ label: R`|{}^0v(1)|`, val: Math.hypot(...v), unit: 'm/s', tol: 0.003, dp: 3 }, { label: R`\(\tau_1\ (\text{d})\)`, val: G[0] + 20, unit: 'N·m', tol: 0.02, dp: 2 }, { label: R`\(\tau_2\ (\text{d})\)`, val: G[1] + 10, unit: 'N·m', tol: 0.02, dp: 2 }],
          init(S) { arm(S, [PI / 6, -PI / 3], p); },
          steps: [
            {
              t: '문제',
              html: head(2, 30, R`<p>The same two-link arm (\(m_1 = 2\), \(m_2 = 1\) kg, \(l_1 = l_2 = 1\) m) moves with cubic joint trajectories (rest to rest, \(t_f = 2\) s): \(\theta_1: \pi/6 \to \pi/2\), \(\theta_2: -\pi/3 \to \pi/3\).</p>
              <p>(a) Find \(\Theta\) and \(\dot\Theta\) at \(t = 1\) s, and show that the arm passes through a singular configuration. When does it happen and what does the arm look like?</p>
              <p>(b) Find \({}^0J\) and the tip velocity \({}^0v\) at \(t = 1\) s. Show that \({}^0v\) is perpendicular to the arm, and explain why no choice of joint rates could give a velocity along the arm at this instant.</p>
              <p>(c) The robot moves through this configuration without any problem. Explain why, and describe what would go wrong if the same path were commanded as a straight line in Cartesian space using \(\dot\Theta = J^{-1}v\).</p>
              <p>(d) Suppose the arm is stopped at this configuration. Find the joint torques needed to hold it while the tip exerts (i) \({}^3F = [10\ \ 0\ \ 0]^T\) N, (ii) \({}^3F = [0\ \ 10\ \ 0]^T\) N. Explain the difference.</p>`)
            },
            {
              t: '(a) t = 1 s: 팔이 쭉 펴진다',
              do(S) { arm(S, q, p); },
              tex: AL(HD('① 일반식'), TX.cubic, TX.cubicD,
                HD('② 가운데 시점 t = tf/2 대입 (Δ = θf − θ₀)'),
                R`&\theta\!\left(\tfrac{t_f}{2}\right) = \theta_0 + \frac{3\Delta}{t_f^2}\cdot\frac{t_f^2}{4} - \frac{2\Delta}{t_f^3}\cdot\frac{t_f^3}{8} = \theta_0 + \frac{\Delta}{2},\qquad \dot\theta\!\left(\tfrac{t_f}{2}\right) = 2\frac{3\Delta}{t_f^2}\frac{t_f}{2} + 3\left(-\frac{2\Delta}{t_f^3}\right)\frac{t_f^2}{4} = \frac{3\Delta}{2t_f}`,
                HD('③ 숫자 대입 (tf = 2)'),
                R`&\text{관절 1: } \Delta = \tfrac{\pi}{2} - \tfrac{\pi}{6} = \tfrac{\pi}{3}:\ \ \theta_1 = \tfrac{\pi}{6} + \tfrac{\pi}{6} = \tfrac{\pi}{3},\ \ \dot\theta_1 = \frac{3(\pi/3)}{2\cdot 2} = \tfrac{\pi}{4} = ${f(qd[0], 4)}\ \text{rad/s}`,
                R`&\text{관절 2: } \Delta = \tfrac{\pi}{3} - \left(-\tfrac{\pi}{3}\right) = \tfrac{2\pi}{3}:\ \ \theta_2 = -\tfrac{\pi}{3} + \tfrac{\pi}{3} = 0,\ \ \dot\theta_2 = \frac{3(2\pi/3)}{2\cdot 2} = \tfrac{\pi}{2} = ${f(qd[1], 4)}\ \text{rad/s}`,
                HD('④ 특이점 판정'), R`&\det J = l_1l_2\sin\theta_2 = (1)(1)\sin 0 = 0`),
              html: R`<p>\(\theta_2\)가 \(-60^\circ\)에서 \(+60^\circ\)로 단조 증가하므로 가운데 시점에 반드시 \(0\)을 지납니다. 그 순간 두 링크가 일직선(쭉 편 자세, 작업공간 바깥 경계)입니다.</p>`
            },
            {
              t: '(b) 끝점 속도는 팔에 수직뿐',
              do(S) { arm(S, q, p); fr(S, 'G0', fromRp(R3(base), p3(S.frames.F3.T)), { hidden: true }); vec(S, 'v', { f: 'G0', p: O }, { f: 'G0', p: [v[0] * 0.35, v[1] * 0.35, 0] }, { c: 'pt', label: '⁰v', w: 1.2 }); },
              tex: AL(HD('① 일반식'),
                R`&{}^0J = \begin{bmatrix}-l_1s_1 - l_2s_{12} & -l_2s_{12}\\ l_1c_1 + l_2c_{12} & l_2c_{12}\end{bmatrix},\qquad {}^0v = {}^0J\,\dot\Theta`,
                HD('② 대입: θ₁ = π/3, θ₂ = 0 → s₁₂ = s₁, c₁₂ = c₁'),
                R`&s_1 = \sin\tfrac{\pi}{3} = ${f(Math.sin(q[0]), 3)},\ \ c_1 = \cos\tfrac{\pi}{3} = ${f(Math.cos(q[0]), 3)},\qquad s_{12} = \sin(\tfrac{\pi}{3} + 0) = s_1,\ \ c_{12} = c_1`,
                R`&{}^0J = \begin{bmatrix}-1(${f(Math.sin(q[0]), 3)}) - 1(${f(Math.sin(q[0]), 3)}) & -1(${f(Math.sin(q[0]), 3)})\\ 1(${f(Math.cos(q[0]), 3)}) + 1(${f(Math.cos(q[0]), 3)}) & 1(${f(Math.cos(q[0]), 3)})\end{bmatrix} = ${bm(Jm, 3)}`,
                R`&{}^0v = ${bm(Jm, 3)}\begin{bmatrix}${f(qd[0], 3)}\\ ${f(qd[1], 3)}\end{bmatrix} = \begin{bmatrix}${f(Jm[0][0], 3)}(${f(qd[0], 3)}) + ${pn(Jm[0][1], 3)}(${f(qd[1], 3)})\\ ${f(Jm[1][0], 3)}(${f(qd[0], 3)}) + ${f(Jm[1][1], 3)}(${f(qd[1], 3)})\end{bmatrix} = ${cv(v, 3)}\ \text{m/s}`,
                HD('③ 팔 방향과 비교 (팔 방향 단위벡터 (c₁, s₁))'),
                R`&{}^0v\cdot(c_1, s_1) = ${pn(v[0])}(${f(Math.cos(q[0]), 3)}) + ${f(v[1])}(${f(Math.sin(q[0]), 3)}) = 0,\qquad |{}^0v| = \sqrt{${pn(v[0])}^2 + ${f(v[1])}^2} = ${f(Math.hypot(...v), 3)}\ (= \pi)`,
                R`&\text{두 열 모두 } (-s_1,\ c_1) \text{의 배수} \Rightarrow {}^0v = (2\dot\theta_1 + \dot\theta_2)(-s_1,\ c_1)`),
              html: R`<p>\(\theta_2 = 0\)이면 두 열이 모두 \((-s_1, c_1)\) 방향, 즉 <b>팔에 수직</b>으로 평행합니다. 관절 속도를 어떻게 섞어도 결과는 그 방향의 배수뿐이라 팔 방향 속도는 만들 수 없습니다(\(J\)의 열공간이 1차원).</p>`
            },
            {
              t: '(c) 관절 공간 궤적은 괜찮고, 직교 공간이면 문제',
              tex: AL(HD('① 일반식: 역 자코비안'),
                R`&\dot\Theta = J^{-1}v,\qquad J^{-1} = \frac{1}{\det J}\begin{bmatrix}l_2c_{12} & l_2s_{12}\\ -l_1c_1 - l_2c_{12} & -l_1s_1 - l_2s_{12}\end{bmatrix},\qquad \det J = l_1l_2s_2`,
                HD('② 이 시점 대입'), R`&\det J = (1)(1)\sin 0 = 0\ \Rightarrow\ \frac{1}{\det J} \to \infty`,
                HD('③ 비교'),
                R`&\text{관절 공간: } \Theta(t) \text{를 직접 줌 } (J^{-1} \text{ 불필요}),\qquad \text{직교 공간: } \dot\Theta = J^{-1}v \to \infty`),
              html: R`${ls([R`이 궤적은 관절각을 시간 함수로 직접 정했으므로 특이 자세도 그냥 지나가는 한 자세일 뿐임`, R`끝점이 직선을 따라가도록 \(v\)를 주고 \(J^{-1}\)로 관절 속도를 구하면, 팔 방향 성분을 요구하는 순간 관절 속도가 무한대로 발산 → 모터 한계 초과`, R`그래서 Ch5에서 직교 공간 경로는 특이점 근처를 피하라고 함`])}`
            },
            {
              t: '(d) 같은 크기 힘, 전혀 다른 토크',
              do(S) { arm(S, q, p, { f3: true }); vec(S, 'F', { f: 'F3', p: O }, { f: 'F3', p: [0.6, 0, 0] }, { c: 'warn', label: '(i) 팔 방향', w: 1.1 }); FV(S, ne2(q, [0, 0], [0, 0], p, [0, 10, 0]), p, { show: ['w', 'ext', 'tau'], k: 0.03, ke: 0.06, kt: 5 }); },
              tex: AL(HD('① 일반식: 정지 상태 (Θ̇ = Θ̈ = 0)'),
                R`&\tau = {}^3J^T\,{}^3F + G(\Theta),\qquad {}^3J = \begin{bmatrix}l_1s_2 & 0\\ l_1c_2 + l_2 & l_2\end{bmatrix},\qquad G = \begin{bmatrix}m_2l_2gc_{12} + (m_1+m_2)l_1gc_1\\ m_2l_2gc_{12}\end{bmatrix}`,
                HD('② 대입: θ₁ = π/3, θ₂ = 0 → s₂ = 0, c₂ = 1, c₁ = c₁₂ = 0.5'),
                R`&{}^3J = \begin{bmatrix}1(0) & 0\\ 1(1) + 1 & 1\end{bmatrix} = \begin{bmatrix}0&0\\2&1\end{bmatrix},\qquad {}^3J^T = \begin{bmatrix}0&2\\0&1\end{bmatrix}`,
                R`&G = \begin{bmatrix}1(1)(9.81)(0.5) + (2+1)(1)(9.81)(0.5)\\ 1(1)(9.81)(0.5)\end{bmatrix} = ${cv(G, 3)}`,
                HD('③ (i) ³F = (10, 0, 0): 팔 방향'),
                R`&{}^3J^T\,{}^3F = \begin{bmatrix}0(10) + 2(0)\\ 0(10) + 1(0)\end{bmatrix} = \begin{bmatrix}0\\0\end{bmatrix}\ \Rightarrow\ \tau = \begin{bmatrix}0\\0\end{bmatrix} + G = ${cv(G, 3)}\ \text{N·m}`,
                HD('④ (ii) ³F = (0, 10, 0): 팔에 수직'),
                R`&{}^3J^T\,{}^3F = \begin{bmatrix}0(0) + 2(10)\\ 0(0) + 1(10)\end{bmatrix} = \begin{bmatrix}20\\10\end{bmatrix}\ \Rightarrow\ \tau = \begin{bmatrix}20 + ${f(G[0], 3)}\\ 10 + ${f(G[1], 3)}\end{bmatrix} = ${cv([G[0] + 20, G[1] + 10], 3)}\ \text{N·m}`),
              html: R`<p class="note">3D: 빨간 화살표가 (i), 검은 화살표와 관절의 호가 (ii)의 손끝 힘과 필요한 토크입니다.</p>
              ${ls([R`(i) 팔 방향 힘은 힘의 작용선이 두 관절을 모두 지나 지렛대 팔이 0 → 외력 토크 0, 자기 무게만 버티면 됨`, R`(ii) 수직 힘은 지렛대 팔이 2 m, 1 m → 20, 10 N·m 추가`, R`(b)와 짝: <b>움직일 수 없는 방향 = 토크 없이 힘을 버티는 방향</b> (\(J\)의 첫 행이 0 ↔ \(J^T\)의 첫 열이 0)`])}`
            }
          ]
        };
      }
    });
  }

  /* ---------- F3: payload, motor sizing ---------- */
  {
    const p = { m1: 2.5, m2: 2.5, l1: 1, l2: 1 }, T = 2, c1 = cubic(0, PI / 2, T);
    const st = t => { const a = c1.ev(t); return { q: [a[0], PI / 2], qd: [a[1], 0], qdd: [a[2], 0] }; };
    const s0 = st(0), s1 = st(1), r0 = mvg(s0.q, s0.qd, s0.qdd, p), r1 = mvg(s1.q, s1.qd, s1.qdd, p);
    const rFast = mvg(s0.q, [0, 0], [cubic(0, PI / 2, 1).ev(0)[2], 0], p);
    sec({
      id: 'f-3', group: 'practice', ref: '실전 · 짐 · 모터 선정', title: 'F3 · 짐을 든 팔: 모터는 충분한가',
      view: V2, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          calcData: { r0, r1, rFast },
          answers: [{ label: R`\(\tau_1(0)\)`, val: r0.tau[0], unit: 'N·m', tol: 0.05, dp: 2 }, { label: R`\(\tau_2(1)\)`, val: r1.tau[1], unit: 'N·m', tol: 0.03, dp: 2 }],
          init(S) { arm(S, s0.q, p, { g: true }); },
          steps: [
            {
              t: '문제',
              html: head(3, 35, R`<p>For the arm of slide 22 with \(m_1 = 2\), \(m_2 = 1\) kg and \(l_1 = l_2 = 1\) m, a 0.5 kg motor is mounted on joint 2 and the gripper holds a 1.5 kg part at the tip. Joint 2 is locked at \(\theta_2 = \pi/2\) while joint 1 lifts the arm with a rest-to-rest cubic, \(\theta_1: 0 \to \pi/2\), \(t_f = 2\) s.</p>
              <p>(a) Find the effective point masses \(m_1', m_2'\), and the joint-1 trajectory values at \(t = 0\) and \(t = 1\) s.</p>
              <p>(b) Find \(\tau_1\) and \(\tau_2\) at \(t = 0\) (start). Which part comes from gravity and which from acceleration?</p>
              <p>(c) Find \(\tau_2\) at \(t = 1\) s. Joint 2 is locked, yet a velocity-dependent torque appears. Identify it and explain its physical origin.</p>
              <p>(d) The joint-1 motor is rated 55 N·m continuous and 80 N·m peak. Is it adequate for this task? Would it still be adequate if the task time were halved? Suggest one design change that helps.</p>`)
            },
            {
              t: '(a) 유효 질량과 궤적',
              do(S) { arm(S, s0.q, p, { g: true }); },
              tex: AL(HD('① 유효 질량: 같은 점에 붙은 질량은 더한다'),
                R`&m_1' = m_1 + m_{\text{motor}} = 2 + 0.5 = 2.5\ \text{kg (관절 2 위치)},\qquad m_2' = m_2 + m_{\text{part}} = 1 + 1.5 = 2.5\ \text{kg (손끝)}`,
                HD('② 일반식: 3차 궤적'), TX.cubic, TX.cubicD,
                HD('③ 관절 1 계수 (θ₀ = 0, θf = π/2, tf = 2)'),
                R`&a_2 = \frac{3(\pi/2)}{2^2} = \frac{3\pi}{8} = ${f(c1.a[2], 4)},\qquad a_3 = -\frac{2(\pi/2)}{2^3} = -\frac{\pi}{8} = ${f(c1.a[3], 4)}`,
                HD('④ 대입'),
                R`&t = 0:\ \ \theta_1 = 0,\ \ \dot\theta_1 = 0,\ \ \ddot\theta_1 = 2\cdot\tfrac{3\pi}{8} = \tfrac{3\pi}{4} = ${f(s0.qdd[0], 4)}`,
                R`&t = 1:\ \ \theta_1 = \tfrac{3\pi}{8}(1)^2 - \tfrac{\pi}{8}(1)^3 = \tfrac{\pi}{4} = ${f(s1.q[0], 4)},\ \ \dot\theta_1 = 2\cdot\tfrac{3\pi}{8}(1) + 3\left(-\tfrac{\pi}{8}\right)(1)^2 = \tfrac{3\pi}{8} = ${f(s1.qd[0], 4)},\ \ \ddot\theta_1 = 2\cdot\tfrac{3\pi}{8} + 6\left(-\tfrac{\pi}{8}\right)(1) = 0`,
                R`&\text{관절 2 고정: } \theta_2 = \tfrac{\pi}{2},\ \ \dot\theta_2 = \ddot\theta_2 = 0`),
              html: R`<p>괄호는 \((\theta_1, \dot\theta_1, \ddot\theta_1)\)입니다. 관절 2가 고정이라 \(\dot\theta_2 = \ddot\theta_2 = 0\). 출발 순간 가속도 최대, 가운데 시점 속도 최대(K1).</p>`
            },
            WT({
              t: '(b) 출발 순간: 중력 + 가속 · M·V·G 사용 (범위 밖 방법)',
              do(S) { arm(S, s0.q, p); FV(S, ne2(s0.q, s0.qd, s0.qdd, p), p, { k: 0.01, kt: 3 }); },
              tex: AL(HD("① 일반식 (m → m′)"), TX.mvg("'"),
                HD('② t = 0 값: θ₁ = 0, θ₂ = π/2'),
                R`&c_1 = 1,\ \ c_2 = 0,\ \ s_2 = 1,\ \ c_{12} = \cos\tfrac{\pi}{2} = 0,\qquad \dot\Theta = 0 \Rightarrow V = 0,\qquad \ddot\Theta = (${f(s0.qdd[0], 4)},\ 0)`,
                HD('③ 1행 (관절 1)'),
                R`&\tau_1 = \big[(2.5+2.5)(1)^2 + 2.5(1)^2 + 2(2.5)(1)(1)(0)\big](${f(s0.qdd[0], 4)}) + \big[2.5(1)^2 + 2.5(1)(1)(0)\big](0) + 0 + 2.5(1)(9.81)(0) + (2.5+2.5)(1)(9.81)(1)`,
                R`&\phantom{\tau_1} = 7.5(${f(s0.qdd[0], 4)}) + 49.05 = \underbrace{${f(r0.Ma[0], 2)}}_{\text{가속}} + \underbrace{${f(r0.G[0], 2)}}_{\text{중력}} = ${f(r0.tau[0], 2)}\ \text{N·m}`,
                HD('④ 2행 (관절 2)'),
                R`&\tau_2 = \big[2.5(1)^2 + 2.5(1)(1)(0)\big](${f(s0.qdd[0], 4)}) + 2.5(1)^2(0) + 2.5(1)(1)(1)(0)^2 + 2.5(1)(9.81)(0) = \underbrace{${f(r0.Ma[1], 2)}}_{\text{가속}} + \underbrace{${f(r0.G[1], 2)}}_{\text{중력}} = ${f(r0.tau[1], 2)}\ \text{N·m}`),
              html: R`<p>\(c_2 = 0\), \(c_{12} = \cos(\pi/2) = 0\): 링크 2가 수직이라 링크 2 질량은 관절 2에 중력 토크를 주지 않지만, 관절 1에서는 수평으로 \(l_1\) 떨어져 있어 \(m_2'l_1g\)를 줍니다. 출발 순간은 속도가 0이라 원심·코리올리 항이 없습니다.</p>`
            }, ne2(s0.q, s0.qd, s0.qdd, p), p, { q: s0.q, k: 0.01, kt: 3 }),
            WT({
              t: '(c) 고정된 관절 2에 생기는 원심 토크 · M·V·G 사용 (범위 밖 방법)',
              do(S) { arm(S, s1.q, p); FV(S, ne2(s1.q, s1.qd, s1.qdd, p), p, { k: 0.012, kt: 4 }); },
              tex: AL(HD("① 일반식: τ의 2행"),
                R`&\tau_2 = (m_2'l_2^2 + m_2'l_1l_2c_2)\ddot\theta_1 + m_2'l_2^2\ddot\theta_2 + m_2'l_1l_2s_2\dot\theta_1^2 + m_2'l_2gc_{12}`,
                HD('② t = 1 값: θ₁ = π/4, θ₂ = π/2'),
                R`&c_2 = 0,\ \ s_2 = 1,\ \ c_{12} = \cos\tfrac{3\pi}{4} = ${f(Math.cos(s1.q[0] + s1.q[1]), 4)},\qquad \dot\theta_1 = ${f(s1.qd[0], 4)},\ \ \ddot\theta_1 = \ddot\theta_2 = 0`,
                HD('③ 대입'),
                R`&\tau_2 = \big[2.5(1)^2 + 0\big](0) + 2.5(1)^2(0) + 2.5(1)(1)(1)(${f(s1.qd[0], 4)})^2 + 2.5(1)(9.81)(${f(Math.cos(s1.q[0] + s1.q[1]), 4)})`,
                R`&\phantom{\tau_2} = \underbrace{${f(r1.V[1], 3)}}_{\text{원심}} + \underbrace{${f(r1.G[1], 3)}}_{\text{중력}} = ${f(r1.tau[1], 3)}\ \text{N·m}`),
              html: R`<p>관절 1이 돌면 끝의 질량은 관절 1을 중심으로 원운동하므로 바깥으로 당겨집니다(원심력). 링크 2가 링크 1에 수직(\(s_2 = 1\))이라 그 힘이 관절 2를 돌리려 하고, 잠겨 있는 관절 2(브레이크·모터)가 이를 버텨야 합니다. 속도의 제곱에 비례합니다.</p>`
            }, ne2(s1.q, s1.qd, s1.qdd, p), p, { q: s1.q, k: 0.012, kt: 4 }),
            {
              t: '(d) 모터 판정과 설계 개선 · M·V·G 사용 (범위 밖 방법)',
              tex: AL(HD('① 판정 기준'),
                R`&\text{연속 정격} \ge \text{자세를 계속 유지하는 중력 토크의 최대},\qquad \text{최대 정격} \ge \text{순간 최대 } \tau_1`,
                HD('② 중력 토크 최대: 팔이 가장 수평인 θ₁ = 0'),
                R`&G_1 = m_2'l_2gc_{12} + (m_1'+m_2')l_1gc_1 = 2.5(1)(9.81)(0) + 5(1)(9.81)(1) = ${f(r0.G[0], 2)} < 55\ \ \checkmark`,
                HD('③ 순간 최대 (b의 출발 순간)'), R`&\tau_1(0) = ${f(r0.tau[0], 2)} < 80\ \ \checkmark`,
                HD('④ tf = 1 s로 줄이면'),
                R`&\ddot\theta_1(0) = 2a_2 = \frac{6\Delta}{t_f^2} = \frac{6(\pi/2)}{1^2} = 3\pi = ${f(cubic(0, PI / 2, 1).ev(0)[2], 4)}`,
                R`&\tau_1(0) = 7.5(${f(cubic(0, PI / 2, 1).ev(0)[2], 4)}) + 49.05 = ${f(rFast.Ma[0], 2)} + ${f(rFast.G[0], 2)} = ${f(rFast.tau[0], 2)} > 80\ \ \times`),
              html: R`${ls([R`연속 정격: 자세를 계속 유지하는 중력 토크(최대 ${f(r0.G[0], 1)} N·m)가 55 이하 → 통과`, R`최대 정격: 출발 순간 잠깐 필요한 ${f(r0.tau[0], 1)} N·m가 80 이하 → 통과`, R`시간을 절반으로 줄이면 가속 항이 4배가 되어 최대 정격 초과`, R`개선: \(t_f\)를 늘리기, 짐·모터를 관절 1 가까이 배치(질량 행렬과 중력의 지렛대 감소), 감속비를 키운 모터, LPB처럼 가속도를 제한한 궤적`])}`
            }
          ]
        };
      }
    });
  }


  const msections = [];
  const msec = o => msections.push(o);
  /* ================= ④ 1-hour mock final (Ch4 · Ch5 · Ch6 up to slide 22) ================= */
  const SCOPE = (txt) => `<span class="scope-tag">${txt}</span>`;
  msec({
    id: 'm-info', group: 'info', ref: '시험 안내', title: '모의 기말 안내: 범위 · 배점 · 시간',
    view: V2, grid: [3, 0.5], scale: 0.7, fsize: 1,
    build() {
      return {
        init(S) { arm(S, [0, PI / 2], { m1: 2, m2: 1, l1: 1, l2: 1 }, { g: true }); },
        steps: [
          {
            t: '시험 범위와 범위 밖',
            html: R`<p><b>세트마다 시험 시간 60분, 3문제, 100점.</b> 세트 1·2는 궤적 → 동역학처럼 챕터를 잇는 복합 문제가 있고, 세트 3은 문제마다 한 챕터만 씁니다. 계산기(CASIO fx-570ES PLUS) 사용, 각도 모드에 주의(문제마다 표시).</p>
            <div class="vh">시험 범위 (이 모의고사에 나오는 것)</div>
            ${ls([R`<b>Ch4</b> 4.1–4.8 전체: 속도 전파, 자코비안(편미분으로 구하기), 특이점, 정역학 \(\tau = J^T\mathcal F\), 가상 일, 힘·속도 좌표 변환`,
              R`<b>Ch5</b> 5.1–5.6 전체: 3차 다항식, 경유점, 5차식, LPB와 최소 가속도, 경유점 LPB`,
              R`<b>Ch6</b> 슬라이드 3–22: 관성 텐서, 회전 좌표계의 가속도, <b>반복 Newton–Euler (슬라이드 21, 손계산 필수)</b>, 슬라이드 22 예제 유형 (Trajectory → Dynamics → 한 시점의 값)`])}
            <div class="vh">범위 밖 (이 모의고사에서 쓰지 않음)</div>
            ${ls([R`Ch6 슬라이드 23 이후: \(\tau = M(\Theta)\ddot\Theta + V + G\) 닫힌 꼴 정리, 라그랑주 방법, 직교 공간 동역학, 마찰·계산량`,
              R`따라서 문제 3은 <b>반드시 반복 Newton–Euler로</b> 풉니다. 닫힌 꼴 \(M, V, G\) 공식은 풀이에 등장하지 않습니다.`,
              R`참고: ③ 실전 기말 문제의 F1 (d)와 F3은 \(M\cdot V\cdot G\) 닫힌 꼴로 항을 나눠 보는 부분이 있어 제목에 "범위 밖 방법"을 표시해 두었습니다.`])}`
          },
          {
            t: '배점과 시간 배분',
            html: R`<div class="vh">세트 1</div>${ls([R`<b>M1</b> (30점, 약 15분) · Ch4: 2R 팔 자코비안 → 역속도 → 버튼 누르기 정역학 → 가상 일로 검산`,
              R`<b>M2</b> (30점, 약 15분) · Ch5: 같은 이동을 3차식과 LPB로 → 모터 한계에서 더 빠른 쪽 판정`,
              R`<b>M3</b> (40점, 약 30분) · Ch6: 3차 궤적 → 반복 Newton–Euler → 넘어가는 링크 2의 토크와 의미`])}
            <div class="vh">세트 2</div>${ls([R`<b>N1</b> (30점, 약 15분) · Ch4: RP 팔 (직동 관절) 자코비안 → 힘과 토크의 단위 → 같은 힘을 {1}에서 다시 계산 → 특이점과 힘의 쌍대성`,
              R`<b>N2</b> (30점, 약 15분) · Ch5: 경유점 3차식 → 휴리스틱 속도 → 경유점 가속도 점프 → 가속도 연속 조건`,
              R`<b>N3</b> (40점, 약 30분) · Ch5 LPB → Ch6: 곧은 팔을 LPB로 들어 올릴 때 혼합 구간과 직선 구간의 토크 비교`])}
            <div class="vh">세트 3 (문제마다 한 챕터만)</div>${ls([R`<b>S1</b> (30점, 약 15분) · Ch4만: 속도 전파로 \({}^3J\) → 정적 힘 전파로 \(\tau\) → 일률의 부호`,
              R`<b>S2</b> (30점, 약 15분) · Ch5만: 5차식 계수 → 최대 속도·가속도(저크 = 0) → 3차식과 비교 → 모터 한계`,
              R`<b>S3</b> (40점, 약 30분) · Ch6만: 막대 링크의 관성 텐서 → 상태를 직접 준 반복 Newton–Euler → 모델링 오차`])}
            <p>모든 풀이는 <b>① 일반식 → ② 이 문제의 값 정리 → ③ 숫자 대입 → 결과</b> 순서이고, 마지막 소문항은 숫자가 의미하는 바를 설명하는 문제입니다.</p>
            <p class="note">각 단계의 "직접 풀기" 칸에 먼저 답을 넣어 보고 풀이를 여세요.</p>`
          }
        ]
      };
    }
  });

  /* ---------- M1 · Ch4: Jacobian, inverse velocity, statics, virtual work ---------- */
  {
    const p = { m1: 0, m2: 0, l1: 0.6, l2: 0.4, vs: 1.25 }, q = [0, -PI / 2];
    const Jm = J0(q, p), det = Jm[0][0] * Jm[1][1] - Jm[0][1] * Jm[1][0];
    const Ji = [[Jm[1][1] / det, -Jm[0][1] / det], [-Jm[1][0] / det, Jm[0][0] / det]];
    const v = [0, -0.2], qd = mv(Ji, v), F = [0, -20], tau = [Jm[0][0] * F[0] + Jm[1][0] * F[1], Jm[0][1] * F[0] + Jm[1][1] * F[1]];
    const Pj = tau[0] * qd[0] + tau[1] * qd[1], Pc = F[0] * v[0] + F[1] * v[1];
    const tipVec = (S, id, w, k, o) => { fr(S, 'G0', fromRp(R3(base), p3(S.frames.F3.T)), { hidden: true }); vec(S, id, { f: 'G0', p: O }, { f: 'G0', p: [w[0] * k, w[1] * k, 0] }, o); };
    msec({
      id: 'm-1', group: 'set1', ref: '문제 1 · 30점 · Ch4', title: 'M1 · 버튼을 누르는 팔: 자코비안과 정역학',
      view: V2, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          calcData: { Jm, det, qd, tau, Pj },
          answers: [{ label: R`\(\dot\theta_1\)`, val: qd[0], unit: 'rad/s', tol: 0.002, dp: 4 }, { label: R`\(\tau_1\)`, val: tau[0], unit: 'N·m', tol: 0.02, dp: 2 }],
          init(S) { arm(S, q, p); },
          steps: [
            {
              t: '문제',
              html: head(1, 30, R`<p>${SCOPE('Ch4 · 슬라이드 21–31')} A planar 2R arm has \(l_1 = 0.6\) m and \(l_2 = 0.4\) m. Its forward kinematics is \(x = l_1c_1 + l_2c_{12}\), \(y = l_1s_1 + l_2s_{12}\) in \(\{0\}\). The arm is at \(\Theta = (0^\circ, -90^\circ)\), with link 1 horizontal and link 2 pointing straight down. Ignore gravity.</p>
              <p>(a) [8 pts] Derive \({}^0J(\Theta)\) by partial differentiation and evaluate it at this configuration. Is the arm singular?</p>
              <p>(b) [8 pts] The tip must move straight down at \(0.2\) m/s. Find \(\dot\Theta\). Explain what the result means for the orientation of link 2.</p>
              <p>(c) [8 pts] The tip now presses a button, pushing straight down with \(20\) N. Find the joint torques. Explain why one of them is zero.</p>
              <p>(d) [6 pts] Using the results of (b) and (c), verify the principle of virtual work and explain in words why it must hold.</p>`)
            },
            {
              t: '(a) 편미분으로 ⁰J',
              do(S) { arm(S, q, p); },
              tex: AL(HD('① 일반식: 자코비안 = 끝점 위치의 관절각 편미분'),
                R`&{}^0J = \begin{bmatrix}\dfrac{\partial x}{\partial\theta_1} & \dfrac{\partial x}{\partial\theta_2}\\[4pt] \dfrac{\partial y}{\partial\theta_1} & \dfrac{\partial y}{\partial\theta_2}\end{bmatrix} = \begin{bmatrix}-l_1s_1 - l_2s_{12} & -l_2s_{12}\\ l_1c_1 + l_2c_{12} & l_2c_{12}\end{bmatrix},\qquad \det J = l_1l_2s_2`,
                HD('② 값 정리: θ₁ = 0°, θ₂ = −90°'),
                R`&s_1 = \sin 0^\circ = 0,\ \ c_1 = 1,\ \ s_{12} = \sin(-90^\circ) = -1,\ \ c_{12} = \cos(-90^\circ) = 0,\ \ s_2 = -1`,
                HD('③ 대입'),
                R`&{}^0J = \begin{bmatrix}-0.6(0) - 0.4(-1) & -0.4(-1)\\ 0.6(1) + 0.4(0) & 0.4(0)\end{bmatrix} = ${bm(Jm, 1)},\qquad \det J = (0.6)(0.4)(-1) = ${f(det, 2)} \ne 0`),
              html: R`${ls([R`1열 = 관절 1만 단위 속도로 돌 때의 끝점 속도, 2열 = 관절 2만 돌 때의 끝점 속도`,
                R`2열 \((0.4, 0)\): 관절 2가 돌면 끝점은 수평으로만 움직임 (링크 2가 수직이므로)`,
                R`\(\det J = -0.24 \ne 0\) → 특이 자세 아님, 어느 방향으로든 끝점을 움직일 수 있음 (부호는 팔이 접힌 방향만 뜻함)`])}`
            },
            {
              t: '(b) 아래로 0.2 m/s: 역속도',
              do(S) { arm(S, q, p); tipVec(S, 'v', v, 2.2, { c: 'pt', label: '⁰v (아래로 0.2 m/s)', w: 1.2 }); },
              tex: AL(HD('① 일반식'),
                R`&\dot\Theta = J^{-1}\,{}^0v,\qquad J^{-1} = \frac{1}{\det J}\begin{bmatrix}J_{22} & -J_{12}\\ -J_{21} & J_{11}\end{bmatrix}`,
                HD('② 대입'),
                R`&J^{-1} = \frac{1}{-0.24}\begin{bmatrix}0 & -0.4\\ -0.6 & 0.4\end{bmatrix} = ${bm(Ji, 4)}`,
                R`&\dot\Theta = ${bm(Ji, 4)}\begin{bmatrix}0\\ -0.2\end{bmatrix} = \begin{bmatrix}${f(Ji[0][0], 4)}(0) + ${pn(Ji[0][1], 4)}(-0.2)\\ ${f(Ji[1][0], 4)}(0) + ${pn(Ji[1][1], 4)}(-0.2)\end{bmatrix} = ${cv(qd, 4)}\ \text{rad/s}`,
                HD('③ 의미'), R`&\dot\theta_1 + \dot\theta_2 = ${f(qd[0], 4)} + ${f(qd[1], 4)} = 0\ \Rightarrow\ \text{링크 2의 절대 각 } \theta_1 + \theta_2 \text{ 일정}`),
              html: R`${ls([R`관절 1이 시계 방향(−)으로 돌아 링크 1 끝(관절 2)이 아래로 내려가고`, R`관절 2가 같은 크기로 반대(+)로 돌아 링크 2가 <b>수직을 유지한 채 평행 이동</b>`, R`그래서 끝점 속도 = 관절 2의 속도 = 수평인 링크 1에 수직(아래) 방향. \(|\dot\theta_1| l_1 = 0.333 \times 0.6 = 0.2\) m/s로 맞아떨어짐`])}`
            },
            {
              t: '(c) 버튼 누르기: τ = Jᵀ𝓕',
              do(S) { arm(S, q, p); tipVec(S, 'F', F, 0.03, { c: 'k', label: '⁰F = (0, −20) N', w: 1.2 }); tq(S, 'tq1', 'J1', tau[0], 8, { col: 'warn', label: `τ₁ = ${f(tau[0], 1)} N·m` }); },
              tex: AL(HD('① 일반식: 정역학'),
                R`&\tau = {}^0J^T\,{}^0\mathcal F\qquad ({}^0\mathcal F = \text{로봇이 환경에 가하는 힘})`,
                HD('② 대입'),
                R`&{}^0J^T = \begin{bmatrix}0.4 & 0.6\\ 0.4 & 0\end{bmatrix},\qquad {}^0\mathcal F = \begin{bmatrix}0\\ -20\end{bmatrix}`,
                R`&\tau = \begin{bmatrix}0.4(0) + 0.6(-20)\\ 0.4(0) + 0(-20)\end{bmatrix} = ${cv(tau, 1)}\ \text{N·m}`),
              html: R`${ls([R`\(\tau_2 = 0\): 아래로 누르는 힘의 작용선이 수직인 링크 2를 따라 <b>관절 2를 지나므로</b> 지렛대 팔이 0`,
                R`\(\tau_1 = -12\): 작용선과 관절 1 사이의 수평 거리 0.6 m × 20 N = 12 N·m, 끝점을 아래로 밀려면 시계 방향(−)`,
                R`(b)와 짝: \(J\)의 2열 \((0.4, 0)\)은 수평 성분만 있음 → 관절 2는 수직 힘에 반응하지 않음 (\(J^T\)의 2행)`])}`
            },
            {
              t: '(d) 가상 일로 검산',
              do(S) { arm(S, q, p); tipVec(S, 'v', v, 2.2, { c: 'pt', label: '⁰v', w: 1.1 }); tipVec(S, 'F', F, 0.03, { c: 'k', label: '⁰F', w: 1.1 }); },
              tex: AL(HD('① 일반식: 일률(=단위 시간당 일)이 같다'),
                R`&W = F\cdot dx\ \Rightarrow\ P = \mathcal F^T v = \tau^T\dot\Theta,\qquad v = J\dot\Theta\ \Rightarrow\ \mathcal F^TJ\dot\Theta = \tau^T\dot\Theta\ \Rightarrow\ \tau = J^T\mathcal F`,
                HD('② 대입'),
                R`&\tau^T\dot\Theta = (-12)(${f(qd[0], 4)}) + (0)(${f(qd[1], 4)}) = ${f(Pj, 2)}\ \text{W}`,
                R`&\mathcal F^T v = (0)(0) + (-20)(-0.2) = ${f(Pc, 2)}\ \text{W}\qquad \Rightarrow\ \text{같다}\ \checkmark`),
              html: R`<p>관절이 하는 일과 끝점이 하는 일은 같은 에너지의 두 표현입니다(에너지 보존, 마찰·관성 무시). 그래서 속도를 잇는 \(J\)가 힘을 잇는 데에도 전치된 채로 쓰입니다. 이 검산은 시험에서 \(J^T\)의 행·열을 헷갈렸는지 확인하는 데 쓸 수 있습니다.</p>`
            }
          ]
        };
      }
    });
  }

  /* ---------- M2 · Ch5: cubic vs LPB under motor limits ---------- */
  {
    const TJ = window.TRAJ, th0 = -20, thf = 40, D = thf - th0, T = 3, A = 30;
    const cu = TJ.cubic(th0, thf, T), lp = TJ.lpb(th0, thf, T, A), Amin = 4 * D / T / T;
    const cuV = 1.5 * D / T, cuA = 6 * D / T / T, Vlim = 32, Alim = 35;
    const tCuV = 1.5 * D / Vlim, tCuA = Math.sqrt(6 * D / Alim), tCu = Math.max(tCuV, tCuA), tLp = D / Vlim + Vlim / Alim;
    const gh = [{ q: th0, label: 'θ₀' }, { q: thf, label: 'θ_f' }];
    const both = (t, title) => TJ.plot(lp, t, { title, extra: [Object.assign({ c: 'var(--mute)' }, TJ.sampled(cu, T))], legend: '실선 LPB · 점선 3차식' });
    msec({
      id: 'm-2', group: 'set1', ref: '문제 2 · 30점 · Ch5', title: 'M2 · 3차식과 LPB: 모터 한계에서 누가 빠른가',
      view: TJ.VIEW1, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          calcData: { cu, lp, tCu, tLp },
          answers: [{ label: R`\(t_b\)`, val: lp.tb, unit: 's', tol: 0.002, dp: 3 }, { label: R`\(t_{f,\min}\) (LPB)`, val: tLp, unit: 's', tol: 0.01, dp: 3 }],
          init(S) { TJ.oneLink(S, th0, gh); },
          steps: [
            {
              t: '문제',
              html: head(2, 30, R`<p>${SCOPE('Ch5 · 슬라이드 9–11, 19–24')} A single joint must move from \(\theta_0 = -20^\circ\) to \(\theta_f = 40^\circ\) in \(t_f = 3\) s, starting and ending at rest.</p>
              <p>(a) [8 pts] For a cubic polynomial trajectory, find \(a_0, \dots, a_3\) and the peak velocity and peak acceleration. State when each peak occurs.</p>
              <p>(b) [10 pts] For a linear segment with parabolic blends (LPB) using \(|\ddot\theta| = 30^\circ/\text{s}^2\): check that the acceleration is sufficient, and find \(t_b\), \(\theta_b\) and the velocity of the linear segment.</p>
              <p>(c) [4 pts] Find \(\theta(0.5)\) for both trajectories. Which one has moved further, and why?</p>
              <p>(d) [8 pts] The motor is limited to \(|\dot\theta| \le 32^\circ/\text{s}\) and \(|\ddot\theta| \le 35^\circ/\text{s}^2\). Which trajectory in (a), (b) is feasible? For each type, find the shortest \(t_f\) that respects both limits, and explain the difference.</p>`)
            },
            {
              t: '(a) 3차식 계수와 최대값',
              do(S) { TJ.oneLink(S, thf, gh, { from: th0 }); },
              vpInfo: TJ.plot(cu, T / 2, { title: '3차식: 가운데에서 속도 최대' }),
              tex: AL(HD('① 일반식'), TX.cubic, TX.cubicD,
                HD('② 최대 속도가 나오는 시점: 속도의 미분(가속도) = 0'),
                R`&\ddot\theta = 2a_2 + 6a_3t = 0\ \Rightarrow\ t = -\frac{a_2}{3a_3} = -\frac{3\Delta/t_f^2}{3(-2\Delta/t_f^3)} = \frac{t_f}{2}\qquad (\Delta = \theta_f - \theta_0)`,
                R`&\dot\theta\!\left(\tfrac{t_f}{2}\right) = 2a_2\frac{t_f}{2} + 3a_3\frac{t_f^2}{4} = \frac{3\Delta}{t_f^2}t_f - \frac{3}{4}\cdot\frac{2\Delta}{t_f^3}t_f^2 = \frac{3\Delta}{t_f} - \frac{3\Delta}{2t_f} = \frac{3\Delta}{2t_f}`,
                HD('③ 최대 가속도: 가속도는 t의 1차식 → 양 끝에서 최대'),
                R`&\ddot\theta(0) = 2a_2 = \frac{6\Delta}{t_f^2},\qquad \ddot\theta(t_f) = 2a_2 + 6a_3t_f = \frac{6\Delta}{t_f^2} - \frac{12\Delta}{t_f^2} = -\frac{6\Delta}{t_f^2}\ \Rightarrow\ |\ddot\theta|_{\max} = \frac{6\Delta}{t_f^2}`,
                HD('④ 대입 (Δ = 40 − (−20) = 60°, tf = 3 s)'),
                R`&a_0 = -20,\ \ a_1 = 0,\ \ a_2 = \frac{3(60)}{3^2} = ${f(cu.a[2], 3)},\ \ a_3 = -\frac{2(60)}{3^3} = ${f(cu.a[3], 3)}`,
                R`&\dot\theta_{\max} = \frac{3\Delta}{2t_f} = \frac{3(60)}{2(3)} = ${f(cuV, 2)}^\circ/\text{s}\ \ (\text{분모의 3은 } t_f = 3\ \text{s, 일어나는 시점은 } t = 1.5\ \text{s})`,
                R`&\text{검산: } \dot\theta(1.5) = 2(${f(cu.a[2], 3)})(1.5) + 3(${f(cu.a[3], 3)})(1.5)^2 = ${f(2 * cu.a[2] * 1.5, 3)} - ${f(-3 * cu.a[3] * 2.25, 3)} = ${f(cuV, 2)}^\circ/\text{s}`,
                R`&|\ddot\theta|_{\max} = \frac{6\Delta}{t_f^2} = \frac{6(60)}{3^2} = ${f(cuA, 2)}^\circ/\text{s}^2\ \ (t = 0,\ 3)`),
              html: R`<p>3차식은 가속도가 직선으로 변해서 <b>출발·도착 순간에 가속도가 가장 크고</b>, 속도는 가운데에서 가장 큽니다.</p>`
            },
            {
              t: '(b) LPB: 최소 가속도, t_b, 직선 속도',
              do(S) { TJ.oneLink(S, lp.thb, gh, { from: th0 }); },
              vpInfo: both(lp.tb, 'LPB: 혼합 끝 (t = t_b)'),
              tex: AL(HD('① 혼합 구간: 정지에서 일정한 가속도로 tb 동안 (등가속도 운동)'),
                R`&\dot\theta(t) = \ddot\theta\,t,\quad \theta(t) = \theta_0 + \tfrac12\ddot\theta t^2\ \Rightarrow\ \dot\theta_{lin} = \ddot\theta\,t_b,\qquad \theta_b = \theta_0 + \tfrac12\ddot\theta t_b^2`,
                HD('② 직선 구간: 대칭이라 가운데 점 (th, θh) = (tf/2, (θ₀+θf)/2)를 지남'),
                R`&\underbrace{\ddot\theta\,t_b}_{\text{혼합 끝 속도}} = \underbrace{\frac{\theta_h - \theta_b}{t_h - t_b}}_{\text{직선의 기울기}}\qquad (\text{속도가 끊기지 않고 이어져야 함})`,
                HD('③ tb에 대한 2차 방정식'),
                R`&\ddot\theta t_b(t_h - t_b) = \theta_h - \theta_0 - \tfrac12\ddot\theta t_b^2\ \ \Rightarrow\ \ \ddot\theta t_b\frac{t_f}{2} - \tfrac12\ddot\theta t_b^2 = \frac{\Delta}{2}\ \ \Rightarrow\ \ \ddot\theta t_b^2 - \ddot\theta t_f\,t_b + \Delta = 0`,
                R`&t_b = \frac{\ddot\theta t_f \pm \sqrt{\ddot\theta^2t_f^2 - 4\ddot\theta\Delta}}{2\ddot\theta} = \frac{t_f}{2} \pm \frac{\sqrt{\ddot\theta^2t_f^2 - 4\ddot\theta\Delta}}{2\ddot\theta}\ \Rightarrow\ \text{혼합은 } t_b \le \tfrac{t_f}{2} \text{ 이므로 } (-)\text{ 선택}`,
                HD('④ 해가 있을 조건 = 최소 가속도'),
                R`&\ddot\theta^2t_f^2 - 4\ddot\theta\Delta \ge 0\ \Rightarrow\ \ddot\theta \ge \frac{4\Delta}{t_f^2}\qquad (\text{등호이면 } t_b = \tfrac{t_f}{2}\text{: 직선 구간 없이 가속 후 바로 감속})`,
                HD('⑤ 대입'),
                R`&\frac{4(60)}{3^2} = ${f(Amin, 2)}^\circ/\text{s}^2 \le 30\ \ \checkmark`,
                R`&t_b = \frac{3}{2} - \frac{\sqrt{30^2(3^2) - 4(30)(60)}}{2(30)} = 1.5 - \frac{\sqrt{8100 - 7200}}{60} = 1.5 - \frac{30}{60} = ${f(lp.tb, 3)}\ \text{s}`,
                R`&\theta_b = -20 + \tfrac12(30)(1)^2 = ${f(lp.thb, 2)}^\circ,\qquad \dot\theta_{lin} = 30(1) = ${f(lp.V, 2)}^\circ/\text{s}`,
                HD('③ 확인: 직선이 가운데 점 (1.5 s, 10°)를 지나는가'),
                R`&\theta(1.5) = \theta_b + \dot\theta_{lin}(1.5 - t_b) = -5 + 30(0.5) = 10 = \tfrac{\theta_0 + \theta_f}{2}\ \checkmark`),
              html: R`<p>최고 속도는 3차식과 같은 30°/s이지만, 최대 가속도는 40 → 30°/s²로 줄었습니다. LPB는 처음 1 s 동안 일정한 가속도로 속도를 올린 뒤 직선 구간에서 그 속도를 유지합니다.</p>`
            },
            {
              t: '(c) t = 0.5 s 비교',
              do(S) { TJ.oneLink(S, lp.ev(0.5)[0], gh.concat([{ q: cu.ev(0.5)[0], label: '3차식', c: 'j2' }]), { from: th0 }); },
              vpInfo: both(0.5, 't = 0.5 s'),
              tex: AL(HD('① 일반식'), R`&\text{3차식: } \theta = a_0 + a_2t^2 + a_3t^3,\qquad \text{LPB 혼합 구간: } \theta = \theta_0 + \tfrac12\ddot\theta t^2\ (t \le t_b)`,
                HD('② 대입'),
                R`&\theta_{cubic}(0.5) = -20 + ${f(cu.a[2], 3)}(0.5)^2 + ${pn(cu.a[3], 3)}(0.5)^3 = ${f(cu.ev(0.5)[0], 3)}^\circ`,
                R`&\theta_{LPB}(0.5) = -20 + \tfrac12(30)(0.5)^2 = ${f(lp.ev(0.5)[0], 3)}^\circ`),
              html: R`<p>3차식이 조금 더 갔습니다. 출발 직후 3차식의 가속도(40 → 30°/s²로 감소 중)가 LPB의 30°/s²보다 크기 때문입니다. 대신 LPB는 1 s 이후 최고 속도를 일정하게 유지해서 같은 시간에 도착합니다.</p>`
            },
            {
              t: '(d) 모터 한계와 최단 시간',
              do(S) { TJ.oneLink(S, thf, gh, { from: th0 }); },
              vpInfo: (() => { const lf = TJ.lpb(th0, thf, tLp, Alim); return TJ.plot(lf, lf.tb, { title: `최단 LPB: t_f = ${f(tLp, 3)} s, |θ̈| = 35` }); })(),
              tex: AL(HD('① 판정 (a), (b)'),
                R`&\text{3차식: } \dot\theta_{\max} = 30 \le 32\ \checkmark,\ \ |\ddot\theta|_{\max} = 40 > 35\ \times\qquad \text{LPB: } 30 \le 32\ \checkmark,\ \ 30 \le 35\ \checkmark`,
                HD('② 3차식의 최단 시간: 최대값 공식 (a)에 한계를 걸고 tf에 대해 푼다'),
                R`&\text{3차식은 모양이 고정이고 } t_f \text{만 바꿀 수 있음} \Rightarrow \dot\theta_{\max} = \frac{3\Delta}{2t_f},\ \ |\ddot\theta|_{\max} = \frac{6\Delta}{t_f^2} \text{ 둘 다 } t_f \text{가 커질수록 작아짐}`,
                R`&\text{속도 한계: } \frac{3\Delta}{2t_f} \le 32\ \xrightarrow{\times\, t_f/32}\ t_f \ge \frac{3\Delta}{2(32)} = \frac{3(60)}{64} = ${f(tCuV, 3)}\ \text{s}`,
                R`&\text{가속도 한계: } \frac{6\Delta}{t_f^2} \le 35\ \xrightarrow{\times\, t_f^2/35}\ t_f^2 \ge \frac{6\Delta}{35}\ \Rightarrow\ t_f \ge \sqrt{\frac{6(60)}{35}} = ${f(tCuA, 3)}\ \text{s}`,
                R`&\text{두 조건을 동시에 만족} \Rightarrow \text{더 긴 쪽: } t_f = \max(${f(tCuV, 3)},\ ${f(tCuA, 3)}) = ${f(tCu, 3)}\ \text{s}\ \ (\text{가속도 한계가 시간을 결정})`,
                HD('③ LPB의 최단 시간: 최대 가속으로 올려 최대 속도로 달린다'),
                R`&t_b = \frac{\dot\theta_{\max}}{\ddot\theta_{\max}}\qquad (\text{정지에서 최대 속도까지 걸리는 시간, } v = at)`,
                R`&\text{혼합 한 번에 가는 각도} = \tfrac12\ddot\theta_{\max}t_b^2 = \tfrac12(\ddot\theta_{\max}t_b)\,t_b = \tfrac12\dot\theta_{\max}t_b\quad (\text{속도 그래프의 삼각형 넓이})`,
                R`&\Delta = \underbrace{2\times\tfrac12\dot\theta_{\max}t_b}_{\text{혼합 2번 = 계수 1}} + \underbrace{\dot\theta_{\max}(t_f - 2t_b)}_{\text{직선 구간}} = \dot\theta_{\max}(t_f - t_b)\ \Rightarrow\ t_f = \frac{\Delta}{\dot\theta_{\max}} + t_b = \frac{\Delta}{\dot\theta_{\max}} + \frac{\dot\theta_{\max}}{\ddot\theta_{\max}}`,
                R`&\text{대입: } t_f = \frac{60}{32} + \frac{32}{35} = ${f(D / Vlim, 4)} + ${f(Vlim / Alim, 4)} = ${f(tLp, 3)}\ \text{s}`,
                R`&\text{확인: 직선 구간 길이 } t_f - 2t_b = ${f(tLp, 3)} - 2(${f(Vlim / Alim, 3)}) = ${f(tLp - 2 * Vlim / Alim, 3)} > 0\ \checkmark\ \ (\text{음수면 최대 속도에 닿기 전에 감속해야 함})`),
              html: R`${ls([R`3차식은 가속도가 출발 순간에만 최대이고 나머지 시간에는 한계보다 작게 남음 → 모터 능력을 다 쓰지 못함, 가속도 한계가 시간을 결정`,
                R`LPB는 가속 구간 내내 한계 가속도를 쓰고, 직선 구간 내내 한계 속도를 씀 → 같은 모터로 약 ${f((1 - tLp / tCu) * 100, 0)}% 빠름`,
                R`대가: LPB는 혼합 구간 경계에서 가속도가 계단처럼 바뀜(저크가 무한대) → 진동이 문제면 5차식이나 3차식이 유리`])}`
            }
          ]
        };
      }
    });
  }

  /* ---------- M3 · Ch6 slide 21–22: trajectory → iterative NE → τ(t*) ---------- */
  {
    const p = { m1: 2, m2: 1, l1: 1, l2: 1 }, T = 2, c2t = cubic(0, PI, T), A = c2t.ev(1), A0 = c2t.ev(0);
    const q = [0, A[0]], qd = [0, A[1]], qdd = [0, A[2]], r = ne2(q, qd, qdd, p);
    const rs = ne2(q, [0, 0], [0, 0], p), wc = Math.sqrt(9.81 / p.l2), tfc = 3 * PI / (2 * wc);
    const k2 = Math.cos(q[1]), s2 = Math.sin(q[1]);
    msec({
      id: 'm-3', group: 'set1', ref: '문제 3 · 40점 · Ch6 슬라이드 21–22', title: 'M3 · 넘어가는 링크 2: 관절 1이 느끼는 힘',
      view: V2, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          calcData: { q, qd, qdd, r, rs, tfc },
          answers: [{ label: R`\(\tau_1(1)\)`, val: r.tau[0], unit: 'N·m', tol: 0.02, dp: 2 }, { label: R`\(\tau_2(1)\)`, val: r.tau[1], unit: 'N·m', tol: 0.02, dp: 2 }, { label: R`\(t_f^*\)`, val: tfc, unit: 's', tol: 0.005, dp: 3 }],
          init(S) { arm(S, [0, 0], p, { g: true }); },
          steps: [
            {
              t: '문제',
              html: head(3, 40, R`<p>${SCOPE('Ch6 · 슬라이드 21–22 (반복 Newton–Euler만 사용)')} Consider the two-link planar arm of slide 22: point masses \(m_1 = 2\) kg and \(m_2 = 1\) kg at the distal ends, \(l_1 = l_2 = 1\) m, gravity \(g = 9.81\) m/s² along \(-\hat Y_0\), no external force at the tip. Joint 1 is held at \(\theta_1 = 0\) (link 1 horizontal) while joint 2 swings link 2 over the top with a rest-to-rest cubic, \(\theta_2: 0 \to \pi\) in \(t_f = 2\) s.</p>
              <p>(a) [6 pts] Find \(\theta_2, \dot\theta_2, \ddot\theta_2\) at \(t = 1\) s. Describe the pose of the arm at that instant.</p>
              <p>(b) [12 pts] Using the outward iteration (use \({}^0\dot v_0 = g\hat Y_0\)), find \({}^1\dot v_{C_1}\), \({}^2\omega_2\), \({}^2\dot\omega_2\) and \({}^2\dot v_{C_2}\) at \(t = 1\) s.</p>
              <p>(c) [12 pts] Using the inward iteration, find \({}^2f_2\), \(\tau_2\), \({}^1f_1\) and \(\tau_1\) at \(t = 1\) s.</p>
              <p>(d) [10 pts] Compare \(\tau_1\) with the torque needed to hold the same pose at rest. Explain the difference physically. For what \(t_f\) would link 2 exert no force at all on joint 2 at the midpoint of the motion?</p>`)
            },
            {
              t: '(a) 궤적: t = 1 s',
              do(S) { arm(S, q, p, { g: true }); },
              tex: AL(HD('① 일반식'), TX.cubic, TX.cubicD,
                HD('② 계수 (θ₀ = 0, θf = π, tf = 2)'),
                R`&a_2 = \frac{3(\pi - 0)}{2^2} = \frac{3\pi}{4} = ${f(c2t.a[2], 4)},\qquad a_3 = -\frac{2(\pi - 0)}{2^3} = -\frac{\pi}{4} = ${f(c2t.a[3], 4)}`,
                HD('③ t = 1 대입'),
                R`&\theta_2 = \tfrac{3\pi}{4}(1)^2 - \tfrac{\pi}{4}(1)^3 = \tfrac{\pi}{2},\quad \dot\theta_2 = 2\cdot\tfrac{3\pi}{4}(1) + 3\left(-\tfrac{\pi}{4}\right)(1)^2 = \tfrac{3\pi}{4} = ${f(qd[1], 4)},\quad \ddot\theta_2 = 2\cdot\tfrac{3\pi}{4} + 6\left(-\tfrac{\pi}{4}\right)(1) = 0`,
                R`&\theta_1 = 0,\ \ \dot\theta_1 = \ddot\theta_1 = 0`),
              html: R`<p>링크 1은 수평, 링크 2는 <b>수직으로 선 순간</b>입니다. 가운데 시점이라 관절 2의 속도가 최대(\(3\pi/4\) rad/s)이고 각가속도는 0입니다. 즉 질량 \(m_2\)는 관절 2를 중심으로 등속 원운동 중인 순간입니다.</p>`
            },
            {
              t: '(b) 바깥쪽 반복',
              do(S) { arm(S, q, p, { g: true }); avec(S, 'a1', 'F2', r.vc1, 0.05, { c: 'j1', label: '¹v̇<sub>C1</sub>', w: 1 }); avec(S, 'a2', 'F3', r.vc2, 0.08, { c: 'j2', label: '²v̇<sub>C2</sub>', w: 1 }); },
              tex: AL(HD('① 일반식: 바깥쪽 반복 (회전 관절)'), TX.out,
                HD('② 이 팔에 맞추기'),
                R`&{}^1P_2 = {}^1P_{C_1} = (l_1, 0, 0),\ \ {}^2P_{C_2} = (l_2, 0, 0),\qquad (0,0,\dot\omega)\times(l,0,0) = (0,\ l\dot\omega,\ 0),\ \ (0,0,\omega)\times\big((0,0,\omega)\times(l,0,0)\big) = (-l\omega^2,\ 0,\ 0)`,
                HD('③ 링크 1 (θ₁ = 0, 정지)'),
                R`&{}^1\omega_1 = \dot\theta_1 = 0,\qquad {}^1\dot\omega_1 = \ddot\theta_1 = 0`,
                R`&{}^1\dot v_1 = {}^1_0R\,(0,\ g,\ 0) = (g\sin\theta_1,\ g\cos\theta_1) = (9.81\sin 0,\ 9.81\cos 0) = ${v2(r.vd1, 2)}`,
                R`&{}^1\dot v_{C_1} = (-l_1\dot\theta_1^2 + gs_1,\ \ l_1\ddot\theta_1 + gc_1) = (-1(0)^2 + 0,\ \ 1(0) + 9.81) = ${v2(r.vc1, 2)}`,
                HD('④ 링크 2'),
                R`&{}^2\omega_2 = \dot\theta_1 + \dot\theta_2 = 0 + ${f(qd[1], 4)} = ${f(r.w2[2], 4)},\qquad {}^2\dot\omega_2 = \ddot\theta_1 + \ddot\theta_2 = 0 + 0 = 0`,
                R`&{}^2\dot v_2 = {}^2_1R\big(0 + 0 + {}^1\dot v_1\big) = R_Z(\theta_2)^T\,{}^1\dot v_{C_1} = (c_2x + s_2y,\ -s_2x + c_2y)`,
                R`&\phantom{{}^2\dot v_2} = \big(\cos 90^\circ(0) + \sin 90^\circ(9.81),\ -\sin 90^\circ(0) + \cos 90^\circ(9.81)\big) = ${v2(r.vd2, 3)}`,
                R`&{}^2\dot v_{C_2} = \underbrace{0\times{}^2P_{C_2}}_{\dot\omega_2 = 0} + \underbrace{(-l_2\omega_2^2,\ 0)}_{\text{구심}} + {}^2\dot v_2 = \big(-1(${f(qd[1], 4)})^2 + 9.81,\ 0\big) = ${v2(r.vc2, 3)}`),
              html: R`${ls([R`{2}의 \(x_2\)축은 링크 2 방향(지금은 위쪽)입니다.`,
                R`\({}^2\dot v_2 = (9.81, 0)\): 중력 트릭 때문에 "위로 g"가 링크 2 방향 성분으로 들어감`,
                R`구심 가속도 \(l_2\omega_2^2 = ${f(p.l2 * qd[1] ** 2, 3)}\)는 관절 2(아래쪽)를 향하므로 \(-x_2\) 방향 → 둘이 상쇄되어 \(${f(r.vc2[0], 3)}\)만 남음`])}`
            },
            WT({
              t: '(c) 안쪽 반복',
              do(S) { arm(S, q, p); FV(S, r, p, { k: 0.03, kt: 6 }); },
              tex: AL(HD('① 일반식: 안쪽 반복'), TX.inw,
                R`&(l,0,0)\times(F_x,F_y,0) = (0,\ 0,\ lF_y)`,
                HD('② 링크 2 (³f₃ = ³n₃ = 0)'),
                R`&{}^2F_2 = m_2\,{}^2\dot v_{C_2} = 1\cdot${v2(r.vc2, 3)} = ${v2(r.F2, 3)}`,
                R`&{}^2f_2 = {}^2_3R\cdot 0 + {}^2F_2 = ${v2(r.f2, 3)}`,
                R`&\tau_2 = \big({}^2P_{C_2}\times{}^2F_2\big)_z = l_2F_{2,y} = 1(${f(r.F2[1], 3)}) = ${f(r.tau[1], 3)}\ \text{N·m}`,
                HD('③ 링크 1'),
                R`&{}^1F_1 = m_1\,{}^1\dot v_{C_1} = 2\cdot${v2(r.vc1, 2)} = ${v2(r.F1, 2)}`,
                R`&{}^1_2R\,{}^2f_2 = (c_2f_{2,x} - s_2f_{2,y},\ s_2f_{2,x} + c_2f_{2,y}) = \big(0(${f(r.f2[0], 3)}) - 1(0),\ 1(${f(r.f2[0], 3)}) + 0(0)\big) = ${v2(r.Rf2, 3)}`,
                R`&{}^1f_1 = {}^1_2R\,{}^2f_2 + {}^1F_1 = ${v2(r.Rf2, 3)} + ${v2(r.F1, 2)} = ${v2(r.f1, 3)}`,
                R`&\tau_1 = l_1F_{1,y} + \tau_2 + l_1({}^1_2R\,{}^2f_2)_y = 1(${f(r.F1[1], 2)}) + 0 + 1(${f(r.Rf2[1], 3)}) = ${f(r.tau[0], 3)}\ \text{N·m}`),
              html: R`${FVNOTE}${ls([R`\(\tau_2 = 0\): 링크 2가 수직이고 각가속도가 0 → \(F_2\)가 링크 방향뿐이라 관절 2에 대한 지렛대 팔이 0`,
                R`관절 1은 움직이지 않는데도 \(\tau_1\)이 필요: 두 질량의 무게를 버티는 것. 단, 링크 2가 관절 2를 누르는 힘이 무게보다 작음`])}`
            }, r, p, { q, k: 0.03, kt: 6 }),
            {
              t: '(d) 정지 유지와 비교 · 힘이 0이 되는 t_f',
              do(S) { arm(S, q, p); FV(S, rs, p, { show: ['w', 'f', 'tau'], k: 0.03, kt: 6 }); },
              tex: AL(HD('① 같은 자세로 정지 (속도·가속도 = 0): (b), (c)에서 구심 항만 빠짐'),
                R`&{}^2f_2 = m_2\,(g,\ 0) = (9.81,\ 0),\qquad \tau_1^{\text{static}} = l_1m_1g + l_1m_2g = 1(2)(9.81) + 1(1)(9.81) = ${f(rs.tau[0], 2)}\ \text{N·m}`,
                HD('② 차이'),
                R`&\tau_1^{\text{static}} - \tau_1 = ${f(rs.tau[0], 2)} - ${f(r.tau[0], 2)} = ${f(rs.tau[0] - r.tau[0], 3)} = l_1m_2l_2\dot\theta_2^2 = 1(1)(1)(${f(qd[1], 4)})^2`,
                HD('③ 관절 2에 걸리는 힘이 0이 되는 조건'), R`&{}^2f_{2,x} = m_2\,(g - l_2\dot\theta_2^2) = 0`,
                R`&\dot\theta_2 = \sqrt{\frac{g}{l_2}} = \sqrt{\frac{9.81}{1}} = ${f(wc, 4)}\ \text{rad/s},\qquad \dot\theta_2\!\left(\tfrac{t_f}{2}\right) = \frac{3\Delta}{2t_f} = \frac{3\pi}{2t_f}`,
                R`&\frac{3\pi}{2t_f} = ${f(wc, 4)}\ \Rightarrow\ t_f^* = \frac{3\pi}{2(${f(wc, 4)})} = ${f(tfc, 3)}\ \text{s}`),
              html: R`<p class="note">3D: 같은 자세로 정지해 있을 때의 무게(회색), 관절 힘(빨강), 토크(호)입니다. (c)의 화면과 비교해 보세요.</p>
              ${ls([R`정지해 있으면 링크 2는 \(m_2\)의 무게 9.81 N을 그대로 관절 2에 얹음`,
                R`넘어가는 중에는 \(m_2\)가 관절 2 둘레를 원운동 → 구심력 \(m_2l_2\dot\theta_2^2\)이 아래(관절 2 쪽)로 필요한데, 무게가 그 일부를 대신 해 줌 → 링크 2가 관절 2를 덜 누름 (놀이기구 꼭대기에서 몸이 가벼워지는 것과 같음)`,
                R`그 결과 관절 1이 버틸 토크가 \(l_1 \times m_2l_2\dot\theta_2^2 = ${f(rs.tau[0] - r.tau[0], 2)}\) N·m만큼 줄어듦`,
                R`\(t_f = ${f(tfc, 2)}\) s보다 빠르면 \(f_{2,x} < 0\): 링크 2가 관절 2를 위로 <b>잡아당김</b> → \(\tau_1 < m_1gl_1\)`])}`
            }
          ]
        };
      }
    });
  }


  /* ================= 세트 2 ================= */
  /* ---------- N1 · Ch4: RP arm, statics in two frames ---------- */
  {
    const CV = window.CH4VIZ, t1d = 30, t1 = t1d / DEG, d2 = 0.5, s1v = Math.sin(t1), c1v = Math.cos(t1);
    const J = [[-d2 * s1v, c1v], [d2 * c1v, s1v]], det = J[0][0] * J[1][1] - J[0][1] * J[1][0];
    const F0 = [10, 0], tau = [J[0][0] * F0[0] + J[1][0] * F0[1], J[0][1] * F0[0] + J[1][1] * F0[1]];
    const F1 = [c1v * F0[0] + s1v * F0[1], -s1v * F0[0] + c1v * F0[1]], J1 = [[0, 1], [d2, 0]];
    const tau1 = [J1[0][0] * F1[0] + J1[1][0] * F1[1], J1[0][1] * F1[0] + J1[1][1] * F1[1]];
    const pp = { t1: t1d, d2 }, DS = CV.DSr;
    const fArrow = (S, id, frame, v, k, o, dd) => { const a = [(dd == null ? d2 : dd) * DS, 0, 0]; vec(S, id, { f: frame, p: a }, { f: frame, p: add(a, scl([v[0], v[1], 0], k)) }, o); };
    msec({
      id: 'n-1', group: 'set2', ref: '문제 1 · 30점 · Ch4', title: 'N1 · RP 팔: 직동 관절의 힘과 좌표계를 바꾼 정역학',
      view: { pos: [1.2, -5.0, 1.4], target: [0.7, 0, 0.55] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          calcData: { J, det, tau, F1, tau1 },
          answers: [{ label: R`\(\tau_1\)`, val: tau[0], unit: 'N·m', tol: 0.02, dp: 2 }, { label: R`\(f_2\)`, val: tau[1], unit: 'N', tol: 0.02, dp: 2 }],
          init(S) { CV.rpScene(S, pp); },
          steps: [
            {
              t: '문제',
              html: head(1, 30, R`<p>${SCOPE('Ch4 · 슬라이드 21–31, 과제 3 유형')} A planar RP arm has a revolute joint \(\theta_1\) about \(\hat Z_0\) and a prismatic joint \(d_2\) that slides radially along \(\hat X_1\). The tip position in \(\{0\}\) is \(x = d_2c_1\), \(y = d_2s_1\). Ignore gravity.</p>
              <p>(a) [8 pts] Derive \({}^0J\) by partial differentiation. Interpret each column physically and find all singular configurations.</p>
              <p>(b) [8 pts] At \(\theta_1 = 30^\circ\), \(d_2 = 0.5\) m the tip pushes on a wall with \({}^0\mathcal F = (10, 0)\) N. Find the joint effort \(\tau = (\tau_1, f_2)\). Give the units of each component.</p>
              <p>(c) [8 pts] Express the same force in \(\{1\}\), find \({}^1J\), and recompute \(\tau = {}^1J^T\,{}^1\mathcal F\). Compare with (b).</p>
              <p>(d) [6 pts] For which direction of \({}^0\mathcal F\) is \(\tau_1 = 0\)? What happens to \(\tau_1\) for a tangential force as \(d_2 \to 0\), and how is this related to the singularity of (a)?</p>`)
            },
            {
              t: '(a) 편미분으로 ⁰J, 열의 의미, 특이점',
              do(S) { CV.rpScene(S, pp); fArrow(S, 'c1', 'F1', [0, d2], 1.6, { c: 'j1', label: '1열: θ₁만 돌 때 (접선)', w: 1 }); fArrow(S, 'c2', 'F1', [1, 0], 0.6, { c: 'j2', label: '2열: d₂만 늘 때 (반지름)', w: 1 }); },
              tex: AL(HD('① 일반식: 끝점 위치의 관절 변수 편미분'),
                R`&{}^0J = \begin{bmatrix}\dfrac{\partial x}{\partial\theta_1} & \dfrac{\partial x}{\partial d_2}\\[4pt] \dfrac{\partial y}{\partial\theta_1} & \dfrac{\partial y}{\partial d_2}\end{bmatrix} = \begin{bmatrix}-d_2s_1 & c_1\\ d_2c_1 & s_1\end{bmatrix}`,
                HD('② 열의 의미'),
                R`&\text{1열} = d_2(-s_1,\ c_1)\text{: 반지름에 수직(접선), 크기 } d_2,\qquad \text{2열} = (c_1,\ s_1)\text{: 반지름 방향 단위벡터}`,
                HD('③ 특이점'),
                R`&\det J = (-d_2s_1)(s_1) - (c_1)(d_2c_1) = -d_2(s_1^2 + c_1^2) = -d_2 = 0\ \Rightarrow\ d_2 = 0\ \ (\theta_1 \text{과 무관})`),
              html: R`${ls([R`관절 1이 돌면 끝점은 원의 접선 방향으로 \(d_2\dot\theta_1\)만큼 움직임 → 팔이 길수록 빠름`, R`관절 2가 늘면 끝점은 팔 방향으로 그대로 움직임 (단위가 m/s라 \(d_2\)가 곱해지지 않음)`, R`\(d_2 = 0\): 끝점이 관절 1 축 위에 있어 돌려도 제자리 → 접선 방향으로 움직일 수 없음`])}`
            },
            {
              t: '(b) ⁰𝓕 = (10, 0) N: τ = ⁰Jᵀ ⁰𝓕',
              do(S) { CV.rpScene(S, pp); fArrow(S, 'F', 'F1', F1, 0.12, { c: 'k', label: '𝓕 = (10, 0) N in {0}', w: 1.2 }); tq(S, 'tq1', 'F1', tau[0], 25, { col: 'warn', label: `τ₁ = ${f(tau[0], 2)} N·m` }); fArrow(S, 'f2', 'F1', [tau[1], 0], 0.08, { c: 'warn', label: `f₂ = ${f(tau[1], 2)} N`, w: 0.9 }); },
              tex: AL(HD('① 일반식'), R`&\tau = {}^0J^T\,{}^0\mathcal F,\qquad {}^0J^T = \begin{bmatrix}-d_2s_1 & d_2c_1\\ c_1 & s_1\end{bmatrix}`,
                HD('② 값 정리: θ₁ = 30°, d₂ = 0.5 m'),
                R`&s_1 = \sin 30^\circ = 0.5,\ \ c_1 = \cos 30^\circ = ${f(c1v, 4)}\ \Rightarrow\ {}^0J^T = \begin{bmatrix}-0.5(0.5) & 0.5(${f(c1v, 4)})\\ ${f(c1v, 4)} & 0.5\end{bmatrix} = \begin{bmatrix}${f(J[0][0], 3)} & ${f(J[1][0], 3)}\\ ${f(J[0][1], 3)} & ${f(J[1][1], 3)}\end{bmatrix}`,
                HD('③ 대입'),
                R`&\tau = \begin{bmatrix}${f(J[0][0], 3)}(10) + ${f(J[1][0], 3)}(0)\\ ${f(J[0][1], 3)}(10) + ${f(J[1][1], 3)}(0)\end{bmatrix} = \begin{bmatrix}${f(tau[0], 2)}\ \text{N·m}\\ ${f(tau[1], 2)}\ \text{N}\end{bmatrix}`),
              html: R`${ls([R`회전 관절의 몫은 <b>토크(N·m)</b>, 직동 관절의 몫은 <b>힘(N)</b>입니다. \(J\)의 1열은 m, 2열은 단위 없음이라 \(J^T\mathcal F\)의 단위도 행마다 다릅니다.`, R`\(f_2 = 8.66\) N: 10 N 중 팔 방향 성분 \(10\cos 30^\circ\)를 직동 관절이 버팀`, R`\(\tau_1 = -2.5\) N·m: 접선 성분 \(10\sin 30^\circ = 5\) N × 팔 길이 0.5 m, 시계 방향`])}`
            },
            {
              t: '(c) 같은 힘을 {1}에서: ¹Jᵀ ¹𝓕',
              do(S) { CV.rpScene(S, pp); fArrow(S, 'Fx', 'F1', [F1[0], 0], 0.12, { c: 'j2', label: `¹𝓕ₓ = ${f(F1[0], 2)} (팔 방향)`, w: 0.9 }); fArrow(S, 'Fy', 'F1', [0, F1[1]], 0.12, { c: 'j1', label: `¹𝓕ᵧ = ${f(F1[1], 2)} (접선)`, w: 0.9 }); fArrow(S, 'F', 'F1', F1, 0.12, { c: 'k', label: '𝓕', w: 1.2 }); },
              tex: AL(HD('① 일반식'),
                R`&{}^1\mathcal F = {}^1_0R\,{}^0\mathcal F = R_Z(\theta_1)^T\,{}^0\mathcal F,\qquad {}^1J = {}^1_0R\,{}^0J,\qquad \tau = {}^1J^T\,{}^1\mathcal F`,
                HD('② 힘 변환'),
                R`&{}^1\mathcal F = \begin{bmatrix}c_1 & s_1\\ -s_1 & c_1\end{bmatrix}\begin{bmatrix}10\\0\end{bmatrix} = \begin{bmatrix}${f(c1v, 4)}(10) + 0.5(0)\\ -0.5(10) + ${f(c1v, 4)}(0)\end{bmatrix} = ${cv(F1, 3)}`,
                HD('③ 자코비안 변환'),
                R`&{}^1J = \begin{bmatrix}c_1 & s_1\\ -s_1 & c_1\end{bmatrix}\begin{bmatrix}-d_2s_1 & c_1\\ d_2c_1 & s_1\end{bmatrix} = \begin{bmatrix}-d_2s_1c_1 + d_2s_1c_1 & c_1^2 + s_1^2\\ d_2s_1^2 + d_2c_1^2 & -s_1c_1 + s_1c_1\end{bmatrix} = \begin{bmatrix}0 & 1\\ d_2 & 0\end{bmatrix} = \begin{bmatrix}0 & 1\\ 0.5 & 0\end{bmatrix}`,
                HD('④ 대입'),
                R`&\tau = \begin{bmatrix}0 & 0.5\\ 1 & 0\end{bmatrix}${cv(F1, 3)} = \begin{bmatrix}0(${f(F1[0], 3)}) + 0.5(${f(F1[1], 3)})\\ 1(${f(F1[0], 3)}) + 0(${f(F1[1], 3)})\end{bmatrix} = ${cv(tau1, 2)}\ \ = \text{(b)와 같음}`),
              html: R`${ls([R`{1}에서 보면 \(J\)가 아주 단순: 접선 성분 × \(d_2\) = \(\tau_1\), 팔 방향 성분 = \(f_2\)`, R`좌표계를 바꾸면 \(J\)와 \(\mathcal F\)는 모두 바뀌지만 \(\tau\)는 그대로 → 관절이 느끼는 힘은 "어디서 보느냐"와 무관한 물리량`, R`시험 팁: 회전 행렬을 곱하기 싫으면 처음부터 팔에 붙은 {1}에서 성분을 나눠 생각하면 빠름`])}`
            },
            {
              t: '(d) τ₁ = 0인 방향, d₂ → 0',
              do(S) { CV.rpScene(S, Object.assign({}, pp, { d2: 0.06 })); fArrow(S, 'Ft', 'F1', [0, 5], 0.12, { c: 'k', label: '접선 힘 (작용선이 관절 1 근처)', w: 1 }, 0.06); },
              tex: AL(HD('① 일반식 ({1} 기준)'), R`&\tau_1 = d_2\,{}^1\mathcal F_y,\qquad f_2 = {}^1\mathcal F_x`,
                HD('② τ₁ = 0'), R`&{}^1\mathcal F_y = 0\ \Leftrightarrow\ \mathcal F \parallel (c_1,\ s_1)\ \ (\text{팔 방향, 작용선이 관절 1을 지남})`,
                HD('③ d₂ → 0'), R`&\tau_1 = d_2\,{}^1\mathcal F_y \to 0\qquad \text{특이점 } (\det J = 0) \text{에서 } J^T \text{에 영공간: } J^T\begin{bmatrix}-s_1\\ c_1\end{bmatrix} = \begin{bmatrix}0\\0\end{bmatrix}`),
              html: R`${ls([R`팔 방향 힘은 지렛대 팔이 0이라 관절 1이 할 일이 없음 → 직동 관절만 버팀`, R`\(d_2 \to 0\)이면 끝점이 관절 1 축 위 → 접선 힘도 축을 지나므로 토크 0으로 버팀`, R`쌍대성: 특이점에서 <b>움직일 수 없는 방향</b>(접선)이 바로 <b>힘 없이 버티는 방향</b>. 속도 \(v = J\dot\Theta\)와 힘 \(\tau = J^T\mathcal F\)가 같은 \(J\)로 이어져 있기 때문`])}`
            }
          ]
        };
      }
    });
  }

  /* ---------- N2 · Ch5: cubic through a via point, continuous acceleration ---------- */
  {
    const TJ = window.TRAJ, P = [0, 30, 90], T = 2, D1 = P[1] - P[0], D2 = P[2] - P[1];
    const m1 = D1 / T, m2 = D2 / T, vh = (m1 + m2) / 2, vc = 3 * (D1 + D2) / (4 * T);
    const pw2 = (a, b) => ({ T: 2 * T, vl: [T], ev: t => t <= T ? a.ev(t) : b.ev(t - T), segs: [a, b] });
    const H = pw2(TJ.cubic(P[0], P[1], T, 0, vh), TJ.cubic(P[1], P[2], T, vh, 0));
    const C = pw2(TJ.cubic(P[0], P[1], T, 0, vc), TJ.cubic(P[1], P[2], T, vc, 0));
    const [h1, h2] = H.segs, [k1, k2] = C.segs;
    const accEnd = (d, v0, vf) => -6 * d / T / T + 2 * v0 / T + 4 * vf / T, accBeg = (d, v0, vf) => 6 * d / T / T - 4 * v0 / T - 2 * vf / T;
    const gh = [{ q: P[0], label: 'θ₀' }, { q: P[1], label: 'θ_v (경유)' }, { q: P[2], label: 'θ_g' }];
    const genC = R`&a_0 = \theta_0,\ \ a_1 = \dot\theta_0,\ \ a_2 = \frac{3(\theta_f - \theta_0)}{T^2} - \frac{2\dot\theta_0}{T} - \frac{\dot\theta_f}{T},\ \ a_3 = -\frac{2(\theta_f - \theta_0)}{T^3} + \frac{\dot\theta_0 + \dot\theta_f}{T^2}`;
    msec({
      id: 'n-2', group: 'set2', ref: '문제 2 · 30점 · Ch5', title: 'N2 · 경유점을 지나는 3차식: 가속도가 끊기는 곳',
      view: TJ.VIEW1, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          calcData: { vh, vc, h1, h2, k1, k2 },
          answers: [{ label: R`\(\dot\theta_v\) (휴리스틱)`, val: vh, unit: '°/s', tol: 0.01, dp: 2 }, { label: R`\(\dot\theta_v\) (가속도 연속)`, val: vc, unit: '°/s', tol: 0.01, dp: 2 }],
          init(S) { TJ.oneLink(S, P[0], gh); },
          steps: [
            {
              t: '문제',
              html: head(2, 30, R`<p>${SCOPE('Ch5 · 경유점 3차식 (슬라이드 12–16)')} A joint must pass \(\theta_0 = 0^\circ \to \theta_v = 30^\circ \to \theta_g = 90^\circ\), spending \(T = 2\) s on each segment and starting and ending at rest. Each segment is a cubic polynomial.</p>
              <p>(a) [6 pts] Choose the via-point velocity \(\dot\theta_v\) with the usual heuristic (average of neighbouring slopes if they have the same sign, otherwise 0).</p>
              <p>(b) [10 pts] Find the coefficients of both cubic segments.</p>
              <p>(c) [10 pts] Compute the acceleration at the via point from both segments. Then find the value of \(\dot\theta_v\) that makes the acceleration continuous at the via point, and the resulting acceleration there.</p>
              <p>(d) [4 pts] Explain why an acceleration jump is undesirable, and what the price of removing it is.</p>`)
            },
            {
              t: '(a) 경유점 속도: 휴리스틱',
              do(S) { TJ.oneLink(S, P[1], gh, { from: P[0] }); },
              vpInfo: TJ.plot(H, T, { title: '휴리스틱: 경유점 속도 = 양쪽 기울기 평균' }),
              tex: AL(HD('① 규칙'), R`&\dot\theta_v = \begin{cases}\tfrac12\left(\dfrac{\theta_v - \theta_0}{T} + \dfrac{\theta_g - \theta_v}{T}\right) & \text{두 기울기 부호가 같으면}\\ 0 & \text{부호가 바뀌면 (되돌아가면)}\end{cases}`,
                HD('② 대입'), R`&\frac{30 - 0}{2} = ${f(m1, 1)}^\circ/\text{s},\quad \frac{90 - 30}{2} = ${f(m2, 1)}^\circ/\text{s}\ \ (\text{같은 부호})\ \Rightarrow\ \dot\theta_v = \frac{${f(m1, 1)} + ${f(m2, 1)}}{2} = ${f(vh, 2)}^\circ/\text{s}`),
              html: R`<p>경유점에서 멈추지 않고 "지나가는" 속도입니다. 앞뒤 구간의 평균 속도를 잇는 자연스러운 값을 고르는 규칙이고, 되돌아가는 경유점이면 거기서 방향을 바꿔야 하므로 0을 씁니다.</p>`
            },
            {
              t: '(b) 두 구간의 계수',
              do(S) { TJ.oneLink(S, P[2], gh, { from: P[0] }); },
              vpInfo: TJ.plot(H, 2 * T, { title: '휴리스틱 경유 3차식' }),
              tex: AL(HD('① 일반식: 양 끝 속도가 있는 3차식 (길이 T)'), genC,
                HD('② 구간 1: θ₀ = 0, θf = 30, 속도 0 → 22.5'),
                R`&a_2 = \frac{3(30)}{2^2} - \frac{2(0)}{2} - \frac{${f(vh, 1)}}{2} = 22.5 - ${f(vh / 2, 3)} = ${f(h1.a[2], 3)},\qquad a_3 = -\frac{2(30)}{2^3} + \frac{0 + ${f(vh, 1)}}{2^2} = -7.5 + ${f(vh / 4, 3)} = ${f(h1.a[3], 4)}`,
                R`&\theta^{(1)}(t) = ${f(h1.a[2], 3)}t^2 ${h1.a[3] < 0 ? '-' : '+'} ${f(Math.abs(h1.a[3]), 4)}t^3`,
                HD('③ 구간 2: θ₀ = 30, θf = 90, 속도 22.5 → 0 (t는 구간 시작부터)'),
                R`&a_2 = \frac{3(60)}{2^2} - \frac{2(${f(vh, 1)})}{2} - \frac{0}{2} = 45 - ${f(vh, 1)} = ${f(h2.a[2], 3)},\qquad a_3 = -\frac{2(60)}{2^3} + \frac{${f(vh, 1)} + 0}{2^2} = -15 + ${f(vh / 4, 3)} = ${f(h2.a[3], 4)}`,
                R`&\theta^{(2)}(t) = 30 + ${f(vh, 1)}t + ${f(h2.a[2], 3)}t^2 ${h2.a[3] < 0 ? '-' : '+'} ${f(Math.abs(h2.a[3]), 4)}t^3`),
              html: R`<p>각 구간은 "양 끝의 각도와 속도" 4개 조건으로 계수 4개가 정해집니다. 경유점 속도를 정하는 순간 두 구간은 서로 독립적으로 계산됩니다.</p>`
            },
            {
              t: '(c) 경유점 가속도와 가속도 연속 조건',
              do(S) { TJ.oneLink(S, P[1], gh, { from: P[0] }); },
              vpInfo: TJ.plot(C, T, { title: '가속도 연속 경유 (점선: 휴리스틱)', extra: [Object.assign({ c: 'var(--mute)' }, TJ.sampled(H, 2 * T))] }),
              tex: AL(HD('① 일반식: 3차식 양 끝 가속도'),
                R`&\ddot\theta(0) = 2a_2 = \frac{6\Delta}{T^2} - \frac{4\dot\theta_0}{T} - \frac{2\dot\theta_f}{T},\qquad \ddot\theta(T) = 2a_2 + 6a_3T = -\frac{6\Delta}{T^2} + \frac{2\dot\theta_0}{T} + \frac{4\dot\theta_f}{T}`,
                HD('② 휴리스틱 속도 22.5에서'),
                R`&\text{구간 1 끝: } -\frac{6(30)}{4} + \frac{2(0)}{2} + \frac{4(${f(vh, 1)})}{2} = -45 + 45 = ${f(accEnd(D1, 0, vh), 2)},\qquad \text{구간 2 시작: } \frac{6(60)}{4} - \frac{4(${f(vh, 1)})}{2} - 0 = 90 - 45 = ${f(accBeg(D2, vh, 0), 2)}\ \ ^\circ/\text{s}^2`,
                HD('③ 두 값이 같아지는 경유점 속도 v'),
                R`&-\frac{6\Delta_1}{T^2} + \frac{4v}{T} = \frac{6\Delta_2}{T^2} - \frac{4v}{T}\ \Rightarrow\ \frac{8v}{T} = \frac{6(\Delta_1 + \Delta_2)}{T^2}\ \Rightarrow\ v = \frac{3(\Delta_1 + \Delta_2)}{4T} = \frac{3(30 + 60)}{4(2)} = ${f(vc, 2)}^\circ/\text{s}`,
                R`&\ddot\theta_v = -45 + \frac{4(${f(vc, 2)})}{2} = ${f(accEnd(D1, 0, vc), 2)} = 90 - \frac{4(${f(vc, 2)})}{2} = ${f(accBeg(D2, vc, 0), 2)}\ \ ^\circ/\text{s}^2\ \checkmark`),
              html: R`${ls([R`휴리스틱: 경유점에서 가속도가 0 → 45°/s²로 <b>순간 점프</b> (속도는 이어지지만 가속도는 끊김)`, R`경유점 속도를 33.75°/s로 올리면 양쪽 가속도가 22.5°/s²로 맞음 → 위치·속도·가속도 모두 연속`])}`
            },
            {
              t: '(d) 의미: 가속도 점프와 그 대가',
              do(S) { TJ.oneLink(S, P[2], gh, { from: P[0] }); },
              vpInfo: TJ.plot(C, 2 * T, { title: '가속도 연속 (점선: 휴리스틱)', extra: [Object.assign({ c: 'var(--mute)' }, TJ.sampled(H, 2 * T))] }),
              tex: AL(HD('① 연결: 토크 ∝ 가속도 (Ch6)'), R`&\tau \approx I\ddot\theta + \dots\ \Rightarrow\ \ddot\theta \text{가 점프하면 } \tau \text{도 점프} \Rightarrow \text{저크 } \dddot\theta \to \infty`,
                HD('② 대가'), R`&\dot\theta_v:\ ${f(vh, 2)} \to ${f(vc, 2)}^\circ/\text{s},\qquad \text{경유점 속도를 자유롭게 고를 수 없음 (조건으로 정해짐)}`),
              html: R`${ls([R`가속도 점프 = 모터 토크가 순간적으로 바뀜 → 기어·링크에 충격, 진동, 소음`, R`해결의 대가: 경유점 속도를 우리가 고르지 못하고 연속 조건이 정함 (여기서는 더 빠른 33.75°/s), 경유점이 많으면 연립 방정식을 풀어야 함`, R`더 매끄럽게 하려면 5차식 (가속도까지 경계 조건으로 지정)`])}`
            }
          ]
        };
      }
    });
  }

  /* ---------- N3 · Ch5 LPB → Ch6 NE: blend vs linear segment ---------- */
  {
    const TJ = window.TRAJ, p = { m1: 2, m2: 1, l1: 1, l2: 1 }, T = 2, A = 2;
    const L = TJ.lpb(-PI / 2, 0, T, A), Ld = TJ.lpb(-90, 0, T, A * DEG), ta = 0.25, tl = 1;
    const sa = L.ev(ta), sl = L.ev(tl);
    const qa = [sa[0], 0], qda = [sa[1], 0], qdda = [sa[2], 0], ra = ne2(qa, qda, qdda, p);
    const ql = [sl[0], 0], qdl = [sl[1], 0], qddl = [0, 0], rl = ne2(ql, qdl, qddl, p);
    const Ieff = p.m1 * p.l1 ** 2 + p.m2 * (p.l1 + p.l2) ** 2;
    const Gat = q1 => (p.m1 * p.l1 + p.m2 * (p.l1 + p.l2)) * 9.81 * Math.cos(q1);
    const sA = Math.sin(qa[0]), cA = Math.cos(qa[0]), sL = Math.sin(ql[0]), cL = Math.cos(ql[0]);
    msec({
      id: 'n-3', group: 'set2', ref: '문제 3 · 40점 · Ch5 → Ch6 슬라이드 21–22', title: 'N3 · LPB로 들어 올리는 곧은 팔: 혼합 구간 vs 직선 구간',
      view: { pos: [0.9, -6.6, -0.1], target: [0.7, 0, -0.55] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          calcData: { L, ra, rl, Ieff },
          answers: [{ label: R`\(\tau_1(0.25)\)`, val: ra.tau[0], unit: 'N·m', tol: 0.03, dp: 2 }, { label: R`\(\tau_1(1)\)`, val: rl.tau[0], unit: 'N·m', tol: 0.03, dp: 2 }],
          init(S) { arm(S, [-PI / 2, 0], p, { g: true }); },
          steps: [
            {
              t: '문제',
              html: head(3, 40, R`<p>${SCOPE('Ch5 LPB → Ch6 슬라이드 21–22 (반복 Newton–Euler만 사용)')} The arm of slide 22 (\(m_1 = 2\) kg, \(m_2 = 1\) kg point masses at the link ends, \(l_1 = l_2 = 1\) m, gravity along \(-\hat Y_0\)) keeps joint 2 locked at \(\theta_2 = 0\), so it moves as one straight arm. Joint 1 lifts it from hanging straight down, \(\theta_1 = -90^\circ\), to horizontal, \(\theta_1 = 0\), in \(t_f = 2\) s with an LPB trajectory of blend acceleration \(|\ddot\theta_1| = 2\) rad/s².</p>
              <p>(a) [8 pts] Check that the acceleration is sufficient and find \(t_b\) and the linear-segment velocity. Find \(\theta_1, \dot\theta_1, \ddot\theta_1\) at \(t = 0.25\) s and \(t = 1\) s.</p>
              <p>(b) [16 pts] Use the iterative Newton–Euler method (\({}^0\dot v_0 = g\hat Y_0\)) to find \(\tau_1\) and \(\tau_2\) at \(t = 0.25\) s.</p>
              <p>(c) [8 pts] Repeat for \(t = 1\) s. Explain why the centripetal acceleration of the masses does not appear in \(\tau_1\).</p>
              <p>(d) [8 pts] Split \(\tau_1(0.25)\) into an inertial part and a gravity part. What happens to \(\tau_1\) at \(t = t_b\), and why?</p>`)
            },
            {
              t: '(a) LPB: t_b, 직선 속도, 두 시점의 상태',
              do(S) { arm(S, qa, p, { g: true }); },
              vpInfo: TJ.plot(Ld, ta, { title: 'LPB (도 단위로 표시)' }),
              tex: AL(HD('① 일반식'),
                R`&\ddot\theta \ge \frac{4\Delta}{t_f^2},\qquad t_b = \frac{t_f}{2} - \frac{\sqrt{\ddot\theta^2t_f^2 - 4\ddot\theta\Delta}}{2\ddot\theta},\qquad \dot\theta_{lin} = \ddot\theta t_b`,
                R`&\text{혼합 } (t \le t_b):\ \theta = \theta_0 + \tfrac12\ddot\theta t^2,\ \ \dot\theta = \ddot\theta t;\qquad \text{직선:}\ \theta = \theta_b + \dot\theta_{lin}(t - t_b),\ \ \ddot\theta = 0`,
                HD('② 대입 (Δ = π/2, tf = 2, θ̈ = 2)'),
                R`&\frac{4(\pi/2)}{2^2} = ${f(L.Amin, 4)} \le 2\ \checkmark,\qquad t_b = 1 - \frac{\sqrt{2^2(2^2) - 4(2)(\pi/2)}}{2(2)} = 1 - \frac{\sqrt{16 - ${f(4 * PI, 3)}}}{4} = ${f(L.tb, 4)}\ \text{s},\qquad \dot\theta_{lin} = 2(${f(L.tb, 4)}) = ${f(L.V, 4)}\ \text{rad/s}`,
                HD('③ t = 0.25 (혼합 구간, 0.25 < tb)'),
                R`&\theta_1 = -\tfrac{\pi}{2} + \tfrac12(2)(0.25)^2 = ${f(sa[0], 4)}\ \text{rad} = ${f(sa[0] * DEG, 2)}^\circ,\quad \dot\theta_1 = 2(0.25) = ${f(sa[1], 3)},\quad \ddot\theta_1 = 2`,
                HD('④ t = 1 (직선 구간, 가운데 점)'),
                R`&\theta_1 = \frac{\theta_0 + \theta_f}{2} = -\tfrac{\pi}{4} = ${f(sl[0], 4)}\ \text{rad},\quad \dot\theta_1 = \dot\theta_{lin} = ${f(sl[1], 4)},\quad \ddot\theta_1 = 0`),
              html: R`<p>관절 2가 잠겨 있으므로 \(\theta_2 = \dot\theta_2 = \ddot\theta_2 = 0\)이고, 회전 행렬 \({}^1_2R = I\)입니다. 계산이 단순해지는 대신 두 질량이 한 줄로 서 있어 관절 1에서 본 관성이 큽니다.</p>`
            },
            WT({
              t: '(b) t = 0.25 s: 반복 Newton–Euler',
              do(S) { arm(S, qa, p); FV(S, ra, p, { k: 0.025, kt: 6 }); },
              tex: AL(HD('① 일반식: 바깥쪽 → 안쪽'), TX.out, TX.inw,
                HD('② 값 정리'),
                R`&s_1 = \sin(${f(qa[0], 4)}) = ${f(sA, 4)},\ \ c_1 = \cos(${f(qa[0], 4)}) = ${f(cA, 4)},\qquad \theta_2 = 0 \Rightarrow {}^1_2R = I`,
                HD('③ 바깥쪽: 링크 1'),
                R`&{}^1\omega_1 = ${f(qda[0], 3)},\ \ {}^1\dot\omega_1 = 2,\qquad {}^1\dot v_1 = (gs_1,\ gc_1) = (9.81(${f(sA, 4)}),\ 9.81(${f(cA, 4)})) = ${v2(ra.vd1)}`,
                R`&{}^1\dot v_{C_1} = (-l_1\omega_1^2 + gs_1,\ l_1\dot\omega_1 + gc_1) = (-1(${f(qda[0], 3)})^2 + ${pn(ra.vd1[0])},\ 1(2) + ${f(ra.vd1[1])}) = ${v2(ra.vc1)}`,
                HD('④ 바깥쪽: 링크 2 (θ̇₂ = θ̈₂ = 0)'),
                R`&{}^2\omega_2 = ${f(qda[0], 3)} + 0,\ \ {}^2\dot\omega_2 = 2 + 0,\qquad {}^2\dot v_2 = I\cdot{}^1\dot v_{C_1} = ${v2(ra.vd2)}`,
                R`&{}^2\dot v_{C_2} = (-l_2\omega_2^2,\ l_2\dot\omega_2) + {}^2\dot v_2 = (-1(${f(qda[0], 3)})^2 + ${pn(ra.vd2[0])},\ 1(2) + ${f(ra.vd2[1])}) = ${v2(ra.vc2)}`,
                HD('⑤ 안쪽: 링크 2'),
                R`&{}^2F_2 = 1\cdot${v2(ra.vc2)},\quad {}^2f_2 = {}^2F_2,\quad \tau_2 = l_2F_{2,y} = 1(${f(ra.F2[1])}) = ${f(ra.tau[1])}\ \text{N·m}`,
                HD('⑥ 안쪽: 링크 1'),
                R`&{}^1F_1 = 2\cdot${v2(ra.vc1)} = ${v2(ra.F1)},\quad {}^1_2R\,{}^2f_2 = {}^2f_2 = ${v2(ra.Rf2)},\quad {}^1f_1 = ${v2(ra.f1)}`,
                R`&\tau_1 = l_1F_{1,y} + \tau_2 + l_1({}^1_2R\,{}^2f_2)_y = 1(${f(ra.F1[1])}) + ${f(ra.tau[1])} + 1(${f(ra.Rf2[1])}) = ${f(ra.tau[0])}\ \text{N·m}`),
              html: R`${FVNOTE}<p>\(\tau_2 \ne 0\): 관절 2는 움직이지 않지만, 링크 2를 같이 가속시키고 무게를 받치려면 잠긴 관절이 토크를 내야 합니다.</p>`
            }, ra, p, { q: qa, k: 0.025, kt: 6 }),
            WT({
              t: '(c) t = 1 s: 직선 구간',
              do(S) { arm(S, ql, p); FV(S, rl, p, { k: 0.025, kt: 6 }); },
              tex: AL(HD('① 값 정리'),
                R`&s_1 = \sin(-\tfrac{\pi}{4}) = ${f(sL, 4)},\ \ c_1 = ${f(cL, 4)},\qquad \omega = ${f(qdl[0], 4)},\ \ \dot\omega = 0`,
                HD('② 바깥쪽'),
                R`&{}^1\dot v_1 = (9.81(${f(sL, 4)}),\ 9.81(${f(cL, 4)})) = ${v2(rl.vd1)},\qquad {}^1\dot v_{C_1} = (-(${f(qdl[0], 4)})^2 + ${pn(rl.vd1[0])},\ 0 + ${f(rl.vd1[1])}) = ${v2(rl.vc1)}`,
                R`&{}^2\dot v_{C_2} = (-(${f(qdl[0], 4)})^2 + ${pn(rl.vc1[0])},\ 0 + ${f(rl.vc1[1])}) = ${v2(rl.vc2)}`,
                HD('③ 안쪽'),
                R`&\tau_2 = l_2F_{2,y} = 1(${f(rl.F2[1])}) = ${f(rl.tau[1])},\qquad \tau_1 = l_1F_{1,y} + \tau_2 + l_1f_{2,y} = 1(${f(rl.F1[1])}) + ${f(rl.tau[1])} + 1(${f(rl.Rf2[1])}) = ${f(rl.tau[0])}\ \text{N·m}`,
                HD('④ 왜 구심 가속도가 τ₁에 없나'),
                R`&\text{구심 항 } -l\omega^2 \text{은 } x \text{ (팔 방향) 성분에만 들어감},\quad \tau = (l,0,0)\times(F_x,F_y,0) = lF_y \text{ 에는 } F_x \text{가 없음}`),
              html: R`${FVNOTE}${ls([R`구심력은 팔을 따라 관절 1 쪽을 향함 → 작용선이 관절 1을 지나 토크 0, 대신 관절 힘 \(f_1\)의 팔 방향 성분을 키움`, R`직선 구간에서는 \(\ddot\theta = 0\) → \(\tau_1\)은 순수하게 중력 토크 \((m_1l_1 + m_2(l_1 + l_2))gc_1\)`])}`
            }, rl, p, { q: ql, k: 0.025, kt: 6 }),
            {
              t: '(d) 관성 몫과 중력 몫 · t_b에서 일어나는 일',
              do(S) { arm(S, qa, p, { g: true }); },
              vpInfo: TJ.plot(Ld, L.tb, { title: 't = t_b: 가속도가 2 → 0으로 점프' }),
              tex: AL(HD('① 곧은 팔 (θ₂ = 0)의 관절 1 토크'),
                R`&\tau_1 = \underbrace{\big(m_1l_1^2 + m_2(l_1 + l_2)^2\big)\ddot\theta_1}_{\text{관성}} + \underbrace{\big(m_1l_1 + m_2(l_1 + l_2)\big)gc_1}_{\text{중력}}\quad (\text{(b)의 } F_{i,y} \text{ 항을 모은 것})`,
                HD('② t = 0.25 대입'),
                R`&I_{\text{eff}} = 2(1)^2 + 1(2)^2 = ${f(Ieff, 0)}\ \text{kg·m}^2,\qquad ${f(Ieff, 0)}(2) + (2 + 2)(9.81)(${f(cA, 4)}) = ${f(Ieff * 2, 2)} + ${f(Gat(qa[0]), 3)} = ${f(Ieff * 2 + Gat(qa[0]), 3)} = \tau_1(0.25)\ \checkmark`,
                HD('③ t = tb 직전 → 직후'),
                R`&\Delta\tau_1 = I_{\text{eff}}\,\Delta\ddot\theta_1 = ${f(Ieff, 0)}(0 - 2) = ${f(-2 * Ieff, 0)}\ \text{N·m}\quad (\text{순간적으로 } 12\ \text{N·m 감소})`),
              html: R`${ls([R`출발 직후에는 팔이 거의 매달려 있어 중력 토크가 작고(\(c_1 \approx 0\)), 토크의 대부분(${f(Ieff * 2 / ra.tau[0] * 100, 0)}%)이 팔을 가속시키는 데 쓰임`, R`\(t_b\)에서 LPB의 가속도가 계단처럼 2 → 0으로 바뀜 → 모터 토크도 12 N·m 계단 변화 → 충격·진동`, R`실제 로봇에서 LPB 혼합 경계를 부드럽게(저크 제한) 만드는 이유가 바로 이것`])}`
            }
          ]
        };
      }
    });
  }

  /* ================= 세트 3: 단일 챕터 ================= */
  /* ---------- S1 · Ch4 only: velocity propagation and static force propagation ---------- */
  {
    const p = { m1: 0, m2: 0, l1: 0.8, l2: 0.5, vs: 1.3 }, q = [30 / DEG, 60 / DEG], qd = [0.5, -1];
    const s2 = Math.sin(q[1]), c2 = Math.cos(q[1]);
    const J3 = [[p.l1 * s2, 0], [p.l1 * c2 + p.l2, p.l2]], v3 = mv(J3, qd), f3 = [0, 10];
    const tau = [J3[0][0] * f3[0] + J3[1][0] * f3[1], J3[0][1] * f3[0] + J3[1][1] * f3[1]];
    const f1 = [c2 * f3[0] - s2 * f3[1], s2 * f3[0] + c2 * f3[1]], n2 = p.l2 * f3[1], n1 = n2 + p.l1 * f1[1];
    const Pj = tau[0] * qd[0] + tau[1] * qd[1], Pc = f3[0] * v3[0] + f3[1] * v3[1];
    const v2 = [p.l1 * s2 * qd[0], p.l1 * c2 * qd[0]];
    msec({
      id: 's-1', group: 'set3', ref: '문제 1 · 30점 · Ch4만', title: 'S1 · 속도 전파로 ³J, 힘 전파로 τ',
      view: V2, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          calcData: { J3, v3, tau, f1, n2, n1, Pj },
          answers: [{ label: R`\(\tau_1\)`, val: tau[0], unit: 'N·m', tol: 0.02, dp: 2 }, { label: R`\(\tau_2\)`, val: tau[1], unit: 'N·m', tol: 0.02, dp: 2 }],
          init(S) { arm(S, q, p, { f3: true }); },
          steps: [
            {
              t: '문제',
              html: head(1, 30, R`<p>${SCOPE('Ch4만 · 속도 전파 · 정적 힘 전파')} A planar 2R arm has \(l_1 = 0.8\) m, \(l_2 = 0.5\) m, and the tool frame \(\{3\}\) at the tip has the same orientation as \(\{2\}\). The arm is at \(\Theta = (30^\circ, 60^\circ)\). Use the modified D–H frames of the lecture; ignore gravity.</p>
              <p>(a) [10 pts] Using velocity propagation from the base, find \({}^3v_3\) in terms of \(\dot\theta_1, \dot\theta_2\), and write \({}^3J(\Theta)\). Evaluate it at this configuration.</p>
              <p>(b) [6 pts] For \(\dot\Theta = (0.5, -1)\) rad/s, find \({}^3v_3\) and explain what each of its components means.</p>
              <p>(c) [10 pts] The tip pushes on the environment with \({}^3f_3 = (0, 10, 0)\) N, \({}^3n_3 = 0\). Using static force propagation toward the base, find \({}^1f_1\), \(\tau_1\) and \(\tau_2\). Verify with \({}^3J^T\,{}^3f_3\).</p>
              <p>(d) [4 pts] Compute the power at the joints and at the tip for the motion of (b) and the force of (c). Interpret the sign.</p>`)
            },
            {
              t: '(a) 속도 전파 → ³J',
              do(S) { arm(S, q, p, { f3: true }); },
              tex: AL(HD('① 일반식: 속도 전파 (회전 관절)'),
                R`&{}^{i+1}\omega_{i+1} = {}^{i+1}_iR\,{}^i\omega_i + \dot\theta_{i+1}\,{}^{i+1}\hat Z_{i+1},\qquad {}^{i+1}v_{i+1} = {}^{i+1}_iR\big({}^iv_i + {}^i\omega_i\times{}^iP_{i+1}\big)`,
                HD('② 링크 1'), R`&{}^1\omega_1 = \dot\theta_1\hat Z,\qquad {}^1v_1 = 0`,
                HD('③ 링크 2'),
                R`&{}^2\omega_2 = (\dot\theta_1 + \dot\theta_2)\hat Z,\qquad {}^2v_2 = {}^2_1R\big(0 + \dot\theta_1\hat Z\times l_1\hat X\big) = R_Z(\theta_2)^T\begin{bmatrix}0\\ l_1\dot\theta_1\end{bmatrix} = \begin{bmatrix}c_2(0) + s_2l_1\dot\theta_1\\ -s_2(0) + c_2l_1\dot\theta_1\end{bmatrix} = \begin{bmatrix}l_1s_2\dot\theta_1\\ l_1c_2\dot\theta_1\end{bmatrix}`,
                HD('④ 끝점 {3} (³₂R = I)'),
                R`&{}^3v_3 = I\big({}^2v_2 + {}^2\omega_2\times l_2\hat X\big) = \begin{bmatrix}l_1s_2\dot\theta_1\\ l_1c_2\dot\theta_1 + l_2(\dot\theta_1 + \dot\theta_2)\end{bmatrix} = \underbrace{\begin{bmatrix}l_1s_2 & 0\\ l_1c_2 + l_2 & l_2\end{bmatrix}}_{{}^3J}\begin{bmatrix}\dot\theta_1\\ \dot\theta_2\end{bmatrix}`,
                HD('⑤ 대입: s₂ = sin 60° = 0.866, c₂ = 0.5'),
                R`&{}^3J = \begin{bmatrix}0.8(${f(s2, 4)}) & 0\\ 0.8(0.5) + 0.5 & 0.5\end{bmatrix} = ${bm(J3, 4)}`),
              html: R`${ls([R`\(\omega \times P\) = "관절이 돌 때 다음 원점이 원을 따라 움직이는 속도"를 차례로 더해 가는 방법`, R`\(\theta_1\)은 \({}^3J\)에 나오지 않음: 팔 전체를 돌려도 {3}에서 본 모양은 같으므로. \({}^0J\)가 필요하면 \({}^0_3R\)을 곱함`])}`
            },
            {
              t: '(b) Θ̇ = (0.5, −1): ³v₃',
              do(S) { arm(S, q, p, { f3: true }); avec(S, 'v', 'F3', [v3[0], v3[1], 0], 2.5, { c: 'pt', label: '³v₃', w: 1.1 }); },
              tex: AL(HD('① 일반식'), R`&{}^3v_3 = {}^3J\,\dot\Theta`,
                HD('② 대입'), R`&{}^3v_3 = ${bm(J3, 4)}\begin{bmatrix}0.5\\ -1\end{bmatrix} = \begin{bmatrix}${f(J3[0][0], 4)}(0.5) + 0(-1)\\ 0.9(0.5) + 0.5(-1)\end{bmatrix} = ${cv(v3, 4)}\ \text{m/s}`),
              html: R`${ls([R`\(x_3\) 성분 (링크 2 방향) \(= ${f(v3[0], 3)}\): 관절 1만 이 방향 속도를 만듦 (\(J_{12} = 0\))`, R`\(y_3\) 성분 (링크 2에 수직) \(= ${f(v3[1], 3)}\): 관절 1의 몫 \(+0.45\)과 관절 2의 몫 \(-0.5\)이 거의 상쇄`])}`
            },
            {
              t: '(c) 정적 힘 전파 → τ',
              do(S) { arm(S, q, p, { f3: true }); avec(S, 'f3', 'F3', [0, 10, 0], 0.05, { c: 'k', label: '³f₃ = (0, 10)', w: 1.1 }); avec(S, 'f2', 'F2', [0, 10, 0], 0.05, { c: 'warn', label: '²f₂', w: 1 }); avec(S, 'f1', 'F1', [f1[0], f1[1], 0], 0.05, { c: 'warn', label: '¹f₁', w: 1 }); tq(S, 't1', 'J1', tau[0], 8, { col: 'j1', label: `τ₁ = ${f(tau[0], 2)}` }); tq(S, 't2', 'J2', tau[1], 8, { col: 'j2', label: `τ₂ = ${f(tau[1], 2)}` }); },
              tex: AL(HD('① 일반식: 정적 힘 전파 (끝 → 베이스)'),
                R`&{}^if_i = {}^i_{i+1}R\,{}^{i+1}f_{i+1},\qquad {}^in_i = {}^i_{i+1}R\,{}^{i+1}n_{i+1} + {}^iP_{i+1}\times{}^if_i,\qquad \tau_i = {}^in_i^T\,{}^i\hat Z_i`,
                HD('② 링크 2'),
                R`&{}^2f_2 = I\,{}^3f_3 = (0,\ 10),\qquad {}^2n_2 = 0 + (l_2, 0, 0)\times(0, 10, 0) = (0,\ 0,\ 0.5(10))\ \Rightarrow\ \tau_2 = ${f(n2, 2)}\ \text{N·m}`,
                HD('③ 링크 1'),
                R`&{}^1f_1 = R_Z(\theta_2)\,{}^2f_2 = \begin{bmatrix}c_2(0) - s_2(10)\\ s_2(0) + c_2(10)\end{bmatrix} = \begin{bmatrix}-${f(s2, 4)}(10)\\ 0.5(10)\end{bmatrix} = ${cv(f1, 3)}`,
                R`&{}^1n_1 = {}^1_2R\,{}^2n_2 + (l_1,0,0)\times{}^1f_1 = ${f(n2, 2)} + 0.8(${f(f1[1], 2)}) = ${f(n1, 2)}\ \Rightarrow\ \tau_1 = ${f(n1, 2)}\ \text{N·m}`,
                HD('④ 검산: τ = ³Jᵀ ³f₃'),
                R`&\begin{bmatrix}${f(J3[0][0], 4)} & 0.9\\ 0 & 0.5\end{bmatrix}\begin{bmatrix}0\\ 10\end{bmatrix} = \begin{bmatrix}${f(J3[0][0], 4)}(0) + 0.9(10)\\ 0(0) + 0.5(10)\end{bmatrix} = ${cv(tau, 2)}\ \checkmark`),
              html: R`${ls([R`힘 자체는 회전만 하며 그대로 전달 (크기 10 N 유지)`, R`모멘트는 "다음 관절의 모멘트 + 지렛대 × 힘"으로 관절마다 쌓임 → 베이스 쪽 관절일수록 토크가 큼`, R`\(J^T\)는 이 전파 과정을 한 번에 계산한 결과`])}`
            },
            {
              t: '(d) 일률과 부호',
              do(S) { arm(S, q, p, { f3: true }); avec(S, 'v', 'F3', [v3[0], v3[1], 0], 2.5, { c: 'pt', label: '³v₃', w: 1.1 }); avec(S, 'f3', 'F3', [0, 10, 0], 0.05, { c: 'k', label: '³f₃', w: 1.1 }); },
              tex: AL(HD('① 일반식'), R`&P = \tau^T\dot\Theta = {}^3f_3^T\,{}^3v_3`,
                HD('② 대입'),
                R`&\tau^T\dot\Theta = ${f(tau[0], 2)}(0.5) + ${f(tau[1], 2)}(-1) = ${f(Pj, 3)}\ \text{W},\qquad f^Tv = 0(${f(v3[0], 4)}) + 10(${f(v3[1], 4)}) = ${f(Pc, 3)}\ \text{W}`),
              html: R`<p>음수: 끝점이 미는 방향(\(+y_3\))과 반대로 움직이고 있습니다. 환경이 로봇을 밀어내며 로봇에 일을 하고, 모터는 에너지를 받아 브레이크처럼 동작합니다.</p>`
            }
          ]
        };
      }
    });
  }

  /* ---------- S2 · Ch5 only: quintic vs cubic ---------- */
  {
    const TJ = window.TRAJ, th0 = 10, thf = 40, D = thf - th0, T = 2;
    const qn = TJ.quintic(th0, thf, T), cu = TJ.cubic(th0, thf, T);
    const vq = 15 * D / (8 * T), u = (3 - Math.sqrt(3)) / 6, ta = u * T, aq = 10 * D / (Math.sqrt(3) * T * T);
    const vc = 1.5 * D / T, ac = 6 * D / T / T, VL = 20, AL_ = 40;
    const Tq = Math.max(15 * D / (8 * VL), Math.sqrt(10 * D / (Math.sqrt(3) * AL_))), Tc = Math.max(1.5 * D / VL, Math.sqrt(6 * D / AL_));
    const gh = [{ q: th0, label: 'θ₀' }, { q: thf, label: 'θ_f' }];
    const both = (t, title) => TJ.plot(qn, t, { title, extra: [Object.assign({ c: 'var(--mute)' }, TJ.sampled(cu, T))], legend: '실선 5차식 · 점선 3차식' });
    msec({
      id: 's-2', group: 'set3', ref: '문제 2 · 30점 · Ch5만', title: 'S2 · 5차식: 매끄러움의 값',
      view: TJ.VIEW1, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          calcData: { qn, vq, ta, aq, Tq, Tc },
          answers: [{ label: R`\(a_3\)`, val: qn.a[3], unit: '', tol: 0.01, dp: 3 }, { label: R`\(|\ddot\theta|_{\max}\)`, val: aq, unit: '°/s²', tol: 0.05, dp: 2 }],
          init(S) { TJ.oneLink(S, th0, gh); },
          steps: [
            {
              t: '문제',
              html: head(2, 30, R`<p>${SCOPE('Ch5만 · 3차식 · 5차식')} A joint moves from \(\theta_0 = 10^\circ\) to \(\theta_f = 40^\circ\) in \(T = 2\) s, with zero velocity and zero acceleration at both ends.</p>
              <p>(a) [8 pts] Find the quintic polynomial \(\theta(t) = a_0 + a_1t + \dots + a_5t^5\).</p>
              <p>(b) [10 pts] Find the peak velocity and the peak acceleration of the quintic, and when they occur. (Hint: the acceleration is extreme where the jerk \(\dddot\theta\) is zero.)</p>
              <p>(c) [6 pts] Compare with the rest-to-rest cubic over the same motion. What does the quintic gain, and what does it pay?</p>
              <p>(d) [6 pts] The motor allows \(|\dot\theta| \le 20^\circ/\text{s}\) and \(|\ddot\theta| \le 40^\circ/\text{s}^2\). Find the shortest \(T\) for each polynomial and explain which limit is active.</p>`)
            },
            {
              t: '(a) 5차식 계수',
              do(S) { TJ.oneLink(S, thf, gh, { from: th0 }); },
              vpInfo: TJ.plot(qn, T, { title: '5차식' }),
              tex: AL(HD('① 조건 6개 → 계수 6개'),
                R`&\theta(0) = \theta_0,\ \dot\theta(0) = 0,\ \ddot\theta(0) = 0,\ \theta(T) = \theta_f,\ \dot\theta(T) = 0,\ \ddot\theta(T) = 0`,
                R`&\Rightarrow\ a_0 = \theta_0,\ a_1 = a_2 = 0,\qquad a_3 = \frac{10\Delta}{T^3},\ \ a_4 = -\frac{15\Delta}{T^4},\ \ a_5 = \frac{6\Delta}{T^5}`,
                R`&(\text{앞 세 식에서 } a_0, a_1, a_2;\ \text{뒤 세 식 } a_3T^3 + a_4T^4 + a_5T^5 = \Delta,\ 3a_3T^2 + 4a_4T^3 + 5a_5T^4 = 0,\ 6a_3T + 12a_4T^2 + 20a_5T^3 = 0 \text{을 풀면})`,
                HD('② 대입 (Δ = 30°, T = 2)'),
                R`&a_3 = \frac{10(30)}{2^3} = ${f(qn.a[3], 3)},\quad a_4 = -\frac{15(30)}{2^4} = ${f(qn.a[4], 4)},\quad a_5 = \frac{6(30)}{2^5} = ${f(qn.a[5], 4)}`,
                R`&\theta(t) = 10 + ${f(qn.a[3], 3)}t^3 - ${f(-qn.a[4], 4)}t^4 + ${f(qn.a[5], 4)}t^5`),
              html: R`<p>3차식은 조건이 4개(위치·속도 양 끝)라 가속도를 정할 수 없었습니다. 5차식은 양 끝 가속도까지 0으로 맞춰서, 출발·정지 순간에 가속도가 갑자기 생기거나 사라지지 않습니다.</p>`
            },
            {
              t: '(b) 최대 속도와 최대 가속도',
              do(S) { TJ.oneLink(S, qn.ev(ta)[0], gh, { from: th0 }); },
              vpInfo: both(ta, `가속도 최대: t = ${f(ta, 3)} s`),
              tex: AL(HD('① 최대 속도: 대칭이라 가운데 (θ̈(T/2) = 0)'),
                R`&\dot\theta = 3a_3t^2 + 4a_4t^3 + 5a_5t^4\ \Rightarrow\ \dot\theta(1) = 3(${f(qn.a[3], 3)})(1)^2 + 4(${f(qn.a[4], 4)})(1)^3 + 5(${f(qn.a[5], 4)})(1)^4 = ${f(qn.ev(1)[1], 3)}^\circ/\text{s}`,
                R`&(\text{일반식으로는 } \dot\theta_{\max} = \tfrac{15\Delta}{8T} = \tfrac{15(30)}{16} = ${f(vq, 3)})`,
                HD('② 최대 가속도: 저크 = 0'),
                R`&\dddot\theta = 6a_3 + 24a_4t + 60a_5t^2 = \frac{60\Delta}{T^3}\left(1 - 6u + 6u^2\right) = 0,\quad u = \frac{t}{T}\ \Rightarrow\ u = \frac{3 - \sqrt3}{6} = ${f(u, 4)}\ \Rightarrow\ t = ${f(ta, 4)}\ \text{s}`,
                R`&\ddot\theta = 6a_3t + 12a_4t^2 + 20a_5t^3 = 6(${f(qn.a[3], 3)})(${f(ta, 4)}) + 12(${f(qn.a[4], 4)})(${f(ta, 4)})^2 + 20(${f(qn.a[5], 4)})(${f(ta, 4)})^3`,
                R`&\phantom{\ddot\theta} = ${f(6 * qn.a[3] * ta, 3)} - ${f(-12 * qn.a[4] * ta * ta, 3)} + ${f(20 * qn.a[5] * ta ** 3, 3)} = ${f(aq, 3)}^\circ/\text{s}^2\quad (= \tfrac{10\Delta}{\sqrt3\,T^2})`),
              html: R`<p>가속도는 0에서 출발해 \(t = ${f(ta, 2)}\) s에 최대가 되고, 가운데에서 0, 감속 쪽에서 같은 크기로 음의 최대가 됩니다 (\(t = T - ${f(ta, 2)}\)).</p>`
            },
            {
              t: '(c) 3차식과 비교',
              do(S) { TJ.oneLink(S, thf, gh, { from: th0 }); },
              vpInfo: both(0.05, '출발 직후: 3차식은 가속도가 이미 최대'),
              tex: AL(HD('① 3차식 (rest-to-rest)'),
                R`&\dot\theta_{\max} = \frac{3\Delta}{2T} = \frac{3(30)}{4} = ${f(vc, 2)},\qquad |\ddot\theta|_{\max} = \frac{6\Delta}{T^2} = \frac{6(30)}{4} = ${f(ac, 2)}\ \ (t = 0)`,
                HD('② 비교'),
                R`&\text{최대 속도: } ${f(vq, 3)} \text{ vs } ${f(vc, 2)}\ (+${f((vq / vc - 1) * 100, 0)}\%),\qquad \text{최대 가속도: } ${f(aq, 2)} \text{ vs } ${f(ac, 2)},\qquad \ddot\theta(0):\ 0 \text{ vs } ${f(ac, 0)}`),
              html: R`${ls([R`얻는 것: 출발·정지 순간 가속도가 0 → 토크가 계단처럼 튀지 않음, 저크 유한 → 진동·충격 감소`, R`치르는 것: 가속을 천천히 시작하므로 가운데에서 더 빨리 달려야 함 → 최대 속도 25% 증가`])}`
            },
            {
              t: '(d) 모터 한계에서 최단 시간',
              do(S) { TJ.oneLink(S, thf, gh, { from: th0 }); },
              tex: AL(HD('① 각 한계를 T에 대해 푼다'),
                R`&\text{5차식: } \frac{15\Delta}{8T} \le 20 \Rightarrow T \ge \frac{15(30)}{8(20)} = ${f(15 * D / (8 * VL), 3)},\qquad \frac{10\Delta}{\sqrt3T^2} \le 40 \Rightarrow T \ge \sqrt{\frac{10(30)}{\sqrt3(40)}} = ${f(Math.sqrt(10 * D / (Math.sqrt(3) * AL_)), 3)}`,
                R`&\text{3차식: } \frac{3\Delta}{2T} \le 20 \Rightarrow T \ge \frac{3(30)}{2(20)} = ${f(1.5 * D / VL, 3)},\qquad \frac{6\Delta}{T^2} \le 40 \Rightarrow T \ge \sqrt{\frac{6(30)}{40}} = ${f(Math.sqrt(6 * D / AL_), 3)}`,
                HD('② 큰 쪽'), R`&T_{\text{5차}} = ${f(Tq, 3)}\ \text{s (속도 한계)},\qquad T_{\text{3차}} = ${f(Tc, 3)}\ \text{s (속도 한계)}`),
              html: R`${ls([R`가속도 한계만 보면 5차식이 오히려 조금 빠름 (최대 가속도가 더 작으므로)`, R`이 모터는 속도 한계가 빡빡해서 둘 다 속도 한계가 시간을 결정 → 가운데에서 더 빨리 달려야 하는 5차식이 ${f(Tq - Tc, 2)} s 더 걸림`, R`결론: 매끄러움(5차식)과 빠름은 모터의 어느 한계가 빡빡한지에 따라 바뀜`])}`
            }
          ]
        };
      }
    });
  }

  /* ---------- S3 · Ch6 only: NE with a distributed-mass link (inertia tensor) ---------- */
  {
    const p = { m1: 2, m2: 1.2, l1: 1, l2: 1, lc: 0.5, g: 9.81 }; p.I2 = p.m2 * p.l2 ** 2 / 12;
    function neRod(q, qd, qdd, pp) {
      const g = pp.g, c1 = Math.cos(q[0]), s1 = Math.sin(q[0]), c2 = Math.cos(q[1]), s2 = Math.sin(q[1]);
      const w1 = qd[0], wd1 = qdd[0], w2 = qd[0] + qd[1], wd2 = qdd[0] + qdd[1];
      const vd1 = [g * s1, g * c1, 0], vc1 = [-pp.l1 * w1 * w1 + vd1[0], pp.l1 * wd1 + vd1[1], 0];
      const vd2 = [c2 * vc1[0] + s2 * vc1[1], -s2 * vc1[0] + c2 * vc1[1], 0];
      const vc2 = [-pp.lc * w2 * w2 + vd2[0], pp.lc * wd2 + vd2[1], 0];
      const F2 = vc2.map(x => x * pp.m2), N2 = (pp.I2 || 0) * wd2, f2 = F2.slice(), n2z = N2 + pp.lc * F2[1];
      const F1 = vc1.map(x => x * pp.m1), Rf2 = [c2 * f2[0] - s2 * f2[1], s2 * f2[0] + c2 * f2[1], 0];
      const f1 = [F1[0] + Rf2[0], F1[1] + Rf2[1], 0], n1z = pp.l1 * F1[1] + n2z + pp.l1 * Rf2[1];
      return { w1: [0, 0, w1], wd1: [0, 0, wd1], w2: [0, 0, w2], wd2: [0, 0, wd2], vd1, vc1, vd2, vc2, F1, F2, N2, f2, f3: [0, 0, 0], Rf2, f1, n2: [0, 0, n2z], n1: [0, 0, n1z], tau: [n1z, n2z] };
    }
    const q = [PI / 2, -PI / 2], qd = [1, 0], qdd = [0, 2], r = neRod(q, qd, qdd, p);
    const rC = neRod(q, qd, qdd, Object.assign({}, p, { I2: 0 })), rT = neRod(q, qd, qdd, Object.assign({}, p, { I2: 0, lc: p.l2 }));
    const Ij = p.I2 + p.m2 * p.lc ** 2;
    const rodArm = (S, o) => {
      arm(S, q, p, { g: o && o.g });
      delete S.bodies.pm2;
      fr(S, 'C2', mul(S.frames.F2.T, tr(p.lc, 0, 0)), { label: 'C₂', size: 0.22, hidden: true });
      body(S, 'rod', 'F2', 'box', [p.l2, 0.09, 0.09], [p.l2 / 2, 0, 0], { c: 'j2', op: 0.55 });
      body(S, 'cm2', 'C2', 'sph', [0.06], O, { c: 'j2' });
    };
    msec({
      id: 's-3', group: 'set3', ref: '문제 3 · 40점 · Ch6만 (슬라이드 3–21)', title: 'S3 · 막대 링크의 Newton–Euler: 관성 텐서까지',
      view: { pos: [0.8, -6.4, 1.0], target: [0.55, 0, 0.6] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        return {
          calcData: { r, rC, rT, Ij },
          answers: [{ label: R`\(\tau_2\)`, val: r.tau[1], unit: 'N·m', tol: 0.02, dp: 3 }, { label: R`\(\tau_1\)`, val: r.tau[0], unit: 'N·m', tol: 0.02, dp: 3 }],
          init(S) { rodArm(S, { g: true }); },
          steps: [
            {
              t: '문제',
              html: head(3, 40, R`<p>${SCOPE('Ch6만 · 관성 텐서 · 반복 Newton–Euler (궤적 없이 상태를 직접 줌)')} A planar 2R arm in a vertical plane (gravity \(g = 9.81\) m/s² along \(-\hat Y_0\)). Link 1 is modelled as a point mass \(m_1 = 2\) kg at its end, \(l_1 = 1\) m. Link 2 is a <b>uniform slender rod</b> of mass \(m_2 = 1.2\) kg and length \(l_2 = 1\) m (centre of mass \(C_2\) at \(l_2/2\)). There is no tip load. At this instant</p>
              <p style="text-align:center">\(\Theta = (90^\circ, -90^\circ),\quad \dot\Theta = (1, 0)\ \text{rad/s},\quad \ddot\Theta = (0, 2)\ \text{rad/s}^2\)</p>
              <p>(a) [8 pts] Write the inertia tensor of link 2 about \(C_2\) (box formula, slender limit). Using the parallel-axis theorem, find its moment of inertia about joint 2, and explain the difference.</p>
              <p>(b) [12 pts] Using the outward iteration (\({}^0\dot v_0 = g\hat Y_0\)), find \({}^1\dot v_{C_1}\), \({}^2\omega_2\), \({}^2\dot\omega_2\) and \({}^2\dot v_{C_2}\).</p>
              <p>(c) [12 pts] Using the inward iteration, find \({}^2F_2\), \({}^2N_2\), \(\tau_2\), \({}^1f_1\) and \(\tau_1\).</p>
              <p>(d) [8 pts] Recompute \(\tau_2\) if link 2 were modelled (i) as a point mass at \(C_2\), (ii) as a point mass at its tip. Which modelling error is larger, and why?</p>`)
            },
            {
              t: '(a) 막대의 관성 텐서와 평행축 정리',
              do(S) { rodArm(S); arc(S, 'Iz', { f: 'C2', c: [0, 0, 0.03], n: Z, u: X, ang: 300, r: 0.14, col: 'j2', label: `I<sub>zz</sub> = ${f(p.I2, 2)}` }); },
              tex: AL(HD('① 일반식: 직육면체 (변 a, b, c), 질량 중심 기준'),
                R`&{}^CI = \begin{bmatrix}\frac{m}{12}(b^2 + c^2) & 0 & 0\\ 0 & \frac{m}{12}(a^2 + c^2) & 0\\ 0 & 0 & \frac{m}{12}(a^2 + b^2)\end{bmatrix}`,
                HD('② 가는 막대: a = l₂ (x₂ 방향), b, c → 0'),
                R`&{}^{C_2}I_2 \approx \begin{bmatrix}0 & 0 & 0\\ 0 & \frac{m_2l_2^2}{12} & 0\\ 0 & 0 & \frac{m_2l_2^2}{12}\end{bmatrix},\qquad I_{zz} = \frac{1.2(1)^2}{12} = ${f(p.I2, 3)}\ \text{kg·m}^2`,
                HD('③ 평행축 정리: 관절 2 기준 (P_C = (l₂/2, 0, 0))'),
                R`&{}^AI = {}^CI + m\big[(P_C^TP_C)I_3 - P_CP_C^T\big]\ \Rightarrow\ I_{zz}^{(J_2)} = \frac{m_2l_2^2}{12} + m_2\left(\frac{l_2}{2}\right)^2 = ${f(p.I2, 3)} + 1.2(0.5)^2 = ${f(Ij, 3)}\ \text{kg·m}^2\ \left(= \tfrac{m_2l_2^2}{3}\right)`),
              html: R`${ls([R`평면 팔이 \(z\)축으로만 돌기 때문에 Newton–Euler에는 \(I_{zz}\)만 쓰입니다.`, R`관절 2 기준 0.4 중 0.3은 "질량 중심이 반지름 0.5로 도는 몫"(\(m r^2\)), 0.1만 "막대가 자기 중심으로 도는 몫"`, R`Newton–Euler는 이 둘을 \(F_2\)(질량 중심의 운동)와 \(N_2\)(자기 회전)로 따로 계산함`])}`
            },
            {
              t: '(b) 바깥쪽 반복',
              do(S) { rodArm(S); avec(S, 'a1', 'F2', r.vc1, 0.05, { c: 'j1', label: '¹v̇<sub>C1</sub>', w: 1 }); avec(S, 'a2', 'C2', r.vc2, 0.05, { c: 'j2', label: '²v̇<sub>C2</sub>', w: 1 }); },
              tex: AL(HD('① 일반식'), TX.out,
                HD('② 값 정리'),
                R`&s_1 = \sin 90^\circ = 1,\ c_1 = 0;\qquad c_2 = \cos(-90^\circ) = 0,\ s_2 = \sin(-90^\circ) = -1;\qquad {}^2P_{C_2} = (l_2/2,\ 0,\ 0) = (0.5,\ 0,\ 0)`,
                HD('③ 링크 1'),
                R`&{}^1\omega_1 = 1,\ \ {}^1\dot\omega_1 = 0,\qquad {}^1\dot v_1 = (gs_1,\ gc_1) = (9.81(1),\ 9.81(0)) = ${v2(r.vd1, 2)}`,
                R`&{}^1\dot v_{C_1} = (-l_1\omega_1^2 + gs_1,\ l_1\dot\omega_1 + gc_1) = (-1(1)^2 + 9.81,\ 1(0) + 0) = ${v2(r.vc1, 2)}`,
                HD('④ 링크 2'),
                R`&{}^2\omega_2 = 1 + 0 = 1,\qquad {}^2\dot\omega_2 = 0 + 2 = 2`,
                R`&{}^2\dot v_2 = R_Z(\theta_2)^T\,{}^1\dot v_{C_1} = (c_2x + s_2y,\ -s_2x + c_2y) = (0(8.81) + (-1)(0),\ 1(8.81) + 0(0)) = ${v2(r.vd2, 2)}`,
                R`&{}^2\dot v_{C_2} = \underbrace{(0,\ 0.5(2))}_{\dot\omega_2\times P_C} + \underbrace{(-0.5(1)^2,\ 0)}_{\omega_2\times(\omega_2\times P_C)} + {}^2\dot v_2 = (-0.5 + 0,\ 1 + 8.81) = ${v2(r.vc2, 2)}`),
              html: R`${ls([R`링크 1은 수직(위), 링크 2는 수평(+x₀ 방향)입니다. {2}의 \(y_2\)는 위쪽.`, R`\({}^2\dot v_2 = (0, 8.81)\): 중력 트릭의 \(g\)(위로 9.81)에서 링크 1 끝의 구심 가속도 1을 뺀 값이 \(y_2\) 방향으로 들어옴`, R`\(\dot v_{C_2}\)는 관절 2가 아니라 <b>막대의 가운데</b>의 가속도 → 지렛대 0.5 사용`])}`
            },
            {
              t: '(c) 안쪽 반복 (N₂ 포함)',
              do(S) { rodArm(S); FV(S, r, p, { c2: 'C2', k: 0.03, kt: 8 }); arc(S, 'N2', { f: 'C2', c: [0, 0, 0.03], n: Z, u: X, ang: r.N2 * 300, r: 0.12, col: 'acc', label: `N₂ = ${f(r.N2, 2)}` }); },
              tex: AL(HD('① 일반식'),
                R`&{}^iF_i = m_i\,{}^i\dot v_{C_i},\quad {}^iN_i = {}^{C_i}I_i\,{}^i\dot\omega_i + {}^i\omega_i\times{}^{C_i}I_i\,{}^i\omega_i,\quad {}^if_i = {}^i_{i+1}R\,{}^{i+1}f_{i+1} + {}^iF_i`,
                R`&{}^in_i = {}^iN_i + {}^i_{i+1}R\,{}^{i+1}n_{i+1} + {}^iP_{C_i}\times{}^iF_i + {}^iP_{i+1}\times{}^i_{i+1}R\,{}^{i+1}f_{i+1},\quad \tau_i = n_{i,z}`,
                HD('② 링크 2 (끝점 하중 없음)'),
                R`&{}^2F_2 = 1.2\,${v2(r.vc2, 2)} = ${v2(r.F2, 3)},\qquad {}^2N_2 = I_{zz}\dot\omega_2 + \underbrace{\omega\times I\omega}_{0\ (\omega \parallel z,\ I\omega \parallel z)} = ${f(p.I2, 3)}(2) = ${f(r.N2, 3)}`,
                R`&{}^2f_2 = {}^2F_2,\qquad \tau_2 = N_{2,z} + ({}^2P_{C_2}\times{}^2F_2)_z = ${f(r.N2, 3)} + 0.5(${f(r.F2[1], 3)}) = ${f(r.tau[1], 3)}\ \text{N·m}`,
                HD('③ 링크 1 (점질량: N₁ = 0)'),
                R`&{}^1F_1 = 2\,${v2(r.vc1, 2)} = ${v2(r.F1, 2)},\qquad {}^1_2R\,{}^2f_2 = (c_2f_x - s_2f_y,\ s_2f_x + c_2f_y) = (0 - (-1)(${f(r.F2[1], 3)}),\ (-1)(${f(r.F2[0], 3)}) + 0) = ${v2(r.Rf2, 3)}`,
                R`&{}^1f_1 = ${v2(r.F1, 2)} + ${v2(r.Rf2, 3)} = ${v2(r.f1, 3)}`,
                R`&\tau_1 = l_1F_{1,y} + \tau_2 + l_1({}^1_2R\,{}^2f_2)_y = 1(0) + ${f(r.tau[1], 3)} + 1(${f(r.Rf2[1], 3)}) = ${f(r.tau[0], 3)}\ \text{N·m}`),
              html: R`${FVNOTE}${ls([R`파란 호 \(N_2\): 막대가 <b>자기 중심 \(C_2\)</b>를 축으로 각가속하는 데 필요한 모멘트 → 질량 중심에 작용`, R`\(\tau_1\)에는 \(m_1\)의 몫이 없음: 링크 1이 수직이라 \(F_1\)이 링크 방향뿐 → 지렛대 0`])}`
            },
            {
              t: '(d) 모델을 바꾸면',
              do(S) { rodArm(S); FV(S, r, p, { c2: 'C2', show: ['F', 'tau'], k: 0.03, kt: 8 }); },
              tex: AL(HD('① (i) C₂에 점질량 (I = 0)'),
                R`&\tau_2 = 0 + 0.5(${f(rC.F2[1], 3)}) = ${f(rC.tau[1], 3)}\ \text{N·m}\qquad (\text{차이 } ${f(r.tau[1] - rC.tau[1], 3)} = N_2)`,
                HD('② (ii) 끝에 점질량 (지렛대 1, I = 0)'),
                R`&{}^2\dot v_{C} = (-1(1)^2 + 0,\ 1(2) + 8.81) = ${v2(rT.vc2, 2)},\quad F = 1.2\,${v2(rT.vc2, 2)} = ${v2(rT.F2, 3)},\quad \tau_2 = 1(${f(rT.F2[1], 3)}) = ${f(rT.tau[1], 3)}\ \text{N·m}`,
                HD('③ 오차 비교'),
                R`&\text{(i): } ${f((rC.tau[1] / r.tau[1] - 1) * 100, 1)}\%,\qquad \text{(ii): } +${f((rT.tau[1] / r.tau[1] - 1) * 100, 0)}\%`),
              html: R`${ls([R`(i) 질량 위치는 맞고 자기 회전 관성만 빠짐 → \(N_2 = 0.2\)만큼, 약 3% 작음`, R`(ii) 질량을 끝에 두면 중력의 지렛대와 가속의 반지름이 둘 다 2배 → 2배 넘게 큼`, R`교훈: 점질량 모델에서는 <b>질량을 어디에 두느냐</b>가 회전 관성 무시보다 훨씬 중요. 그래서 슬라이드 22 예제는 질량을 실제로 링크 끝에 있다고 가정함`])}`
            }
          ]
        };
      }
    });
  }

  window.COURSE.chapters.push({ id: 'final', title: '기말 대비: 개념 · 예제 · 실전', short: '🎯 기말 대비', groups: { concept: '① 핵심 개념', example: '② 연습 예제', practice: '③ 실전 기말 문제' }, sections });
  window.COURSE.chapters.push({ id: 'mockfinal', title: '1시간 모의 기말 (Ch4 · Ch5 · Ch6 슬라이드 22까지)', short: '⏱ 모의 기말', groups: { info: '시험 안내', set1: '세트 1 (복합)', set2: '세트 2 (복합)', set3: '세트 3 (단일 챕터)' }, sections: msections });
})();
