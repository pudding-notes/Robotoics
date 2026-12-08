/* =========================================================
   Homework 2 — official-number solutions (following the posted solution)
   appended to Ch2 / Ch3
   ========================================================= */
(function () {
  'use strict';
  const R = String.raw;
  const { I, mul, rx, rz, tr, app, R3, p3, fromRp, f, D, atan2d } = M;
  const { robot, fr, pt, vec, ln, arc, drop } = window.KIN;
  const c = a => Math.cos(a * D), s = a => Math.sin(a * D);
  const wipe = S => { ['frames', 'pts', 'vecs', 'lines', 'arcs', 'bodies'].forEach(k => drop(S, k)); S.watch = null; };
  const ls = items => `<ul class="ls">${items.map(x => `<li>${x}</li>`).join('')}</ul>`;
  const bm = (A, n) => R`\begin{bmatrix}${A.map(r => r.map(x => typeof x === 'number' ? f(x, n == null ? 4 : n) : x).join('&')).join(R`\\`)}\end{bmatrix}`;
  const chap = id => window.COURSE.chapters.find(ch => ch.id === id);

  /* ---------- HW2 Problem 2 ---------- */
  {
    const L1 = 0.4, L2 = 0.3, Pd = [0.476, 0.275, 0.260];
    const rows = [{ al: 0, a: 0, d: 0, th: 0, type: 'R' }, { al: 90, a: L1, d: 0, th: 0, type: 'R' }, { al: 0, a: L2, d: 0, th: 0, type: 'R' }];
    const draw = (S, q, o) => { wipe(S); robot(S, rows, q, Object.assign({ base: I(), tool: 0.06, fs: 0.12, w: 0.025, jr: 0.035, jh: 0.08, noDrag: true }, o || {})); pt(S, 'P', Pd, 'P (목표)', { c: 'k', r: 0.4 }); };
    const r = Math.hypot(Pd[0], Pd[1]), t1 = atan2d(Pd[1], Pd[0]), t2 = atan2d(Pd[2], r - L1), t23 = atan2d(0.6428, 0.7660);
    chap('ch2').sections.push({
      id: 'c2-hw2-p2', group: 'practice', ref: '과제 2 · 문제 2 (정답 풀이)', title: '과제 2-2: 3자유도 팔의 프레임·변환·관절각',
      view: { pos: [1.0, -1.25, 0.85], target: [0.25, 0.1, 0.15] }, grid: [0.8, 0.1], scale: 0.18, fsize: 1,
      build() {
        return {
          answers: [{ label: R`\(\theta_1\)`, val: t1, unit: '°', tol: 0.2, dp: 2 }, { label: R`\(\theta_2\)`, val: t2, unit: '°', tol: 0.2, dp: 2 }, { label: R`\(\theta_3\)`, val: t23 - 60, unit: '°', tol: 0.2, dp: 2 }],
          init(S) { draw(S, [0, 0, 0]); },
          steps: [
            {
              t: '문제',
              tex: R`L_1 = 0.4\ \text{m},\ L_2 = 0.3\ \text{m},\qquad P = [0.476\ \ 0.275\ \ 0.260]^T\ \text{m},\qquad {}^0_3R = \begin{bmatrix}0.6634 & -0.5567 & 0.5000\\ 0.3830 & -0.3214 & -0.8660\\ 0.6428 & 0.7660 & 0\end{bmatrix}`,
              html: R`<p>관절 1과 2는 서로 수직, 관절 2와 3은 평행한 3자유도 팔입니다.</p>
              <ol class="ls"><li>링크 프레임 {0}~{3}을 붙이시오.</li><li>\({}^0_1T, {}^1_2T, {}^2_3T, {}^0_3T\)를 구하시오.</li><li>{3}의 위치가 \(P\)가 되는 \(\theta_1, \theta_2\)를 구하시오.</li><li>{3}의 방향이 \({}^0_3R\)이 되는 \(\theta_3\)를 구하시오.</li></ol>
              <p class="note">교수님 정답 풀이의 흐름을 그대로 따릅니다.</p>`
            },
            {
              t: '① 프레임과 D-H 표',
              do(S) { draw(S, [30, 60, -20]); },
              tex: R`\begin{array}{c|ccc} i & 1 & 2 & 3\\ \hline \alpha_{i-1} & 0 & 90^\circ & 0\\ a_{i-1} & 0 & L_1 & L_2\\ d_i & 0 & 0 & 0\\ \theta_i & \theta_1 & \theta_2 & \theta_3\end{array}`,
              html: R`${ls([R`\(\hat Z_0 = \hat Z_1\): 관절 1 축 (세로)`, R`\(\hat Z_2\): 관절 2 축 (가로). 관절 1과 수직이므로 \(\alpha_1 = 90^\circ\), 두 축 사이 거리 \(a_1 = L_1\)`, R`\(\hat Z_3 \parallel \hat Z_2\): 관절 3은 2와 평행 (\(\alpha_2 = 0\)), 거리 \(a_2 = L_2\)`, R`{3}은 관절 3 위에 있음`])}`
            },
            {
              t: '② 링크 변환',
              tex: R`{}^0_1T = \begin{bmatrix}c_1&-s_1&0&0\\ s_1&c_1&0&0\\ 0&0&1&0\\ 0&0&0&1\end{bmatrix},\ {}^1_2T = \begin{bmatrix}c_2&-s_2&0&L_1\\ 0&0&-1&0\\ s_2&c_2&0&0\\ 0&0&0&1\end{bmatrix},\ {}^2_3T = \begin{bmatrix}c_3&-s_3&0&L_2\\ s_3&c_3&0&0\\ 0&0&1&0\\ 0&0&0&1\end{bmatrix}`,
              html: R`<p>\({}^{i-1}_{\ \ i}T = R_X(\alpha_{i-1})D_X(a_{i-1})R_Z(\theta_i)D_Z(d_i)\)에 표의 값을 넣은 것입니다. \({}^1_2T\)의 둘째·셋째 행은 \(R_X(90^\circ)\) 때문에 섞입니다.</p>`
            },
            {
              t: '② ⁰₃T',
              tex: R`{}^0_3T = {}^0_1T\,{}^1_2T\,{}^2_3T = \begin{bmatrix}c_1c_{23} & -c_1s_{23} & s_1 & c_1(L_1 + L_2c_2)\\ s_1c_{23} & -s_1s_{23} & -c_1 & s_1(L_1 + L_2c_2)\\ s_{23} & c_{23} & 0 & L_2s_2\\ 0&0&0&1\end{bmatrix}`,
              html: R`<p>{3}은 관절 3 위에 있으므로 \(\theta_3\)은 <b>방향만</b> 바꾸고 위치(넷째 열)에는 나타나지 않습니다. 그래서 위치는 \(\theta_1, \theta_2\)로, 방향은 \(\theta_3\)로 나눠 풀 수 있습니다.</p>`
            },
            {
              t: '③ θ₁: 위에서 내려다본 방향',
              do(S) { draw(S, [t1, 0, 0], { known: [1] }); arc(S, 'a1', { c: [0, 0, 0], n: [0, 0, 1], u: [1, 0, 0], ang: t1, r: 0.18, col: 'j1', label: 'θ₁' }); ln(S, 'pr', [0, 0, 0], [Pd[0], Pd[1], 0], { c: 'mute' }); },
              tex: R`x = (L_1 + L_2c_2)c_1,\ \ y = (L_1 + L_2c_2)s_1,\quad L_1 > L_2\Rightarrow L_1 + L_2c_2 > 0\ \Rightarrow\ \theta_1 = \text{atan2}(y, x) = \text{atan2}(0.275, 0.476) = ${f(t1, 2)}^\circ`,
              html: R`<p>\(L_1 + L_2c_2\)는 항상 양수이므로 \(x, y\)의 부호가 \(c_1, s_1\)의 부호와 같습니다. 그래서 \(\theta_1\)이 하나로 정해집니다(회색 선 = P를 바닥에 내린 그림자).</p>`
            },
            {
              t: '③ θ₂: 팔이 서 있는 평면에서',
              do(S) { draw(S, [t1, t2, 0], { known: [1, 2] }); },
              tex: R`r = \sqrt{x^2+y^2} = ${f(r, 4)},\quad r - L_1 = L_2c_2 = ${f(r - L1, 4)},\quad z = L_2s_2 = 0.260\ \Rightarrow\ \theta_2 = \text{atan2}(z,\ r - L_1) = ${f(t2, 2)}^\circ`,
              html: R`<p>관절 2부터는 \(\theta_1\)으로 돌린 세로 평면 안의 문제입니다. 관절 2가 원점에서 \(L_1\)만큼 떨어져 있으니 \(r\)에서 \(L_1\)을 빼고, 남은 수평·수직 거리로 \(\theta_2\)를 구합니다.</p>
              <p>확인: \((0.4 + 0.3\cos60^\circ)\cos30^\circ = 0.476\), \((0.4+0.3\cos60^\circ)\sin30^\circ = 0.275\), \(0.3\sin60^\circ = 0.260\) ✓</p>`
            },
            {
              t: '④ θ₃: 방향의 셋째 행에서',
              do(S) { draw(S, [30, 60, -20], { known: [1, 2, 3] }); },
              tex: R`{}^0_3R\ \text{셋째 행} = [s_{23}\ \ c_{23}\ \ 0] = [0.6428\ \ 0.7660\ \ 0]\ \Rightarrow\ \theta_2+\theta_3 = \text{atan2}(0.6428, 0.7660) = ${f(t23, 2)}^\circ\ \Rightarrow\ \theta_3 = 40^\circ - 60^\circ = -20^\circ`,
              html: R`<p>셋째 행에는 \(\theta_2+\theta_3\)만 들어 있어 바로 풀립니다. 답: \(\theta_1 = 30^\circ,\ \theta_2 = 60^\circ,\ \theta_3 = -20^\circ\).</p>`
            }
          ]
        };
      }
    });
  }

  /* ---------- HW2 Problem 3 ---------- */
  {
    const W = [0.35 * Math.sqrt(3), 0.35, 0.10];
    const R03 = mul(rz(30), rx(-90)), R36 = [[Math.sqrt(3) / 2, 0.5, 0], [0, 0, -1], [-0.5, Math.sqrt(3) / 2, 0]];
    const scene = (S, lv) => {
      wipe(S);
      fr(S, 'F0', I(), { label: '0', size: 0.14 });
      vec(S, 'pw', [0, 0, 0], W, { c: 'pt', label: '손목점', w: 0.6 });
      fr(S, 'T6', fromRp([[1, 0, 0], [0, 1, 0], [0, 0, 1]], W), { label: '6 (목표)', size: 0.12 });
      if (lv >= 1) fr(S, 'T3', fromRp(R3(R03), W), { label: '3', size: 0.09, cols: ['j1', 'j1', 'j1'] });
    };
    const t3b = 2 * Math.atan(1 / 3) / D, t2b = 2 * Math.atan(-7) / D;
    chap('ch3').sections.push({
      id: 'c3-hw2-p3', group: 'practice', ref: '과제 2 · 문제 3 (정답 풀이)', title: '과제 2-3: Pieper 방법 (과제 숫자)',
      view: { pos: [1.1, -0.9, 0.7], target: [0.3, 0.17, 0.05] }, grid: [0.8, 0.1], scale: 0.18, fsize: 1,
      build() {
        return {
          answers: ['θ₁', 'θ₂', 'θ₃', 'θ₄', 'θ₅', 'θ₆'].map((l, i) => ({ label: l, val: [30, 0, 0, -90, 90, 60][i], unit: '°', tol: 0.3, dp: 2 })),
          init(S) { scene(S, 0); },
          steps: [
            {
              t: '문제',
              tex: R`a_1 = 0,\ d_2 = 0,\ \alpha_1 = -90^\circ,\ f_1 = 0.4 + 0.3c_3 + 0.1s_3,\ f_2 = 0.3s_3 - 0.1c_3,\ f_3 = 0,\qquad {}^0_6T_d = \begin{bmatrix}1&0&0&0.35\sqrt3\\0&1&0&0.35\\0&0&1&0.10\\0&0&0&1\end{bmatrix}`,
              html: R`<p>마지막 세 축이 끝점 원점에서 만나는 6축 로봇입니다. \({}^0_3R = R_Z(\theta_1)R_X(-90^\circ)R_Z(\theta_2+\theta_3)\), \({}^3_6R = R_Z(\theta_4)R_Y(\theta_5)R_Z(\theta_6)\).</p>
              <p>제한: \(-90^\circ\le\theta_1\le90^\circ\), \(0^\circ\le\theta_2\le90^\circ\), \(0^\circ<\theta_5<180^\circ\).</p>
              <p class="note">교수님 정답 풀이의 흐름을 따릅니다. 숫자를 바꾼 연습은 바로 위 "Pieper 방법으로 6개 관절각 구하기"에 있습니다.</p>`
            },
            {
              t: '① 손목점까지 거리 r → θ₃',
              do(S) { scene(S, 0); },
              tex: R`\begin{aligned}r &= x^2+y^2+z^2 = 0.3675 + 0.1225 + 0.01 = 0.5 = f_1^2 + f_2^2 = 0.26 + 0.24c_3 + 0.08s_3\\ &\Rightarrow 3c_3 + s_3 = 3\ \xrightarrow{t = \tan(\theta_3/2)}\ 3\tfrac{1-t^2}{1+t^2} + \tfrac{2t}{1+t^2} = 3\ \Rightarrow\ -6t^2 + 2t = 0\ \Rightarrow\ \theta_3 = 0^\circ\ \text{또는}\ ${f(t3b, 2)}^\circ\end{aligned}`,
              html: R`<p>세 손목 축이 한 점에서 만나므로 <b>손목점 위치는 θ₁~θ₃만으로</b> 정해집니다. 그중 원점까지의 거리는 \(\theta_1\)(수직축 회전)과 \(\theta_2\)(\(a_1 = 0\))에 무관하므로 \(\theta_3\)만의 식이 됩니다.</p>`
            },
            {
              t: '② 높이 z → θ₂',
              tex: R`\begin{aligned}&z = -f_1s_2 - f_2c_2 = 0.1\\ &\theta_3 = 0^\circ:\ f_1 = 0.7,\ f_2 = -0.1\ \Rightarrow\ 7s_2 - c_2 + 1 = 0\ \Rightarrow\ 2u(u+7) = 0\ \Rightarrow\ \theta_2 = 0^\circ\ \text{또는}\ ${f(t2b, 2)}^\circ\ (\text{제한 밖})\\ &\theta_3 = ${f(t3b, 2)}^\circ:\ f_1 = 0.7,\ f_2 = 0.1\ \Rightarrow\ 7s_2 + c_2 + 1 = 0\ \Rightarrow\ 0^\circ\le\theta_2\le90^\circ\ \text{에서 해 없음}\end{aligned}`,
              html: R`<p>높이 \(z\)는 \(\theta_1\)(수직축 회전)과 무관하므로 \(\theta_2, \theta_3\)만의 식입니다. 두 \(\theta_3\) 후보를 차례로 넣어 봅니다.</p>
              ${ls([R`\(\theta_3 = 36.87^\circ\)이면 \(\theta_2\) 범위 안에서 \(\sin, \cos\)가 모두 양수라 좌변이 1보다 커서 해가 없음`, R`따라서 \(\theta_2 = 0^\circ,\ \theta_3 = 0^\circ\)`])}
              <p class="note">\(u = \tan(\theta_2/2) = -7\)이면 \(\theta_2 = 2\tan^{-1}(-7) = -163.74^\circ\)입니다(정답 파일의 −168.74°/−167.74°는 계산 오타로 보입니다). 어느 쪽이든 제한 밖이라 결론은 같습니다.</p>`
            },
            {
              t: '③ θ₁',
              tex: R`g_1 = c_2f_1 - s_2f_2 = 0.7,\ \ g_2 = 0\ \Rightarrow\ \theta_1 = \text{atan2}(yg_1 - xg_2,\ xg_1 + yg_2) = \text{atan2}(0.35, 0.35\sqrt3) = 30^\circ`,
              html: R`<p>\(g_2 = 0\)이라 \(\theta_1\)은 손목점을 바닥에 내린 방향 그대로입니다.</p>`
            },
            {
              t: '④ ³₆R: 남은 회전',
              do(S) { scene(S, 1); },
              tex: R`{}^0_3R = R_Z(30^\circ)R_X(-90^\circ)R_Z(0) = \begin{bmatrix}\frac{\sqrt3}{2}&0&-\frac12\\ \frac12&0&\frac{\sqrt3}{2}\\ 0&-1&0\end{bmatrix},\qquad {}^3_6R = {}^0_3R^T\,{}^0_6R_d = {}^0_3R^T\,I = \begin{bmatrix}\frac{\sqrt3}{2}&\frac12&0\\ 0&0&-1\\ -\frac12&\frac{\sqrt3}{2}&0\end{bmatrix}`,
              html: R`<p>팔(θ₁~θ₃)이 만든 방향(청록 {3})과 목표 방향({6})의 차이를 손목이 메워야 합니다. 그 차이가 \({}^3_6R\)입니다.</p>`
            },
            {
              t: '⑤ Z-Y-Z로 θ₄, θ₅, θ₆',
              tex: R`R_Z(\theta_4)R_Y(\theta_5)R_Z(\theta_6) = \begin{bmatrix}\cdot&\cdot&c_4s_5\\ \cdot&\cdot&s_4s_5\\ -s_5c_6&s_5s_6&c_5\end{bmatrix}:\ \ \theta_5 = \cos^{-1}r_{33} = 90^\circ,\ \ \theta_4 = \text{atan2}(r_{23}, r_{13}) = \text{atan2}(-1, 0) = -90^\circ,\ \ \theta_6 = \text{atan2}(r_{32}, -r_{31}) = 60^\circ`,
              html: R`<p>\(0^\circ<\theta_5<180^\circ\)이므로 \(s_5>0\)이고, 셋째 열과 셋째 행에서 나눗셈 없이 atan2로 바로 읽습니다.</p>
              <p><b>답: \(\Theta = (30^\circ,\ 0^\circ,\ 0^\circ,\ -90^\circ,\ 90^\circ,\ 60^\circ)\)</b></p>`
            }
          ]
        };
      }
    });
  }
})();
