/* =========================================================
   예상 시험 문제 (과제형) — one exam-style problem per homework problem.
   Statements in English (exam style); solutions explain what each step means.
   ========================================================= */
(function () {
  'use strict';
  const R = String.raw;
  const { I, mul, rx, ry, rz, tr, app, R3, p3, fromRp, unit, norm, cross, add, sub, scl, atan2d, f, tm, D } = M;
  const { fr, pt, vec, ln, arc, body, drop, robot } = window.KIN;
  const X = [1, 0, 0], Z = [0, 0, 1], O = [0, 0, 0];
  const c = a => Math.cos(a * D), s = a => Math.sin(a * D);
  const wipe = S => { ['frames', 'pts', 'vecs', 'lines', 'arcs', 'bodies'].forEach(k => drop(S, k)); S.watch = null; };
  const ls = items => `<ul class="ls">${items.map(x => `<li>${x}</li>`).join('')}</ul>`;
  const bm = (A, n) => R`\begin{bmatrix}${A.map(r => r.map(x => typeof x === 'number' ? f(x, n == null ? 4 : n) : x).join('&')).join(R`\\`)}\end{bmatrix}`;
  const cv = (v, n) => bm(v.map(x => [x]), n);
  const head = (n, src, pts, body) => `<div class="exam-q"><div class="exam-h">Problem ${n} <span>(${pts} points · ${src})</span></div>${body}</div>`;
  const row = (al, a, d) => ({ al, a, d, th: 0, type: 'R' });
  const sections = [];
  const sec = o => sections.push(o);
  const V1 = { pos: [5, -6, 4.5], target: [0, 0.6, 0.8] };

  /* ===== E1 · HW1 P1: cylindrical robot ===== */
  {
    const Pt = [-0.3, 0.5196, 0.8], r = Math.hypot(Pt[0], Pt[1]), al = atan2d(Pt[1], Pt[0]);
    const scene = (S, lv) => {
      wipe(S); fr(S, 'F0', I(), { label: '0', size: 0.35 });
      pt(S, 'P', Pt, 'P', { c: 'k', r: 0.6 });
      if (lv >= 1) { arc(S, 'cy', { c: [0, 0, Pt[2]], n: Z, u: X, ang: 359, r, noHead: true, col: 'mute' }); arc(S, 'al', { c: [0, 0, 0.01], n: Z, u: X, ang: al, r: 0.25, col: 'j1', label: 'α' }); ln(S, 'rr', [0, 0, Pt[2]], Pt, { c: 'j2', label: 'r', dash: false }); ln(S, 'll', [Pt[0], Pt[1], 0], Pt, { c: 'j3', label: 'l' }); }
      if (lv >= 2) { pt(S, 'W', [r, 0, Pt[2]], '순서를 바꾸면', { c: 'warn', r: 0.6 }); }
    };
    sec({
      id: 'e-hw1-1', group: 'practice', ref: '과제 1 · 문제 1 유형', title: '예상 1 · 원통형 로봇: 순서가 바꾸는 것',
      view: { pos: [1.6, -1.8, 1.5], target: [0, 0.2, 0.4] }, grid: [1.2, 0.2], scale: 0.25, fsize: 1,
      build() {
        return {
          answers: [{ label: R`\(r\)`, val: r, unit: 'm', tol: 0.002, dp: 3 }, { label: R`\(\alpha\)`, val: al, unit: '°', tol: 0.2, dp: 2 }, { label: R`\(l\)`, val: 0.8, unit: 'm', tol: 0.002, dp: 3 }],
          init(S) { scene(S, 0); },
          steps: [
            {
              t: '문제',
              html: head(1, 'HW1-1 type', 15, R`<p>A cylindrical robot positions its tool by three operations, all with respect to the <b>fixed</b> frame {0}: a translation \(r\) along \(\hat X_0\), then a rotation \(\alpha\) about \(\hat Z_0\), then a translation \(l\) along \(\hat Z_0\).</p>
              <p>(a) Write \({}^0_TT\) as a product of basic transforms, and find \(r, \alpha, l\) that place the tool at \(P = [-0.3\ \ 0.5196\ \ 0.8]^T\) m.</p>
              <p>(b) Each joint variable controls one geometric quantity of the tool position. Name them and explain why this robot is called "cylindrical".</p>
              <p>(c) A student performs the rotation \(\alpha\) <i>first</i> and then the translation \(r\) (still about/along fixed axes). Where does the tool end up? Explain in words why the order matters.</p>`)
            },
            {
              t: '(a) 고정 좌표계 연산은 왼쪽에 곱한다',
              do(S) { scene(S, 1); },
              tex: R`{}^0_TT = D_Z(l)\,R_Z(\alpha)\,D_X(r) = \begin{bmatrix}c_\alpha & -s_\alpha & 0 & r\,c_\alpha\\ s_\alpha & c_\alpha & 0 & r\,s_\alpha\\ 0&0&1&l\\ 0&0&0&1\end{bmatrix}\ \Rightarrow\ r = \sqrt{x^2+y^2} = ${f(r, 4)},\ \alpha = \text{atan2}(y, x) = ${f(al, 2)}^\circ,\ l = z = 0.8`,
              html: R`<p>고정 좌표계 기준 연산은 나중 것이 <b>왼쪽</b>에 붙습니다. 위치 열 \((r c_\alpha, r s_\alpha, l)\)이 원통 좌표 그 자체입니다.</p>`
            },
            {
              t: '(b) 각 관절이 맡는 것',
              do(S) { scene(S, 1); },
              tex: R`r:\ \text{Z축에서의 거리 (반지름)},\qquad \alpha:\ \text{방위각},\qquad l:\ \text{높이}`,
              html: R`${ls([R`\(r\) (분홍): 회색 원의 반지름. 팔이 얼마나 뻗었는가`, R`\(\alpha\) (청록): 위에서 본 방향`, R`\(l\) (점선): 바닥에서의 높이`, R`세 값이 수학의 원통 좌표 \((r, \theta, z)\)와 정확히 대응 → 작업공간이 속이 빈 원통 모양`])}`
            },
            {
              t: '(c) 회전을 먼저 하면',
              do(S) { scene(S, 2); },
              tex: R`D_Z(l)\,D_X(r)\,R_Z(\alpha):\quad \text{위치} = (r,\ 0,\ l) = (${f(r, 3)},\ 0,\ 0.8)`,
              html: R`<p>원점에 있는 공구를 \(\hat Z_0\)축으로 돌려도 <b>위치는 그대로</b>이고 방향만 돕니다. 그다음 고정된 \(\hat X_0\) 방향으로 \(r\)만큼 가므로 항상 \(\hat X_0\)축 위(빨간 점)에 도착합니다.</p>
              <p>의미: 행렬 곱은 교환법칙이 성립하지 않고, "어느 축 기준으로, 어떤 순서로" 움직였는지가 결과를 결정합니다.</p>`
            }
          ]
        };
      }
    });
  }

  /* ===== E2 · HW1 P2: rotation matrix meaning ===== */
  {
    const th = 30, Rb = rz(th);
    const scene = (S, lv) => { wipe(S); fr(S, 'A', I(), { label: 'A', size: 1.2 }); fr(S, 'B', Rb, { label: 'B', size: 0.9, cols: ['j2', 'j2', 'j2'] }); if (lv >= 1) { ln(S, 'px', [c(th) * 0.9, s(th) * 0.9, 0], [c(th) * 0.9, 0, 0], { c: 'x' }); ln(S, 'py', [c(th) * 0.9, s(th) * 0.9, 0], [0, s(th) * 0.9, 0], { c: 'y' }); } };
    sec({
      id: 'e-hw1-2', group: 'practice', ref: '과제 1 · 문제 2 유형', title: '예상 2 · 회전행렬의 열이 뜻하는 것',
      view: { pos: [1.5, -2.6, 2.6], target: [0.4, 0.3, 0.2] }, grid: [3, 0.5], scale: 0.6, fsize: 1,
      build() {
        return {
          init(S) { scene(S, 0); },
          steps: [
            {
              t: '문제',
              html: head(2, 'HW1-2 type', 10, R`<p>Frame {B} is obtained by rotating {A} by \(\theta\) about \(\hat Z_A\).</p>
              <p>(a) Using dot products of unit vectors, derive the <b>first column</b> of \({}^A_BR\). What does each column of a rotation matrix represent?</p>
              <p>(b) For \(\theta = 30^\circ\), a range sensor fixed in {B} points along \({}^B\hat v = [1\ 0\ 0]^T\). Express this direction in {A}.</p>
              <p>(c) Using only the meaning of the columns, explain why \(R^TR = I\) and therefore \(R^{-1} = R^T\).</p>`)
            },
            {
              t: '(a) 내적 = 한 축을 다른 축에 투영한 길이',
              do(S) { scene(S, 1); },
              tex: R`{}^A_BR = \begin{bmatrix}\hat X_B\cdot\hat X_A & \hat Y_B\cdot\hat X_A & \hat Z_B\cdot\hat X_A\\ \hat X_B\cdot\hat Y_A & \hat Y_B\cdot\hat Y_A & \hat Z_B\cdot\hat Y_A\\ \hat X_B\cdot\hat Z_A & \hat Y_B\cdot\hat Z_A & \hat Z_B\cdot\hat Z_A\end{bmatrix},\quad \text{1열} = \begin{bmatrix}\cos\theta\\ \sin\theta\\ 0\end{bmatrix}`,
              html: R`<p>\(\hat X_B\cdot\hat X_A = \cos\theta\)는 \(\hat X_B\)를 \(\hat X_A\)에 투영한 길이입니다(빨간 점선). \(\hat Y_A\)로의 투영은 \(\sin\theta\)(초록 점선), \(\hat Z_A\)로는 0입니다.</p>
              <p>즉 <b>\(i\)번째 열 = {B}의 \(i\)번째 축을 {A}에서 본 단위벡터</b>입니다.</p>`
            },
            {
              t: '(b) 센서 방향을 A로',
              tex: R`{}^A\hat v = {}^A_BR\,{}^B\hat v = {}^A_BR\begin{bmatrix}1\\0\\0\end{bmatrix} = \text{1열} = \begin{bmatrix}0.866\\ 0.5\\ 0\end{bmatrix}`,
              html: R`<p>\([1\ 0\ 0]^T\)를 곱하면 첫째 열만 골라집니다. 센서가 \(\hat X_B\)를 향하니 당연히 "\(\hat X_B\)를 {A}에서 본 것"이 답입니다. 계산이 아니라 의미로 바로 읽을 수 있습니다.</p>`
            },
            {
              t: '(c) 직교행렬인 이유',
              tex: R`(R^TR)_{ij} = (\text{i열})\cdot(\text{j열}) = \hat e_{B,i}\cdot\hat e_{B,j} = \begin{cases}1 & i = j\ (\text{단위벡터})\\ 0 & i\ne j\ (\text{서로 수직})\end{cases}\ \Rightarrow\ R^TR = I,\ \ R^{-1} = R^T`,
              html: R`<p>세 열은 {B}의 세 축이므로 길이가 1이고 서로 수직입니다. 그래서 역행렬을 계산할 필요 없이 전치만 하면 되고, 전치의 열은 거꾸로 "{A}의 축을 {B}에서 본 것"이 됩니다(\({}^B_AR = {}^A_BR^T\)).</p>`
            }
          ]
        };
      }
    });
  }

  /* ===== E3 · HW1 P3: X-Y-Z fixed angles & gimbal lock ===== */
  {
    const Rm = mul(rz(60), mul(ry(30), rx(20)));
    sec({
      id: 'e-hw1-3', group: 'practice', ref: '과제 1 · 문제 3 유형', title: '예상 3 · 고정각 추출과 짐벌 락',
      view: { pos: [2.4, -2.6, 2.2], target: [0, 0, 0.2] }, grid: [3, 0.5], scale: 0.6, fsize: 1,
      build() {
        const R3m = R3(Rm);
        return {
          answers: [{ label: R`\(\gamma\)`, val: 20, unit: '°', tol: 0.2, dp: 2 }, { label: R`\(\beta\)`, val: 30, unit: '°', tol: 0.2, dp: 2 }, { label: R`\(\alpha\)`, val: 60, unit: '°', tol: 0.2, dp: 2 }],
          init(S) { wipe(S); fr(S, 'A', I(), { label: 'A', size: 1.1 }); fr(S, 'B', Rm, { label: 'B', size: 0.8, cols: ['j2', 'j2', 'j2'] }); },
          steps: [
            {
              t: '문제',
              html: head(3, 'HW1-3 type', 15, R`<p>An IMU reports the orientation of a drone {B} relative to the ground {A} as</p>
              \[{}^A_BR = ${bm(R3m, 4)}\]
              <p>(a) Interpreting the orientation as X-Y-Z <b>fixed</b> angles \((\gamma, \beta, \alpha)\), find the three angles.</p>
              <p>(b) Explain why the same matrix is also the Z-Y-X <b>Euler</b> angles \((\alpha, \beta, \gamma)\).</p>
              <p>(c) If the drone pitches to \(\beta = 90^\circ\), show that \(\gamma\) and \(\alpha\) can no longer be found individually, and explain physically what has happened.</p>`)
            },
            {
              t: '(a) 셋째 행과 첫째 열에서 읽기',
              tex: R`R = R_Z(\alpha)R_Y(\beta)R_X(\gamma):\quad \beta = \text{atan2}\!\left(-r_{31}, \sqrt{r_{11}^2+r_{21}^2}\right) = 30^\circ,\ \ \alpha = \text{atan2}(r_{21}, r_{11}) = 60^\circ,\ \ \gamma = \text{atan2}(r_{32}, r_{33}) = 20^\circ`,
              html: R`<p>\(r_{31} = -s_\beta\)만 \(\beta\) 하나로 이루어진 성분이라 먼저 \(\beta\)를 구하고, \(c_\beta\)로 나눈 첫째 열·셋째 행에서 \(\alpha, \gamma\)를 atan2로 읽습니다.</p>`
            },
            {
              t: '(b) 고정각 = 순서를 뒤집은 오일러각',
              tex: R`\underbrace{R_Z(\alpha)R_Y(\beta)R_X(\gamma)}_{\text{고정축: X → Y → Z 순서}} = \underbrace{R_Z(\alpha)R_{Y'}(\beta)R_{X''}(\gamma)}_{\text{움직이는 축: Z → Y' → X'' 순서}}`,
              html: R`${ls([R`고정축 기준 회전: 나중 회전이 왼쪽에 곱해짐`, R`움직이는 축 기준 회전: 나중 회전이 오른쪽에 곱해짐`, R`그래서 같은 행렬을 두 방식으로 읽을 수 있음. 드론의 yaw-pitch-roll이 바로 Z-Y-X 오일러각`])}`
            },
            {
              t: '(c) β = 90°: 짐벌 락',
              tex: R`R_Z(\alpha)R_Y(90^\circ)R_X(\gamma) = \begin{bmatrix}0 & s_{\gamma-\alpha} & c_{\gamma-\alpha}\\ 0 & c_{\gamma-\alpha} & -s_{\gamma-\alpha}\\ -1 & 0 & 0\end{bmatrix}`,
              html: R`<p>행렬에 \(\gamma - \alpha\)만 남아 둘을 따로 구할 수 없습니다(관례상 \(\alpha = 0\)으로 두고 \(\gamma\)만 구함).</p>
              <p>물리적 의미: pitch가 90°가 되면 처음의 X축 회전과 마지막의 Z축 회전이 <b>같은 축</b>을 돌게 되어 자유도 하나를 잃습니다(<b>짐벌 락</b>). Ch4의 특이점과 같은 현상입니다.</p>`
            }
          ]
        };
      }
    });
  }

  /* ===== E4 · HW1 P4: chaining frames ===== */
  {
    const AB = mul(tr(3, 0, 0), rz(90)), BC = mul(tr(0, 2, 0), rx(90)), AC = mul(AB, BC);
    sec({
      id: 'e-hw1-4', group: 'practice', ref: '과제 1 · 문제 4 유형', title: '예상 4 · 변환 연결과 "읽는" 법',
      view: { pos: [5.5, -5, 4.5], target: [1.5, 0.5, 0.5] }, grid: [5, 1], scale: 1.4, fsize: 1.6,
      build() {
        const scene = (S, lv) => { wipe(S); fr(S, 'A', I(), { label: 'A', size: 1.2 }); fr(S, 'B', AB, { label: 'B', size: 1, cols: ['j1', 'j1', 'j1'] }); fr(S, 'C', AC, { label: 'C', size: 0.9, cols: ['j2', 'j2', 'j2'] }); if (lv >= 1) pt(S, 'p', [2, 0, 0], 'Q', { c: 'k' }); };
        return {
          init(S) { scene(S, 0); },
          steps: [
            {
              t: '문제',
              html: head(4, 'HW1-4 type', 15, R`<p>Frame {B} is located at \([3\ 0\ 0]^T\) in {A} and rotated \(90^\circ\) about \(\hat Z_A\). Frame {C} is located at \([0\ 2\ 0]^T\) in {B} and rotated \(90^\circ\) about \(\hat X_B\).</p>
              <p>(a) Write \({}^A_BT\), \({}^B_CT\), and compute \({}^A_CT\).</p>
              <p>(b) <b>Without further calculation</b>, read from \({}^A_CT\): where is the origin of {C}, and in which direction of {A} does \(\hat Z_C\) point? Check with the figure.</p>
              <p>(c) A point Q is fixed at \({}^CQ = [0\ 0\ 1]^T\). Find \({}^AQ\) and explain why the homogeneous coordinate 1 is necessary.</p>`)
            },
            {
              t: '(a) 왼쪽부터 차례로 곱하기',
              tex: R`{}^A_BT = ${bm(AB, 0)},\quad {}^B_CT = ${bm(BC, 0)},\quad {}^A_CT = {}^A_BT\,{}^B_CT = ${bm(AC, 0)}`,
              html: R`<p>"{B}에서 본 {C}"를 "{A}에서 본 {B}"에 이어 붙이는 것이므로 위첨자·아래첨자가 이어지는 순서(\({}^A_B\,{}^B_C\))로 곱합니다.</p>`
            },
            {
              t: '(b) 열을 읽으면 답이 보인다',
              tex: R`{}^A_CT = \begin{bmatrix}\hat X_C & \hat Y_C & \hat Z_C & P_{CORG}\\ 0&0&0&1\end{bmatrix}_{\{A\}}:\quad P_{CORG} = (1, 0, 0),\ \ \hat Z_C = (1, 0, 0) = \hat X_A`,
              html: R`<p>넷째 열이 {C} 원점, 셋째 열이 \(\hat Z_C\)입니다. 그림에서 분홍 {C}의 Z축이 {A}의 X축(빨강)과 같은 방향인지 확인하세요.</p>
              <p>의미: 변환행렬은 계산 도구이기 전에 "그 좌표계가 어디에, 어느 방향으로 있는가"를 적어 놓은 표입니다.</p>`
            },
            {
              t: '(c) 점 변환과 동차 좌표',
              do(S) { scene(S, 1); },
              tex: R`\begin{bmatrix}{}^AQ\\1\end{bmatrix} = {}^A_CT\begin{bmatrix}0\\0\\1\\1\end{bmatrix} = \hat Z_C + P_{CORG} = \begin{bmatrix}2\\0\\0\\1\end{bmatrix}`,
              html: R`<p>넷째 성분 1이 넷째 열(원점 위치)을 "켜서" 더해 줍니다. 0을 넣으면 회전만 적용되어 <b>방향 벡터</b>(위치가 없는 양)를 변환하는 것이 됩니다.</p>`
            }
          ]
        };
      }
    });
  }

  /* ===== E5 · HW1 P5: eye-in-hand camera ===== */
  {
    const T5C = mul(tr(0.08, 0, 0.05), rz(90)), T5E = tr(0, 0, 0.15), PC = [0.02, 0.08, 0.40];
    const P5 = app(T5C, PC), PE = sub(P5, [0, 0, 0.15]);
    sec({
      id: 'e-hw1-5', group: 'practice', ref: '과제 1 · 문제 5 유형', title: '예상 5 · 손에 단 카메라로 물체 잡기',
      view: { pos: [1.0, -0.9, 0.7], target: [0.03, 0.02, 0.25] }, grid: [1, 0.1], scale: 0.15, fsize: 1,
      build() {
        const scene = (S, lv) => { wipe(S); fr(S, 'L5', I(), { label: '5', size: 0.1 }); fr(S, 'Cm', T5C, { label: 'C', size: 0.07, cols: ['j5', 'j5', 'j5'] }); fr(S, 'E', T5E, { label: 'E', size: 0.08, cols: ['j2', 'j2', 'j2'] }); body(S, 'cam', 'Cm', 'box', [0.04, 0.04, 0.03], [0, 0, 0], { c: 'j5', op: 0.6 }); pt(S, 'O', P5, '물체', { c: 'k', r: 0.4 }); if (lv >= 1) vec(S, 'eo', p3(T5E), P5, { c: 'pt', label: 'ᴱP', w: 0.6 }); };
        return {
          answers: PE.map((v, i) => ({ label: R`\({}^EP_${'xyz'[i]}\)`, val: v, unit: 'm', tol: 0.002, dp: 3 })),
          init(S) { scene(S, 0); },
          steps: [
            {
              t: '문제',
              html: head(5, 'HW1-5 type', 15, R`<p>A camera {C} is rigidly mounted on link 5 of a 6-DOF arm, and the gripper frame {E} is also fixed relative to link 5:</p>
              \[{}^5_CT = D(0.08, 0, 0.05)\,R_Z(90^\circ),\qquad {}^5_ET = D(0, 0, 0.15)\ \ (\text{m}).\]
              <p>The camera detects an object at \({}^CP = [0.02\ \ 0.08\ \ 0.40]^T\) m.</p>
              <p>(a) Find the object position in the gripper frame, \({}^EP\).</p>
              <p>(b) The gripper approaches along \(+\hat Z_E\). Is the object in front of the gripper? How far must the gripper move, and how large is the remaining sideways error?</p>
              <p>(c) Explain why this calculation does <b>not</b> need any joint angle of the robot.</p>`)
            },
            {
              t: '(a) 카메라 → 링크 5 → 그리퍼',
              do(S) { scene(S, 1); },
              tex: R`{}^EP = ({}^5_ET)^{-1}\,{}^5_CT\,{}^CP:\quad {}^5P = R_Z(90^\circ)${cv(PC, 2)} + ${cv([0.08, 0, 0.05], 2)} = ${cv(P5, 3)},\quad {}^EP = {}^5P - ${cv([0, 0, 0.15], 2)} = ${cv(PE, 3)}`,
              html: R`<p>카메라 좌표 → 링크 5 좌표 → 그리퍼 좌표로 두 번 옮깁니다. \(R_Z(90^\circ)\)는 \((x, y)\to(-y, x)\)로 바꿉니다.</p>`
            },
            {
              t: '(b) 결과를 행동으로 해석',
              tex: R`{}^EP_z = ${f(PE[2], 2)} > 0\ (\text{앞쪽}),\qquad \text{옆 오차} = \sqrt{{}^EP_x^2 + {}^EP_y^2} = ${f(Math.hypot(PE[0], PE[1]), 3)}\ \text{m}`,
              html: R`${ls([R`\(z\) 성분이 양수 → 물체가 그리퍼 앞쪽에 있음. \(\hat Z_E\) 방향으로 ${f(PE[2], 2)} m 전진`, R`\(x, y\) 성분 → 그 전에 옆으로 맞춰야 할 오차 (여기서는 \(y\)로 ${f(PE[1], 2)} m)`])}`
            },
            {
              t: '(c) 왜 관절각이 필요 없나',
              tex: R`{}^EP = ({}^5_ET)^{-1}\,{}^5_CT\,{}^CP\qquad(\text{관절각이 들어간 } {}^0_5T \text{ 가 등장하지 않음})`,
              html: R`<p>카메라와 그리퍼가 <b>같은 링크(5)</b>에 고정되어 있으므로 둘 사이의 관계는 로봇이 어떻게 움직이든 변하지 않습니다. 베이스 기준 위치가 필요할 때만 \({}^0_5T\)(순기구학)가 필요합니다.</p>`
            }
          ]
        };
      }
    });
  }

  /* ===== E6 · HW1 P6: screw / angle-axis ===== */
  {
    const k = [2 / 3, 1 / 3, 2 / 3];
    const Rk = (() => { const th = 120 * D, K = [[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]], KK = K.map(r => [0, 1, 2].map(j => r.reduce((sm, x, q) => sm + x * K[q][j], 0))); return [0, 1, 2].map(i => [0, 1, 2].map(j => (i === j ? 1 : 0) + Math.sin(th) * K[i][j] + (1 - Math.cos(th)) * KK[i][j])); })();
    sec({
      id: 'e-hw1-6', group: 'practice', ref: '과제 1 · 문제 6 유형', title: '예상 6 · 나사 조이기: 각-축 표현의 의미',
      view: { pos: [2.6, -2.4, 2.2], target: [0.3, 0.2, 0.4] }, grid: [3, 0.5], scale: 0.6, fsize: 1,
      build() {
        const scene = (S, lv) => { wipe(S); fr(S, 'A', I(), { label: 'A', size: 1 }); ln(S, 'ax', scl(k, -0.3), scl(k, 1.8), { c: 'k', label: 'k̂', dash: false }); vec(S, 'adv', scl(k, 0.6), scl(k, 1.3), { c: 'warn', label: '전진 방향', w: 1 }); arc(S, 'rot', { c: scl(k, 0.9), n: k, u: unit(cross(k, Z)), ang: 120, r: 0.3, col: 'acc', label: '+120°' }); if (lv >= 1) fr(S, 'B', fromRp(Rk, O), { label: 'B', size: 0.7, cols: ['j2', 'j2', 'j2'] }); };
        return {
          init(S) { scene(S, 0); },
          steps: [
            {
              t: '문제',
              html: head(6, 'HW1-6 type', 15, R`<p>A screwdriver tightens a right-handed single-start screw whose axis in the base frame {A} is \({}^A\hat k = \frac13[2\ \ 1\ \ 2]^T\), pointing from the screw head into the workpiece. The pitch is 1.5 mm.</p>
              <p>(a) To tighten, should the tool rotate by \(+\theta\) or \(-\theta\) about \(\hat k\)? Justify with the right-hand rule.</p>
              <p>(b) Find the rotation matrix for a \(120^\circ\) turn and check it using the trace.</p>
              <p>(c) After 2.5 turns, find the displacement vector of the screw in {A}.</p>`)
            },
            {
              t: '(a) 오른손 법칙과 전진 방향',
              do(S) { scene(S, 0); },
              tex: R`\text{오른나사: 엄지} = \text{전진 방향},\ \text{네 손가락} = \text{도는 방향}\ \Rightarrow\ \hat k\ \text{가 박히는 쪽이므로}\ +\theta`,
              html: R`<p>\(\hat k\)가 나사가 박혀 들어가는 쪽을 가리키므로, 오른손 엄지를 \(\hat k\)에 맞추면 손가락 방향(+θ)으로 돌릴 때 조여집니다. 풀 때는 −θ입니다.</p>`
            },
            {
              t: '(b) 로드리게스 식과 트레이스 확인',
              do(S) { scene(S, 1); },
              tex: R`R_K(\theta) = I + \sin\theta\,[\hat k]_\times + (1-\cos\theta)[\hat k]_\times^2 = ${bm(Rk, 4)},\qquad \text{tr}R = 1 + 2\cos120^\circ = 0`,
              html: R`<p>대각 성분의 합(트레이스)은 축과 무관하게 \(1 + 2\cos\theta\)입니다. 계산한 행렬의 대각 합이 \(0.1667 - 0.3333 + 0.1667 = 0\)이므로 \(\theta = 120^\circ\)와 맞습니다.</p>
              <p>의미: 어떤 회전행렬이든 "축 하나 + 그 축 둘레 각 하나"로 표현됩니다(<b>등가 각-축</b>). 나사처럼 축이 분명한 작업에는 이 표현이 가장 자연스럽습니다.</p>`
            },
            {
              t: '(c) 몇 바퀴 → 얼마나 들어가나',
              tex: R`\Delta = 2.5 \times 1.5\ \text{mm} = 3.75\ \text{mm},\qquad {}^A\Delta = 3.75\,\hat k = [2.5\ \ 1.25\ \ 2.5]^T\ \text{mm}`,
              html: R`<p>한 바퀴에 피치만큼 \(\hat k\) 방향으로 들어갑니다. 회전(방향)과 이동(위치)이 같은 축에 묶인 <b>나사 운동</b>입니다.</p>`
            }
          ]
        };
      }
    });
  }

  /* ===== E7 · HW2 P1: DH parameters meaning (PUMA-like) ===== */
  {
    const a2 = 0.4318, a3 = 0.0203, d3 = 0.15, d4 = 0.4318;
    const rows = [row(0, 0, 0), row(-90, 0, 0), row(0, a2, d3), row(-90, a3, d4), row(90, 0, 0), row(-90, 0, 0)];
    const wrist = (q, dd3) => { const [t1, t2, t3] = q, k = a2 * c(t2) + a3 * c(t2 + t3) - d4 * s(t2 + t3); return [c(t1) * k - dd3 * s(t1), s(t1) * k + dd3 * c(t1), -a3 * s(t2 + t3) - a2 * s(t2) - d4 * c(t2 + t3)]; };
    const base = rx(180);
    sec({
      id: 'e-hw2-1', group: 'practice', ref: '과제 2 · 문제 1 유형', title: '예상 7 · D-H 파라미터가 뜻하는 것 (PUMA형)',
      view: { pos: [1.6, -1.6, 0.8], target: [0.25, 0.05, -0.15] }, grid: [1.2, 0.1], scale: 0.2, fsize: 1,
      build() {
        const q = [0, 0, 0, 0, 0, 0], W0 = wrist([0, 0, 0], d3);
        const draw = (S, dd) => { wipe(S); const rr = rows.map((r, i) => (i === 2 ? Object.assign({}, r, { d: dd }) : r)); robot(S, rr, q, { base, tool: 0.05, fs: 0.1, w: 0.02, jr: 0.03, jh: 0.06, noDrag: true }); };
        return {
          init(S) { draw(S, d3); },
          steps: [
            {
              t: '문제',
              html: head(7, 'HW2-1 type', 15, R`<p>A PUMA-560-type arm has the D-H parameters below (Craig's frame assignment; units m).</p>
              \[\begin{array}{c|cccccc} i & 1&2&3&4&5&6\\ \hline \alpha_{i-1} & 0 & -90^\circ & 0 & -90^\circ & 90^\circ & -90^\circ\\ a_{i-1} & 0&0&a_2&a_3&0&0\\ d_i & 0&0&d_3&d_4&0&0\end{array}\qquad a_2 = 0.4318,\ a_3 = 0.0203,\ d_3 = 0.15,\ d_4 = 0.4318\]
              <p>(a) Explain, in terms of joint axes, what \(a_2\), \(d_3\) and \(d_4\) measure.</p>
              <p>(b) For each joint, which parameter is the variable, and why do the other three stay constant?</p>
              <p>(c) The wrist center is \({}^0P_{4} = [c_1k - d_3s_1,\ s_1k + d_3c_1,\ -a_3s_{23} - a_2s_2 - d_4c_{23}]^T\) with \(k = a_2c_2 + a_3c_{23} - d_4s_{23}\). Evaluate it at \(\Theta = 0\), and explain what changes if \(d_3 = 0\).</p>`)
            },
            {
              t: '(a) 축 사이의 거리와 축을 따라 간 거리',
              tex: R`a_{i-1}:\ \hat Z_{i-1}\text{과 }\hat Z_i\text{ 사이 공통 수선의 길이},\qquad d_i:\ \hat Z_i\text{ 를 따라 잰 두 공통 수선 사이 거리}`,
              html: R`${ls([R`\(a_2 = 0.4318\): 어깨(관절 2)축과 팔꿈치(관절 3)축 사이 거리 = <b>상완 길이</b>`, R`\(d_3 = 0.15\): 관절 3축 방향으로 옆으로 비켜난 거리 = <b>어깨 오프셋</b> (팔이 몸통 중심선에서 옆으로 나와 있음)`, R`\(d_4 = 0.4318\): 관절 4축(팔뚝 방향)을 따라 손목 중심까지 = <b>전완 길이</b>`])}`
            },
            {
              t: '(b) 회전 관절에서는 θ만 변한다',
              tex: R`\text{회전 관절: } \theta_i\ \text{변수},\ \ (\alpha_{i-1}, a_{i-1}, d_i)\ \text{상수}`,
              html: R`<p>\(a, \alpha\)는 링크(금속 몸체)의 모양, \(d\)는 축을 따라 붙은 위치라서 만든 뒤에는 변하지 않습니다. 회전 관절이 돌면 \(\hat X\)축 사이의 각 \(\theta_i\)만 바뀝니다. 직동 관절이라면 반대로 \(d_i\)가 변수가 됩니다.</p>`
            },
            {
              t: '(c) 어깨 오프셋 d₃의 역할',
              do(S) { draw(S, 0); },
              tex: R`\Theta = 0:\ k = a_2 + a_3 = 0.4521,\quad {}^0P_4 = [0.4521\ \ ${f(W0[1], 3)}\ \ ${f(W0[2], 4)}]^T;\qquad d_3 = 0\ \Rightarrow\ {}^0P_4 = [c_1k\ \ s_1k\ \ \cdot]^T`,
              html: R`<p>\(d_3\)는 \(y\) 성분에 그대로 나타납니다. 화면은 \(d_3 = 0\)으로 바꾼 팔입니다.</p>
              ${ls([R`\(d_3 = 0\)이면 손목이 항상 관절 1축을 포함한 세로 평면 안에 있음 → \(\theta_1 = \text{atan2}(y, x)\)로 바로 풀림`, R`\(d_3 \ne 0\)이면 손목이 그 평면에서 비켜나므로 역기구학에서 \(\theta_1\)에 <b>두 해(왼팔/오른팔 자세)</b>가 생기고 \(\theta_1 = \text{atan2}(y,x) - \text{atan2}(d_3, \pm\sqrt{x^2+y^2-d_3^2})\) 꼴이 됨`])}`
            }
          ]
        };
      }
    });
  }

  /* ===== E8 · HW2 P2: reachability of the 3-DOF arm ===== */
  {
    const L1 = 0.4, L2 = 0.3, rowsA = [row(0, 0, 0), row(90, L1, 0), row(0, L2, 0)];
    const P1 = [0.6598 * c(60), 0.6598 * s(60), 0.15], P2b = [0.5, 0.2, 0.3];
    sec({
      id: 'e-hw2-2', group: 'practice', ref: '과제 2 · 문제 2 유형', title: '예상 8 · 3자유도 팔이 닿을 수 있는 곳',
      view: { pos: [1.1, -1.4, 1.0], target: [0.15, 0.2, 0.1] }, grid: [0.8, 0.1], scale: 0.18, fsize: 1,
      build() {
        const draw = (S, q, lv) => {
          wipe(S); robot(S, rowsA, q, { base: I(), tool: 0.06, fs: 0.12, w: 0.025, jr: 0.035, jh: 0.08, noDrag: true });
          pt(S, 'P1', P1, 'P₁', { c: 'k', r: 0.4 });
          if (lv >= 1) { arc(S, 'tor', { c: [L1 * c(60), L1 * s(60), 0], n: [-s(60), c(60), 0], u: [c(60), s(60), 0], ang: 359, r: L2, noHead: true, col: 'mute' }); arc(S, 'ring', { c: [0, 0, 0], n: Z, u: X, ang: 359, r: L1, noHead: true, col: 'mute' }); }
          if (lv >= 2) pt(S, 'P2', P2b, 'P₂ (도달 불가)', { c: 'warn', r: 0.4 });
        };
        return {
          answers: [{ label: R`\(\theta_1\)`, val: 60, unit: '°', tol: 0.2, dp: 2 }, { label: R`\(\theta_2\)`, val: 30, unit: '°', tol: 0.2, dp: 2 }],
          init(S) { draw(S, [0, 0, 0], 0); },
          steps: [
            {
              t: '문제',
              html: head(8, 'HW2-2 type', 15, R`<p>Consider the 3-DOF arm of HW2 Problem 2 (\(L_1 = 0.4\), \(L_2 = 0.3\) m) whose frame {3} position is</p>
              \[{}^0P_3 = [c_1(L_1 + L_2c_2)\ \ \ s_1(L_1 + L_2c_2)\ \ \ L_2s_2]^T.\]
              <p>(a) Find \(\theta_1, \theta_2\) for \(P_1 = [0.3299\ \ 0.5714\ \ 0.15]^T\) m. Is the solution unique? Compare with a planar 2-link arm (elbow-up/down).</p>
              <p>(b) Show that every reachable point satisfies \((\sqrt{x^2+y^2} - L_1)^2 + z^2 = L_2^2\). Describe this set geometrically, and decide whether \(P_2 = [0.5\ \ 0.2\ \ 0.3]^T\) is reachable.</p>
              <p>(c) What is \(\theta_3\) used for, and why can't it help reach \(P_2\)?</p>`)
            },
            {
              t: '(a) 해가 하나뿐인 이유',
              do(S) { draw(S, [60, 30, 0], 0); },
              tex: R`\theta_1 = \text{atan2}(y, x) = 60^\circ,\quad r = \sqrt{x^2+y^2} = 0.6598,\quad \theta_2 = \text{atan2}(z,\ r - L_1) = \text{atan2}(0.15,\ 0.2598) = 30^\circ`,
              html: R`<p>\(r - L_1 = L_2c_2\)와 \(z = L_2s_2\)가 \(\cos\)와 \(\sin\)을 <b>둘 다</b> 따로 정해 주므로 atan2로 하나만 나옵니다(\(L_1 > L_2\)라 \(\theta_1\)도 하나).</p>
              <p>평면 2링크 팔은 거리 하나(\(\cos\theta_2\))만 주어져 \(\pm\theta_2\) 두 해가 생기지만, 이 팔은 끝점까지 링크가 하나(\(L_2\))뿐이라 꺾을 "팔꿈치"가 없습니다.</p>`
            },
            {
              t: '(b) 도달 가능한 곳은 곡면뿐',
              do(S) { draw(S, [60, 30, 0], 2); },
              tex: R`(r - L_1)^2 + z^2 = L_2^2c_2^2 + L_2^2s_2^2 = L_2^2\qquad P_2:\ (\sqrt{0.29} - 0.4)^2 + 0.3^2 = ${f((Math.sqrt(0.29) - 0.4) ** 2 + 0.09, 4)} \ne 0.09`,
              html: R`<p>관절 2를 돌리면 끝점은 반지름 \(L_2\)인 원(회색 세로 원)을 그리고, 관절 1이 그 원을 수직축 둘레로 돌리므로 전체는 <b>도넛 표면(토러스)</b>입니다. 부피가 아니라 면이라서 대부분의 점에는 닿지 못합니다.</p>
              <p>위치에 쓰이는 관절이 2개(θ₁, θ₂)뿐인데 3차원 위치는 3개를 정해야 하므로 당연한 결과입니다. \(P_2\)는 식을 만족하지 않으므로 도달 불가입니다.</p>`
            },
            {
              t: '(c) θ₃는 방향 전용',
              tex: R`{}^0P_3\ \text{에 } \theta_3 \text{ 가 없음},\qquad {}^0_3R\ \text{의 셋째 행} = [s_{23}\ \ c_{23}\ \ 0]`,
              html: R`<p>{3}이 관절 3 위에 있으므로 \(\theta_3\)은 끝 프레임의 <b>방향</b>만 돌립니다. 위치 문제에는 도움이 안 되고, 과제처럼 원하는 방향(\(\theta_2+\theta_3\))을 맞추는 데 쓰입니다.</p>`
            }
          ]
        };
      }
    });
  }

  /* ===== E9 · HW2 P3: Pieper decoupling ===== */
  {
    const W = [0.35 * Math.sqrt(3), 0.35, 0.10];
    const R03 = R3(mul(rz(30), rx(-90))), R06 = R3(rz(90));
    sec({
      id: 'e-hw2-3', group: 'practice', ref: '과제 2 · 문제 3 유형', title: '예상 9 · Pieper: 위치와 방향의 분리',
      view: { pos: [1.1, -0.9, 0.7], target: [0.3, 0.17, 0.05] }, grid: [0.8, 0.1], scale: 0.18, fsize: 1,
      build() {
        const scene = (S, lv) => { wipe(S); fr(S, 'F0', I(), { label: '0', size: 0.14 }); vec(S, 'pw', O, W, { c: 'pt', label: '손목점', w: 0.6 }); fr(S, 'T3', fromRp(R03, W), { label: '3', size: 0.08, cols: ['j1', 'j1', 'j1'] }); fr(S, 'T6', fromRp(lv >= 1 ? R06 : [[1, 0, 0], [0, 1, 0], [0, 0, 1]], W), { label: lv >= 1 ? '6 (새 목표)' : '6', size: 0.12 }); };
        return {
          answers: ['θ₄', 'θ₅', 'θ₆'].map((l, i) => ({ label: l, val: [-90, 90, 150][i], unit: '°', tol: 0.3, dp: 2 })),
          init(S) { scene(S, 0); },
          steps: [
            {
              t: '문제',
              html: head(9, 'HW2-3 type', 20, R`<p>For the 6R arm of HW2 Problem 3 (wrist axes intersect; \({}^3_6R = R_Z(\theta_4)R_Y(\theta_5)R_Z(\theta_6)\)), the solution for \({}^0_6T_d\) with \({}^0_6R_d = I\) was \(\Theta = (30^\circ, 0, 0, -90^\circ, 90^\circ, 60^\circ)\).</p>
              <p>(a) Explain why intersecting wrist axes allow solving \(\theta_1\)–\(\theta_3\) from the <b>position</b> alone.</p>
              <p>(b) The task now requires the tool to be spun by \(90^\circ\) about its own approach axis: \({}^0_6R_d = R_Z(90^\circ)\), same position. Without redoing the position part, find the new \(\theta_4, \theta_5, \theta_6\). Which joints changed, and why does that make sense?</p>
              <p>(c) If a target required \(\theta_5 = 0\), explain why \(\theta_4\) and \(\theta_6\) could not be determined individually.</p>`)
            },
            {
              t: '(a) 손목점은 손목 관절과 무관',
              tex: R`{}^0P_{6ORG} = {}^0P_{4ORG}\ (\text{세 축의 교점}) = f(\theta_1, \theta_2, \theta_3)\quad\Rightarrow\quad \text{위치} \to \theta_{1,2,3},\ \ \text{방향} \to \theta_{4,5,6}`,
              html: R`<p>θ₄~θ₆이 어떻게 돌든 세 축의 교점(손목점)은 움직이지 않습니다. 그래서 6개짜리 연립방정식이 "위치 3개 + 방향 3개"의 두 문제로 나뉩니다.</p>`
            },
            {
              t: '(b) 방향만 바뀌면 손목만 다시 푼다',
              do(S) { scene(S, 1); },
              tex: R`\theta_{1,2,3} = (30^\circ, 0, 0)\ \text{그대로},\quad {}^3_6R = {}^0_3R^T\,R_Z(90^\circ) = \begin{bmatrix}0.5 & -0.866 & 0\\ 0 & 0 & -1\\ 0.866 & 0.5 & 0\end{bmatrix}\ \Rightarrow\ \theta_5 = 90^\circ,\ \theta_4 = \text{atan2}(-1, 0) = -90^\circ,\ \theta_6 = \text{atan2}(0.5, -0.866)\!\to\! 150^\circ`,
              html: R`<p>\(\theta_6 = \text{atan2}(r_{32}, -r_{31}) = \text{atan2}(0.5, -0.866) = 150^\circ\). θ₄, θ₅는 그대로이고 <b>θ₆만 60°→150°(+90°)</b> 바뀌었습니다.</p>
              <p>의미: 공구를 자기 접근축(\(\hat Z_6\)) 둘레로만 돌리는 것은 마지막 관절이 하는 일 그 자체입니다.</p>`
            },
            {
              t: '(c) θ₅ = 0: 손목 특이점',
              tex: R`\theta_5 = 0:\ R_Z(\theta_4)R_Y(0)R_Z(\theta_6) = R_Z(\theta_4 + \theta_6)`,
              html: R`<p>θ₅ = 0이면 관절 4축과 관절 6축이 <b>한 줄로 겹쳐</b> 같은 회전을 하게 됩니다. 합 \(\theta_4+\theta_6\)만 정해지고 각각은 무수히 많습니다. 이것이 Ch4의 <b>작업공간 내부 특이점</b>의 대표적인 예입니다.</p>`
            }
          ]
        };
      }
    });
  }

  /* ===== E10 · HW3 P1: RP Jacobian columns ===== */
  {
    const t1 = 30, d2 = 0.5, J = [[-d2 * s(t1), c(t1)], [d2 * c(t1), s(t1)]], det = J[0][0] * J[1][1] - J[0][1] * J[1][0];
    const v = [0, 0.2], qd = [(v[0] * J[1][1] - J[0][1] * v[1]) / det, (J[0][0] * v[1] - J[1][0] * v[0]) / det];
    const DS = 2.4, base = rx(90);
    sec({
      id: 'e-hw3-1', group: 'practice', ref: '과제 3 · 문제 1 유형', title: '예상 10 · RP 팔: 자코비안의 열을 읽기',
      view: { pos: [1.2, -5.0, 1.4], target: [0.7, 0, 0.55] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        const T1 = mul(base, rz(t1)), Tt = mul(T1, tr(d2 * DS, 0, 0));
        const scene = (S, lv) => {
          wipe(S); fr(S, 'F0', base, { label: '0', size: 0.7 }); fr(S, 'F1', T1, { hidden: true });
          body(S, 'slv', 'F1', 'box', [0.62, 0.17, 0.17], [0.31, 0, 0], { c: 'j1' }); body(S, 'rod', 'F1', 'box', [d2 * DS, 0.07, 0.07], [d2 * DS / 2, 0, 0], { c: 'j2' });
          fr(S, 'G', fromRp(R3(base), p3(Tt)), { hidden: true });
          if (lv >= 1) { vec(S, 'c1', { f: 'G', p: O }, { f: 'G', p: [J[0][0] * 2, J[1][0] * 2, 0] }, { c: 'j1', label: '1열 (θ̇₁)', w: 0.9 }); vec(S, 'c2', { f: 'G', p: O }, { f: 'G', p: [J[0][1] * 2, J[1][1] * 2, 0] }, { c: 'j2', label: '2열 (ḋ₂)', w: 0.9 }); }
          if (lv >= 2) vec(S, 'vv', { f: 'G', p: O }, { f: 'G', p: [0, 0.2 * 4, 0] }, { c: 'pt', label: 'v = (0, 0.2)', w: 1.2 });
        };
        return {
          answers: [{ label: R`\(\dot\theta_1\)`, val: qd[0], unit: 'rad/s', tol: 0.002, dp: 4 }, { label: R`\(\dot d_2\)`, val: qd[1], unit: 'm/s', tol: 0.002, dp: 4 }],
          init(S) { scene(S, 0); },
          steps: [
            {
              t: '문제',
              html: head(10, 'HW3-1 type', 15, R`<p>For the RP arm of HW3 Problem 1, \({}^0J(\Theta) = \begin{bmatrix}-d_2s_1 & c_1\\ d_2c_1 & s_1\end{bmatrix}\).</p>
              <p>(a) Interpret each column of \({}^0J\) as a velocity: what motion of the tool does it describe, and in which direction does it point relative to the arm?</p>
              <p>(b) Compute \(\det J\). At which configuration is the arm singular, and which tool motion is lost there?</p>
              <p>(c) At \(\theta_1 = 30^\circ, d_2 = 0.5\) m the tool must move straight up, \({}^0v = [0\ \ 0.2]^T\) m/s. Find \(\dot\theta_1, \dot d_2\) and explain the sign of each in words.</p>`)
            },
            {
              t: '(a) 열 = 관절 하나만 움직일 때의 속도',
              do(S) { scene(S, 1); },
              tex: R`\text{1열} = d_2\begin{bmatrix}-s_1\\ c_1\end{bmatrix}\ (\perp\ \text{팔},\ \text{크기 } d_2),\qquad \text{2열} = \begin{bmatrix}c_1\\ s_1\end{bmatrix}\ (\parallel\ \text{팔},\ \text{단위벡터})`,
              html: R`${ls([R`1열: \(\dot\theta_1 = 1\) rad/s로 돌 때 끝점 속도. 원운동의 접선 방향이고, 팔이 길수록(\(d_2\)) 빠름`, R`2열: \(\dot d_2 = 1\) m/s로 늘일 때 속도. 팔 방향 그대로`, R`두 열이 항상 서로 수직이라 평면의 모든 방향을 만들 수 있음 (단, 1열 길이가 0이 아닐 때)`])}`
            },
            {
              t: '(b) det J = −d₂',
              tex: R`\det J = (-d_2s_1)(s_1) - (c_1)(d_2c_1) = -d_2(s_1^2 + c_1^2) = -d_2\ \Rightarrow\ d_2 = 0\ \text{에서 특이}`,
              html: R`<p>\(d_2 = 0\)이면 끝점이 회전축 위에 있어 \(\theta_1\)을 돌려도 끝점이 움직이지 않습니다(1열 = 0). 팔에 수직인 방향의 속도를 만들 수 없게 됩니다. 행렬식의 크기 \(d_2\)는 두 열이 만드는 평행사변형의 넓이입니다.</p>`
            },
            {
              t: '(c) 위로 움직이려면',
              do(S) { scene(S, 2); },
              tex: R`\dot\Theta = J^{-1}v = \frac{1}{${f(det, 3)}}\begin{bmatrix}s_1 & -c_1\\ -d_2c_1 & -d_2s_1\end{bmatrix}\begin{bmatrix}0\\0.2\end{bmatrix} = \begin{bmatrix}${f(qd[0], 4)}\ \text{rad/s}\\ ${f(qd[1], 4)}\ \text{m/s}\end{bmatrix}`,
              html: R`${ls([R`\(\dot\theta_1 > 0\): 반시계로 돌려 위쪽 성분을 만듦`, R`\(\dot d_2 > 0\): 팔이 30° 기울어 있어 늘이면 위쪽 성분이 생김. 동시에 회전이 만드는 왼쪽(−x) 성분을 늘이기의 오른쪽(+x) 성분이 상쇄`, R`확인: \(J\dot\Theta = (-0.25\cdot0.3464 + 0.866\cdot0.1,\ 0.433\cdot0.3464 + 0.5\cdot0.1) = (0,\ 0.2)\) ✓`])}`
            }
          ]
        };
      }
    });
  }

  /* ===== E11 · HW3 P2: torque, lever arms, duality ===== */
  {
    const L = [0.4, 0.3, 0.1], DS = 3, base = rx(90), Lu = L.map(x => x * DS);
    const rows3 = [row(0, 0, 0), row(0, Lu[0], 0), row(0, Lu[1], 0)];
    const tau = (q, F) => { const s23 = s(q[1] + q[2]), c23 = c(q[1] + q[2]), s3 = s(q[2]), c3 = c(q[2]); return [(L[0] * s23 + L[1] * s3) * F[0] + (L[0] * c23 + L[1] * c3 + L[2]) * F[1] + F[2], L[1] * s3 * F[0] + (L[1] * c3 + L[2]) * F[1] + F[2], L[2] * F[1] + F[2]]; };
    const qa = [0, 30, -30], ta = tau(qa, [0, 10, 0]), tb = tau([0, 0, 0], [10, 0, 0]);
    sec({
      id: 'e-hw3-2', group: 'practice', ref: '과제 3 · 문제 2 유형', title: '예상 11 · 3R 팔이 벽을 밀 때: 지렛대와 쌍대성',
      view: { pos: [1.5, -5.6, 1.9], target: [1.0, 0, 0.5] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        const scene = (S, q, F) => { wipe(S); const rr = robot(S, rows3, q, { base, tool: Lu[2], fs: 0.26, w: 0.06, jr: 0.08, jh: 0.14, noDrag: true, frameOpt: { 0: { size: 0.4 } } }); const Tt = mul(rr.Ts[3], tr(Lu[2], 0, 0)); fr(S, 'FT', Tt, { label: 'T', size: 0.26 }); vec(S, 'F', { f: 'FT', p: O }, { f: 'FT', p: [F[0] * 0.07, F[1] * 0.07, 0] }, { c: 'warn', label: 'ᵀF', w: 1.2 }); const t = tau(q, F); t.forEach((v, i) => { if (Math.abs(v) > 0.05) arc(S, 'tq' + i, { f: 'J' + (i + 1), c: [0, 0, 0.02], n: Z, u: X, ang: Math.max(-330, Math.min(330, v * 30)), r: [0.3, 0.26, 0.22][i], col: 'j' + (i + 1), label: `τ${'₁₂₃'[i]}` }); }); };
        return {
          answers: ta.map((v, i) => ({ label: R`\(\tau_${i + 1}\)`, val: v, unit: 'N·m', tol: 0.005, dp: 3 })),
          init(S) { scene(S, qa, [0, 10, 0]); },
          steps: [
            {
              t: '문제',
              html: head(11, 'HW3-2 type', 20, R`<p>The planar 3R arm of HW3 Problem 2 (\(L_1 = 0.4, L_2 = 0.3, L_3 = 0.1\) m) satisfies \(\tau = {}^TJ^T\,{}^T\mathcal F\) with</p>
              \[{}^TJ^T = \begin{bmatrix}L_1s_{23}+L_2s_3 & L_1c_{23}+L_2c_3+L_3 & 1\\ L_2s_3 & L_2c_3+L_3 & 1\\ 0 & L_3 & 1\end{bmatrix}.\]
              <p>(a) At \(\Theta = (0, 30^\circ, -30^\circ)\) the tool pushes on a wall with \({}^T\mathcal F = [0\ \ 10\ \text{N}\ \ 0]^T\). Find \(\tau\).</p>
              <p>(b) Show that each \(\tau_i\) equals (force) × (perpendicular distance from joint \(i\) to the force line). Which joint works hardest and why?</p>
              <p>(c) At the stretched posture \(\Theta = 0\), the tool pushes along the arm, \({}^T\mathcal F = [10\ \text{N}\ \ 0\ \ 0]^T\). Find \(\tau\) and relate the result to the velocity singularity of the same posture.</p>`)
            },
            {
              t: '(a) τ = JᵀF',
              tex: R`s_{23} = 0,\ c_{23} = 1,\ s_3 = -0.5,\ c_3 = 0.866:\quad \tau = \begin{bmatrix}(0.4 + 0.2598 + 0.1)\cdot10\\ (0.2598 + 0.1)\cdot10\\ 0.1\cdot10\end{bmatrix} = ${cv(ta, 3)}\ \text{N·m}`,
              html: R`<p>\(f_x = n_z = 0\)이므로 Jᵀ의 둘째 열만 쓰입니다.</p>`
            },
            {
              t: '(b) 토크 = 힘 × 지렛대 팔',
              tex: R`\tau_1 = 10\times0.7598,\quad \tau_2 = 10\times0.3598,\quad \tau_3 = 10\times0.1\qquad(\text{각 관절에서 힘의 작용선까지 수직 거리})`,
              html: R`<p>{T}의 \(\hat X_T\)가 수평이고 힘은 \(\hat Y_T\)(수직) 방향이므로, 각 관절에서 공구 끝까지의 <b>수평 거리</b>가 지렛대 팔입니다.</p>
              ${ls([R`관절 1: 0.4 + 0.2598 + 0.1 = 0.7598 m → 가장 큰 토크`, R`베이스에 가까운 관절일수록 팔이 길어 더 큰 토크가 필요 → 실제 로봇도 아래쪽 모터가 큼`])}`
            },
            {
              t: '(c) 쭉 편 팔은 길이 방향 힘을 공짜로 버틴다',
              do(S) { scene(S, [0, 0, 0], [10, 0, 0]); },
              tex: R`\Theta = 0:\ {}^TJ^T = \begin{bmatrix}0 & 0.8 & 1\\ 0 & 0.4 & 1\\ 0 & 0.1 & 1\end{bmatrix},\quad \tau = {}^TJ^T\begin{bmatrix}10\\0\\0\end{bmatrix} = ${cv(tb, 0)}`,
              html: R`<p>Jᵀ의 첫째 열이 모두 0이라 팔 방향 힘에는 토크가 전혀 필요 없습니다. 힘의 작용선이 모든 관절을 지나 지렛대 팔이 0이기 때문입니다(구조물이 압축으로 버팀).</p>
              <p><b>쌍대성</b>: 같은 자세에서 \(J\)의 첫째 행도 0이라 팔 방향으로는 <b>움직일 수 없었습니다</b>(4.5절, 과제 ⑤). "움직일 수 없는 방향 = 토크 없이 힘을 버티는 방향"입니다.</p>`
            }
          ]
        };
      }
    });
  }

  /* ===== E12 · HW3 P3: rotated sensor, contact localisation ===== */
  {
    const DSs = 4, TS = fromRp(R3(rx(180)), [0, 0, 1.4]), TT = mul(TS, mul(tr(0, 0, 0.15 * DSs), rz(90)));
    sec({
      id: 'e-hw3-3', group: 'practice', ref: '과제 3 · 문제 3 유형', title: '예상 12 · 힘 센서: 회전된 공구와 접촉점 찾기',
      view: { pos: [1.2, -4.2, 1.3], target: [0, 0, 1.0] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        const scene = (S, lv) => {
          wipe(S); fr(S, 'W', I(), { hidden: true });
          fr(S, 'S', TS, { label: 'S', size: 0.38, cols: ['j5', 'j5', 'j5'] });
          body(S, 'sn', 'S', 'box', [0.7, 0.5, 0.3], [0, 0, -0.16], { c: 'j5', op: 0.45 });
          body(S, 'tool', 'S', 'cyl', [0.03, 0.15 * DSs], [0, 0, 0.15 * DSs / 2], { c: 'ink' });
          fr(S, 'T', TT, { label: 'T', size: 0.3, cols: ['warn', 'warn', 'warn'] });
          if (lv === 1) { vec(S, 'sF', { f: 'S', p: O }, { f: 'S', p: [0, -8 * 0.05, 0] }, { c: 'warn', label: 'ˢF', w: 1.1 }); vec(S, 'sN', { f: 'S', p: O }, { f: 'S', p: [1.2 * 0.3, 0, 0] }, { c: 'k', label: 'ˢN', w: 1.1 }); }
          if (lv === 2) { vec(S, 'fF', { f: 'S', p: [0, 0, 0.6] }, { f: 'S', p: [4 * 0.08, 0, 0.6] }, { c: 'warn', label: '접촉력', w: 1.1 }); pt(S, 'h', app(TS, [0, 0, 0.6]), 'h = 0.15 m', { c: 'warn' }); }
        };
        return {
          answers: [{ label: R`\(h\)`, val: 0.15, unit: 'm', tol: 0.002, dp: 3 }],
          init(S) { scene(S, 0); },
          steps: [
            {
              t: '문제',
              html: head(12, 'HW3-3 type', 20, R`<p>A straight probe is mounted under a force sensor {S}. The tool frame {T} is at the tip, \({}^SP_{TORG} = [0\ \ 0\ \ 0.15]^T\) m, but rotated by \(90^\circ\) about \(\hat Z_S\): \({}^S_TR = R_Z(90^\circ)\).</p>
              <p>(a) The sensor reads \({}^SF = [0\ \ -8\ \ 0]^T\) N, \({}^SN = [1.2\ \ 0\ \ 0]^T\) N·m. Find \({}^TF\) and \({}^TN\) using \({}^T_ST_f\).</p>
              <p>(b) Explain why the force <i>components</i> changed even though the force itself is the same, while the moment vanished.</p>
              <p>(c) In another test the sensor reads \({}^SF = [4\ \ 0\ \ 0]^T\) N and \({}^SN = [0\ \ 0.6\ \ 0]^T\) N·m. Assuming a pure point force applied somewhere on the probe axis \((0, 0, h)\), find \(h\). What does this tell you about what a force sensor can be used for?</p>`)
            },
            {
              t: '(a) 회전까지 있는 힘 변환',
              do(S) { scene(S, 1); },
              tex: R`\begin{aligned}{}^T_SR &= R_Z(-90^\circ) = \begin{bmatrix}0&1&0\\-1&0&0\\0&0&1\end{bmatrix},\quad {}^TP_{SORG} = -{}^T_SR\,{}^SP_{TORG} = [0\ \ 0\ \ -0.15]^T\\ {}^TF &= {}^T_SR\,{}^SF = [-8\ \ 0\ \ 0]^T\ \text{N}\\ {}^TN &= {}^TP_{SORG}\times{}^TF + {}^T_SR\,{}^SN = [0\ \ 1.2\ \ 0]^T + [0\ \ -1.2\ \ 0]^T = [0\ \ 0\ \ 0]^T\end{aligned}`,
              html: R`<p>\(T_f\)의 블록 \([R,\ 0;\ P\times R,\ R]\)을 그대로 적용합니다. 과제와 달리 \(R \ne I\)이므로 힘도 축을 바꿔 적어야 합니다.</p>`
            },
            {
              t: '(b) 성분은 좌표계, 모멘트는 기준점',
              tex: R`|{}^TF| = |{}^SF| = 8\ \text{N},\qquad {}^SN = {}^SP_{TORG}\times{}^SF = [0\ 0\ 0.15]\times[0\ {-8}\ 0] = [1.2\ \ 0\ \ 0]`,
              html: R`${ls([R`힘: 같은 화살표를 90° 돌아간 축으로 읽었을 뿐 (크기 8 N 그대로)`, R`모멘트: 끝에서 힘만 작용하는 점 접촉이라 끝 기준 모멘트는 0. 센서가 잰 1.2 N·m는 0.15 m 지렛대 팔이 만든 것`])}`
            },
            {
              t: '(c) 모멘트로 접촉점 위치 찾기',
              do(S) { scene(S, 2); },
              tex: R`{}^SN = [0\ 0\ h]\times[4\ 0\ 0] = [0\ \ 4h\ \ 0] = [0\ \ 0.6\ \ 0]\ \Rightarrow\ h = \frac{0.6}{4} = 0.15\ \text{m}`,
              html: R`<p>모멘트 ÷ 힘 = 지렛대 팔이므로 <b>어디를 눌렀는지</b>를 알아낼 수 있습니다. 힘 센서는 힘의 크기뿐 아니라 접촉 위치를 찾는 촉각 센서로도 쓰입니다(예: 탐침으로 표면 위치 측정, 충돌 지점 추정).</p>`
            }
          ]
        };
      }
    });
  }


  /* ===== E13 · Ch6: inertia of a link with payload ===== */
  {
    const m = 2, Lr = 0.6, mp = 1, al = 5;
    const Ic = m * Lr * Lr / 12, Ie = m * Lr * Lr / 3, Ip = mp * Lr * Lr, Itot = Ie + Ip;
    sec({
      id: 'e-ch6-1', group: 'practice', ref: '강의 6 · 관성 텐서·평행축', title: '예상 13 · 링크와 짐: 모터가 느끼는 관성',
      view: { pos: [1.2, -2.6, 1.6], target: [0.3, 0, 0.2] }, grid: [2, 0.2], scale: 0.4, fsize: 1,
      build() {
        const scene = (S, lv) => { wipe(S); fr(S, 'J', I(), { label: '관절', size: 0.3 }); body(S, 'hub', 'J', 'cyl', [0.05, 0.12], [0, 0, 0], { c: 'j1' }); body(S, 'rod', 'J', 'box', [Lr, 0.04, 0.04], [Lr / 2, 0, 0], { c: 'body' }); pt(S, 'cm', [Lr / 2, 0, 0], 'C', { c: 'pt' }); if (lv >= 1) body(S, 'pay', 'J', 'sph', [0.06], [Lr, 0, 0], { c: 'warn' }); arc(S, 'w', { c: [0, 0, 0.08], n: Z, u: X, ang: 120, r: 0.2, col: 'acc', label: 'θ̈' }); };
        return {
          answers: [{ label: R`\(I_{zz}\ (\text{관절})\)`, val: Ie, unit: 'kg·m²', tol: 0.002, dp: 3 }, { label: R`\(\tau\)`, val: Itot * al, unit: 'N·m', tol: 0.01, dp: 3 }],
          init(S) { scene(S, 0); },
          steps: [
            {
              t: '문제',
              html: head(13, 'Lecture 6 type', 15, R`<p>A link is modeled as a slender uniform rod of mass \(m = 2\) kg and length \(L = 0.6\) m, rotating in a horizontal plane about a joint at one end (gravity does not act on this motion).</p>
              <p>(a) The inertia of the rod about a vertical axis through its center of mass is \({}^CI_{zz} = mL^2/12\). Use the parallel-axis theorem to find \(I_{zz}\) about the joint. Explain why it is four times larger.</p>
              <p>(b) The robot now grips a payload of \(1\) kg (point mass) at the tip. Find the total inertia about the joint and the torque needed for \(\ddot\theta = 5\) rad/s².</p>
              <p>(c) Explain why, in a real arm, the motors near the base must be much stronger even when they do not hold anything heavier.</p>`)
            },
            {
              t: '(a) 평행축 정리',
              do(S) { scene(S, 0); },
              tex: R`{}^CI_{zz} = \frac{mL^2}{12} = ${f(Ic, 3)},\qquad I_{zz} = {}^CI_{zz} + m\left(\frac L2\right)^2 = \frac{mL^2}{12} + \frac{mL^2}{4} = \frac{mL^2}{3} = ${f(Ie, 3)}\ \text{kg·m}^2`,
              html: R`<p>질량 중심이 관절에서 \(L/2\) 떨어져 있어 \(m(L/2)^2\)이 더해집니다. 회전축에서 멀리 있는 질량일수록 거리의 <b>제곱</b>으로 관성을 키우므로, 같은 막대라도 끝을 잡고 돌리면 가운데를 잡을 때보다 4배 무겁게 느껴집니다.</p>`
            },
            {
              t: '(b) 짐을 들면',
              do(S) { scene(S, 1); arc(S, 'tq', { f: 'J', c: [0, 0, 0.14], n: Z, u: X, ang: Itot * al * 40, r: 0.26, col: 'warn', label: `τ = ${f(Itot * al, 2)} N·m` }); },
              tex: R`I_{tot} = \frac{mL^2}{3} + m_pL^2 = ${f(Ie, 3)} + ${f(Ip, 3)} = ${f(Itot, 3)}\ \text{kg·m}^2,\qquad \tau = I_{tot}\ddot\theta = ${f(Itot, 3)}\times5 = ${f(Itot * al, 2)}\ \text{N·m}`,
              html: R`<p>짐(1 kg)이 막대(2 kg)보다 가볍지만 끝에 있어서 관성은 막대보다 더 큽니다. 짐이 끝에 있을수록 로봇이 같은 속도로 가속하기 어려워집니다.</p>`
            },
            {
              t: '(c) 베이스 모터가 큰 이유',
              tex: R`M_{11} = (m_1+m_2)l_1^2 + m_2l_2^2 + 2m_2l_1l_2c_2\quad(\text{6.4절 2링크})`,
              html: R`<p>관절 1은 자기 뒤에 달린 <b>모든 링크와 짐</b>을 돌려야 하고, 그것들이 관절 1에서 가장 멀리 있습니다. 질량 행렬의 \(M_{11}\)이 가장 큰 이유이고, 중력 항 \(G_1\)도 같은 이유로 가장 큽니다. 그래서 산업용 로봇은 베이스 쪽 모터·감속기가 가장 크고, 손목 쪽은 작고 가볍게 만듭니다.</p>`
            }
          ]
        };
      }
    });
  }

  /* ===== E14 · Ch6: centrifugal & gravity terms of the 2-link arm ===== */
  {
    const m1 = 2, m2 = 1, l1 = 1, l2 = 0.8, g = 9.81, base = rx(90);
    const MVG = (q, qd) => { const c2 = c(q[1]), s2 = s(q[1]), c1 = c(q[0]), c12 = c(q[0] + q[1]); return { M: [[(m1 + m2) * l1 * l1 + m2 * l2 * l2 + 2 * m2 * l1 * l2 * c2, m2 * l2 * l2 + m2 * l1 * l2 * c2], [m2 * l2 * l2 + m2 * l1 * l2 * c2, m2 * l2 * l2]], V: [-m2 * l1 * l2 * s2 * qd[1] ** 2 - 2 * m2 * l1 * l2 * s2 * qd[0] * qd[1], m2 * l1 * l2 * s2 * qd[0] ** 2], G: [m2 * l2 * g * c12 + (m1 + m2) * l1 * g * c1, m2 * l2 * g * c12] }; };
    const q = [0, 90], qd = [1, 0], r1 = MVG(q, qd), PI2 = Math.PI / 2;
    sec({
      id: 'e-ch6-2', group: 'practice', ref: '강의 6 · 2링크 M·V·G', title: '예상 14 · 2링크 팔: 원심력과 중력 항 읽기',
      view: { pos: [0.6, -5.4, 1.2], target: [0.6, 0, 0.5] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        const scene = (S, lv) => { wipe(S); robot(S, [row(0, 0, 0), row(0, l1, 0)], q, { base, tool: l2, fs: 0.3, w: 0.05, jr: 0.08, jh: 0.14, noDrag: true, frameOpt: { 0: { size: 0.45 } } }); fr(S, 'Tp', mul(base, tr(l1, l2, 0)), { hidden: true }); body(S, 'mm2', 'Tp', 'sph', [0.1], [0, 0, 0], { c: 'j2' }); body(S, 'mm1', 'F2', 'sph', [0.13], [0, 0, 0], { c: 'j1' }); if (lv >= 1) vec(S, 'cf', { f: 'Tp', p: O }, { f: 'Tp', p: [0.5, 0.4, 0] }, { c: 'warn', label: '원심력 (바깥으로)', w: 1 }); if (lv >= 2) vec(S, 'gv', [l1, 0, 0], [l1, 0, -0.6], { c: 'k', label: 'm g', w: 1 }); };
        return {
          answers: [{ label: R`\(\tau_1\)`, val: r1.V[0] + r1.G[0], unit: 'N·m', tol: 0.02, dp: 2 }, { label: R`\(\tau_2\)`, val: r1.V[1] + r1.G[1], unit: 'N·m', tol: 0.01, dp: 3 }],
          init(S) { scene(S, 0); },
          steps: [
            {
              t: '문제',
              html: head(14, 'Lecture 6 type', 20, R`<p>The 2-link planar arm with point masses at the link ends (\(m_1 = 2\), \(m_2 = 1\) kg, \(l_1 = 1\), \(l_2 = 0.8\) m, gravity \(-\hat Y_0\)) has \(\tau = M(\Theta)\ddot\Theta + V(\Theta,\dot\Theta) + G(\Theta)\) with</p>
              \[V = \begin{bmatrix}-m_2l_1l_2s_2\dot\theta_2^2 - 2m_2l_1l_2s_2\dot\theta_1\dot\theta_2\\ m_2l_1l_2s_2\dot\theta_1^2\end{bmatrix},\quad G = \begin{bmatrix}m_2l_2gc_{12} + (m_1+m_2)l_1gc_1\\ m_2l_2gc_{12}\end{bmatrix}.\]
              <p>The arm is at \(\Theta = (0^\circ, 90^\circ)\) (link 1 horizontal, link 2 pointing up), with \(\dot\Theta = (1, 0)\) rad/s and \(\ddot\Theta = 0\).</p>
              <p>(a) Compute \(V\), \(G\) and \(\tau\).</p>
              <p>(b) Joint 2 is not moving and gravity gives no torque on it, yet \(\tau_2 \ne 0\). Explain physically where \(\tau_2\) comes from. What happens to it if \(\dot\theta_1\) doubles?</p>
              <p>(c) Which term is a centrifugal term and which is a Coriolis term? Why does \(G_1\) dominate here?</p>`)
            },
            {
              t: '(a) 값 대입',
              do(S) { scene(S, 0); },
              tex: R`s_2 = 1,\ c_2 = 0,\ c_1 = 1,\ c_{12} = 0:\quad V = ${cv(r1.V, 2)},\quad G = \begin{bmatrix}0 + 3\cdot1\cdot9.81\\ 0\end{bmatrix} = ${cv(r1.G, 2)},\quad \tau = V + G = ${cv([r1.V[0] + r1.G[0], r1.V[1] + r1.G[1]], 2)}\ \text{N·m}`,
              html: R`<p>\(\ddot\Theta = 0\)이므로 \(M\ddot\Theta\) 항은 사라지고, \(\dot\theta_2 = 0\)이므로 \(V_1\)의 두 항도 0입니다.</p>`
            },
            {
              t: '(b) τ₂는 원심력을 붙잡는 토크',
              do(S) { scene(S, 1); window.DYNVIZ.forceViz(S, window.DYNVIZ.ne2([0, PI2], qd, [0, 0], { m1, m2, l1, l2, g }), { m1, m2, l1, l2, g }, { show: ['tau'], c2: 'Tp', kt: 30 }); },
              tex: R`\tau_2 = m_2l_1l_2s_2\dot\theta_1^2 = 1\cdot1\cdot0.8\cdot1\cdot1^2 = 0.8\ \text{N·m}\qquad(\dot\theta_1 \times 2\ \Rightarrow\ \tau_2 \times 4)`,
              html: R`<p>관절 1이 돌면 질량 \(m_2\)는 관절 1을 중심으로 원운동을 하므로 바깥쪽(관절 1에서 멀어지는 방향)으로 당겨집니다. 링크 2가 세로로 서 있으면 이 힘이 관절 2를 축으로 링크 2를 쓰러뜨리려 하고, 관절 2 모터가 이를 붙잡아야 합니다(빨간 화살표).</p>
              <p>원심력은 속도의 <b>제곱</b>에 비례하므로 \(\dot\theta_1\)이 2배면 4배가 됩니다. 빠른 로봇에서 \(V\) 항을 무시할 수 없는 이유입니다.</p>`
            },
            {
              t: '(c) 항의 이름과 중력이 큰 이유',
              do(S) { scene(S, 1); window.DYNVIZ.forceViz(S, window.DYNVIZ.ne2([0, PI2], qd, [0, 0], { m1, m2, l1, l2, g }), { m1, m2, l1, l2, g }, { show: ['w', 'f', 'tau'], c2: 'Tp', k: 0.02, kt: 6 }); },
              tex: R`\underbrace{\dot\theta_i^2}_{\text{원심력}}\qquad \underbrace{\dot\theta_1\dot\theta_2}_{\text{코리올리}}\qquad G_1 = (m_1+m_2)l_1g = 29.43\ \text{N·m}`,
              html: R`${ls([R`\(\dot\theta_i^2\) 항(같은 관절 속도의 제곱): 원심력`, R`\(\dot\theta_1\dot\theta_2\) 항(서로 다른 관절 속도의 곱): 코리올리 힘. 6.2절의 \(2\Omega\times v\)에서 옴`, R`\(G_1\): 링크 1이 수평이라 두 질량 모두 관절 1에서 \(l_1\)만큼 수평으로 떨어져 있어 중력의 지렛대 팔이 최대. 느린 동작에서는 토크의 대부분이 중력을 버티는 데 쓰임`])}`
            }
          ]
        };
      }
    });
  }

  /* ===== E15 · Ch6: Lagrangian RP — what the prismatic actuator feels ===== */
  {
    const m2 = 1, g = 9.81, d2 = 0.5, w = 2;
    const f2 = (t1, dd2) => m2 * dd2 - m2 * d2 * w * w + m2 * g * s(t1);
    const base = rx(90), DS = 2.2;
    sec({
      id: 'e-ch6-3', group: 'practice', ref: '강의 6 · 라그랑주 (RP 팔)', title: '예상 15 · RP 팔: 늘어나는 관절이 느끼는 힘 (시험 범위 아님)',
      view: { pos: [0.6, -5.0, 1.2], target: [0.6, 0, 0.6] }, grid: [3, 0.5], scale: 0.7, fsize: 1,
      build() {
        const scene = (S, t1, F) => { wipe(S); const T1 = mul(base, rz(t1)); fr(S, 'F0', base, { label: '0', size: 0.6 }); fr(S, 'F1', T1, { hidden: true }); body(S, 'hub', 'F1', 'cyl', [0.1, 0.18], [0, 0, 0], { c: 'j1' }); body(S, 'rod', 'F1', 'box', [d2 * DS, 0.07, 0.07], [d2 * DS / 2, 0, 0], { c: 'j2' }); body(S, 'm2', 'F1', 'sph', [0.09], [d2 * DS, 0, 0], { c: 'warn' }); if (F != null && Math.abs(F) > 0.05) vec(S, 'f2', { f: 'F1', p: [d2 * DS, 0, 0] }, { f: 'F1', p: [d2 * DS + F * 0.08, 0, 0] }, { c: 'k', label: `f₂ = ${f(F, 2)} N`, w: 1.1 }); };
        return {
          answers: [{ label: R`\(f_2\ (\theta_1 = 0)\)`, val: f2(0, 0), unit: 'N', tol: 0.01, dp: 2 }, { label: R`\(f_2\ (\theta_1 = 90^\circ)\)`, val: f2(90, 0), unit: 'N', tol: 0.01, dp: 2 }],
          init(S) { scene(S, 0, null); },
          steps: [
            {
              t: '문제',
              html: head(15, 'Lecture 6 type', 20, R`<p>For the RP arm of the lecture example, link 2 (mass \(m_2 = 1\) kg) has its center of mass at the variable distance \(d_2\) from joint 1. Gravity acts along \(-\hat Y_0\), and \(\theta_1\) is measured from the horizontal.</p>
              <p>(a) Write the kinetic and potential energy of link 2 and derive the equation for the prismatic force \(f_2\) using Lagrange's equation.</p>
              <p>(b) The arm spins at \(\dot\theta_1 = 2\) rad/s with \(d_2 = 0.5\) m held constant (\(\dot d_2 = \ddot d_2 = 0\)). Find \(f_2\) at \(\theta_1 = 0^\circ\) and at \(\theta_1 = 90^\circ\). Interpret the sign of each.</p>
              <p>(c) From \(\tau_1\), explain why extending \(d_2\) makes joint 1 harder to accelerate.</p>`)
            },
            {
              t: '(a) 에너지에서 운동 방정식으로',
              tex: R`\begin{aligned}k_2 &= \tfrac12m_2(d_2^2\dot\theta_1^2 + \dot d_2^2) + \tfrac12I_{zz2}\dot\theta_1^2,\qquad u_2 = m_2g\,d_2s_1 + \text{const}\\ \frac{d}{dt}\frac{\partial k_2}{\partial\dot d_2} &= m_2\ddot d_2,\quad \frac{\partial k_2}{\partial d_2} = m_2d_2\dot\theta_1^2,\quad \frac{\partial u_2}{\partial d_2} = m_2g\,s_1\\ f_2 &= m_2\ddot d_2 - m_2d_2\dot\theta_1^2 + m_2g\,s_1\end{aligned}`,
              html: R`<p>힘의 평형을 따로 세우지 않아도, 에너지를 \(d_2\)로 미분하는 것만으로 "가속에 드는 힘 − 원심력 + 중력"이 나옵니다.</p>`
            },
            {
              t: '(b) 수평일 때: 원심력을 당겨서 붙잡는다',
              do(S) { scene(S, 0, f2(0, 0)); },
              tex: R`\theta_1 = 0^\circ:\ f_2 = 0 - 1\cdot0.5\cdot2^2 + 1\cdot9.81\cdot0 = ${f(f2(0, 0), 2)}\ \text{N}`,
              html: R`<p>음수 = 안쪽으로 <b>당기는</b> 힘입니다. 돌고 있는 질량은 바깥으로 날아가려 하므로(원심력 \(m_2d_2\dot\theta_1^2 = 2\) N), 길이를 유지하려면 직동 관절이 그만큼 당겨 줘야 합니다. 돌리는 줄 끝의 돌멩이를 손이 당기는 것과 같습니다.</p>`
            },
            {
              t: '(b) 수직일 때: 중력이 더해진다',
              do(S) { scene(S, 90, f2(90, 0)); },
              tex: R`\theta_1 = 90^\circ:\ f_2 = 0 - 2 + 1\cdot9.81\cdot1 = ${f(f2(90, 0), 2)}\ \text{N}`,
              html: R`<p>팔이 위를 향하면 중력(9.81 N)이 막대를 아래로, 즉 관절 쪽으로 누릅니다. 원심력이 그중 2 N을 덜어 주어 직동 관절은 위로 7.81 N을 <b>밀어</b> 버팁니다. 같은 속도라도 자세에 따라 필요한 힘의 방향까지 바뀝니다.</p>`
            },
            {
              t: '(c) 늘이면 돌리기 무거워진다',
              tex: R`\tau_1 = \left(m_1l_1^2 + I_{zz1} + I_{zz2} + m_2d_2^2\right)\ddot\theta_1 + 2m_2d_2\dot d_2\dot\theta_1 + (m_1l_1 + m_2d_2)g\,c_1`,
              html: R`<p>\(\ddot\theta_1\) 앞의 계수(질량 행렬 \(M_{11}\))에 \(m_2d_2^2\)이 있어, 막대를 늘일수록 거리의 제곱으로 관성이 커집니다. 피겨 선수가 팔을 펴면 회전이 느려지는 것과 같은 원리입니다. 또 늘이는 동안(\(\dot d_2 \ne 0\))에는 코리올리 항 \(2m_2d_2\dot d_2\dot\theta_1\)이 관절 1을 거스르는 토크로 나타납니다.</p>`
            }
          ]
        };
      }
    });
  }

  window.COURSE.chapters.push({ id: 'expect', title: '예상 시험 문제 (과제형)', short: '📌 예상 문제', sections });
})();
