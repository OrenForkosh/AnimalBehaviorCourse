/*
  Learning by numbers — step-by-step models of learning
  - Habituation (Aplysia): reflex → memory → saturating memory → forgetting
  - Classical conditioning (Pavlov): expectation → prediction error → Rescorla–Wagner rule → two stimuli
  Each model is built in four steps that follow the lecture slides; every step adds one term.
  Time is discrete. The strips under the plot are the protocol (click to edit); the plot
  shows what the model does with it, one time step at a time.
  Deep link: learning.html?model=hab|rw&level=1..4&preset=<id>&t=<n|all>
*/

(function () {
  const I18N = window.i18n;
  I18N.add({
    'Animal Behavior — Learning by numbers': 'התנהגות בעלי חיים — למידה במספרים',
    'Learning by numbers': 'למידה במספרים',
    'Model selector': 'בחירת מודל',
    'Model step': 'שלב במודל',
    'Habituation': 'הביטואציה',
    'Classical conditioning': 'התניה קלאסית',
    'Protocol': 'פרוטוקול',
    'Stimulus and response over time': 'גירוי ותגובה לאורך זמן',
    'Reset': 'איפוס',
    'Back': 'אחורה',
    'Show all': 'הצגת הכול',
    'Back to the start (R)': 'חזרה להתחלה (R)',
    'One step back (←)': 'צעד אחד אחורה (←)',
    'Advance one step (→)': 'התקדמות בצעד אחד (→)',
    'Play the protocol (Space)': 'הרצת הפרוטוקול (רווח)',
    'Jump to the end (E)': 'קפיצה לסוף (E)',
    'Do it by hand': 'הפעלה ידנית',
    'This step': 'הצעד הנוכחי',
    'Time steps': 'צעדי זמן',
    'Settings': 'הגדרות',
    'Pin curves': 'נעיצת העקומות',
    'Unpin curves': 'הסרת העקומות הנעוצות',
    'Defaults': 'ברירות מחדל',
    'Keep the current curves in the background for comparison': 'השארת העקומות הנוכחיות ברקע לצורך השוואה',
    'Restore the default parameters': 'שחזור פרמטרי ברירת המחדל',
    'Step table': 'טבלת הצעדים',
    // Level titles and captions: habituation
    'No memory': 'ללא זיכרון',
    'Memory': 'זיכרון',
    'Saturating memory': 'זיכרון עם רוויה',
    'Forgetting': 'שכחה',
    'A reflex: the same response to every stimulus. Nothing is learned.': 'רפלקס: אותה תגובה לכל גירוי. דבר אינו נלמד.',
    'Every stimulus adds Δm to the memory, and the response shrinks. But the memory grows without limit.': 'כל גירוי מוסיף Δm לזיכרון, והתגובה קטנה. אבל הזיכרון גדל ללא גבול.',
    'The memory approaches 1 in ever smaller steps; τh sets how fast. But it never comes back down.': 'הזיכרון מתקרב ל־1 בצעדים הולכים וקטנים; τh קובע באיזה קצב. אבל הוא לעולם אינו יורד בחזרה.',
    'Without stimulation the memory decays with time constant τf, and the response recovers.': 'ללא גירוי הזיכרון דועך בקבוע זמן τf, והתגובה מתאוששת.',
    // Level titles and captions: classical conditioning
    'Expectation': 'ציפייה',
    'Prediction error': 'שגיאת ניבוי',
    'Learning rule': 'כלל הלמידה',
    'Two stimuli': 'שני גירויים',
    'The expected reward is the weight of the stimulus. The weight is fixed, so nothing is learned yet.': 'התגמול הצפוי הוא המשקל של הגירוי. המשקל קבוע, ולכן עדיין לא נלמד דבר.',
    'Surprise: the reward that arrived minus the reward that was expected.': 'הפתעה: התגמול שהתקבל פחות התגמול שהיה צפוי.',
    'Rescorla–Wagner: the weight moves by a fraction ε of the surprise, and only when the stimulus is present.': 'רסקורלה–וגנר: המשקל משתנה בשיעור ε מההפתעה, ורק כשהגירוי נוכח.',
    'Stimuli share one prediction error. A stimulus that adds no surprise learns nothing (blocking).': 'הגירויים חולקים שגיאת ניבוי אחת. גירוי שאינו מוסיף הפתעה אינו לומד דבר (חסימה).',
    // Equation labels
    'Expected reward': 'תגמול צפוי',
    'Weight': 'משקל',
    'Stimulus (1 or 0)': 'גירוי (1 או 0)',
    'Actual reward': 'תגמול בפועל',
    'Learning rate': 'קצב למידה',
    'if': 'אם',
    // Protocols
    'Custom': 'מותאם אישית',
    'Every other step': 'כל צעד שני',
    'Every step': 'בכל צעד',
    'Habituate, rest, test': 'הביטואציה, מנוחה, מבחן',
    'Irregular': 'לא סדיר',
    'Empty (by hand)': 'ריק (הפעלה ידנית)',
    'Acquisition': 'רכישה',
    'Acquisition, then extinction': 'רכישה ואז הכחדה',
    'Partial reinforcement (50%)': 'חיזוק חלקי (50%)',
    'Unpaired (food without bell)': 'ללא צימוד (אוכל בלי פעמון)',
    'Blocking': 'חסימה',
    'Overshadowing': 'האפלה',
    // Strips, legend, axes
    'Stimulus': 'גירוי',
    'Bell': 'פעמון',
    'Light': 'אור',
    'Food': 'אוכל',
    'Time': 'זמן',
    'Response F': 'תגובה F',
    'Memory m': 'זיכרון m',
    'Expected reward V': 'תגמול צפוי V',
    'Weight w': 'משקל w',
    'Weight of the bell': 'משקל הפעמון',
    'Weight of the light': 'משקל האור',
    'Prediction error δ': 'שגיאת ניבוי δ',
    'Pinned': 'נעוץ',
    // Quick actions
    'Stimulate': 'מתן גירוי',
    'Wait': 'המתנה',
    'Bell + food': 'פעמון + אוכל',
    'Bell only': 'פעמון בלבד',
    'Food only': 'אוכל בלבד',
    'Nothing': 'כלום',
    'Bell + light + food': 'פעמון + אור + אוכל',
    'Light only': 'אור בלבד',
    // Parameters
    'Memory step Δm:': 'תוספת זיכרון Δm:',
    'Habituation time constant τh:': 'קבוע זמן ההביטואציה τh:',
    'Forgetting time constant τf:': 'קבוע זמן השכחה τf:',
    'Weight w:': 'משקל w:',
    'Initial weight w:': 'משקל התחלתי w:',
    'Learning rate ε:': 'קצב למידה ε:',
    // Worked step
    'Press Step, or do it by hand with the buttons under the plot.': 'לחצו על "צעד", או הפעילו ידנית בעזרת הכפתורים שמתחת לגרף.',
    'no stimulus': 'אין גירוי',
    'nothing happens': 'לא קורה דבר',
    'Response': 'תגובה',
    'Expected': 'צפוי',
    'Error': 'שגיאה',
    'unchanged': 'ללא שינוי',
    'Gill withdrawal': 'נסיגת הזים',
    'Salivation': 'ריור',
    'not run yet': 'עדיין לא הורץ',
  });
  const t = (s) => I18N.t(s);

  // ---------- Colors (validated against the dark plot surface) ----------
  const C = {
    response: '#00a888',  // response F / expectation V  (bars)
    memory: '#eb6263',    // memory m / weight of stimulus A  (line)
    weightB: '#338ced',   // weight of stimulus B  (line)
    delta: '#9887ef',     // prediction error  (bars, own panel)
    ink: '#e7ebf2',
    muted: '#a9b1c6',
    grid: '#1c2231',
    axis: '#39415a',
    surface: '#0f121a',
  };

  // ---------- Model definitions ----------
  const fill = (T, fn) => Array.from({ length: T }, (_, i) => (fn(i) ? 1 : 0));
  // Small seeded generator so "partial reinforcement" looks the same every time it is selected
  function seeded(seed) {
    let s = seed >>> 0;
    return () => { s = (s * 1664525 + 1013904223) >>> 0; return s / 4294967296; };
  }

  const MODELS = {
    hab: {
      levels: [
        { title: 'No memory', caption: 'A reflex: the same response to every stimulus. Nothing is learned.' },
        { title: 'Memory', caption: 'Every stimulus adds Δm to the memory, and the response shrinks. But the memory grows without limit.' },
        { title: 'Saturating memory', caption: 'The memory approaches 1 in ever smaller steps; τh sets how fast. But it never comes back down.' },
        { title: 'Forgetting', caption: 'Without stimulation the memory decays with time constant τf, and the response recovers.' },
      ],
      rows: () => [{ key: 'a', label: 'Stimulus', color: C.memory }],
      presets: [
        { id: 'regular', label: 'Every other step', make: (T) => ({ a: fill(T, (i) => i % 2 === 0) }) },
        { id: 'every', label: 'Every step', make: (T) => ({ a: fill(T, () => true) }) },
        { id: 'rest', label: 'Habituate, rest, test', make: (T) => {
          const on = Math.round(T * 0.3), test = Math.round(T * 0.8);
          return { a: fill(T, (i) => i < on || (i >= test && i < test + 4)) };
        } },
        { id: 'irregular', label: 'Irregular', make: (T) => {
          const at = [1, 3, 7, 8, 9, 18, 30, 31].map((x) => Math.round((x * T) / 40));
          return { a: fill(T, (i) => at.includes(i)) };
        } },
        { id: 'empty', label: 'Empty (by hand)', make: (T) => ({ a: fill(T, () => false) }) },
      ],
      params: [
        { key: 'dm', label: 'Memory step Δm:', min: 0.05, max: 0.5, step: 0.05, def: 0.2, digits: 2, levels: [2] },
        { key: 'tauH', label: 'Habituation time constant τh:', min: 1, max: 20, step: 1, def: 5, digits: 0, levels: [3, 4] },
        { key: 'tauF', label: 'Forgetting time constant τf:', min: 2, max: 60, step: 1, def: 20, digits: 0, levels: [4] },
      ],
      quick: () => [
        { label: 'Stimulate', code: 'KeyS', set: { a: 1 } },
        { label: 'Wait', code: 'KeyW', set: { a: 0 } },
      ],
    },
    rw: {
      levels: [
        { title: 'Expectation', caption: 'The expected reward is the weight of the stimulus. The weight is fixed, so nothing is learned yet.' },
        { title: 'Prediction error', caption: 'Surprise: the reward that arrived minus the reward that was expected.' },
        { title: 'Learning rule', caption: 'Rescorla–Wagner: the weight moves by a fraction ε of the surprise, and only when the stimulus is present.' },
        { title: 'Two stimuli', caption: 'Stimuli share one prediction error. A stimulus that adds no surprise learns nothing (blocking).' },
      ],
      rows: (level) => (level === 4
        ? [{ key: 'a', label: 'Bell', color: C.memory }, { key: 'b', label: 'Light', color: C.weightB }, { key: 'r', label: 'Food', color: C.ink }]
        : [{ key: 'a', label: 'Bell', color: C.memory }, { key: 'r', label: 'Food', color: C.ink }]),
      presets: [
        { id: 'acq', label: 'Acquisition', make: (T) => ({ a: fill(T, () => true), r: fill(T, () => true) }) },
        { id: 'ext', label: 'Acquisition, then extinction', make: (T) => ({ a: fill(T, () => true), r: fill(T, (i) => i < T / 2) }) },
        { id: 'partial', label: 'Partial reinforcement (50%)', make: (T) => {
          const rnd = seeded(7);
          return { a: fill(T, () => true), r: fill(T, () => rnd() < 0.5) };
        } },
        { id: 'unpaired', label: 'Unpaired (food without bell)', make: (T) => ({ a: fill(T, (i) => i % 2 === 0), r: fill(T, (i) => i % 2 === 1) }) },
        { id: 'blocking', label: 'Blocking', levels: [4], make: (T) => {
          const p1 = Math.round(T * 0.4), p2 = Math.round(T * 0.8), p3 = p2 + Math.floor((T - p2) / 2);
          return {
            a: fill(T, (i) => i < p2 || i >= p3),
            b: fill(T, (i) => i >= p1 && i < p3),
            r: fill(T, (i) => i < p2),
          };
        } },
        { id: 'overshadow', label: 'Overshadowing', levels: [4], make: (T) => {
          const p2 = Math.round(T * 0.8), p3 = p2 + Math.floor((T - p2) / 2);
          return {
            a: fill(T, (i) => i < p2 || i >= p3),
            b: fill(T, (i) => i < p3),
            r: fill(T, (i) => i < p2),
          };
        } },
        { id: 'empty', label: 'Empty (by hand)', make: (T) => ({ a: fill(T, () => false), r: fill(T, () => false) }) },
      ],
      params: [
        { key: 'wFix', label: 'Weight w:', min: 0, max: 1, step: 0.05, def: 0.5, digits: 2, levels: [1, 2] },
        { key: 'w0', label: 'Initial weight w:', min: 0, max: 1, step: 0.05, def: 0, digits: 2, levels: [3, 4] },
        { key: 'eps', label: 'Learning rate ε:', min: 0.05, max: 1, step: 0.05, def: 0.2, digits: 2, levels: [3, 4] },
      ],
      quick: (level) => (level === 4
        ? [
          { label: 'Bell + food', code: 'KeyP', set: { a: 1, b: 0, r: 1 } },
          { label: 'Bell + light + food', code: 'KeyL', set: { a: 1, b: 1, r: 1 } },
          { label: 'Bell only', code: 'KeyB', set: { a: 1, b: 0, r: 0 } },
          { label: 'Light only', code: 'KeyO', set: { a: 0, b: 1, r: 0 } },
          { label: 'Nothing', code: 'KeyN', set: { a: 0, b: 0, r: 0 } },
        ]
        : [
          { label: 'Bell + food', code: 'KeyP', set: { a: 1, r: 1 } },
          { label: 'Bell only', code: 'KeyB', set: { a: 1, r: 0 } },
          { label: 'Food only', code: 'KeyF', set: { a: 0, r: 1 } },
          { label: 'Nothing', code: 'KeyN', set: { a: 0, r: 0 } },
        ]),
    },
  };

  // ---------- State (one per model, so switching tabs keeps your place) ----------
  function freshState(model) {
    const def = MODELS[model];
    const params = {};
    def.params.forEach((p) => { params[p.key] = p.def; });
    const st = { model, level: 1, T: 40, t: 0, preset: def.presets[0].id, sched: null, params, pin: null };
    st.sched = normalize(def.presets[0].make(st.T), st.T);
    return st;
  }
  function normalize(sched, T) {
    const out = {};
    ['a', 'b', 'r'].forEach((k) => {
      const src = sched[k] || [];
      out[k] = Array.from({ length: T }, (_, i) => (src[i] ? 1 : 0));
    });
    return out;
  }
  const store = { hab: freshState('hab'), rw: freshState('rw') };
  let S = store.hab;
  let running = false;
  let runTimer = null;
  let hoverSlot = -1;

  // ---------- The models ----------
  function simulate(st) {
    const out = [];
    const L = st.level, p = st.params;
    if (st.model === 'hab') {
      let m = 0;
      for (let i = 0; i < st.T; i++) {
        const s = st.sched.a[i] ? 1 : 0;
        const m0 = m;
        let F;
        if (L === 1) F = s;
        else if (L < 4) F = s ? Math.max(1 - m, 0) : 0;
        else F = s ? 1 - m : 0;
        if (L === 2 && s) m = m + p.dm;
        if (L >= 3 && s) m = m + (1 - m) / p.tauH;
        if (L === 4 && !s) m = m - m / p.tauF;
        out.push({ s, m0, F, m1: m });
      }
    } else {
      let wA = L <= 2 ? p.wFix : p.w0;
      let wB = 0;
      for (let i = 0; i < st.T; i++) {
        const sA = st.sched.a[i] ? 1 : 0;
        const sB = L === 4 && st.sched.b[i] ? 1 : 0;
        const r = st.sched.r[i] ? 1 : 0;
        const wA0 = wA, wB0 = wB;
        const V = wA * sA + wB * sB;
        const d = r - V;
        if (L >= 3) {
          if (sA) wA += p.eps * d;
          if (sB) wB += p.eps * d;
        }
        out.push({ sA, sB, r, V, d, wA0, wB0, wA1: wA, wB1: wB });
      }
    }
    return out;
  }
  let data = simulate(S);

  // ---------- Small helpers ----------
  const $ = (id) => document.getElementById(id);
  const els = {
    tabHab: $('tabHab'), tabRw: $('tabRw'), levelBar: $('levelBar'), legend: $('legend'), preset: $('preset'),
    wrap: $('chartWrap'), canvas: $('chart'), tip: $('tip'), resetBtn: $('resetBtn'), backBtn: $('backBtn'),
    stepBtn: $('stepBtn'), runBtn: $('runBtn'), endBtn: $('endBtn'), quick: $('quick'), clock: $('clock'),
    levelTitle: $('levelTitle'), equations: $('equations'), levelCaption: $('levelCaption'), work: $('work'),
    params: $('params'), speed: $('speed'), speedValue: $('speedValue'), steps: $('steps'), pinBtn: $('pinBtn'),
    defaultsBtn: $('defaultsBtn'), tableDetails: $('tableDetails'), table: $('stepTable'),
  };
  const ctx = els.canvas.getContext('2d');
  function el(tag, cls, text) {
    const n = document.createElement(tag);
    if (cls) n.className = cls;
    if (text != null) n.textContent = text;
    return n;
  }
  // Up to three decimals, without trailing zeros
  function fmt(x) {
    if (!isFinite(x)) return String(x);
    let s = (Math.round(x * 1000) / 1000).toFixed(3).replace(/\.?0+$/, '');
    if (s === '-0') s = '0';
    return s.replace('-', '−');
  }
  const sub = (base, s) => `${base}<sub>${s}</sub>`;

  // ---------- Equations (static markup; follows the notation of the slides) ----------
  function piecewise(lhs, cases) {
    const rows = cases.map((c) => (
      `<span class="case${c.isNew ? ' new' : ''}"><span class="expr">${c.expr}</span><span class="cond">${c.cond}</span></span>`
    )).join('');
    return `<div class="eq"><span class="lhs">${lhs}</span><span class="cases">${rows}</span></div>`;
  }
  function labelled(terms, isNew) {
    const body = terms.map((x) => {
      if (typeof x === 'string') return `<span class="op">${x}</span>`;
      return `<span class="term"><span class="sym">${x.sym}</span>${x.label ? `<span class="lbl">${t(x.label)}</span>` : ''}</span>`;
    }).join('');
    return `<div class="eq terms${isNew ? ' new' : ''}">${body}</div>`;
  }
  function equationsHtml(model, L) {
    const m = '<span class="mem">m<sub>t</sub></span>';
    const m1 = '<span class="mem">m<sub>t+1</sub></span>';
    const st = sub('s', 't');
    const iff = (v) => `${t('if')} ${st} = ${v}`;
    if (model === 'hab') {
      if (L === 1) {
        return piecewise(`F(${st}) =`, [
          { expr: '1', cond: iff(1) },
          { expr: '0', cond: iff(0) },
        ]);
      }
      const F = piecewise(`F(${st}; ${m}) =`, [
        { expr: L === 4 ? `1 − ${m}` : `max(1 − ${m}, 0)`, cond: iff(1), isNew: L === 2 },
        { expr: '0', cond: iff(0) },
      ]);
      const tauH = `<span class="frac">1/τ<sub>h</sub></span>`;
      const tauF = `<span class="frac">1/τ<sub>f</sub></span>`;
      const cases = [];
      if (L === 2) cases.push({ expr: `${m} + Δm`, cond: iff(1), isNew: true });
      if (L >= 3) cases.push({ expr: `${m} + ${tauH} (1 − ${m})`, cond: iff(1), isNew: L === 3 });
      if (L === 4) cases.push({ expr: `${m} − ${tauF} ${m}`, cond: iff(0), isNew: true });
      return F + piecewise(`${m1} =`, cases);
    }
    const w = '<span class="mem">w</span>';
    if (L < 4) {
      let html = labelled([
        { sym: sub('V', 't'), label: 'Expected reward' }, '=',
        { sym: w, label: 'Weight' },
        { sym: st, label: 'Stimulus (1 or 0)' },
      ], L === 1);
      if (L >= 2) {
        html += labelled([
          { sym: sub('δ', 't'), label: 'Prediction error' }, '=',
          { sym: sub('r', 't'), label: 'Actual reward' }, '−',
          { sym: sub('V', 't'), label: 'Expected reward' },
        ], L === 2);
      }
      if (L >= 3) {
        html += labelled([
          { sym: w }, '←', { sym: w }, '+',
          { sym: 'ε', label: 'Learning rate' },
          { sym: sub('δ', 't'), label: 'Prediction error' },
          { sym: `<span class="cond">${iff(1)}</span>` },
        ], L === 3);
      }
      return html;
    }
    const wA = '<span class="mem">w<sub>A</sub></span>';
    const wB = '<span class="mem b">w<sub>B</sub></span>';
    return labelled([
      { sym: sub('V', 't'), label: 'Expected reward' }, '=',
      { sym: `${wA} s<sub>A</sub>`, label: 'Bell' }, '+',
      { sym: `${wB} s<sub>B</sub>`, label: 'Light' },
    ], true)
      + labelled([
        { sym: sub('δ', 't'), label: 'Prediction error' }, '=',
        { sym: sub('r', 't'), label: 'Actual reward' }, '−',
        { sym: sub('V', 't'), label: 'Expected reward' },
      ])
      + labelled([
        { sym: wA }, '←', { sym: wA }, '+', { sym: `ε ${sub('δ', 't')}` },
        { sym: `<span class="cond">${t('if')} s<sub>A</sub> = 1</span>` },
      ])
      + labelled([
        { sym: wB }, '←', { sym: wB }, '+', { sym: `ε ${sub('δ', 't')}` },
        { sym: `<span class="cond">${t('if')} s<sub>B</sub> = 1</span>` },
      ], true);
  }

  // ---------- Worked calculation for the last completed step ----------
  function workLine(key, html, swatch) {
    const row = el('div', 'work-line');
    const k = el('span', 'k');
    if (swatch) { const sw = el('i', 'sw'); sw.style.background = swatch; k.appendChild(sw); }
    k.appendChild(document.createTextNode(t(key)));
    const v = el('span', 'v');
    v.dir = 'ltr';
    v.innerHTML = html; // numbers and fixed symbols only
    row.append(k, v);
    return row;
  }
  function renderWork() {
    const box = els.work;
    box.textContent = '';
    if (S.t === 0) {
      box.appendChild(el('p', 'work-empty', t('Press Step, or do it by hand with the buttons under the plot.')));
      return;
    }
    const i = S.t - 1, d = data[i], L = S.level, p = S.params;
    const head = el('div', 'work-head');
    const tt = el('span', 'work-t', `t = ${i + 1}`);
    tt.dir = 'ltr';
    head.appendChild(tt);
    const b = (x) => `<b>${x}</b>`;
    let gauge, gaugeLabel;
    if (S.model === 'hab') {
      head.appendChild(el('span', 'work-what', d.s ? `${t('Stimulus').toLowerCase()} (s = 1)` : `${t('no stimulus')} (s = 0)`));
      box.appendChild(head);
      const m = fmt(d.m0);
      let f;
      if (!d.s) f = `F = ${b(0)}`;
      else if (L === 1) f = `F = ${b(1)}`;
      else if (L < 4) f = `F = max(1 − m, 0) = max(1 − ${m}, 0) = ${b(fmt(d.F))}`;
      else f = `F = 1 − m = 1 − ${m} = ${b(fmt(d.F))}`;
      box.appendChild(workLine('Response', f, C.response));
      if (L >= 2) {
        let mm;
        if (d.s && L === 2) mm = `m ← m + Δm = ${m} + ${fmt(p.dm)} = ${b(fmt(d.m1))}`;
        else if (d.s) mm = `m ← m + (1/τ<sub>h</sub>)(1 − m) = ${m} + (1/${fmt(p.tauH)})(1 − ${m}) = ${b(fmt(d.m1))}`;
        else if (L === 4) mm = `m ← m − (1/τ<sub>f</sub>) m = ${m} − (1/${fmt(p.tauF)}) ${m} = ${b(fmt(d.m1))}`;
        else mm = `m = ${b(m)} <span class="note">(${t('unchanged')})</span>`;
        box.appendChild(workLine('Memory', mm, C.memory));
      }
      gauge = d.F; gaugeLabel = 'Gill withdrawal';
    } else {
      const what = [];
      if (d.sA) what.push(t('Bell').toLowerCase());
      if (d.sB) what.push(t('Light').toLowerCase());
      if (d.r) what.push(t('Food').toLowerCase());
      head.appendChild(el('span', 'work-what', what.length ? what.join(' + ') : t('nothing happens')));
      box.appendChild(head);
      if (L < 4) {
        const w = fmt(d.wA0);
        box.appendChild(workLine('Expected', `V = w · s = ${w} × ${d.sA} = ${b(fmt(d.V))}`, C.response));
        if (L >= 2) box.appendChild(workLine('Error', `δ = r − V = ${d.r} − ${fmt(d.V)} = ${b(fmt(d.d))}`, C.delta));
        if (L >= 3) {
          const ww = d.sA
            ? `w ← w + ε δ = ${w} + ${fmt(p.eps)} × ${fmt(d.d)} = ${b(fmt(d.wA1))}`
            : `s = 0 → w = ${b(w)} <span class="note">(${t('unchanged')})</span>`;
          box.appendChild(workLine('Weight', ww, C.memory));
        }
      } else {
        const wa = fmt(d.wA0), wb = fmt(d.wB0);
        box.appendChild(workLine('Expected', `V = w<sub>A</sub>s<sub>A</sub> + w<sub>B</sub>s<sub>B</sub> = ${wa} × ${d.sA} + ${wb} × ${d.sB} = ${b(fmt(d.V))}`, C.response));
        box.appendChild(workLine('Error', `δ = r − V = ${d.r} − ${fmt(d.V)} = ${b(fmt(d.d))}`, C.delta));
        box.appendChild(workLine('Bell', d.sA
          ? `w<sub>A</sub> ← ${wa} + ${fmt(p.eps)} × ${fmt(d.d)} = ${b(fmt(d.wA1))}`
          : `s<sub>A</sub> = 0 → w<sub>A</sub> = ${b(wa)} <span class="note">(${t('unchanged')})</span>`, C.memory));
        box.appendChild(workLine('Light', d.sB
          ? `w<sub>B</sub> ← ${wb} + ${fmt(p.eps)} × ${fmt(d.d)} = ${b(fmt(d.wB1))}`
          : `s<sub>B</sub> = 0 → w<sub>B</sub> = ${b(wb)} <span class="note">(${t('unchanged')})</span>`, C.weightB));
      }
      gauge = d.V; gaugeLabel = 'Salivation';
    }
    // How strongly the animal responds right now
    const g = el('div', 'gauge');
    g.appendChild(el('span', 'gauge-label', t(gaugeLabel)));
    const track = el('span', 'gauge-track');
    const bar = el('span', 'gauge-fill');
    bar.style.width = `${Math.max(0, Math.min(1, gauge)) * 100}%`;
    track.appendChild(bar);
    g.appendChild(track);
    const gv = el('span', 'gauge-value', fmt(gauge));
    gv.dir = 'ltr';
    g.appendChild(gv);
    box.appendChild(g);
  }

  // ---------- Step table (the same numbers as the plot, for reading off exact values) ----------
  function renderTable() {
    if (!els.tableDetails.open) return;
    const L = S.level;
    let cols;
    if (S.model === 'hab') {
      cols = [['t', (d, i) => i + 1], ['s', (d) => d.s]];
      if (L >= 2) cols.push(['m<sub>t</sub>', (d) => fmt(d.m0)]);
      cols.push(['F', (d) => fmt(d.F)]);
      if (L >= 2) cols.push(['m<sub>t+1</sub>', (d) => fmt(d.m1)]);
    } else if (L < 4) {
      cols = [['t', (d, i) => i + 1], ['s', (d) => d.sA], ['r', (d) => d.r], ['w', (d) => fmt(d.wA0)], ['V', (d) => fmt(d.V)]];
      if (L >= 2) cols.push(['δ', (d) => fmt(d.d)]);
      if (L >= 3) cols.push(['w′', (d) => fmt(d.wA1)]);
    } else {
      cols = [['t', (d, i) => i + 1], ['s<sub>A</sub>', (d) => d.sA], ['s<sub>B</sub>', (d) => d.sB], ['r', (d) => d.r],
        ['w<sub>A</sub>', (d) => fmt(d.wA0)], ['w<sub>B</sub>', (d) => fmt(d.wB0)], ['V', (d) => fmt(d.V)], ['δ', (d) => fmt(d.d)],
        ['w<sub>A</sub>′', (d) => fmt(d.wA1)], ['w<sub>B</sub>′', (d) => fmt(d.wB1)]];
    }
    let html = `<thead><tr>${cols.map((c) => `<th>${c[0]}</th>`).join('')}</tr></thead><tbody>`;
    for (let i = 0; i < S.t; i++) {
      html += `<tr>${cols.map((c) => `<td>${c[1](data[i], i)}</td>`).join('')}</tr>`;
    }
    if (S.t === 0) html += `<tr><td colspan="${cols.length}" class="empty">—</td></tr>`;
    els.table.innerHTML = `${html}</tbody>`; // numbers and fixed symbols only
  }

  // ---------- Chart ----------
  let G = null; // geometry of the last draw, used for hit-testing
  function sizeCanvas() {
    const r = els.wrap.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const w = Math.max(320, Math.floor(r.width)), h = Math.max(260, Math.floor(r.height));
    if (els.canvas.width !== Math.round(w * dpr) || els.canvas.height !== Math.round(h * dpr)) {
      els.canvas.width = Math.round(w * dpr);
      els.canvas.height = Math.round(h * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { w, h };
  }
  function roundedBar(x, yTop, w, yBase, r) {
    // Rounded at the data end, square at the baseline; works for bars going up or down
    const h = yBase - yTop;
    const rr = Math.min(r, w / 2, Math.abs(h));
    const sgn = h >= 0 ? 1 : -1;
    ctx.beginPath();
    ctx.moveTo(x, yBase);
    ctx.lineTo(x, yTop + sgn * rr);
    ctx.quadraticCurveTo(x, yTop, x + rr, yTop);
    ctx.lineTo(x + w - rr, yTop);
    ctx.quadraticCurveTo(x + w, yTop, x + w, yTop + sgn * rr);
    ctx.lineTo(x + w, yBase);
    ctx.closePath();
  }
  function font(size, weight) { return `${weight || 500} ${size}px system-ui, -apple-system, "Segoe UI", Roboto, sans-serif`; }
  // "w" with a subscript, then " = value"; returns the width drawn
  function drawSymbolValue(x, y, base, subscript, value, align) {
    ctx.font = font(13, 700);
    const wBase = ctx.measureText(base).width;
    ctx.font = font(10, 700);
    const wSub = subscript ? ctx.measureText(subscript).width + 1 : 0;
    ctx.font = font(13, 700);
    const rest = ` = ${value}`;
    const wRest = ctx.measureText(rest).width;
    const total = wBase + wSub + wRest;
    let x0 = x;
    if (align === 'right') x0 = x - total;
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    // A surface-colored halo keeps the label readable over lines and bars
    ctx.lineWidth = 4; ctx.strokeStyle = C.surface; ctx.lineJoin = 'round';
    ctx.fillStyle = C.ink;
    ctx.font = font(13, 700);
    ctx.strokeText(base, x0, y); ctx.fillText(base, x0, y);
    if (subscript) {
      ctx.font = font(10, 700);
      ctx.strokeText(subscript, x0 + wBase + 1, y + 4); ctx.fillText(subscript, x0 + wBase + 1, y + 4);
    }
    ctx.font = font(13, 700);
    ctx.strokeText(rest, x0 + wBase + wSub, y); ctx.fillText(rest, x0 + wBase + wSub, y);
    return total;
  }

  function draw() {
    const { w: W, h: H } = sizeCanvas();
    const L = S.level, T = S.T, tNow = S.t;
    const rows = MODELS[S.model].rows(L);
    const showDelta = S.model === 'rw' && L >= 2;
    const showMem = !(S.model === 'hab' && L === 1);
    ctx.clearRect(0, 0, W, H);
    ctx.direction = 'ltr';

    // Layout: main plot, optional prediction-error panel, protocol strips, time axis
    ctx.font = font(13, 600);
    let left = 46;
    rows.forEach((r) => { left = Math.max(left, ctx.measureText(t(r.label)).width + 26); });
    const right = 92, top = 16, bottom = 26; // room on the right for the end labels of the lines
    const compact = H < 400; // small projector or laptop window
    const stripH = compact ? 22 : 28, stripGap = compact ? 4 : 6;
    const stripsH = rows.length * stripH + (rows.length - 1) * stripGap;
    const deltaH = showDelta ? Math.max(54, Math.min(120, Math.round(H * 0.2))) : 0;
    const gap = compact ? 10 : 14, deltaGap = compact ? 26 : 30; // the prediction-error panel carries its title in the gap above it
    const mainTop = top, mainBottom = H - bottom - stripsH - gap - (showDelta ? deltaH + deltaGap : 0);
    const deltaTop = mainBottom + deltaGap, deltaBottom = deltaTop + deltaH;
    const stripsTop = H - bottom - stripsH;
    const plotW = W - left - right;
    const slotW = plotW / T;
    const xc = (i) => left + (i + 0.5) * slotW;
    const yPad = 10;
    const y = (v) => mainBottom - Math.max(0, Math.min(1.06, v)) * (mainBottom - mainTop - yPad) / 1.06;
    const barW = Math.max(3, Math.min(22, slotW * 0.56));
    G = { left, right, plotW, slotW, T, rows, stripsTop, stripH, stripGap, mainTop, H, W, bottom };

    // The step that will run next
    if (tNow < T) {
      ctx.fillStyle = 'rgba(255,255,255,0.045)';
      ctx.fillRect(left + tNow * slotW, mainTop, slotW, H - bottom - mainTop);
    }

    // Main plot grid and ticks
    ctx.lineWidth = 1;
    ctx.font = font(12, 500);
    ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    [0, 0.5, 1].forEach((v) => {
      const yy = Math.round(y(v)) + 0.5;
      ctx.strokeStyle = v === 0 ? C.axis : C.grid;
      ctx.beginPath(); ctx.moveTo(left, yy); ctx.lineTo(left + plotW, yy); ctx.stroke();
      ctx.fillStyle = C.muted;
      ctx.fillText(String(v), left - 10, yy);
    });

    // Pinned curves, drawn underneath in the secondary ink
    if (S.pin) {
      const pd = S.pin.data, n = Math.min(tNow, pd.length, T);
      const val = (d) => (S.pin.model === 'hab' ? d.F : d.V);
      const act = (d) => (S.pin.model === 'hab' ? d.s : (d.sA || d.sB));
      ctx.strokeStyle = 'rgba(169,177,198,0.75)'; ctx.lineWidth = 1.5;
      for (let i = 0; i < n; i++) {
        if (!act(pd[i])) continue;
        const yy = y(val(pd[i]));
        ctx.strokeRect(Math.round(xc(i) - barW / 2) + 0.5, Math.round(yy) + 0.5, Math.round(barW), Math.max(1, Math.round(mainBottom - yy)));
      }
      if (S.pin.showMem && n > 0) {
        ctx.beginPath();
        for (let i = 0; i < n; i++) {
          const v = S.pin.model === 'hab' ? pd[i].m0 : pd[i].wA0;
          if (i === 0) ctx.moveTo(xc(i), y(v)); else ctx.lineTo(xc(i), y(v));
        }
        if (n < T && n < pd.length) ctx.lineTo(xc(n), y(S.pin.model === 'hab' ? pd[n - 1].m1 : pd[n - 1].wA1));
        ctx.stroke();
      }
    }

    // Response bars (only where a stimulus was given)
    ctx.fillStyle = C.response;
    for (let i = 0; i < tNow; i++) {
      const d = data[i];
      const active = S.model === 'hab' ? d.s : (d.sA || d.sB);
      if (!active) continue;
      const v = S.model === 'hab' ? d.F : d.V;
      const yy = y(v);
      if (mainBottom - yy < 2.5) {
        // A stimulus with no response still leaves a visible mark on the baseline
        ctx.fillRect(xc(i) - barW / 2, mainBottom - 2.5, barW, 2.5);
      } else {
        roundedBar(xc(i) - barW / 2, yy, barW, mainBottom, 4);
        ctx.fill();
      }
    }

    // Memory / weight lines: the value going into each step, plus the value after the last one
    const endLabels = [];
    function memLine(color, v0, v1, base, subscript) {
      const pts = [];
      for (let i = 0; i < tNow; i++) pts.push([xc(i), v0(data[i])]);
      let last;
      if (tNow === 0) last = [xc(0), v0(data[0])];
      else if (tNow < T) last = [xc(tNow), v1(data[tNow - 1])];
      else last = [left + plotW - 1, v1(data[T - 1])];
      pts.push(last);
      ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.lineJoin = 'round'; ctx.lineCap = 'round';
      ctx.beginPath();
      pts.forEach((p, k) => { if (k === 0) ctx.moveTo(p[0], y(p[1])); else ctx.lineTo(p[0], y(p[1])); });
      ctx.stroke();
      const lx = last[0], ly = y(last[1]);
      ctx.beginPath(); ctx.arc(lx, ly, 6.5, 0, Math.PI * 2); ctx.fillStyle = C.surface; ctx.fill();
      ctx.beginPath(); ctx.arc(lx, ly, 4.5, 0, Math.PI * 2); ctx.fillStyle = color; ctx.fill();
      endLabels.push({ x: lx, y: ly, base, subscript, value: fmt(last[1]), over: last[1] > 1.06 });
    }
    if (showMem) {
      if (S.model === 'hab') memLine(C.memory, (d) => d.m0, (d) => d.m1, 'm', '');
      else {
        memLine(C.memory, (d) => d.wA0, (d) => d.wA1, 'w', L === 4 ? 'A' : '');
        if (L === 4) memLine(C.weightB, (d) => d.wB0, (d) => d.wB1, 'w', 'B');
      }
    }
    // End labels; when two ends are close, one goes above and one below
    if (endLabels.length === 2 && Math.abs(endLabels[0].y - endLabels[1].y) < 18) {
      const up = endLabels[0].y <= endLabels[1].y ? 0 : 1;
      const gapY = 18 - Math.abs(endLabels[0].y - endLabels[1].y);
      endLabels[up].dy = -gapY / 2; endLabels[1 - up].dy = gapY / 2;
    }
    endLabels.forEach((e) => {
      let ly = e.y + (e.dy != null ? e.dy : 0);
      ly = Math.max(mainTop + 8, Math.min(mainBottom - 8, ly));
      drawSymbolValue(e.x + 11, ly, e.base, e.subscript, e.value, 'left');
    });

    // Prediction error panel
    if (showDelta) {
      const mid = (deltaTop + deltaBottom) / 2, half = (deltaBottom - deltaTop) / 2 - 4;
      ctx.lineWidth = 1;
      ctx.font = font(12, 500); ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
      [[1, '+1'], [0, '0'], [-1, '−1']].forEach(([v, lab]) => {
        const yy = Math.round(mid - v * half) + 0.5;
        ctx.strokeStyle = v === 0 ? C.axis : C.grid;
        ctx.beginPath(); ctx.moveTo(left, yy); ctx.lineTo(left + plotW, yy); ctx.stroke();
        ctx.fillStyle = C.muted; ctx.fillText(lab, left - 10, yy);
      });
      ctx.fillStyle = C.delta;
      for (let i = 0; i < tNow; i++) {
        const v = data[i].d;
        if (Math.abs(v) * half < 1) continue;
        roundedBar(xc(i) - barW / 2, mid - v * half, barW, mid, 4);
        ctx.fill();
      }
      ctx.font = font(12, 600); ctx.textAlign = 'left'; ctx.textBaseline = 'bottom';
      ctx.fillStyle = C.muted;
      ctx.fillText(t('Prediction error δ'), left, deltaTop - 3);
    }

    // Protocol strips: filled dot = delivered, ring = planned
    rows.forEach((row, k) => {
      const y0 = stripsTop + k * (stripH + stripGap);
      ctx.fillStyle = 'rgba(255,255,255,0.04)';
      ctx.beginPath();
      if (ctx.roundRect) ctx.roundRect(left, y0, plotW, stripH, 6); else ctx.rect(left, y0, plotW, stripH);
      ctx.fill();
      ctx.font = font(13, 600); ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
      ctx.fillStyle = C.muted;
      ctx.fillText(t(row.label), left - 10, y0 + stripH / 2);
      const rad = Math.max(2.5, Math.min(5.5, slotW * 0.3));
      for (let i = 0; i < T; i++) {
        if (!S.sched[row.key][i]) continue;
        ctx.beginPath(); ctx.arc(xc(i), y0 + stripH / 2, rad, 0, Math.PI * 2);
        if (i < tNow) { ctx.fillStyle = row.color; ctx.fill(); }
        else { ctx.strokeStyle = row.color; ctx.lineWidth = 1.5; ctx.globalAlpha = 0.8; ctx.stroke(); ctx.globalAlpha = 1; }
      }
    });

    // Time axis
    ctx.font = font(12, 500); ctx.textAlign = 'center'; ctx.textBaseline = 'top';
    ctx.fillStyle = C.muted;
    const every = T <= 20 ? 1 : (T <= 40 ? 5 : 10);
    for (let i = 0; i < T; i++) {
      if (i === 0 || (i + 1) % every === 0) ctx.fillText(String(i + 1), xc(i), H - bottom + 7);
    }
    ctx.textAlign = 'right';
    ctx.fillText(t('Time'), left - 10, H - bottom + 7);

    // "Now" line between what has happened and what is planned
    if (tNow > 0 && tNow < T) {
      const xx = Math.round(left + tNow * slotW) + 0.5;
      ctx.strokeStyle = 'rgba(231,235,242,0.35)'; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(xx, mainTop); ctx.lineTo(xx, H - bottom); ctx.stroke();
    }
    // Hover crosshair
    if (hoverSlot >= 0 && hoverSlot < T) {
      const xx = Math.round(xc(hoverSlot)) + 0.5;
      ctx.strokeStyle = 'rgba(231,235,242,0.55)'; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(xx, mainTop); ctx.lineTo(xx, H - bottom); ctx.stroke();
    }
  }

  // ---------- Legend ----------
  function renderLegend() {
    const L = S.level;
    const items = [];
    if (S.model === 'hab') {
      items.push(['bar', C.response, 'Response F']);
      if (L >= 2) items.push(['line', C.memory, 'Memory m']);
    } else {
      items.push(['bar', C.response, 'Expected reward V']);
      if (L < 4) items.push(['line', C.memory, 'Weight w']);
      else { items.push(['line', C.memory, 'Weight of the bell']); items.push(['line', C.weightB, 'Weight of the light']); }
      if (L >= 2) items.push(['bar', C.delta, 'Prediction error δ']);
    }
    if (S.pin) items.push(['ghost', C.muted, 'Pinned']);
    els.legend.textContent = '';
    items.forEach(([kind, color, label]) => {
      const it = el('div', 'legend-item');
      const key = el('span', `key ${kind}`);
      if (kind === 'ghost') key.style.borderColor = color; else key.style.background = color;
      it.append(key, document.createTextNode(t(label)));
      els.legend.appendChild(it);
    });
  }

  // ---------- Controls ----------
  function renderLevelBar() {
    els.levelBar.textContent = '';
    MODELS[S.model].levels.forEach((lv, k) => {
      const btn = el('button', `level-btn${S.level === k + 1 ? ' active' : ''}${S.level > k + 1 ? ' done' : ''}`);
      btn.type = 'button';
      btn.setAttribute('role', 'tab');
      btn.setAttribute('aria-selected', S.level === k + 1 ? 'true' : 'false');
      const num = el('span', 'num', String(k + 1));
      num.dir = 'ltr';
      btn.append(num, el('span', 'ttl', t(lv.title)));
      btn.addEventListener('click', () => setLevel(k + 1));
      els.levelBar.appendChild(btn);
    });
  }
  function renderPresets() {
    els.preset.textContent = '';
    const list = MODELS[S.model].presets.filter((p) => !p.levels || p.levels.includes(S.level));
    list.forEach((p) => {
      const o = el('option', null, t(p.label));
      o.value = p.id;
      els.preset.appendChild(o);
    });
    if (S.preset === 'custom' || !list.some((p) => p.id === S.preset)) {
      const o = el('option', null, t('Custom'));
      o.value = 'custom';
      els.preset.appendChild(o);
      S.preset = 'custom';
    }
    els.preset.value = S.preset;
  }
  function renderParams() {
    els.params.textContent = '';
    MODELS[S.model].params.filter((p) => p.levels.includes(S.level)).forEach((p) => {
      const g = el('div', 'control-group');
      const lab = el('label');
      lab.htmlFor = `param-${p.key}`;
      const val = el('span', 'param-value', S.params[p.key].toFixed(p.digits));
      val.dir = 'ltr';
      lab.append(document.createTextNode(`${t(p.label)} `), val);
      const inp = el('input');
      inp.type = 'range'; inp.id = `param-${p.key}`;
      inp.min = p.min; inp.max = p.max; inp.step = p.step; inp.value = S.params[p.key];
      inp.addEventListener('input', () => {
        S.params[p.key] = parseFloat(inp.value);
        val.textContent = S.params[p.key].toFixed(p.digits);
        recompute();
      });
      g.append(lab, inp);
      els.params.appendChild(g);
    });
  }
  function renderQuick() {
    els.quick.textContent = '';
    MODELS[S.model].quick(S.level).forEach((q) => {
      const btn = el('button', 'btn quick-btn');
      btn.type = 'button';
      btn.append(document.createTextNode(t(q.label)), el('kbd', null, q.code.replace('Key', '')));
      btn.addEventListener('click', () => doQuick(q));
      els.quick.appendChild(btn);
    });
  }
  function renderModelCard() {
    const lv = MODELS[S.model].levels[S.level - 1];
    els.levelTitle.textContent = `${S.level}. ${t(lv.title)}`;
    els.equations.innerHTML = equationsHtml(S.model, S.level); // static markup defined above
    els.levelCaption.textContent = t(lv.caption);
  }
  function renderClock() { els.clock.textContent = `t = ${S.t} / ${S.T}`; }

  function writeUrl() {
    try {
      const url = new URL(window.location.href);
      url.searchParams.set('model', S.model);
      url.searchParams.set('level', String(S.level));
      if (S.preset !== 'custom') url.searchParams.set('preset', S.preset); else url.searchParams.delete('preset');
      url.searchParams.delete('t');
      window.history.replaceState(null, '', url.toString());
    } catch (_) {}
  }

  // Redraw the things that change on every step
  function refresh() {
    draw();
    renderWork();
    renderClock();
    renderTable();
    els.backBtn.disabled = S.t === 0;
    els.resetBtn.disabled = S.t === 0;
    els.stepBtn.disabled = S.t >= S.T;
    els.endBtn.disabled = S.t >= S.T;
  }
  function recompute() { data = simulate(S); refresh(); }
  // Rebuild everything (model, level or language changed)
  function renderAll() {
    document.body.classList.toggle('model-hab', S.model === 'hab');
    document.body.classList.toggle('model-rw', S.model === 'rw');
    els.tabHab.classList.toggle('active', S.model === 'hab');
    els.tabRw.classList.toggle('active', S.model === 'rw');
    els.tabHab.setAttribute('aria-selected', S.model === 'hab' ? 'true' : 'false');
    els.tabRw.setAttribute('aria-selected', S.model === 'rw' ? 'true' : 'false');
    renderLevelBar(); renderPresets(); renderParams(); renderQuick(); renderModelCard(); renderLegend();
    els.steps.value = String(S.T);
    if (![...els.steps.options].some((o) => o.value === String(S.T))) {
      const o = el('option', null, String(S.T)); o.value = String(S.T); els.steps.appendChild(o); els.steps.value = String(S.T);
    }
    els.pinBtn.textContent = t(S.pin ? 'Unpin curves' : 'Pin curves');
    const lab = els.runBtn.querySelector('.label');
    if (lab) lab.textContent = t(running ? 'Pause' : 'Run');
    recompute();
    writeUrl();
  }

  function stop() {
    running = false;
    if (runTimer) { clearTimeout(runTimer); runTimer = null; }
    els.runBtn.classList.remove('running');
    const lab = els.runBtn.querySelector('.label');
    if (lab) lab.textContent = t('Run');
  }
  function tick() {
    if (!running) return;
    if (S.t >= S.T) { stop(); return; }
    S.t += 1;
    refresh();
    if (S.t >= S.T) { stop(); return; }
    runTimer = setTimeout(tick, parseInt(els.speed.value, 10) || 350);
  }
  function run() {
    if (running) { stop(); return; }
    if (S.t >= S.T) S.t = 0;
    running = true;
    els.runBtn.classList.add('running');
    const lab = els.runBtn.querySelector('.label');
    if (lab) lab.textContent = t('Pause');
    tick();
  }
  function step() { stop(); if (S.t < S.T) { S.t += 1; refresh(); } }
  function back() { stop(); if (S.t > 0) { S.t -= 1; refresh(); } }
  function reset() { stop(); S.t = 0; refresh(); }
  function showAll() { stop(); S.t = S.T; refresh(); }

  function applyPreset(id) {
    const p = MODELS[S.model].presets.find((x) => x.id === id);
    if (!p) return;
    S.preset = id;
    S.sched = normalize(p.make(S.T), S.T);
    S.t = 0;
  }
  function setModel(model) {
    if (S.model === model) return;
    stop();
    S = store[model];
    hoverSlot = -1; els.tip.hidden = true;
    renderAll();
  }
  function setLevel(level) {
    if (level < 1 || level > 4 || level === S.level) return;
    stop();
    const prev = S.level;
    S.level = level;
    if (S.model === 'rw') {
      // The two-stimulus step has its own protocols
      const current = MODELS.rw.presets.find((p) => p.id === S.preset);
      if (level === 4 && prev !== 4 && S.preset !== 'custom') applyPreset('blocking');
      else if (level !== 4 && current && current.levels) applyPreset('acq');
    }
    S.t = 0;
    renderAll();
  }
  function setSteps(T) {
    stop();
    const old = S.sched;
    S.T = T;
    const p = MODELS[S.model].presets.find((x) => x.id === S.preset);
    S.sched = p ? normalize(p.make(T), T) : normalize(old, T);
    S.t = Math.min(S.t, T);
    renderAll();
  }
  function markCustom() {
    if (S.preset === 'custom') return;
    S.preset = 'custom';
    renderPresets();
    writeUrl();
  }
  // "Do it by hand": set what happens at the next step, then run that step
  function doQuick(q) {
    stop();
    if (S.t >= S.T) {
      if (S.T >= 120) return;
      S.T += 10;
      S.sched = normalize(S.sched, S.T);
      els.steps.value = String(S.T);
      if (els.steps.value !== String(S.T)) {
        const o = el('option', null, String(S.T)); o.value = String(S.T); els.steps.appendChild(o); els.steps.value = String(S.T);
      }
    }
    Object.keys(q.set).forEach((k) => { S.sched[k][S.t] = q.set[k]; });
    markCustom();
    S.t += 1;
    recompute();
  }

  // ---------- Events ----------
  els.tabHab.addEventListener('click', () => setModel('hab'));
  els.tabRw.addEventListener('click', () => setModel('rw'));
  els.stepBtn.addEventListener('click', step);
  els.backBtn.addEventListener('click', back);
  els.resetBtn.addEventListener('click', reset);
  els.endBtn.addEventListener('click', showAll);
  els.runBtn.addEventListener('click', run);
  els.preset.addEventListener('change', () => {
    stop();
    if (els.preset.value !== 'custom') { applyPreset(els.preset.value); renderPresets(); }
    recompute();
    writeUrl();
  });
  els.steps.addEventListener('change', () => setSteps(parseInt(els.steps.value, 10) || 40));
  els.speed.addEventListener('input', () => { els.speedValue.textContent = els.speed.value; });
  els.pinBtn.addEventListener('click', () => {
    S.pin = S.pin ? null : { data: simulate(S), model: S.model, showMem: !(S.model === 'hab' && S.level === 1) };
    els.pinBtn.textContent = t(S.pin ? 'Unpin curves' : 'Pin curves');
    renderLegend();
    draw();
  });
  els.defaultsBtn.addEventListener('click', () => {
    MODELS[S.model].params.forEach((p) => { S.params[p.key] = p.def; });
    renderParams();
    recompute();
  });
  els.tableDetails.addEventListener('toggle', renderTable);

  // Pointer: hover readout everywhere, click or drag on the strips to edit the protocol
  function locate(e) {
    if (!G) return null;
    const r = els.canvas.getBoundingClientRect();
    const x = e.clientX - r.left, y = e.clientY - r.top;
    const slot = Math.floor((x - G.left) / G.slotW);
    if (slot < 0 || slot >= G.T) return { x, y, slot: -1, row: null };
    let row = null;
    G.rows.forEach((rw, k) => {
      const y0 = G.stripsTop + k * (G.stripH + G.stripGap);
      if (y >= y0 - G.stripGap / 2 && y < y0 + G.stripH + G.stripGap / 2) row = rw;
    });
    return { x, y, slot, row };
  }
  function tipRow(color, kind, name, value) {
    const row = el('div', 'tip-row');
    const key = el('span', `key ${kind}`);
    key.style.background = color;
    row.append(key, el('span', 'tip-name', name), el('b', null, value));
    return row;
  }
  function showTip(pos) {
    const i = pos.slot, L = S.level;
    const tip = els.tip;
    tip.textContent = '';
    tip.dir = I18N.lang === 'he' ? 'rtl' : 'ltr';
    const head = el('div', 'tip-head', `t = ${i + 1}`);
    head.dir = 'ltr';
    tip.appendChild(head);
    G.rows.forEach((rw) => {
      tip.appendChild(tipRow(rw.color, 'dot', t(rw.label), String(S.sched[rw.key][i] ? 1 : 0)));
    });
    if (i < S.t) {
      const d = data[i];
      if (S.model === 'hab') {
        tip.appendChild(tipRow(C.response, 'bar', t('Response F'), fmt(d.F)));
        if (L >= 2) tip.appendChild(tipRow(C.memory, 'line', t('Memory m'), `${fmt(d.m0)} → ${fmt(d.m1)}`));
      } else {
        tip.appendChild(tipRow(C.response, 'bar', t('Expected reward V'), fmt(d.V)));
        if (L >= 2) tip.appendChild(tipRow(C.delta, 'bar', t('Prediction error δ'), fmt(d.d)));
        tip.appendChild(tipRow(C.memory, 'line', t(L === 4 ? 'Weight of the bell' : 'Weight w'), `${fmt(d.wA0)} → ${fmt(d.wA1)}`));
        if (L === 4) tip.appendChild(tipRow(C.weightB, 'line', t('Weight of the light'), `${fmt(d.wB0)} → ${fmt(d.wB1)}`));
      }
    } else {
      tip.appendChild(el('div', 'tip-note', t('not run yet')));
    }
    tip.hidden = false;
    const wrapR = els.wrap.getBoundingClientRect();
    const tw = tip.offsetWidth, th = tip.offsetHeight;
    let tx = pos.x + 16, ty = pos.y - th - 12;
    if (tx + tw > wrapR.width - 6) tx = pos.x - tw - 16;
    if (ty < 6) ty = pos.y + 16;
    tip.style.left = `${Math.max(6, tx)}px`;
    tip.style.top = `${Math.max(6, Math.min(wrapR.height - th - 6, ty))}px`;
  }
  let painting = null; // { key, value }
  function paint(pos) {
    if (!painting || pos.slot < 0) return;
    if (S.sched[painting.key][pos.slot] === painting.value) return;
    S.sched[painting.key][pos.slot] = painting.value;
    markCustom();
    recompute();
  }
  els.canvas.addEventListener('pointerdown', (e) => {
    const pos = locate(e);
    if (!pos || pos.slot < 0 || !pos.row) return;
    stop();
    painting = { key: pos.row.key, value: S.sched[pos.row.key][pos.slot] ? 0 : 1 };
    try { els.canvas.setPointerCapture(e.pointerId); } catch (_) {}
    paint(pos);
  });
  els.canvas.addEventListener('pointermove', (e) => {
    const pos = locate(e);
    if (!pos) return;
    if (painting) paint(pos);
    els.canvas.style.cursor = pos.row && pos.slot >= 0 ? 'pointer' : 'default';
    const prev = hoverSlot;
    hoverSlot = pos.slot;
    if (pos.slot >= 0) showTip(pos); else els.tip.hidden = true;
    if (prev !== hoverSlot) draw();
  });
  const endPaint = () => { painting = null; };
  els.canvas.addEventListener('pointerup', endPaint);
  els.canvas.addEventListener('pointercancel', endPaint);
  els.canvas.addEventListener('pointerleave', () => {
    if (painting) return;
    hoverSlot = -1; els.tip.hidden = true; draw();
  });

  // Keyboard: e.code, so the shortcuts also work with a Hebrew keyboard layout
  document.addEventListener('keydown', (e) => {
    if (e.metaKey || e.ctrlKey || e.altKey) return;
    const tag = (e.target && e.target.tagName) || '';
    if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
    if (e.code === 'Space') {
      if (tag === 'BUTTON' || tag === 'SUMMARY') return; // let the focused control handle it
      e.preventDefault(); run(); return;
    }
    if (e.code === 'ArrowRight') { e.preventDefault(); step(); return; }
    if (e.code === 'ArrowLeft') { e.preventDefault(); back(); return; }
    if (e.code === 'KeyR' || e.code === 'Home') { e.preventDefault(); reset(); return; }
    if (e.code === 'KeyE' || e.code === 'End') { e.preventDefault(); showAll(); return; }
    const digit = /^Digit([1-4])$/.exec(e.code);
    if (digit) { setLevel(parseInt(digit[1], 10)); return; }
    const q = MODELS[S.model].quick(S.level).find((x) => x.code === e.code);
    if (q) { e.preventDefault(); doQuick(q); }
  });

  window.addEventListener('i18n:change', renderAll);
  if (window.ResizeObserver) new ResizeObserver(() => draw()).observe(els.wrap);
  else window.addEventListener('resize', draw);

  // ---------- Boot (optionally from a deep link) ----------
  (function boot() {
    let tParam = null;
    try {
      const q = new URL(window.location.href).searchParams;
      const model = (q.get('model') || '').toLowerCase();
      if (model === 'rw' || model === 'hab') S = store[model];
      const level = parseInt(q.get('level'), 10);
      if (level >= 1 && level <= 4) S.level = level;
      const preset = q.get('preset');
      const def = MODELS[S.model].presets.find((p) => p.id === preset && (!p.levels || p.levels.includes(S.level)));
      if (def) applyPreset(def.id);
      else if (S.model === 'rw' && S.level === 4) applyPreset('blocking');
      tParam = q.get('t');
    } catch (_) {}
    if (tParam === 'all') S.t = S.T;
    else if (tParam != null && !isNaN(parseInt(tParam, 10))) S.t = Math.max(0, Math.min(S.T, parseInt(tParam, 10)));
    renderAll();
  })();
})();
