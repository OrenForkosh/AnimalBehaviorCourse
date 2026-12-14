/*
  Guess 2/3 of the Average — presenter page
  1. Collect: shows a QR code to play.html and counts the guesses as they arrive
  2. Reveal, one click at a time: histogram → average → 2/3 of the average → the three best guesses
  A "round" is everything submitted after the round started (later than the newest row the
  sheet had at that moment), so the same form can be reused for many rounds and classes.
  Rehearsal without students: guess.html?demo=40  (add &stage=0..4 to jump to a step)
*/

(function () {
  const I18N = window.i18n;
  I18N.add({
    'Animal Behavior — Guess 2/3 of the Average': 'התנהגות בעלי חיים — נחשו 2/3 מהממוצע',
    'Guess 2/3 of the Average': 'נחשו 2/3 מהממוצע',
    'Scan to play': 'סרקו כדי לשחק',
    'QR code': 'קוד QR',
    'Simulated data': 'נתונים מדומים',
    'Pick a number between 0 and 100.': 'בחרו מספר בין 0 ל־100.',
    'We take the average of all the guesses, and then two thirds of it.': 'נחשב את הממוצע של כל הניחושים, ואז שני שלישים ממנו.',
    'The guess closest to that number wins.': 'הניחוש הקרוב ביותר למספר הזה מנצח.',
    'guesses so far': 'ניחושים עד כה',
    'Histogram of the guesses': 'היסטוגרמה של הניחושים',
    'L0: a random guess, 50 on average. Each level answers the one before it with two thirds of its guess. Nash equilibrium: everyone guesses 0.': 'L0: ניחוש אקראי, 50 בממוצע. כל רמה עונה לרמה שלפניה בשני שלישים מהניחוש שלה. שיווי משקל נאש: כולם מנחשים 0.',
    'Guesses': 'ניחושים',
    'Average': 'ממוצע',
    '2/3 of the average': '2/3 מהממוצע',
    'Back': 'אחורה',
    'One step back (←)': 'צעד אחד אחורה (←)',
    'Next step (→)': 'השלב הבא (→)',
    'Show the histogram': 'הצגת ההיסטוגרמה',
    'Show the average': 'הצגת הממוצע',
    'Show 2/3 of the average': 'הצגת 2/3 מהממוצע',
    'Show the winners': 'הצגת המנצחים',
    'Levels of reasoning': 'רמות חשיבה',
    'New round': 'סיבוב חדש',
    'Click again to start a new round': 'לחצו שוב כדי להתחיל סיבוב חדש',
    'All guesses': 'כל הניחושים',
    'Options': 'אפשרויות',
    'Count guesses from': 'לספור ניחושים מתוך',
    'This round': 'הסיבוב הנוכחי',
    'All of today': 'כל היום',
    'Rehearse with a simulated class': 'חזרה עם כיתה מדומה',
    'Back to the live game': 'חזרה למשחק החי',
    'Round': 'סיבוב',
    'Live': 'מחובר',
    'Connecting…': 'מתחבר…',
    'No connection to the results sheet. Retrying…': 'אין חיבור לגיליון התוצאות. מנסה שוב…',
    'Guessing is closed': 'הניחושים נסגרו',
    'Guess': 'ניחוש',
    'Number of guesses': 'מספר הניחושים',
    'off by': 'מרחק',
    'Name': 'שם',
    'Distance': 'מרחק מהיעד',
  });
  const t = (s) => I18N.t(s);
  const B = window.GuessBackend;

  const C = { bar: '#338ced', barHover: '#6aabf1', ink: '#e7ebf2', muted: '#a9b1c6', grid: '#1c2231', axis: '#39415a', surface: '#0f121a' };
  const STAGE_LABELS = ['Show the histogram', 'Show the average', 'Show 2/3 of the average', 'Show the winners'];
  const BIN = 5, NBINS = 100 / BIN;

  const $ = (id) => document.getElementById(id);
  const els = {
    qr: $('qr'), joinUrl: $('joinUrl'), roundTag: $('roundTag'), demoTag: $('demoTag'), status: $('status'),
    collectView: $('collectView'), resultView: $('resultView'), count: $('count'), chips: $('chips'),
    histWrap: $('histWrap'), hist: $('hist'), histTip: $('histTip'), levelsNote: $('levelsNote'),
    tileN: $('tileN'), tileMean: $('tileMean'), tileTarget: $('tileTarget'), podium: $('podium'),
    backBtn: $('backBtn'), nextBtn: $('nextBtn'), levelsLabel: $('levelsLabel'), levelsChk: $('levelsChk'),
    newRoundBtn: $('newRoundBtn'), history: $('history'), allDetails: $('allDetails'), allTable: $('allTable'),
    scope: $('scope'), demoLink: $('demoLink'), liveLink: $('liveLink'),
  };
  const ctx = els.hist.getContext('2d');
  function el(tag, cls, text) {
    const n = document.createElement(tag);
    if (cls) n.className = cls;
    if (text != null) n.textContent = text;
    return n;
  }

  let params;
  try { params = new URL(window.location.href).searchParams; } catch (_) { params = new URLSearchParams(); }
  const DEMO = params.has('demo');
  const DEMO_N = Math.max(3, Math.min(300, parseInt(params.get('demo'), 10) || 40));

  // ---------- State ----------
  let all = [];       // every valid guess in the sheet, oldest first
  let entries = [];   // the guesses of this round; frozen while the results are on screen
  let stats = null;   // { n, mean, target, ranked }
  let stage = 0;      // 0 collecting · 1 histogram · 2 + average · 3 + target · 4 + winners
  let round = null;   // { id, since, startedAt, n, day }
  let history = [];   // earlier rounds of today: { n, count, mean, target }
  let pollTimer = null;
  let connected = null; // null = not yet, true/false afterwards
  let hoverBin = -1;
  let qrFor = '';

  const now = new Date();
  const today = `${now.getFullYear()}-${now.getMonth() + 1}-${now.getDate()}`;

  // Saved so that a reload in the middle of class keeps the round; the rehearsal never touches it
  function load(key) {
    if (DEMO) return null;
    try { return JSON.parse(localStorage.getItem(key)); } catch (_) { return null; }
  }
  function save(key, value) {
    if (DEMO) return;
    try { localStorage.setItem(key, JSON.stringify(value)); } catch (_) {}
  }
  (function restore() {
    const r = load('guess23.round');
    if (r && r.day === today && Date.now() - r.startedAt < 8 * 3600 * 1000) round = r;
    const h = load('guess23.history');
    if (h && h.day === today && Array.isArray(h.rounds)) history = h.rounds;
  })();

  // ---------- Simulated class (rehearsal) ----------
  const ANIMALS = ['Aplysia', 'Octopus', 'Magpie', 'Honeybee', 'Crow', 'Dolphin', 'Meerkat', 'Gecko', 'Starling', 'Hyena',
    'Bonobo', 'Cuttlefish', 'Finch', 'Locust', 'Mole rat', 'Barn owl', 'Hedgehog', 'Jackal', 'Ibex', 'Hoopoe'];
  let demoPool = [], demoShown = 0, demoClock = Date.now();
  function gauss(mean, sd) {
    const u = 1 - Math.random(), v = Math.random();
    return mean + sd * Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }
  function makeDemoPool(roundNumber) {
    // A mix of "levels of reasoning"; later rounds drift towards zero, as real classes do
    const shift = Math.pow(2 / 3, roundNumber - 1);
    demoPool = [];
    for (let i = 0; i < DEMO_N; i++) {
      const u = Math.random();
      let g;
      if (u < 0.2) g = Math.random() * 100 * shift;
      else if (u < 0.48) g = gauss(33, 6) * shift;
      else if (u < 0.74) g = gauss(22, 5) * shift;
      else if (u < 0.88) g = gauss(14, 4) * shift;
      else if (u < 0.95) g = Math.random() < 0.6 ? 0 : 1;
      else g = [66, 67, 100][Math.floor(Math.random() * 3)];
      g = Math.max(0, Math.min(100, Math.round(g)));
      demoClock += 1000;
      demoPool.push({ ts: demoClock, day: today, name: `${ANIMALS[i % ANIMALS.length]} ${i + 1}`, guess: g });
    }
    demoShown = 0;
  }
  function demoNext() {
    demoShown = Math.min(demoPool.length, demoShown + 1 + Math.floor(Math.random() * 3));
    return all.filter((e) => !demoPool.includes(e)).concat(demoPool.slice(0, demoShown));
  }

  // ---------- Rounds ----------
  function compute(list) {
    const n = list.length;
    if (!n) return null;
    const mean = list.reduce((a, e) => a + e.guess, 0) / n;
    const target = (2 / 3) * mean;
    const ranked = list
      .map((e) => ({ name: e.name, guess: e.guess, ts: e.ts, dist: Math.abs(e.guess - target) }))
      .sort((a, b) => a.dist - b.dist || a.ts - b.ts);
    return { n, mean, target, ranked };
  }
  function roundEntries() {
    if (!round) return [];
    if (!DEMO && els.scope.value === 'today') return all.filter((e) => e.day === today);
    return all.filter((e) => e.ts > round.since);
  }
  function startRound(keepHistory) {
    if (keepHistory && round && entries.length) {
      const s = compute(entries);
      history.push({ n: round.n, count: s.n, mean: s.mean, target: s.target });
      save('guess23.history', { day: today, rounds: history });
    }
    const since = all.length ? all[all.length - 1].ts : 0;
    round = { id: Date.now().toString(36), since, startedAt: Date.now(), n: history.length + 1, day: today };
    save('guess23.round', round);
    if (DEMO) makeDemoPool(round.n);
    entries = [];
    stats = null;
  }

  // ---------- Loading guesses ----------
  async function poll() {
    pollTimer = null;
    try {
      all = DEMO ? demoNext() : await B.loadEntries();
      connected = true;
      if (!round) startRound(false);
      if (stage === 0) entries = roundEntries();
    } catch (_) {
      connected = false;
    }
    if (stage === 0) {
      render();
      pollTimer = setTimeout(poll, DEMO ? 600 : 2500);
    }
  }
  function startPolling() {
    if (pollTimer) clearTimeout(pollTimer);
    poll();
  }

  // ---------- QR code and join link ----------
  function joinUrl() {
    const host = window.location.hostname;
    const local = window.location.protocol === 'file:' || host === '' || host === 'localhost' || /^127\./.test(host);
    const base = local && B.config.publicUrl ? B.config.publicUrl : new URL('.', window.location.href).href;
    const u = new URL('play.html', base);
    if (round) u.searchParams.set('r', round.id);
    if (I18N.lang === 'he') u.searchParams.set('lang', 'he');
    if (DEMO) u.searchParams.set('demo', '1');
    return u.href;
  }
  function renderQR() {
    const url = joinUrl();
    if (url === qrFor) return;
    qrFor = url;
    els.joinUrl.textContent = url.replace(/^https?:\/\//, '').replace(/\?.*$/, ''); // short enough to type by hand
    els.joinUrl.href = url;
    try {
      const qr = window.qrcode(0, 'M');
      qr.addData(url);
      qr.make();
      const n = qr.getModuleCount(), quiet = 4, size = n + quiet * 2;
      let d = '';
      for (let r = 0; r < n; r++) {
        for (let c = 0; c < n; c++) if (qr.isDark(r, c)) d += `M${c + quiet} ${r + quiet}h1v1h-1z`;
      }
      els.qr.innerHTML = `<svg viewBox="0 0 ${size} ${size}" shape-rendering="crispEdges" xmlns="http://www.w3.org/2000/svg">`
        + `<rect width="${size}" height="${size}" fill="#fff"/><path d="${d}" fill="#000"/></svg>`;
    } catch (_) {
      els.qr.textContent = '';
    }
  }

  // ---------- Rendering ----------
  const fmt1 = (x) => x.toFixed(1);
  const fmt2 = (x) => x.toFixed(2);
  const fmtGuess = (x) => String(Math.round(x * 100) / 100);

  function renderStatus() {
    let text, cls = 'status';
    if (stage > 0) text = t('Guessing is closed');
    else if (connected === null) text = t('Connecting…');
    else if (connected) { text = t('Live'); cls += ' live'; }
    else { text = t('No connection to the results sheet. Retrying…'); cls += ' bad'; }
    els.status.className = cls;
    els.status.textContent = text;
  }
  function renderCollect() {
    els.count.textContent = String(entries.length);
    // Names only, so nobody is influenced by the numbers of the others
    if (els.chips.children.length > entries.length) els.chips.textContent = '';
    for (let i = els.chips.children.length; i < entries.length; i++) {
      els.chips.appendChild(el('span', 'chip-name', entries[i].name));
    }
    els.chips.classList.toggle('many', entries.length > 45);
    renderQR();
  }
  function renderResults() {
    els.tileN.textContent = String(stats.n);
    els.tileMean.textContent = stage >= 2 ? fmt2(stats.mean) : '?';
    els.tileTarget.textContent = stage >= 3 ? fmt2(stats.target) : '?';
    els.podium.textContent = '';
    if (stage >= 4) {
      const medals = ['🥇', '🥈', '🥉'];
      stats.ranked.slice(0, 3).forEach((w, i) => {
        const card = el('div', `winner place-${i + 1}`);
        card.dir = I18N.lang === 'he' ? 'rtl' : 'ltr';
        card.appendChild(el('span', 'medal', medals[i]));
        const info = el('div', 'winner-info');
        info.appendChild(el('div', 'winner-name', w.name));
        info.appendChild(el('div', 'winner-detail', `${t('Guess')} ${fmtGuess(w.guess)} · ${t('off by')} ${fmt2(w.dist)}`));
        card.appendChild(info);
        els.podium.appendChild(card);
      });
    }
    els.allDetails.hidden = stage < 4;
    if (stage >= 4) renderAllTable();
    els.levelsNote.hidden = !els.levelsChk.checked;
    drawHist();
  }
  function renderAllTable() {
    const table = els.allTable;
    table.textContent = '';
    table.dir = I18N.lang === 'he' ? 'rtl' : 'ltr';
    const head = el('tr');
    ['#', t('Name'), t('Guess'), t('Distance')].forEach((h) => head.appendChild(el('th', null, h)));
    table.appendChild(el('thead')).appendChild(head);
    const body = table.appendChild(el('tbody'));
    stats.ranked.forEach((w, i) => {
      const tr = el('tr');
      tr.append(el('td', null, String(i + 1)), el('td', null, w.name), el('td', null, fmtGuess(w.guess)), el('td', null, fmt2(w.dist)));
      body.appendChild(tr);
    });
  }
  function renderHistory() {
    els.history.textContent = '';
    els.history.dir = I18N.lang === 'he' ? 'rtl' : 'ltr';
    history.forEach((h) => {
      els.history.appendChild(el('span', 'history-chip',
        `${t('Round')} ${h.n}: ${h.count} ${t('Guesses')} · ${t('Average')} ${fmt1(h.mean)} · ${t('2/3 of the average')} ${fmt1(h.target)}`));
    });
  }
  function render() {
    document.body.className = document.body.className.replace(/\bstage-\d\b/, `stage-${stage}`);
    els.collectView.hidden = stage > 0;
    els.resultView.hidden = stage === 0;
    els.roundTag.textContent = round ? `${t('Round')} ${round.n}` : '';
    els.demoTag.hidden = !DEMO;
    els.demoLink.hidden = DEMO;
    els.liveLink.hidden = !DEMO;
    els.backBtn.hidden = stage === 0;
    els.nextBtn.hidden = stage >= 4;
    els.nextBtn.textContent = t(STAGE_LABELS[Math.min(stage, 3)]);
    els.nextBtn.disabled = entries.length === 0;
    els.levelsLabel.hidden = stage === 0;
    renderStatus();
    renderHistory();
    if (stage === 0) renderCollect(); else renderResults();
  }
  function setStage(next) {
    next = Math.max(0, Math.min(4, next));
    if (next === stage) return;
    if (next > 0 && entries.length === 0) return;
    const was = stage;
    stage = next;
    if (was === 0) {
      // Freeze the guesses: nothing that arrives during the reveal changes the numbers
      if (pollTimer) { clearTimeout(pollTimer); pollTimer = null; }
      stats = compute(entries);
    }
    render();
    if (stage === 0) startPolling();
  }

  // ---------- Histogram ----------
  function niceStep(max) {
    const steps = [1, 2, 5, 10, 20, 25, 50, 100];
    for (const s of steps) if (max / s <= 5) return s;
    return 200;
  }
  function font(size, weight) { return `${weight || 500} ${size}px system-ui, -apple-system, "Segoe UI", Roboto, sans-serif`; }
  let G = null;
  function drawHist() {
    if (stage === 0 || !stats) return;
    const r = els.histWrap.getBoundingClientRect();
    const W = Math.max(320, Math.floor(r.width)), H = Math.max(240, Math.floor(r.height));
    const dpr = window.devicePixelRatio || 1;
    if (els.hist.width !== Math.round(W * dpr) || els.hist.height !== Math.round(H * dpr)) {
      els.hist.width = Math.round(W * dpr); els.hist.height = Math.round(H * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, W, H);
    ctx.direction = 'ltr';

    const levels = els.levelsChk.checked;
    const left = 46, right = 22, top = 74, bottom = 52 + (levels ? 30 : 0);
    const plotW = W - left - right, plotH = H - top - bottom, base = top + plotH;
    const counts = new Array(NBINS).fill(0);
    entries.forEach((e) => { counts[Math.min(NBINS - 1, Math.floor(e.guess / BIN))] += 1; });
    const maxC = Math.max(1, ...counts);
    const stepY = niceStep(maxC), yMax = Math.ceil(maxC / stepY) * stepY;
    const x = (v) => left + (v / 100) * plotW;
    const y = (c) => base - (c / yMax) * plotH;
    const slot = plotW / NBINS;
    G = { left, slot, top, base, counts };

    // Grid and count axis
    ctx.lineWidth = 1; ctx.font = font(13, 500); ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    for (let c = 0; c <= yMax; c += stepY) {
      const yy = Math.round(y(c)) + 0.5;
      ctx.strokeStyle = c === 0 ? C.axis : C.grid;
      ctx.beginPath(); ctx.moveTo(left, yy); ctx.lineTo(left + plotW, yy); ctx.stroke();
      ctx.fillStyle = C.muted; ctx.fillText(String(c), left - 10, yy);
    }
    // Bars, with a small gap between neighbours
    let tallest = 0;
    counts.forEach((c, i) => { if (c > counts[tallest]) tallest = i; });
    counts.forEach((c, i) => {
      if (!c) return;
      const x0 = left + i * slot + 1, w = slot - 2, yTop = y(c);
      const rr = Math.min(4, w / 2, base - yTop);
      ctx.fillStyle = i === hoverBin ? C.barHover : C.bar;
      ctx.beginPath();
      ctx.moveTo(x0, base); ctx.lineTo(x0, yTop + rr);
      ctx.quadraticCurveTo(x0, yTop, x0 + rr, yTop);
      ctx.lineTo(x0 + w - rr, yTop);
      ctx.quadraticCurveTo(x0 + w, yTop, x0 + w, yTop + rr);
      ctx.lineTo(x0 + w, base); ctx.closePath(); ctx.fill();
    });
    // Guess axis
    ctx.font = font(13, 500); ctx.textAlign = 'center'; ctx.textBaseline = 'top'; ctx.fillStyle = C.muted;
    for (let v = 0; v <= 100; v += 10) ctx.fillText(String(v), x(v), base + 8);
    ctx.font = font(13, 600);
    ctx.fillText(t('Guess'), left + plotW / 2, base + 28);

    // Reference lines: dashed, labelled with name and number
    const refs = [];
    if (stage >= 2) refs.push({ v: stats.mean, label: `${t('Average')}  ${fmt1(stats.mean)}`, color: C.muted, width: 1.5, row: 0, weight: 600 });
    if (stage >= 3) refs.push({ v: stats.target, label: `${t('2/3 of the average')}  ${fmt1(stats.target)}`, color: C.ink, width: 2, row: 1, weight: 800 });
    refs.forEach((ref) => {
      const xx = Math.round(x(ref.v)) + 0.5;
      const yLab = 14 + ref.row * 24;
      ctx.save();
      ctx.setLineDash([6, 4]); ctx.strokeStyle = ref.color; ctx.lineWidth = ref.width;
      ctx.beginPath(); ctx.moveTo(xx, yLab + 10); ctx.lineTo(xx, base); ctx.stroke();
      ctx.restore();
      ref.x = xx; ref.y = yLab;
    });
    // Labels go on last, each on a plate of the surface color, so a line passing behind never cuts through the text
    // In Hebrew the label is laid out right-to-left, so the number ends up after the words
    ctx.direction = I18N.lang === 'he' ? 'rtl' : 'ltr';
    refs.forEach((ref) => {
      ctx.font = font(15, ref.weight); ctx.textBaseline = 'middle';
      const tw = ctx.measureText(ref.label).width;
      let x0;
      if (ref.row === 1 && ref.x - 12 - tw >= 2) {
        // The target is always left of the average: its label goes to the left, on the same row
        x0 = ref.x - 12 - tw; ref.y = 14;
      } else {
        x0 = ref.x + 8 + tw <= W - 4 ? ref.x + 4 : ref.x - 12 - tw;
      }
      ctx.fillStyle = C.surface;
      ctx.fillRect(x0, ref.y - 11, tw + 8, 22);
      ctx.fillStyle = C.ink; ctx.textAlign = 'left';
      ctx.fillText(ref.label, x0 + 4, ref.y);
    });
    ctx.direction = 'ltr';
    // The tallest bar carries its count; the others are in the tooltip and the table
    if (counts[tallest] > 0) {
      ctx.font = font(13, 700); ctx.textAlign = 'center'; ctx.textBaseline = 'bottom';
      ctx.lineWidth = 4; ctx.strokeStyle = C.surface; ctx.lineJoin = 'round';
      const cx = left + (tallest + 0.5) * slot, cy = y(counts[tallest]) - 5;
      ctx.strokeText(String(counts[tallest]), cx, cy);
      ctx.fillStyle = C.ink; ctx.fillText(String(counts[tallest]), cx, cy);
    }
    // Levels of reasoning: 50 × (2/3)^k, and the Nash equilibrium at 0
    if (levels) {
      const marks = [[50, 'L0'], [100 / 3, 'L1'], [200 / 9, 'L2'], [400 / 27, 'L3'], [0, 'Nash']];
      ctx.font = font(12, 700); ctx.textAlign = 'center'; ctx.textBaseline = 'top';
      marks.forEach(([v, lab]) => {
        const xx = x(v), yy = base + 50;
        ctx.fillStyle = C.muted;
        ctx.beginPath(); ctx.moveTo(xx, yy); ctx.lineTo(xx - 5, yy + 8); ctx.lineTo(xx + 5, yy + 8); ctx.closePath(); ctx.fill();
        ctx.fillStyle = C.ink;
        ctx.fillText(lab, v === 0 ? Math.max(xx, left - 30 + ctx.measureText(lab).width / 2) : xx, yy + 11);
      });
    }
  }
  function histHover(e) {
    if (!G || stage === 0) return;
    const r = els.hist.getBoundingClientRect();
    const px = e.clientX - r.left, py = e.clientY - r.top;
    const i = Math.floor((px - G.left) / G.slot);
    const inside = i >= 0 && i < NBINS && py >= G.top && py <= G.base + 4 && G.counts[i] > 0;
    const next = inside ? i : -1;
    if (next !== hoverBin) { hoverBin = next; drawHist(); }
    const tip = els.histTip;
    if (!inside) { tip.hidden = true; return; }
    tip.textContent = '';
    tip.dir = I18N.lang === 'he' ? 'rtl' : 'ltr';
    const head = el('div', 'tip-head', `${i * BIN}–${(i + 1) * BIN}`);
    head.dir = 'ltr';
    const row = el('div', 'tip-row');
    const key = el('span', 'key bar');
    key.style.background = C.bar;
    row.append(key, el('span', 'tip-name', t('Guesses')), el('b', null, String(G.counts[i])));
    tip.append(head, row);
    tip.hidden = false;
    const tw = tip.offsetWidth, th = tip.offsetHeight;
    let tx = px + 14;
    if (tx + tw > r.width - 6) tx = px - tw - 14;
    tip.style.left = `${Math.max(6, tx)}px`;
    tip.style.top = `${Math.max(6, py - th - 10)}px`;
  }

  // ---------- Events ----------
  els.nextBtn.addEventListener('click', () => setStage(stage + 1));
  els.backBtn.addEventListener('click', () => setStage(stage - 1));
  els.levelsChk.addEventListener('change', () => { els.levelsNote.hidden = !els.levelsChk.checked; drawHist(); });
  els.scope.addEventListener('change', () => { if (stage === 0) { entries = roundEntries(); render(); } });
  // Starting a round hides the current one, so it takes two clicks
  let armed = null;
  function disarm() {
    if (armed) clearTimeout(armed);
    armed = null;
    els.newRoundBtn.classList.remove('danger');
    els.newRoundBtn.textContent = t('New round');
  }
  els.newRoundBtn.addEventListener('click', () => {
    if (!armed) {
      els.newRoundBtn.classList.add('danger');
      els.newRoundBtn.textContent = t('Click again to start a new round');
      armed = setTimeout(disarm, 4000);
      return;
    }
    disarm();
    if (!round) return;
    startRound(true);
    stage = 0;
    els.chips.textContent = '';
    render();
    startPolling();
  });
  els.hist.addEventListener('pointermove', histHover);
  els.hist.addEventListener('pointerleave', () => { els.histTip.hidden = true; if (hoverBin !== -1) { hoverBin = -1; drawHist(); } });
  document.addEventListener('keydown', (e) => {
    if (e.metaKey || e.ctrlKey || e.altKey) return;
    const tag = (e.target && e.target.tagName) || '';
    if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA' || tag === 'BUTTON' || tag === 'SUMMARY' || tag === 'A') return;
    if (e.code === 'ArrowRight' || e.code === 'Space') { e.preventDefault(); setStage(stage + 1); }
    else if (e.code === 'ArrowLeft') { e.preventDefault(); setStage(stage - 1); }
  });
  window.addEventListener('i18n:change', () => { disarm(); render(); });
  if (window.ResizeObserver) new ResizeObserver(() => drawHist()).observe(els.histWrap);
  else window.addEventListener('resize', drawHist);

  // ---------- Boot ----------
  render();
  if (DEMO && params.has('stage')) {
    // Jump straight to a step of the reveal with a full simulated class
    startRound(false);
    demoShown = demoPool.length;
    all = demoPool.slice();
    entries = roundEntries();
    connected = true;
    setStage(parseInt(params.get('stage'), 10) || 0);
    if (params.has('levels')) { els.levelsChk.checked = true; render(); }
    if (stage === 0) startPolling();
  } else {
    startPolling();
  }
})();
