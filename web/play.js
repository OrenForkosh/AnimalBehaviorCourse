/*
  Guess 2/3 of the Average — the student's form (opened from the QR code on guess.html)
  One guess per phone and round: after sending, the page remembers it and shows the confirmation.
  play.html?demo=1 goes through the motions without sending anything.
*/

(function () {
  const I18N = window.i18n;
  I18N.add({
    'Guess 2/3 of the Average': 'נחשו 2/3 מהממוצע',
    'Pick a number between 0 and 100. The winner is the one closest to two thirds of the class average.': 'בחרו מספר בין 0 ל־100. מנצח מי שהכי קרוב לשני שלישים מהממוצע של הכיתה.',
    'Name or nickname': 'שם או כינוי',
    'It will be shown in class.': 'השם יוצג בכיתה.',
    'Your guess (0 to 100)': 'הניחוש שלך (0 עד 100)',
    'Send my guess': 'שליחת הניחוש',
    'Sending…': 'שולח…',
    'Got it!': 'התקבל!',
    'Your guess:': 'הניחוש שלך:',
    'Send again': 'שליחה חוזרת',
    'Please enter a name or nickname.': 'נא להזין שם או כינוי.',
    'Please enter a number between 0 and 100.': 'נא להזין מספר בין 0 ל־100.',
    'Could not send. Check your connection and try again.': 'השליחה נכשלה. בדקו את החיבור ונסו שוב.',
    'Now watch the big screen.': 'עכשיו הביטו במסך הגדול.',
    'Checking that it arrived…': 'בודק שהניחוש הגיע…',
    'Sent. If your name does not show up on the big screen, send it again.': 'נשלח. אם השם שלך לא מופיע על המסך הגדול, שלחו שוב.',
    'Practice mode: nothing was sent.': 'מצב תרגול: דבר לא נשלח.',
  });
  const t = (s) => I18N.t(s);
  const B = window.GuessBackend;
  const $ = (id) => document.getElementById(id);
  const els = {
    formCard: $('formCard'), doneCard: $('doneCard'), form: $('guessForm'), name: $('name'), guess: $('guess'),
    error: $('error'), sendBtn: $('sendBtn'), doneGuess: $('doneGuess'), doneNote: $('doneNote'), retryBtn: $('retryBtn'),
  };

  let params;
  try { params = new URL(window.location.href).searchParams; } catch (_) { params = new URLSearchParams(); }
  const DEMO = params.has('demo');
  const d = new Date();
  // The round id comes from the QR code; without it, one guess per day
  const roundId = (params.get('r') || `${d.getFullYear()}-${d.getMonth() + 1}-${d.getDate()}`).replace(/[^\w-]/g, '').slice(0, 24);
  const KEY = `guess23.sent.${roundId}`;

  let sent = null;       // { name, guess }
  let note = '';         // English key of the line under the confirmation
  let errorKey = '';
  let busy = false;

  function remember(value) {
    try {
      if (value) localStorage.setItem(KEY, JSON.stringify(value)); else localStorage.removeItem(KEY);
    } catch (_) {}
  }
  try { sent = JSON.parse(localStorage.getItem(KEY)); } catch (_) { sent = null; }
  if (sent && (typeof sent.name !== 'string' || typeof sent.guess !== 'number')) sent = null;
  if (sent) note = 'Now watch the big screen.';

  function render() {
    els.formCard.hidden = !!sent;
    els.doneCard.hidden = !sent;
    els.error.hidden = !errorKey;
    els.error.textContent = errorKey ? t(errorKey) : '';
    els.sendBtn.disabled = busy;
    els.sendBtn.textContent = t(busy ? 'Sending…' : 'Send my guess');
    if (sent) {
      els.doneGuess.textContent = String(sent.guess);
      els.doneNote.textContent = note ? t(note) : '';
      els.retryBtn.hidden = note !== 'Sent. If your name does not show up on the big screen, send it again.';
    }
  }

  // Accepts "33", "33.5" and "33,5"; at most two decimals
  function parseGuess(text) {
    const s = String(text).trim().replace(',', '.');
    if (!/^\d{1,3}(\.\d*)?$|^\.\d+$/.test(s)) return NaN;
    const v = Math.round(parseFloat(s) * 100) / 100;
    return v >= 0 && v <= 100 ? v : NaN;
  }

  // The form answers opaquely, so look for the new row in the results sheet
  async function confirmArrival(name, guess) {
    const waits = [1500, 2000, 3000, 4000, 5000];
    for (const wait of waits) {
      await new Promise((r) => setTimeout(r, wait));
      try {
        const rows = await B.loadEntries();
        if (rows.slice(-200).some((e) => e.name === name && Math.abs(e.guess - guess) < 1e-9)) return true;
      } catch (_) { /* try again */ }
    }
    return false;
  }

  els.form.addEventListener('submit', async (e) => {
    e.preventDefault();
    if (busy) return;
    const name = els.name.value.trim().replace(/\s+/g, ' ').slice(0, 24);
    const guess = parseGuess(els.guess.value);
    if (!name) { errorKey = 'Please enter a name or nickname.'; render(); els.name.focus(); return; }
    if (isNaN(guess)) { errorKey = 'Please enter a number between 0 and 100.'; render(); els.guess.focus(); return; }
    errorKey = ''; busy = true; render();
    try {
      if (DEMO) await new Promise((r) => setTimeout(r, 500));
      else await B.submit(name, guess);
    } catch (_) {
      busy = false; errorKey = 'Could not send. Check your connection and try again.'; render();
      return;
    }
    busy = false;
    sent = { name, guess };
    remember(sent);
    if (DEMO) { note = 'Practice mode: nothing was sent.'; render(); return; }
    note = 'Checking that it arrived…';
    render();
    const arrived = await confirmArrival(name, guess);
    note = arrived ? 'Now watch the big screen.' : 'Sent. If your name does not show up on the big screen, send it again.';
    render();
  });

  els.retryBtn.addEventListener('click', () => {
    els.name.value = sent ? sent.name : '';
    els.guess.value = sent ? String(sent.guess) : '';
    sent = null; note = ''; remember(null);
    render();
  });

  window.addEventListener('i18n:change', render);
  render();
})();
