/*
  Guess 2/3 of the Average — where the guesses go
  The site is static, so guesses are stored with a Google Form:
  - the student page (play.html) posts each guess to the form
  - the presenter page (guess.html) reads the form's response sheet
  To use another form: create a Google Form with two short-answer questions (name, guess),
  allow anonymous responses, link it to a response sheet shared as "Anyone with the link: Viewer",
  and fill in the four values below. The entry ids are in the form's "Get pre-filled link" URL.
*/

(function () {
  const CONFIG = {
    // Form id, from https://docs.google.com/forms/d/e/<formId>/viewform
    formId: '1FAIpQLSfMOLcfXfeu8UZVQ8NC9-0HR_4oKOVVr9PHUk6MxXBpu3sbjw',
    // Question fields of the form
    fields: { name: 'entry.622584496', guess: 'entry.947376083' },
    // Response sheet (columns: Timestamp, Name, Guess)
    sheetId: '17al7fcehn-Ew2FQ8_K0SqTIkqDPh5GDXGiTZnE63PTo',
    // Where students open the form when the presenter page runs from a local file or localhost
    publicUrl: 'https://orenforkosh.github.io/AnimalBehaviorCourse/',
  };

  let reqId = 0;

  // The sheet is read with JSONP, which also works from file:// and needs no API key
  function loadTable() {
    return new Promise((resolve, reject) => {
      const id = ++reqId;
      const cb = `__guessSheet${id}`;
      const script = document.createElement('script');
      let timer = null;
      const cleanup = () => {
        if (timer) clearTimeout(timer);
        try { delete window[cb]; } catch (_) { window[cb] = undefined; }
        if (script.parentNode) script.parentNode.removeChild(script);
      };
      window[cb] = (resp) => {
        cleanup();
        if (resp && resp.status === 'ok' && resp.table) resolve(resp.table);
        else reject(new Error('sheet error'));
      };
      script.onerror = () => { cleanup(); reject(new Error('network')); };
      timer = setTimeout(() => {
        // Leave a no-op behind so a late answer does not throw
        cleanup();
        window[cb] = () => { try { delete window[cb]; } catch (_) {} };
        reject(new Error('timeout'));
      }, 12000);
      const query = encodeURIComponent('select A,B,C where A is not null');
      script.src = `https://docs.google.com/spreadsheets/d/${CONFIG.sheetId}/gviz/tq`
        + `?tqx=out:json;responseHandler:${cb};reqId:${id}&headers=1&tq=${query}`;
      document.head.appendChild(script);
    });
  }

  // All valid guesses in the sheet, oldest first: { ts, day, name, guess }
  // ts is the sheet's own wall-clock time; it is only ever compared with other ts values
  async function loadEntries() {
    const table = await loadTable();
    const out = [];
    (table.rows || []).forEach((row) => {
      const c = row.c || [];
      const m = c[0] && /Date\((\d+),(\d+),(\d+)(?:,(\d+),(\d+),(\d+))?/.exec(String(c[0].v));
      if (!m) return;
      const ts = Date.UTC(+m[1], +m[2], +m[3], +(m[4] || 0), +(m[5] || 0), +(m[6] || 0));
      const name = c[1] && c[1].v != null ? String(c[1].v).trim().slice(0, 40) : '';
      const guess = c[2] && c[2].v != null ? parseFloat(c[2].v) : NaN;
      if (!name || !isFinite(guess) || guess < 0 || guess > 100) return;
      out.push({ ts, day: `${m[1]}-${+m[2] + 1}-${m[3]}`, name, guess });
    });
    out.sort((a, b) => a.ts - b.ts);
    return out;
  }

  // Post one guess to the form. The answer is opaque (no-cors), so the promise only tells
  // whether the request left the phone; play.html then looks for the row in the sheet.
  function submit(name, guess) {
    const body = new URLSearchParams();
    body.set(CONFIG.fields.name, name);
    body.set(CONFIG.fields.guess, String(guess));
    return fetch(`https://docs.google.com/forms/d/e/${CONFIG.formId}/formResponse`, {
      method: 'POST',
      mode: 'no-cors',
      body,
    });
  }

  window.GuessBackend = { config: CONFIG, loadEntries, submit };
})();
