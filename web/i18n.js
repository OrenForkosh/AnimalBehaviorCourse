/*
  Interface language switch (English / Hebrew)
  - English text lives in index.html / simulations.js as-is
  - Hebrew translations are looked up by the exact (trimmed) English text
  - Translation is stateless: any text node or attribute is mapped back to English
    via the reverse table, then forward to the current language
  - Choice persists in localStorage and can be forced with ?lang=he|en
  - This file holds the strings shared by all pages and those of simulations.html;
    the other pages add their own with i18n.add({...}) at the top of their script
*/

(function() {
  // ⁦ … ⁩ isolate left-to-right formulas inside Hebrew sentences
  const HE = {
    // Shared by all pages
    'All demos': 'כל ההדגמות',
    'Animal Behavior — Simulations': 'התנהגות בעלי חיים — סימולציות',
    // Document / header
    "Animal Behavior — Schelling's Model": 'התנהגות בעלי חיים — מודל שלינג',
    'Animal Behavior Simulations': 'סימולציות בהתנהגות בעלי חיים',
    'A HUJI Course on Animal Behavior and Cognition': 'קורס באוניברסיטה העברית בהתנהגות ובקוגניציה של בעלי חיים',
    'The Hebrew University of Jerusalem': 'האוניברסיטה העברית בירושלים',
    'Simulation selector': 'בחירת סימולציה',
    'Animal Behavior icon': 'סמל התנהגות בעלי חיים',
    'Schelling grid': 'רשת הסימולציה',
    'Expanded diagram': 'דיאגרמה מוגדלת',
    // Tabs
    'Schelling': 'שלינג',
    'Game of Life': 'משחק החיים',
    'GoL': 'החיים',
    'Boids': 'בוידס',
    'Fireflies': 'גחליליות',
    'Logistic': 'לוגיסטי',
    'Sierpinski': 'שרפינסקי',
    // Simulation titles
    "Schelling's Model of Segregation": 'מודל ההפרדה של שלינג',
    "Conway's Game of Life": 'משחק החיים של קונוויי',
    "Reynolds' Boids": 'הבוידס של ריינולדס',
    'Fireflies Synchronization': 'סנכרון גחליליות',
    'Logistic Growth': 'גדילה לוגיסטית',
    'Sierpinski Triangle': 'משולש שרפינסקי',
    // Buttons
    'Initialize': 'אתחול',
    'Step': 'צעד',
    'Run': 'הרצה',
    'Pause': 'השהיה',
    'Clear': 'ניקוי',
    'Initialize a new random grid': 'אתחול רשת אקראית חדשה',
    'Advance one step': 'התקדמות בצעד אחד',
    'Run until convergence with delay': 'הרצה עד להתכנסות, עם השהיה',
    'Remove all agents from the grid': 'הסרת כל הסוכנים מהרשת',
    'Clear all live cells': 'ניקוי כל התאים החיים',
    // Controls
    'Controls': 'פקדים',
    'Advanced': 'מתקדם',
    'Edit': 'עריכה',
    'Grid size:': 'גודל רשת:',
    'Occupancy (% filled):': 'תפוסה (% מלא):',
    'Boids:': 'בוידס:',
    'Perception radius:': 'רדיוס תפיסה:',
    'Growth rate r:': 'קצב גדילה r:',
    'Initial populations:': 'אוכלוסיות התחלתיות:',
    'Points per step:': 'נקודות לכל צעד:',
    'Step delay (ms):': 'השהיה בין צעדים (מ״ש):',
    'Max steps': 'מספר צעדים מרבי',
    'Wrap edges (toroidal)': 'גבולות מחוברים (טורוס)',
    'Show unsatisfied markers': 'סימון סוכנים לא מרוצים',
    'Type A ratio (of agents):': 'שיעור סוג A (מהסוכנים):',
    'Minimum similar neighbors:': 'מינימום שכנים דומים:',
    'Agents are satisfied if at least this percent of neighbors are the same type.': 'סוכן מרוצה אם לפחות אחוז זה משכניו הם מאותו הסוג.',
    'Initial pattern': 'תבנית התחלתית',
    'Random': 'אקראי',
    'Glider': 'רחפן',
    'Blinker': 'מהבהב',
    'Pulsar': 'פולסר',
    'Gosper Glider Gun': 'תותח הרחפנים של גוספר',
    'Separation distance:': 'מרחק הפרדה:',
    'Max speed:': 'מהירות מרבית:',
    'Max force:': 'כוח מרבי:',
    'Separation weight:': 'משקל הפרדה:',
    'Alignment weight:': 'משקל יישור:',
    'Cohesion weight:': 'משקל לכידות:',
    'Trails': 'שובלים',
    'Enable trails': 'הפעלת שובלים',
    'Trail persistence:': 'התמדת שובל:',
    'Mouse force:': 'כוח העכבר:',
    'Positive attracts; negative repels. Move mouse over canvas.': 'ערך חיובי מושך; שלילי דוחה. הזיזו את העכבר מעל הקנבס.',
    'Obstacle avoidance:': 'הימנעות ממכשולים:',
    'Shift+Click: add obstacle; Alt+Click: remove nearest.': 'Shift+לחיצה: הוספת מכשול; Alt+לחיצה: הסרת הקרוב ביותר.',
    'Neighborhood radius:': 'רדיוס שכנות:',
    'Coupling:': 'צימוד:',
    'Base period (steps):': 'מחזור בסיס (צעדים):',
    'Period jitter:': 'פיזור מחזור:',
    'Enable editing': 'אפשור עריכה',
    // Stats
    'Agents': 'סוכנים',
    'Unsatisfied': 'לא מרוצים',
    'Satisfied': 'מרוצים',
    'Moved (last)': 'זזו (אחרון)',
    // Legends / paint badge
    'Type A': 'סוג A',
    'Type B': 'סוג B',
    'Empty': 'ריק',
    'Alive': 'חי',
    'Dead': 'מת',
    'Boid': 'בויד',
    'Flashing': 'מהבהבת',
    'Idle': 'כבויה',
    'Population (normalized)': 'אוכלוסייה (מנורמלת)',
    'Point': 'נקודה',
    // Rules: shared
    'Model Rules ↗': 'כללי המודל ↗',
    'Simulation Options': 'אפשרויות הסימולציה',
    'Agents:': 'סוכנים:',
    'Neighborhood:': 'שכנות:',
    'Moore neighborhood (8 surrounding cells).': 'שכנות מור (8 התאים הסובבים).',
    'Wrap edges:': 'גבולות מחוברים:',
    'Step/Run:': 'צעד/הרצה:',
    'Edit:': 'עריכה:',
    // Rules: Schelling
    'Two types: A (blue) and B (red). Empty cells are gray.': 'שני סוגים: A (כחול) ו־B (אדום). תאים ריקים אפורים.',
    'Tolerance:': 'סובלנות:',
    'An agent is satisfied if at least the selected percent of its non-empty neighbors are the same type.': 'סוכן מרוצה אם לפחות האחוז שנבחר משכניו (שאינם ריקים) הם מאותו הסוג.',
    'No neighbors:': 'ללא שכנים:',
    'Agents with zero neighbors are considered satisfied.': 'סוכנים ללא שכנים נחשבים מרוצים.',
    'Update rule:': 'כלל העדכון:',
    'In each iteration, all unsatisfied agents relocate in parallel to randomly chosen empty cells.': 'בכל איטרציה, כל הסוכנים הלא מרוצים עוברים במקביל לתאים ריקים שנבחרו באקראי.',
    'Convergence:': 'התכנסות:',
    'Reached when no agents are unsatisfied or no empty cells remain.': 'מושגת כאשר אין סוכנים לא מרוצים או שלא נותרו תאים ריקים.',
    'When enabled, the grid is a torus; when disabled, borders are bounds. Manual moves and distance calculations respect this.': 'כשהאפשרות פעילה, הרשת היא טורוס; כשהיא כבויה, השוליים הם גבולות. הזזות ידניות וחישובי מרחק מתחשבים בכך.',
    'Advance one iteration or run until convergence using the model’s update rule.': 'התקדמות באיטרציה אחת, או הרצה עד להתכנסות לפי כלל העדכון של המודל.',
    'Manual move:': 'הזזה ידנית:',
    'Clicking an unsatisfied agent moves it to the nearest empty cell that would satisfy it (if any); otherwise to a random empty cell.': 'לחיצה על סוכן לא מרוצה מזיזה אותו לתא הריק הקרוב ביותר שבו יהיה מרוצה (אם יש כזה); אחרת לתא ריק אקראי.',
    'Markers:': 'סימונים:',
    'Toggle': 'הפעילו או כבו את',
    'to highlight agents that want to move.': 'כדי להדגיש סוכנים שרוצים לזוז.',
    // Rules: Life
    'Cells:': 'תאים:',
    'Each cell is either': 'כל תא הוא',
    'alive': 'חי',
    'or': 'או',
    'dead': 'מת',
    'Birth:': 'לידה:',
    'A dead cell with exactly 3 live neighbors becomes alive.': 'תא מת עם בדיוק 3 שכנים חיים הופך לחי.',
    'Survival:': 'הישרדות:',
    'A live cell with 2 or 3 live neighbors stays alive; otherwise it dies.': 'תא חי עם 2 או 3 שכנים חיים נשאר בחיים; אחרת הוא מת.',
    'Sync update:': 'עדכון מסונכרן:',
    'All cells update simultaneously each step.': 'כל התאים מתעדכנים בו־זמנית בכל צעד.',
    'When enabled, the grid is a torus; when disabled, borders are bounds.': 'כשהאפשרות פעילה, הרשת היא טורוס; כשהיא כבויה, השוליים הם גבולות.',
    'Advance a single generation or continuously with a delay.': 'התקדמות בדור אחד, או ברציפות עם השהיה.',
    'Initialize:': 'אתחול:',
    'Use': 'השתמשו באפשרות',
    'Occupancy': 'תפוסה',
    'for random seeds or pick a preset pattern (Glider, Blinker, Pulsar, Gosper Gun).': 'לזריעה אקראית, או בחרו תבנית מוכנה (רחפן, מהבהב, פולסר, תותח גוספר).',
    'Click the grid to toggle cells alive/dead.': 'לחצו על הרשת כדי להחליף מצב תא בין חי למת.',
    // Rules: Boids
    'Boids move in continuous space with position and velocity.': 'הבוידס נעים במרחב רציף, עם מיקום ומהירות.',
    'Perception:': 'תפיסה:',
    'Each boid senses neighbors within a radius.': 'כל בויד חש בשכנים שבתוך רדיוס מסוים.',
    'Separation:': 'הפרדה:',
    'Steer to avoid crowding neighbors closer than a separation distance.': 'היגוי להימנעות מצפיפות עם שכנים הקרובים יותר ממרחק ההפרדה.',
    'Alignment:': 'יישור:',
    'Steer towards the average direction of nearby boids.': 'היגוי לעבר הכיוון הממוצע של הבוידס הסמוכים.',
    'Cohesion:': 'לכידות:',
    'Steer towards the average position (center) of nearby boids.': 'היגוי לעבר המיקום הממוצע (המרכז) של הבוידס הסמוכים.',
    'Limits:': 'מגבלות:',
    'Acceleration is limited by': 'התאוצה מוגבלת על ידי',
    'max force': 'כוח מרבי',
    ', speed by': ', והמהירות על ידי',
    'max speed': 'מהירות מרבית',
    'When enabled, boids wrap around; otherwise they bounce at borders.': 'כשהאפשרות פעילה, בוידס שיוצאים מצד אחד חוזרים מהצד השני; אחרת הם ניתזים מהגבולות.',
    'Sliders:': 'מחוונים:',
    'Control boid count, perception radius, separation distance, and weights.': 'שליטה במספר הבוידס, ברדיוס התפיסה, במרחק ההפרדה ובמשקלים.',
    'Interactions:': 'אינטראקציות:',
    'Click canvas to add a boid; Shift+Click to add an obstacle; Alt+Click to remove the nearest obstacle.': 'לחיצה על הקנבס מוסיפה בויד; Shift+לחיצה מוסיפה מכשול; Alt+לחיצה מסירה את המכשול הקרוב ביותר.',
    // Rules: Fireflies
    'Fireflies occupy cells; each has its own flash period.': 'הגחליליות ממוקמות בתאים; לכל אחת מחזור הבהוב משלה.',
    'Phase:': 'מופע:',
    'Each firefly advances its phase each step; upon completing a cycle, it flashes and resets.': 'כל גחלילית מקדמת את המופע שלה בכל צעד; בסיום מחזור היא מהבהבת ומתאפסת.',
    'Neighbor phases pull each firefly forward/backward; stronger coupling yields faster synchronization.': 'המופעים של השכנות מושכים כל גחלילית קדימה או אחורה; צימוד חזק יותר מוביל לסנכרון מהיר יותר.',
    'Moore neighborhood with adjustable radius; respects': 'שכנות מור עם רדיוס מתכוונן; מתחשבת באפשרות',
    'Wrap edges': 'גבולות מחוברים',
    'Base period:': 'מחזור בסיס:',
    'Average steps per flash; jitter randomizes individuals.': 'מספר הצעדים הממוצע בין הבהובים; הפיזור יוצר שונות בין הפרטים.',
    "Strength of adjustment towards neighbors' phase (0–1).": 'עוצמת ההתאמה למופע של השכנות (0–1).',
    'Radius:': 'רדיוס:',
    'Number of cells around each firefly that influence it.': 'מספר התאים סביב כל גחלילית שמשפיעים עליה.',
    // Rules: Logistic
    'Equation:': 'משוואה:',
    'dN/dt = r N (1 - N) with N normalized 0–1.': '⁦dN/dt = r N (1 - N)⁩, כאשר N מנורמל לטווח 0–1.',
    'Multiple initial conditions:': 'תנאי התחלה מרובים:',
    'Tracks many random initial N(0) in (0,1).': 'מעקב אחר ערכים התחלתיים אקראיים רבים של ⁦N(0)⁩ בטווח ⁦(0,1)⁩.',
    'Parameters:': 'פרמטרים:',
    'r is intrinsic growth rate.': 'r הוא קצב הגדילה הפנימי.',
    'Growth rate (0–4).': 'קצב גדילה (0–4).',
    'Number of random initial N(0).': 'מספר הערכים ההתחלתיים האקראיים של ⁦N(0)⁩.',
    'Bifurcation diagram of the logistic map showing long-term values versus growth rate r': 'דיאגרמת ההתפצלות של המפה הלוגיסטית: ערכים לטווח ארוך כפונקציה של קצב הגדילה r',
    'Bifurcation diagram of the logistic map: long-term normalized population versus growth rate r.': 'דיאגרמת ההתפצלות של המפה הלוגיסטית: האוכלוסייה המנורמלת לטווח ארוך כפונקציה של קצב הגדילה r.',
    // Rules: Sierpinski
    'Chaos game:': 'משחק הכאוס:',
    'Start at a random point; at each step select a random vertex and move halfway towards it, plotting the new point.': 'מתחילים בנקודה אקראית; בכל צעד בוחרים קודקוד אקראי, מתקדמים חצי מהדרך אליו ומסמנים את הנקודה החדשה.',
    'Fractal:': 'פרקטל:',
    'Repeated steps generate the Sierpinski triangle pattern.': 'חזרה על הצעדים יוצרת את תבנית משולש שרפינסקי.',
    'Controls:': 'פקדים:',
    'Points per step controls how many points are added per iteration.': '"נקודות לכל צעד" קובע כמה נקודות מתווספות בכל איטרציה.',
  };
  const EN = {};
  for (const k in HE) EN[HE[k]] = k;

  const LANGS = ['en', 'he'];
  const ATTRS = ['title', 'alt', 'aria-label'];
  let lang = 'en';

  function t(s) {
    if (typeof s !== 'string') return s;
    const m = s.match(/^(\s*)([\s\S]*?)(\s*)$/);
    const core = m[2];
    if (!core) return s;
    const en = EN[core] || core;
    const out = (lang === 'he' && HE[en]) ? HE[en] : en;
    return m[1] + out + m[3];
  }

  function translateTree(root) {
    const walker = document.createTreeWalker(root, NodeFilter.SHOW_TEXT, {
      acceptNode(n) {
        const p = n.parentNode;
        if (!p || p.nodeName === 'SCRIPT' || p.nodeName === 'STYLE') return NodeFilter.FILTER_REJECT;
        if (p.closest && p.closest('[data-no-i18n]')) return NodeFilter.FILTER_REJECT;
        return NodeFilter.FILTER_ACCEPT;
      }
    });
    for (let n = walker.nextNode(); n; n = walker.nextNode()) {
      const next = t(n.nodeValue);
      if (next !== n.nodeValue) n.nodeValue = next;
    }
    root.querySelectorAll('[title],[alt],[aria-label]').forEach((el) => {
      ATTRS.forEach((a) => {
        const v = el.getAttribute(a);
        if (v) { const next = t(v); if (next !== v) el.setAttribute(a, next); }
      });
    });
  }

  function setLang(next) {
    if (!LANGS.includes(next)) next = 'en';
    lang = next;
    const html = document.documentElement;
    html.lang = lang;
    html.dir = lang === 'he' ? 'rtl' : 'ltr';
    document.title = t(document.title);
    translateTree(document.body);
    const btn = document.getElementById('langToggle');
    if (btn) {
      btn.textContent = lang === 'he' ? 'English' : 'עברית';
      btn.setAttribute('aria-label', lang === 'he' ? 'Switch to English' : 'החלפה לעברית');
      btn.lang = lang === 'he' ? 'en' : 'he';
    }
    try { localStorage.setItem('lang', lang); } catch (_) {}
    try {
      const url = new URL(window.location.href);
      if (lang === 'en') url.searchParams.delete('lang'); else url.searchParams.set('lang', lang);
      window.history.replaceState(null, '', url.toString());
    } catch (_) {}
    window.dispatchEvent(new CustomEvent('i18n:change', { detail: { lang } }));
  }

  // Pages register their own strings: i18n.add({ 'English text': 'Hebrew text', ... })
  function add(dict) {
    for (const k in dict) { HE[k] = dict[k]; EN[dict[k]] = k; }
    if (lang !== 'en') setLang(lang);
  }

  window.i18n = { t, add, setLang, get lang() { return lang; } };

  // Boot: URL param wins, then saved choice, then English
  let initial = 'en';
  try { const saved = localStorage.getItem('lang'); if (LANGS.includes(saved)) initial = saved; } catch (_) {}
  try {
    const q = (new URL(window.location.href).searchParams.get('lang') || '').toLowerCase();
    if (LANGS.includes(q)) initial = q;
  } catch (_) {}
  const btn = document.getElementById('langToggle');
  if (btn) btn.addEventListener('click', () => setLang(lang === 'he' ? 'en' : 'he'));
  setLang(initial);
})();
