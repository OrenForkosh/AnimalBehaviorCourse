# Animal Behavior — Simulations

Web-based demos for a course on Animal Behavior. Everything is static HTML, CSS and JavaScript: no build step, no server-side code.

## Pages

| Page | What it is |
|---|---|
| `index.html` | Home: all demos, grouped by topic |
| `simulations.html` | Schelling, Game of Life, Boids, Fireflies, Logistic growth, Sierpinski (`?sim=schelling\|life\|boids\|fireflies\|logistic\|sierpinski`) |
| `learning.html` | Learning by numbers: habituation and classical conditioning, built step by step |
| `guess.html` | Guess 2/3 of the Average: the presenter's screen (QR code, histogram, winners) |
| `play.html` | Guess 2/3 of the Average: the students' form, opened from the QR code |

Old links of the form `index.html?sim=boids` are forwarded to `simulations.html`.

```
index.html  simulations.html  learning.html  guess.html  play.html
web/
  styles.css         shared look (header, panels, buttons) and the simulations page
  site.css           home, learning and game pages
  i18n.js            English/Hebrew switch; shared strings and those of simulations.html
  simulations.js     the six simulations
  learning.js        the learning models, chart and worked calculations
  guess-backend.js   where the guesses are stored (Google Form + sheet) — edit this to use another form
  guess.js           presenter page
  play.js            student form
  vendor/qrcode.js   QR code generator (Kazuhiko Arase, MIT)
matlab/              logistic map script
```

## Quick start

Open `index.html` in a browser, or serve the folder:

```
python3 -m http.server 8080
# then visit http://localhost:8080/
```

Every page has an English/Hebrew switch in the header (`?lang=he` forces Hebrew).

## Learning by numbers (`learning.html`)

Two models, each built in four steps that follow the slides of the Learning and Memory lecture. Each step adds one term to the equations (highlighted on the right).

| | Habituation (Aplysia) | Classical conditioning (Pavlov) |
|---|---|---|
| 1 | No memory: a fixed reflex | Expectation: V = w·s |
| 2 | Memory: m grows by Δm per stimulus | Prediction error: δ = r − V |
| 3 | Saturating memory: time constant τh | Learning rule (Rescorla–Wagner): w ← w + εδ |
| 4 | Forgetting: time constant τf | Two stimuli: blocking and overshadowing |

How the page works:

- The strips under the plot are the protocol (when the stimulus, bell, light and food occur). Pick a protocol from the list, or click and drag on a strip to edit it.
- **Step** runs one time step and shows the calculation with the actual numbers under *This step*. **Back** undoes a step, **Run** plays the protocol, **Show all** jumps to the end.
- The buttons after the divider do one step by hand (for example *Stimulate* / *Wait*), which is the easiest way to improvise in class.
- Changing the step of the model returns to t = 0, so you can ask what will happen before stepping through again. **Pin curves** keeps the current curves in the background for comparison.
- *Step table* under the chart lists every value.

Keyboard: `→` step, `←` back, `Space` run/pause, `R` reset, `E` show all, `1`–`4` model step. By hand: `S` stimulate, `W` wait (habituation); `P` bell + food, `B` bell only, `F` food only, `N` nothing (conditioning; with two stimuli also `L` bell + light + food and `O` light only). The shortcuts also work with a Hebrew keyboard layout.

Links to a given state, for example from a slide: `learning.html?model=hab|rw&level=1..4&preset=<id>&t=<n|all>`.
Protocol ids: `regular`, `every`, `rest`, `irregular`, `empty` (habituation); `acq`, `ext`, `partial`, `unpaired`, `blocking`, `overshadow`, `empty` (conditioning).

## Guess 2/3 of the Average (`guess.html`)

1. Open `guess.html` on the projector. It shows a QR code and counts the guesses as they arrive (names only, no numbers).
2. Students scan the code, which opens `play.html`: name or nickname, a number between 0 and 100, send. One guess per phone and round.
3. When everyone has voted, press the main button (or `→`) to reveal one thing at a time: the histogram, the average, 2/3 of the average, and the three best guesses. Guesses that arrive after the reveal started are not counted.
4. **New round** (two clicks) starts over with a fresh QR code; earlier rounds of the day stay listed under the buttons, which makes it easy to play a second round after discussing the first.

Extras: *Levels of reasoning* marks 50, 33, 22, 15 and the Nash equilibrium (0) under the histogram. *Options → Rehearse with a simulated class* (`guess.html?demo=40`) runs the whole flow with invented guesses and sends nothing; the QR code then leads to a practice form.

### Where the guesses go

The site is static, so the guesses are stored with a Google Form. `play.html` posts each guess to the form, and `guess.html` reads the form's response sheet. A round is everything submitted after the round started, so the same form serves every round and every class. The ids are at the top of `web/guess-backend.js`.

To use a different form:

1. Create a Google Form with two short-answer questions (name, guess) that does not require sign-in.
2. Link it to a response sheet, and share the sheet as "Anyone with the link: Viewer". The names and guesses in it are then readable by anyone who has the link.
3. Put the form id, the two `entry.…` field ids (visible in the form's *Get pre-filled link* URL) and the sheet id in `web/guess-backend.js`.

The QR code points to `play.html` next to wherever `guess.html` is served from. When `guess.html` is opened from a local file or `localhost`, it points to `publicUrl` from the same file instead, so the published site must be up to date.

## Schelling controls (`simulations.html`)

- Grid size: Number of rows/columns in the grid.
- Occupancy: Percentage of cells initially filled with agents.
- Type A ratio: Split between Type A and Type B among agents.
- Minimum similar neighbors: Tolerance threshold for satisfaction.
- Wrap edges: Use a torus topology; otherwise edges are borders.
- Delay per step: Rendering delay when running until convergence.
- Max steps: Safety cap to stop extremely slow convergence.

Actions: **Initialize** creates a new random configuration, **Step** advances one iteration, **Run** iterates until convergence (or pause).

Notes: the model uses Moore neighborhoods (8 neighbors); agents with no neighbors are considered satisfied; each step moves unsatisfied agents to random empty cells in parallel.

## Translations

English text is written directly in the HTML and scripts. Hebrew is looked up by the exact English text: shared strings and those of `simulations.html` are in `web/i18n.js`; every other page registers its own with `i18n.add({ 'English': 'עברית' })` at the top of its script. Two different English strings should not share the same Hebrew translation, because switching back to English looks the text up in reverse.

## Branding

- Favicon: Mouse icon at `web/icon.svg`. Replace if desired.
- HUJI logo: The header uses `web/huji-logo.svg`. Replace this file with the institution-approved asset to update the logo.
