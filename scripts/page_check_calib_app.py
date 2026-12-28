"""Browser check of the calibration app page, with Playwright and the installed Chrome.

Not a pytest module, so the normal script tests never need Playwright. Run it
against an app that is already running:

    BASALT_CALIB_URL=URL dev/scratch/playwright_venv/bin/python scripts/page_check_calib_app.py \
        [--shots DIR] [--run all|camera|imu] [--sizes 1280x720,640x480] \
        [--image-view [--frame-ms 100]] [--plots] [--options] \
        [--mockup MOCKUP.html --compare DIR]

It fails, with exit 1, on a page error, a control outside its panel or the
window and not reachable by scrolling, two controls overlapping, a page that
scrolls as a whole, a camera count written as "camera(s)", or (with --run) a
run that does not end saved.

With --image-view, each tab whose step has run in this app must show a picture
per camera with the marks the server holds for the frame, drawn on their
corners; the frame slider, its buttons and the View tick boxes must work; the
legend must name only the marks the step can make; and no frame may take
longer than --frame-ms, during the solve of each step as well.

With --plots, tab 1 must draw "Error by angle" and "Error by direction" for
each camera of a camera step run in this app, with every point inside the
axes and the x axis inside 0 to 180 and -180 to 180 degrees.

With --options, the tick boxes beside "Drop corners above" and "Hold out
every Nth frame" must turn the option on and off in the app's settings while
the number stays in the field, and a box ticked on an empty field must not
stay ticked, and the "Lens model" list must set every camera's lens model and
agree with the list of Open recording. The settings are put back afterwards.
With --run as well, the options must be locked while the step runs; give the
app a new result folder, or a run from the cache can end before the page
shows it running.

With --mockup, each view is also shown at 1280x720 beside the same view of the
approved mockup, saved as one picture per view in --compare, and the order of
the parts both pages share is checked against the mockup's: the image area
above the plot and results, the form lines of Open recording, the sections of
the left panel and of the sidebar.
"""

import argparse
import base64
import json
import sys
import os
import time
import urllib.parse
from collections.abc import Callable
from pathlib import Path
from typing import Any

from playwright.sync_api import Browser, Page, sync_playwright

RUN_WAIT_S = 3600

# Runs in the page: every visible control is inside the window sideways, and
# inside it up and down or inside a scrolling box; no two controls of one
# panel overlap; the page itself does not scroll.
LAYOUT_JS = r"""
() => {
  const bad = [];
  const name = (e) => e.tagName.toLowerCase() + (e.id ? '#' + e.id : '') + ' "' + (e.textContent || e.value || '').trim().slice(0, 30) + '"';
  const scrolls = (e) => /auto|scroll/.test(getComputedStyle(e).overflowY);
  const de = document.documentElement;
  if (de.scrollHeight > innerHeight + 1 || de.scrollWidth > innerWidth + 1) bad.push('page scrolls ' + de.scrollWidth + 'x' + de.scrollHeight);
  const controls = [...document.querySelectorAll('button,input,select')].filter((e) => e.checkVisibility() && e.getBoundingClientRect().width > 0);
  for (const e of controls) {
    const b = e.getBoundingClientRect();
    if (b.left < -1 || b.right > innerWidth + 1) bad.push('outside sideways: ' + name(e));
    let inScroll = false;
    for (let n = e.parentElement; n; n = n.parentElement) if (scrolls(n)) inScroll = true;
    if (!inScroll && (b.top < -1 || b.bottom > innerHeight + 1)) bad.push('outside up or down: ' + name(e));
  }
  const panel = (e) => e.closest('.panel,header,.logbar,.dlg');
  // WHY: rows scrolled out of a list still have boxes under the dialog's
  // footer; only the part shown inside each scrolling box can overlap.
  const shown = (e) => {
    const r = e.getBoundingClientRect();
    let top = r.top, bottom = r.bottom;
    for (let n = e.parentElement; n; n = n.parentElement) {
      if (!scrolls(n)) continue;
      const c = n.getBoundingClientRect();
      top = Math.max(top, c.top); bottom = Math.min(bottom, c.bottom);
    }
    return { left: r.left, right: r.right, top, bottom };
  };
  controls.forEach((e, i) => controls.slice(i + 1).forEach((f) => {
    if (panel(e) !== panel(f)) return;
    const a = shown(e), b = shown(f);
    if (Math.min(a.right, b.right) - Math.max(a.left, b.left) > 1 && Math.min(a.bottom, b.bottom) - Math.max(a.top, b.top) > 1) bad.push('overlap: ' + name(e) + ' / ' + name(f));
  }));
  return { bad, font: document.fonts.check("12px 'Chakra Petch'") };
}
"""


def check_layout(page: Page, label: str, errors: list[str], problems: list[str]) -> None:
    page.wait_for_timeout(400)
    verdict = page.evaluate(LAYOUT_JS)
    for item in verdict['bad']:
        problems.append(f'{label}: {item}')
    if 'camera(s)' in page.inner_text('body'):
        problems.append(f'{label}: a camera count reads "camera(s)"')
    if not verdict['font']:
        problems.append(f'{label}: Chakra Petch not loaded')
    for e in errors:
        problems.append(f'{label}: page error: {e}')
    errors.clear()


def state(page: Page) -> dict:
    return page.evaluate("""async () => {
      const t = new URLSearchParams(location.search).get('t');
      const r = await fetch('/api/state', { headers: { 'X-Calib-Token': t } });
      return r.json();
    }""")


def shot(page: Page, shots: Path | None, name: str) -> None:
    if shots:
        page.screenshot(path=str(shots / f'{name}.png'))


def go(page: Page, view: str) -> None:
    """Show a view: 'open', 'cam' or 'imu'. Open recording has no tabs; its
    OPEN button leads to the cameras tab, as in the mockup."""
    if view == 'open':
        if page.is_visible('#tab-open'):
            page.click('#tab-open')
    elif page.is_visible('#view-open'):
        page.click('#b-open')
        if view == 'imu':
            page.click('#tab-imu')
    else:
        page.click('#tab-cam' if view == 'cam' else '#tab-imu')


def check_views(page: Page, size: str, shots: Path | None, errors: list[str], problems: list[str]) -> None:
    go(page, 'open')
    check_layout(page, f'{size} open', errors, problems)
    shot(page, shots, f'{size}_open')
    go(page, 'cam')
    check_layout(page, f'{size} cameras', errors, problems)
    # WHY: with no recording chosen the sidebar read "0 camera(s), ".
    if not state(page)['config']['dataset_path'] and page.inner_text('#side-recinfo') != 'Choose one on Open recording.':
        problems.append(f'{size} cameras: no recording, but the sidebar reads {page.inner_text("#side-recinfo")!r}')
    shot(page, shots, f'{size}_cameras')
    if page.is_enabled('#tab-imu'):
        page.click('#tab-imu')
        check_layout(page, f'{size} imu', errors, problems)
        shot(page, shots, f'{size}_imu')
    page.click('#b-log')
    check_layout(page, f'{size} log', errors, problems)
    page.click('#b-log')
    go(page, 'open')
    page.click('#b-dataset')
    page.wait_for_selector('#files .rec', timeout=10000)
    check_layout(page, f'{size} browse', errors, problems)
    shot(page, shots, f'{size}_browse')
    page.click('#dlg-cancel')


def time_frames_during_run(page: Page, view: dict, step: str) -> dict:
    """Step through the frames of the step's tab while its solve runs; the times the page took, ms."""
    go(page, 'imu' if step == 'imu' else 'cam')
    last = view['frames'] - 1
    times = [show_frame(page, frame) for frame in range(0, min(last, 20) + 1)]
    # Jumps as well: a far frame is not in any cache.
    times += [show_frame(page, frame) for frame in (last, last // 2, last // 3, 2 * last // 3)]
    ordered = sorted(times)
    return {'median_ms': round(ordered[len(ordered) // 2], 1), 'slowest_ms': round(ordered[-1], 1), 'frames_timed': len(times)}


def run_from_page(page: Page, step: str, shots: Path | None, problems: list[str], timing: dict | None = None,
                  options: bool = False) -> dict:
    go(page, 'open')
    if options:
        page.evaluate(WATCH_OPTIONS_JS)
    if not page.is_checked('#f-gridok'):
        page.check('#f-gridok')
        page.wait_for_timeout(500)
    if step == 'imu':
        go(page, 'imu')
        page.click('#b-run')
    else:
        # The box is hidden for a recording without IMU data, which has no IMU step to skip.
        if step == 'camera' and page.is_visible('#f-continue'):
            page.uncheck('#f-continue')
            page.wait_for_timeout(500)
        page.click('#b-runall')
    page.wait_for_timeout(1500)
    deadline = time.monotonic() + RUN_WAIT_S
    while True:
        s = state(page)
        if not s['running'] and s['progress']['job'] != 'running':
            break
        now = s['progress']['step']
        untimed = timing is not None and now in ('camera', 'imu') and now not in timing
        if untimed and s['view'][now] and s['progress']['stage'] == 'solve':
            timing[now] = time_frames_during_run(page, s['view'][now], now)
        if time.monotonic() > deadline:
            problems.append('run did not end')
            return s
        time.sleep(0.3 if untimed else 2)
    page.wait_for_timeout(1500)
    if options:
        check_options_locked(page, problems)
    shot(page, shots, f'run_{step}_end')
    go(page, 'cam')
    shot(page, shots, f'run_{step}_cameras')
    if page.is_enabled('#tab-imu'):
        go(page, 'imu')
        shot(page, shots, f'run_{step}_imu')
    return s


CAMERA_TABLE_JS = """() => {
  const box = document.getElementById('results-box'), table = document.getElementById('cam-table');
  return { hidden: table.hidden, rows: [...document.querySelectorAll('#cam-rows tr')].map((r) => [...r.cells].map((c) => c.innerText)),
    // How far the widest cell reaches past the box that clips it, px.
    past: Math.round(Math.max(...[...table.querySelectorAll('th,td')].map((c) => c.getBoundingClientRect().right)) - box.getBoundingClientRect().right
      + parseFloat(getComputedStyle(box).paddingRight)) };
}"""


def check_camera_table(page: Page, size: str, problems: list[str]) -> None:
    """Checklist 15h: under the graded rows, tab 1 has one line for each camera
    of the result: error and frames, lens and picture size, place from cam 0."""
    result = state(page)['results']['camera']
    if not result or not result['calibration']:
        # Called after a run: a result without its calibration summary is a fault, not a reason to skip.
        problems.append(f'{size} camera table: the camera result or its calibration summary is missing')
        return
    go(page, 'cam')
    table = page.evaluate(CAMERA_TABLE_JS)
    cams = result['calibration']['cameras']
    if table['hidden'] or len(table['rows']) != len(cams):
        problems.append(f'{size} camera table: {len(table["rows"])} lines for {len(cams)} camera(s)')
        return
    if table['past'] > 0:
        problems.append(f'{size} camera table: reaches {table["past"]} px past the results box')
    for i, (row, cam) in enumerate(zip(table['rows'], cams, strict=True)):
        size_text = ' x '.join(str(v) for v in cam['resolution'])
        ok = (row[0].startswith(f'cam {i}') and 'px' in row[1] and ('frames' in row[1] or 'images' in row[1]) and 'fx' in row[2] and size_text in row[2]
              and (('mm' in row[3] and 'x: ' in row[3] and 'CHECK' in row[4]) if i else (row[3] == '-' and row[4] == '')))
        if not ok:
            problems.append(f'{size} camera table: the line of cam {i} reads {row}')
    names = [r.inner_text() for r in page.locator('#results tr td:first-child').all()]
    if 'Baseline' in names or any('lens' in n for n in names):
        problems.append(f'{size} camera table: the rows above it still hold {names}')


def check_banner(page: Page, want: str | None, without: str | None, problems: list[str]) -> None:
    """The Cameras tab banner after a run: it names what happened, and nothing that did not."""
    if want is None and without is None:
        return
    go(page, 'cam')
    shown = page.is_visible('#banner')
    text = f"{page.inner_text('#banner-title')} {page.inner_text('#banner-text')}" if shown else ''
    if want is not None and want not in text:
        problems.append(f'banner: "{want}" is not in "{text}"')
    if without is not None and without in text:
        problems.append(f'banner: "{without}" is in "{text}"')


# Runs in the page: holds the next settings request back for 300 ms, so a
# request made after it would reach the app first if the page did not queue them.
SLOW_FIRST_SEND_JS = r"""
() => {
  const send = window.fetch;
  window.fetch = async (url, options) => {
    if (String(url).endsWith('/api/config')) {
      window.fetch = send;
      await new Promise((done) => setTimeout(done, 300));
    }
    return send(url, options);
  };
}
"""


def _act(page: Page, action: Callable[[], object]) -> None:
    """Do one thing in the page and wait until it has sent it and read the settings back."""
    # Without the wait the next click lands before the page has shown the
    # settings of this one, far faster than a person can click.
    with page.expect_response(lambda r: r.url.endswith('/api/state')) as reply:
        action()
    reply.value.body()
    page.evaluate('() => new Promise((done) => setTimeout(done, 0))')


def _leave(page: Page, field: str, text: str) -> None:
    """Type into a field and leave it, which is what sends its number."""
    page.fill(field, text)
    page.evaluate('document.activeElement.blur()')


def _typed(page: Page, field: str, text: str) -> None:
    """Type a number and wait for the page to send it; the same number again sends nothing."""
    if page.input_value(field) != text:
        _act(page, lambda: _leave(page, field, text))


def _option_settles(page: Page, option: tuple[str, str, str], number: float, on: bool, what: str,
                    problems: list[str]) -> None:
    """The settings and the page must both show this number and this box, the field dimmed only when off."""
    field, number_key, on_key = option
    want = {number_key: number, on_key: on}
    got, shown = {}, ()
    for _ in range(40):
        cfg = state(page)['config']
        got = {k: cfg[k] for k in want}
        dimmed = 'unused' in (page.get_attribute(field, 'class') or '')
        shown = (page.input_value(field), page.is_checked(field + '-on'), dimmed)
        if got == want and shown == (f'{number:g}' if number else '', on, not on):
            return
        page.wait_for_timeout(50)
    problems.append(f'options: {what}: settings {got}, page shows (number, box, dimmed) {shown}, wanted {want}')


def _box_needs_a_number(page: Page, option: tuple[str, str, str], label: str, action: Callable[[], object],
                        what: str, problems: list[str]) -> None:
    """A box that would be on without a number goes off, with the page's own message naming the option."""
    told = page.locator('.toast').count()
    _act(page, action)
    _option_settles(page, option, 0, False, what, problems)
    said = page.locator('.toast').all_inner_texts()
    if len(said) <= told or said[-1] != f'"{label}" needs a number; its box is off.':
        problems.append(f'options: {what}: the messages went from {told} to {said}')


def _check_option_box(page: Page, option: tuple[str, str, str], label: str, number: float,
                      before: dict[str, Any], problems: list[str]) -> None:
    """One option of tab 1 with a number: its tick box turns it on and off, and the number stays."""
    field, number_key, on_key = option
    box = field + '-on'
    text = f'{number:g}'
    # The box is clicked, not check()ed: check() fails when the page unticks
    # the box again, as it does for an empty field.
    _typed(page, field, '')
    _option_settles(page, option, 0, False, 'field emptied', problems)
    _box_needs_a_number(page, option, label, lambda: page.click(box), 'box ticked on an empty field', problems)
    _typed(page, field, text)
    _option_settles(page, option, number, False, 'number typed with the box off', problems)
    _act(page, lambda: page.click(box))
    _option_settles(page, option, number, True, 'box ticked', problems)
    _act(page, lambda: page.click(box))
    _option_settles(page, option, number, False, 'box unticked', problems)
    _act(page, lambda: page.click(box))
    _box_needs_a_number(page, option, label, lambda: _leave(page, field, ''), 'field emptied with the box on',
                        problems)
    # A number typed and its box clicked at once: the two sends must be applied
    # in that order, even when the first is slow to leave.
    page.evaluate(SLOW_FIRST_SEND_JS)
    _leave(page, field, text)
    page.click(box)
    # Long enough for the slow send to land, or the look comes before it.
    page.wait_for_timeout(800)
    _option_settles(page, option, number, True, 'number typed and the box clicked at once', problems)
    # Put back what the app had, through the page, so the page shows it too.
    _typed(page, field, f'{before[number_key]:g}' if before[number_key] else '')
    if page.is_checked(box) != before[on_key]:
        _act(page, lambda: page.click(box))
    _option_settles(page, option, before[number_key], before[on_key], 'settings put back', problems)


def check_option_boxes(page: Page, problems: list[str]) -> None:
    """Tab 1 Options: a tick box, not an empty field, turns each option with a number on and off."""
    go(page, 'cam')
    page.evaluate("document.getElementById('d-options').open = true")
    keys = ('reject_px', 'reject_on', 'holdout_every', 'holdout_on', 'cam_types')
    before = {k: v for k, v in state(page)['config'].items() if k in keys}
    _check_option_box(page, ('#o-reject', 'reject_px', 'reject_on'), 'Drop corners above, px', 2.5, before, problems)
    _check_option_box(page, ('#o-holdout', 'holdout_every', 'holdout_on'), 'Hold out every Nth frame', 5, before,
                      problems)
    # The lens model of Open recording is in Options too, one model for every camera.
    if not before['cam_types']:
        problems.append('options: the app has no camera list, so the lens model was not checked')
        return
    if len(set(before['cam_types'])) > 1:
        # One choice sets every camera, so the list cannot put a mixed set back.
        problems.append(f"options: the cameras have {before['cam_types']}, so the lens model was not checked")
        return
    other = 'kb4' if before['cam_types'][0] != 'kb4' else 'ds'
    for lens in (other, before['cam_types'][0]):
        _act(page, lambda: page.select_option('#o-lens', lens))
        got = state(page)['config']['cam_types']
        shown = (page.input_value('#o-lens'), page.input_value('#f-lens'))
        if got != [lens] * len(before['cam_types']) or shown != (lens, lens):
            problems.append(f'options: lens model {lens} chosen: settings {got}, Options and Open recording show {shown}')


# Runs in the page before a run: notes every option that can still be changed
# at a moment when Cancel is on, which is only while the page shows a step running.
WATCH_OPTIONS_JS = r"""
() => {
  const ids = ['o-reject', 'o-reject-on', 'o-holdout', 'o-holdout-on', 'o-readmit', 'o-lens', 'o-terms'];
  const seen = window.optionsLock = { ran: false, free: [] };
  const cancel = document.getElementById('b-cancel');
  new MutationObserver(() => {
    if (cancel.disabled) return;
    seen.ran = true;
    for (const id of ids) if (!document.getElementById(id).disabled && !seen.free.includes(id)) seen.free.push(id);
  }).observe(cancel, { attributes: true, attributeFilter: ['disabled'] });
}
"""


def check_options_locked(page: Page, problems: list[str]) -> None:
    """After a run watched by WATCH_OPTIONS_JS: the Options of tab 1 could not be changed during it."""
    seen = page.evaluate('window.optionsLock')
    if not seen['ran']:
        problems.append('options: the page never showed the step running, so the lock was not checked')
    if seen['free']:
        problems.append(f"options: {seen['free']} could be changed while a step ran")


# Runs in the page: what each camera's picture shows against the marks the
# server holds for that frame. Returns the problems found.
IMAGE_VIEW_JS = r"""
async ([frame, step]) => {
  const bad = [];
  const token = new URLSearchParams(location.search).get('t');
  const shown = window.calibMarks();
  const canvases = [...document.querySelectorAll('#images canvas')];
  if (!shown.length || shown.length !== canvases.length) return ['no picture is shown'];
  for (let cam = 0; cam < shown.length; cam++) {
    const s = shown[cam], cv = canvases[cam], at = `frame ${frame} cam ${cam}: `;
    if (!s.loaded || s.frame !== frame) { bad.push(at + 'picture not loaded'); continue; }
    const m = await (await fetch(`/api/overlay?step=${step}&i=${frame}&cam=${cam}`, { headers: { 'X-Calib-Token': token } })).json();
    // Every View tick box is on when the page opens.
    const want = m.corners.length + m.detector_rejected.length + m.first_guess.length + (m.solved && m.has_pose ? m.solved_points.length : 0);
    if (s.marks.length !== want) bad.push(at + `${s.marks.length} marks drawn, ${want} expected`);
    const W = cv.clientWidth, H = cv.clientHeight, scale = Math.min(W / s.fullW, H / s.fullH);
    const x0 = (W - s.fullW * scale) / 2, y0 = (H - s.fullH * scale) / 2;
    const corners = s.marks.filter((k) => ['used', 'held', 'rej', 'nopose'].includes(k.kind));
    corners.forEach((k, i) => {
      if (Math.abs(k.x - m.corners[i][0]) > 0.01 || Math.abs(k.y - m.corners[i][1]) > 0.01) bad.push(at + `corner ${i} is not the server's`);
    });
    for (const k of s.marks) {
      // A corner at (0, 0) is the middle of the first pixel.
      if (Math.abs(k.px - (x0 + (k.x + 0.5) * scale)) > 0.6 || Math.abs(k.py - (y0 + (k.y + 0.5) * scale)) > 0.6) { bad.push(at + 'a mark is drawn off its place'); break; }
      if (['solve', 'init'].includes(k.kind)) continue;  // a corner out of view is solved outside the picture
      if (k.px < x0 - 1 || k.px > x0 + s.fullW * scale + 1 || k.py < y0 - 1 || k.py > y0 + s.fullH * scale + 1) { bad.push(at + 'a mark is outside the picture'); break; }
    }
    const kinds = new Set(s.marks.map((k) => k.kind));
    if (m.dropped ? !kinds.has('rej') : m.solved && !m.has_pose ? !kinds.has('nopose') : m.held_out ? !kinds.has('held') : m.rejected.length === m.corners.length ? false : !kinds.has('used')) bad.push(at + 'the frame is drawn with the wrong mark');
    // The picture itself is drawn: its pixels are not all one value.
    const g = cv.getContext('2d'), dpr = cv.width / W;
    const d = g.getImageData(Math.round((x0 + 2) * dpr), Math.round((y0 + s.fullH * scale / 2) * dpr), Math.round((s.fullW * scale - 4) * dpr), 1).data;
    let lo = 255, hi = 0;
    for (let i = 0; i < d.length; i += 4) { lo = Math.min(lo, d[i]); hi = Math.max(hi, d[i]); }
    if (hi - lo < 10) bad.push(at + 'the picture is blank');
    if (!s.caption || /not built/.test(s.caption)) bad.push(at + `caption reads "${s.caption}"`);
  }
  return bad;
}
"""


def wait_shown(page: Page, frame: int) -> None:
    """Wait until every camera shows the frame."""
    # NOTE: not page.wait_for_function, which the page's script rules refuse.
    deadline = time.monotonic() + 20
    while not page.evaluate('(n) => window.calibMarks().length > 0 && window.calibMarks().every((c) => c.frame === n)', frame):
        if time.monotonic() > deadline:
            raise TimeoutError(f'frame {frame} was not shown')
        page.wait_for_timeout(20)


def show_frame(page: Page, frame: int) -> float:
    """Move the frame slider and wait for the pictures; the time the page took, ms."""
    page.evaluate("(n) => { const f = document.getElementById('frame'); f.value = n; f.dispatchEvent(new Event('input')); }", frame)
    wait_shown(page, frame)
    return float(page.evaluate('() => window.calibMarks()[0].ms'))


# What a plot of tab 1 shows: its tab's name, the text under the x axis, and the axis ends it must stay inside.
ANGLE_PLOTS = {'angle': ('Error by angle', 'angle from the centre, degrees', 0.0, 180.0),
               'dir': ('Error by direction', 'direction around the centre, degrees (0 = down, 90 = right)', -180.0, 180.0)}
# The drawn plot: series, points and the range of each axis. `plot`, `plotKind` and `tab` are the page's own
# variables.
PLOT_JS = """() => (!plot || !document.getElementById('plot-empty').hidden ? null : {
  kind: plotKind[tab], series: plot.series.length - 1,
  points: plot.data.slice(1).map((y) => y.filter((v) => v !== null).length),
  lowest: Math.min(...plot.data.slice(1).flat().filter((v) => v !== null)),
  highest: Math.max(...plot.data.slice(1).flat().filter((v) => v !== null)),
  x: [plot.scales.x.min, plot.scales.x.max], y: [plot.scales.y.min, plot.scales.y.max],
  first: plot.data[0][0], last: plot.data[0][plot.data[0].length - 1],
  ends_drawn: [0, plot.data[0].length - 1].every((j) => plot.data.slice(1).some((y) => y[j] !== null)),
  label: plot.axes[0].label, y_label: plot.axes[1].label,
  names: plot.series.slice(1).map((s) => s.label),
  legend: document.getElementById('plot-legend').hidden ? null : document.getElementById('plot-legend').innerText,
  overflow: Math.round(plot.root.getBoundingClientRect().bottom - document.getElementById('plot').getBoundingClientRect().bottom) })"""
# What a plot of tab 2 shows: its tab's name, the text beside the y axis, and its series when a solve exists.
MOTION_SERIES = [f'{axis} {what}' for what in ('reading', 'fitted') for axis in 'xyz']
MOTION_LEGEND = {'accel': 'readings', 'gyro': 'readings', 'pos': 'from the grid', 'rot': 'angle between'}
MOTION_PLOTS = {'accel': ('Accel', 'm/s²', MOTION_SERIES),
                'gyro': ('Gyro', 'rad/s', MOTION_SERIES),
                'pos': ('Position', 'm', [f'{axis} {what}' for what in ('from the grid', 'fitted') for axis in 'xyz']),
                'rot': ('Rotation error', 'degrees', ['fitted against measured'])}


def check_angle_plots(page: Page, problems: list[str], shots: Path | None, size: str) -> dict:
    """Checklist 15c: tab 1 draws "Error by angle" and "Error by direction" for
    each camera, with every point inside the axes and no empty end on the x axis."""
    view = state(page)['view']['camera']
    if not view or not view['solved']:
        problems.append('plots: the app holds no solved camera step; run one first (--run)')
        return {}
    go(page, 'cam')
    cams = view['cams']
    seen: dict = {}
    for kind, (name, label, low, high) in ANGLE_PLOTS.items():
        drawn = _draw_plot(page, kind, name, problems)
        if not drawn:
            continue
        seen[kind] = drawn
        if drawn['series'] != cams or min(drawn['points']) == 0:
            problems.append(f'plots: "{name}" has {drawn["points"]} points for {cams} camera(s)')
        if drawn['label'] != label:
            problems.append(f'plots: "{name}" has the x axis text "{drawn["label"]}"')
        # The plot library's own legend ran out of the box; cameras are named in the line above, one camera not at all.
        named = drawn['legend'] or ''
        if drawn['overflow'] > 1 or page.locator('#plot .u-legend').count() or (f'cam {cams - 1}' in named) != (cams > 1):
            problems.append(f'plots: "{name}" runs {drawn["overflow"]} px out of its box, or its legend reads "{named}" for {cams} camera(s)')
        shot(page, shots, f'{size}_plot_{kind}')
        if not (low <= drawn['x'][0] <= drawn['first'] < drawn['last'] <= drawn['x'][1] <= high):
            problems.append(f'plots: "{name}" has points from {drawn["first"]} to {drawn["last"]} on the x axis {drawn["x"]}')
        if not drawn['ends_drawn']:
            problems.append(f'plots: "{name}" has an end of its x axis with no point')
        if not (drawn['y'][0] <= drawn['lowest'] and drawn['highest'] <= drawn['y'][1]) or drawn['lowest'] < 0:
            problems.append(f'plots: "{name}" has points from {drawn["lowest"]} to {drawn["highest"]} px on the y axis {drawn["y"]}')
    # Checklist 12a: the two plots of every run also hold all their points and stay in their box.
    for kind, name in (('solver', 'Solver error'), ('image', 'Error per image')):
        # NOTE: the solver error of the camera step is kept by the open page only, so a page loaded after
        # RUN ALL went on to the IMU step has none to draw. An empty plot is not checked.
        page.locator(f'#plottabs button[data-kind="{kind}"]').click()
        page.wait_for_timeout(500)
        if page.is_visible('#plot-empty'):
            continue
        drawn = _draw_plot(page, kind, name, problems)
        if drawn and (not (drawn['y'][0] <= drawn['lowest'] and drawn['highest'] <= drawn['y'][1]) or min(drawn['points']) == 0
                      or drawn['overflow'] > 1):
            problems.append(f'plots: "{name}" has points from {drawn["lowest"]} to {drawn["highest"]} on the y axis {drawn["y"]}, '
                            f'{drawn["points"]} points, {drawn["overflow"]} px out of its box')
    return seen


def _draw_plot(page: Page, kind: str, name: str, problems: list[str]) -> dict | None:
    """Press a plot tab and wait until that plot is drawn."""
    button = page.locator(f'#plottabs button[data-kind="{kind}"]')
    if button.count() != 1 or button.inner_text() != name:
        problems.append(f'plots: no plot tab named "{name}"')
        return None
    button.click()
    deadline = time.monotonic() + 20
    # NOTE: not page.wait_for_function, which the page's script rules refuse.
    while time.monotonic() < deadline:
        drawn = page.evaluate(PLOT_JS)
        if drawn and drawn['kind'] == kind:
            return drawn
        page.wait_for_timeout(20)
    problems.append(f'plots: "{name}" was not drawn')
    return None


def check_motion_plots(page: Page, problems: list[str], shots: Path | None, size: str) -> dict:
    """Checklist 15d: tab 2 draws "Accel", "Gyro", "Position" and "Rotation error"
    with readings and fitted values, every point inside the axes."""
    view = state(page)['view']['imu']
    if not view or not view['solved']:
        return {}
    go(page, 'imu')
    seen: dict = {}
    for kind, (name, unit, names) in MOTION_PLOTS.items():
        drawn = _draw_plot(page, kind, name, problems)
        if not drawn:
            continue
        seen[kind] = drawn
        shot(page, shots, f'{size}_plot_{kind}')
        if drawn['names'] != names or min(drawn['points']) < 10:
            problems.append(f'plots: "{name}" has the series {drawn["names"]} with {drawn["points"]} points')
        # WHY: uPlot's own legend of six series ran out of the plot's box; the page names the colours in a line.
        if drawn['overflow'] > 1 or MOTION_LEGEND[kind] not in (drawn['legend'] or ''):
            problems.append(f'plots: "{name}" runs {drawn["overflow"]} px out of its box, or its legend reads "{drawn["legend"]}"')
        if drawn['label'] != 'time, s' or drawn['y_label'] != unit:
            problems.append(f'plots: "{name}" has the axis texts "{drawn["label"]}" and "{drawn["y_label"]}"')
        if not (drawn['x'][0] <= drawn['first'] < drawn['last'] <= drawn['x'][1]):
            problems.append(f'plots: "{name}" has points from {drawn["first"]} to {drawn["last"]} s on the x axis {drawn["x"]}')
        if not (drawn['y'][0] <= drawn['lowest'] and drawn['highest'] <= drawn['y'][1]):
            problems.append(f'plots: "{name}" has points from {drawn["lowest"]} to {drawn["highest"]} on the y axis {drawn["y"]}')
    return seen


def check_vignette_plot(page: Page, problems: list[str], shots: Path | None, size: str) -> dict:
    """Checklist 15e: on tab 1's "Vignette" plot the button "Fit vignette" fits
    the vignette and the plot then shows one curve for each camera."""
    view = state(page)['view']['camera']
    if not view or not view['solved']:
        return {}
    go(page, 'cam')
    tab_button = page.locator('#plottabs button[data-kind="vign"]')
    if tab_button.count() != 1 or tab_button.inner_text() != 'Vignette':
        problems.append('plots: no plot tab named "Vignette"')
        return {}
    tab_button.click()
    fit = page.locator('#b-vignette')
    if not fit.is_visible() or fit.is_disabled():
        problems.append('plots: "Fit vignette" is not shown or cannot be pressed after a camera step')
        return {}
    if 'Press Fit vignette' not in page.locator('#plot-empty').inner_text():
        problems.append(f'plots: the empty Vignette plot reads "{page.locator("#plot-empty").inner_text()}"')
    camera_state = state(page)['progress']['camera_state']
    fit.click()
    deadline = time.monotonic() + 120
    # NOTE: not page.wait_for_function, which the page's script rules refuse.
    while time.monotonic() < deadline and state(page)['progress']['vignette_state'] not in ('done', 'failed'):
        page.wait_for_timeout(50)
    if state(page)['progress']['vignette_state'] != 'done':
        problems.append(f'plots: the vignette job ended as "{state(page)["progress"]["vignette_state"]}"')
        return {}
    drawn = _draw_plot(page, 'vign', 'Vignette', problems)
    if not drawn:
        return {}
    shot(page, shots, f'{size}_plot_vign')
    if drawn['series'] != view['cams'] or min(drawn['points']) < 10:
        problems.append(f'plots: "Vignette" has {drawn["points"]} points for {view["cams"]} camera(s)')
    if drawn['label'] != 'distance from the optical centre, px' or drawn['y_label'] != 'brightness':
        problems.append(f'plots: "Vignette" has the axis texts "{drawn["label"]}" and "{drawn["y_label"]}"')
    if drawn['overflow'] > 1 or 'cam 0' not in (drawn['legend'] or ''):
        problems.append(f'plots: "Vignette" runs {drawn["overflow"]} px out of its box, or its legend reads "{drawn["legend"]}"')
    if not (drawn['x'][0] <= drawn['first'] < drawn['last'] <= drawn['x'][1] and drawn['ends_drawn']):
        problems.append(f'plots: "Vignette" has points from {drawn["first"]} to {drawn["last"]} px on the x axis {drawn["x"]}')
    if not (drawn['y'][0] <= drawn['lowest'] and drawn['highest'] <= drawn['y'][1]):
        problems.append(f'plots: "Vignette" has points from {drawn["lowest"]} to {drawn["highest"]} on the y axis {drawn["y"]}')
    if state(page)['progress']['camera_state'] != camera_state or not page.locator('#tab-cam.on').count():
        problems.append('plots: the vignette job changed the camera step state or left tab 1')
    return {'vign': drawn}


SINGLE_PRESSES = ('load_dataset', 'detect_corners', 'init_cam_intr', 'init_cam_poses', 'init_cam_extr', 'init_opt',
                  'optimize', 'optimize')


def check_single_steps(page: Page, problems: list[str]) -> None:
    """Checklist 15f: "Single steps" is closed until opened, has the buttons the
    app offers, and each press of tab 1's buttons says what it did.
    NOTE: the presses load the recording again, so the step reads not run after this check."""
    before = state(page)
    # Tab 2 cannot be opened for a recording without IMU data.
    imu_tab = page.locator('#tab-imu').is_enabled()
    if before['results']['camera'] and imu_tab:
        # Tab 2 names the lens model of the camera result it starts from, not the page's lens terms.
        go(page, 'imu')
        lens = page.inner_text('#side-recinfo')
        types = {c['type'] for c in before['results']['camera']['calibration']['cameras']}
        if not lens.startswith('Lens model ') or not all(t in lens for t in types) or ('pinhole-radtan8' not in types and 'term' in lens):
            problems.append(f'single steps: tab 2 starts from "{lens}" for the lens models {sorted(types)}')
    go(page, 'cam')
    if page.evaluate("document.getElementById('d-single').open"):
        problems.append('single steps: the panel is open before anyone opened it')
    page.evaluate("document.getElementById('d-single').open = true")
    names = page.locator('#single-btns button').all_inner_texts()
    if names != [f'{i + 1}. {n}' for i, n in enumerate(state(page)['single']['camera'])]:
        problems.append(f'single steps: tab 1 has the buttons {names}')
    for button in SINGLE_PRESSES:
        page.click(f'#single-btns button[data-single="{button}"]')
        deadline = time.monotonic() + 120
        press = None
        # NOTE: not page.wait_for_function, which the page's script rules refuse.
        while time.monotonic() < deadline:
            s = state(page)
            press = s['progress']['press']
            if not s['running'] and press and press['button'] == button and press['state'] != 'running':
                break
            page.wait_for_timeout(50)
        # The page draws the press a moment after the app reports it.
        note = ''
        while time.monotonic() < deadline:
            note = page.inner_text('#single-note')
            if note == f'{button}: done' or 'failed' in note:
                break
            page.wait_for_timeout(50)
        if not press or press['state'] != 'done' or note != f'{button}: done':
            problems.append(f'single steps: after {button} the press is {press} and the panel reads "{note}"')
            return
    s = state(page)
    if not s['view']['camera'] or not s['view']['camera']['solved']:
        problems.append(f'single steps: after optimize the view is {s["view"]["camera"]}')
    if s['progress']['camera_state'] != 'not_run' or not page.locator('#tab-cam.on').count():
        problems.append(f'single steps: the step reads {s["progress"]["camera_state"]} after presses, or the page left tab 1')
    if imu_tab:
        go(page, 'imu')
        names = page.locator('#single-btns button').all_inner_texts()
        if names != [f'{i + 1}. {n}' for i, n in enumerate(s['single']['imu'])]:
            problems.append(f'single steps: tab 2 has the buttons {names}')
        go(page, 'cam')


def check_key(page: Page, problems: list[str], step: str) -> None:
    """The key names every kind of mark drawn, only the kinds the step can
    make, and none whose View tick box is off."""
    legend_js = "() => [...document.querySelectorAll('#legend span')].filter((e) => e.checkVisibility()).map((e) => e.dataset.kind)"
    legend = page.evaluate(legend_js)
    # The camera + IMU step holds no frame out and rejects no corner.
    wanted = ['used', 'solve', 'detector', 'nopose', 'init'] if step == 'imu' else ['used', 'solve', 'held', 'rej', 'detector', 'nopose', 'init']
    if legend != wanted:
        problems.append(f'image view: the legend shows {legend}, not {wanted}')
    page.check('#v-init')
    legend = page.evaluate(legend_js)
    drawn = set(page.evaluate('() => window.calibMarks().flatMap((c) => c.marks.map((m) => m.kind))'))
    if drawn - set(legend) or 'init' not in legend:
        problems.append(f'image view: the key {legend} misses marks drawn, {sorted(drawn)}')
    page.uncheck('#v-init')
    page.uncheck('#v-solve')
    if {'init', 'solve'} & set(page.evaluate(legend_js)):
        problems.append('image view: the key names marks whose tick boxes are off')
    page.check('#v-solve')
    page.check('#v-init')


def check_zoom(page: Page, problems: list[str]) -> None:
    """Scrolling over a picture zooms about the pointer with the marks kept
    on their corners, dragging moves it, and a double click shows the whole
    picture again."""
    marks = lambda: page.evaluate('() => window.calibMarks()[0]')  # noqa: E731
    before = marks()
    corners = [m for m in before['marks'] if m['kind'] == 'used']
    if len(corners) < 2:
        problems.append('image view: zoom not checked, the frame has under two used corners')
        return
    page.locator('#images canvas').first.scroll_into_view_if_needed()
    box = page.locator('#images canvas').first.bounding_box()
    a = corners[0]
    # The page is told the pointer's place in whole px, so the pointer is put on one.
    at = (round(box['x'] + a['px']), round(box['y'] + a['py']))
    off = (a['px'] - (at[0] - box['x']), a['py'] - (at[1] - box['y']))
    page.mouse.move(*at)
    for _ in range(12):
        page.mouse.wheel(0, -100)
    page.wait_for_function('() => window.calibMarks()[0].zoom > 14')
    # A sideways scroll is not a zoom.
    page.mouse.wheel(100, 0)
    after = marks()
    if abs(after['zoom'] - 1.25 ** 12) > 0.01:
        problems.append(f"image view: twelve notches and a sideways scroll gave zoom {after['zoom']:.2f}")
    b = next(m for m in after['marks'] if m['x'] == a['x'] and m['y'] == a['y'])
    # The point under the pointer stays; a corner off[] px from it is zoom times as far.
    slip = (b['px'] - a['px'] - off[0] * (after['zoom'] - 1), b['py'] - a['py'] - off[1] * (after['zoom'] - 1))
    if abs(slip[0]) > 0.1 or abs(slip[1]) > 0.1:
        problems.append(f"image view: zooming moved the point under the pointer by {slip[0]:.2f}, {slip[1]:.2f} px")
    # A corner sits on the middle of its pixel: half a pixel of the recording
    # is over two screen px at this zoom.
    scale = min(box['width'] / after['fullW'], box['height'] / after['fullH']) * after['zoom']
    want = (box['width'] / 2 + (a['x'] + 0.5 - after['cx']) * scale, box['height'] / 2 + (a['y'] + 0.5 - after['cy']) * scale)
    if scale < 2 or abs(b['px'] - want[0]) > 0.3 or abs(b['py'] - want[1]) > 0.3:
        problems.append(f"image view: at {scale:.1f} screen px to one, a corner is drawn {b['px'] - want[0]:.2f}, {b['py'] - want[1]:.2f} px off the middle of its pixel")
    # Two corners are zoom times further apart on the screen, so the marks moved with the picture.
    far = lambda ms: next(m for m in ms if m['x'] == corners[1]['x'] and m['y'] == corners[1]['y'])  # noqa: E731
    apart = lambda p, q: ((p['px'] - q['px']) ** 2 + (p['py'] - q['py']) ** 2) ** 0.5  # noqa: E731
    grew = (apart(far(after['marks']), b), apart(far(before['marks']), a))
    if abs(grew[0] - grew[1] * after['zoom']) > 1:
        problems.append(f"image view: at zoom {after['zoom']:.2f} two corners are {grew[0]:.1f} px apart, {grew[1]:.1f} px before")
    if f"zoom x{after['zoom']:.1f}" not in after['caption']:
        problems.append(f"image view: the caption reads \"{after['caption']}\" at zoom {after['zoom']:.1f}")
    page.mouse.down()
    page.mouse.move(at[0] + 30, at[1] + 20, steps=3)
    page.mouse.up()
    c = next(m for m in marks()['marks'] if m['x'] == a['x'] and m['y'] == a['y'])
    if abs(c['px'] - b['px'] - 30) > 0.1 or abs(c['py'] - b['py'] - 20) > 0.1:
        problems.append(f"image view: a drag of 30, 20 px moved the picture {c['px'] - b['px']:.1f}, {c['py'] - b['py']:.1f} px")
    page.mouse.dblclick(box['x'] + box['width'] / 2, box['y'] + box['height'] / 2)
    back = marks()
    d = next(m for m in back['marks'] if m['x'] == a['x'] and m['y'] == a['y'])
    if back['zoom'] != 1 or abs(d['px'] - a['px']) > 0.01 or abs(d['py'] - a['py']) > 0.01:
        problems.append(f"image view: a double click left the zoom at {back['zoom']}")


def check_image_view(page: Page, problems: list[str], limit_ms: float, step: str) -> dict:
    """Checklist 15a and 15b: pictures with the server's marks on them, the
    frame controls, the View tick boxes, the legend, and the time one frame
    takes, on the tab of step ('camera' or 'imu')."""
    all_problems, problems = problems, []
    # Asked before the tab is opened: a recording without IMU data has tab 2 switched off.
    view = state(page)['view'][step]
    if not view or not view['frames']:
        return {}
    go(page, 'imu' if step == 'imu' else 'cam')
    last = view['frames'] - 1
    times = []
    for frame in sorted({0, last // 2, last}):
        times.append(show_frame(page, frame))
        problems.extend('image view: ' + p for p in page.evaluate(IMAGE_VIEW_JS, [frame, step]))
    # Stepping, for the time per frame, and the buttons.
    show_frame(page, 0)
    for frame in range(1, min(last, 30) + 1):
        page.click('#b-next')
        wait_shown(page, frame)
        times.append(float(page.evaluate('() => window.calibMarks()[0].ms')))
    page.click('#b-prev')
    if page.input_value('#frame') != str(max(0, min(last, 30) - 1)):
        problems.append(f'image view: the previous button left the slider at {page.input_value("#frame")}')
    if max(times) > limit_ms:
        problems.append(f'image view: a frame took {max(times):.0f} ms, over {limit_ms:.0f} ms')
    # Each View tick box takes its marks away.
    show_frame(page, last // 2)
    count = lambda kinds: page.evaluate('(k) => window.calibMarks()[0].marks.filter((m) => k.includes(m.kind)).length', kinds)  # noqa: E731
    for box, kinds in (('#v-corners', ['used', 'held', 'nopose']), ('#v-solve', ['solve']), ('#v-rejected', ['rej', 'detector'])):
        before = count(kinds)
        page.uncheck(box)
        if count(kinds) != 0:
            problems.append(f'image view: {box} off still draws its marks')
        page.check(box)
        if count(kinds) != before:
            problems.append(f'image view: {box} on again does not draw its marks')
    if not page.is_checked('#v-init') or not page.is_checked('#v-ids'):
        problems.append('image view: a View tick box is off when the page opens')
    if view['solved'] and count(['init']) == 0:
        problems.append('image view: First guess draws nothing')
    page.uncheck('#v-init')
    if count(['init']) != 0:
        problems.append('image view: First guess off still draws')
    page.check('#v-init')
    check_key(page, problems, step)
    check_zoom(page, problems)
    all_problems.extend(p.replace('image view:', f'image view, {step} step:', 1) for p in problems)
    ordered = sorted(times)
    return {'frames': view['frames'], 'median_ms': round(ordered[len(ordered) // 2], 1), 'slowest_ms': round(ordered[-1], 1)}


# The same view of the app and of the mockup. The mockup is driven by its
# address; its sample-data controls bar is hidden so both have equal height.
COMPARE_VIEWS = [
    ('open', 'open', 'view=open&{setup}'),
    ('cameras', 'cam', 'view=cam&{setup}&cam=saved'),
    ('options', 'options', 'view=cam&{setup}&cam=saved'),
    ('imu', 'imu', 'view=imu&{setup}&cam=saved&imu=saved'),
    ('browse', 'browse', 'view=open&{setup}'),
]

# The mockup's recording for the app's: two cameras with IMU, or one camera.
MOCKUP_SETUPS = {'two': 'rec=air_02&cams=lr', 'one': 'rec=gopro&cams=l'}

# Runs in either page: the order of the parts both share, top to bottom.
LANDMARKS_JS = r"""
() => {
  const vis = (e) => e && e.checkVisibility();
  const texts = (q) => [...document.querySelectorAll(q)].filter(vis).map((e) => e.textContent.trim());
  const images = document.querySelector('.images'), lower = document.querySelector('.lower');
  return {
    imagesAboveResults: vis(images) && vis(lower) ? images.getBoundingClientRect().bottom <= lower.getBoundingClientRect().top : null,
    formLines: texts('.form .line > .k'),
    leftPanel: texts('.pick h3'),
    sidebar: texts('.side summary'),
    dialog: !!vis(document.querySelector('.dlg')),
  };
}
"""

# Owner decision 2026-12-21: no single-step buttons.
DROPPED_SIDEBAR = {'Single steps'}


def compare_landmarks(name: str, view: str, app: dict, mock: dict, problems: list[str]) -> None:
    if view in ('cam', 'options', 'imu') and mock['imagesAboveResults'] is None:
        problems.append(f'compare {name}: the mockup shows no image area, so its order was not checked')
    if mock['imagesAboveResults'] and not app['imagesAboveResults']:
        problems.append(f'compare {name}: the image area is not above the plot and results')
    if mock['dialog'] != app['dialog']:
        problems.append(f'compare {name}: folder browser open in app {app["dialog"]}, mockup {mock["dialog"]}')
    if mock['formLines'] != app['formLines']:
        problems.append(f'compare {name}: form lines {app["formLines"]}, mockup {mock["formLines"]}')
    if mock['leftPanel'] != app['leftPanel']:
        problems.append(f'compare {name}: left panel {app["leftPanel"]}, mockup {mock["leftPanel"]}')
    want = [t for t in mock['sidebar'] if t not in DROPPED_SIDEBAR]
    if want != app['sidebar']:
        problems.append(f'compare {name}: sidebar {app["sidebar"]}, mockup {want}')


def _png_uri(data: bytes) -> str:
    return 'data:image/png;base64,' + base64.b64encode(data).decode()


def side_by_side(browser: Browser, app_png: bytes, mock_png: bytes, out: Path, name: str) -> None:
    page = browser.new_page(viewport={'width': 2600, 'height': 760})
    img = _png_uri
    page.set_content(
        '<body style="margin:0;background:#000;color:#fff;font:14px sans-serif;display:flex;gap:40px">'
        f'<div><div>app: {name}</div><img src="{img(app_png)}"></div>'
        f'<div><div>mockup: {name}</div><img src="{img(mock_png)}"></div></body>')
    page.wait_for_timeout(200)
    page.screenshot(path=str(out / f'compare_{name}.png'), full_page=True)
    page.close()


def compare_with_mockup(browser: Browser, url: str, mockup: Path, out: Path, setup: str, problems: list[str]) -> None:
    out.mkdir(parents=True, exist_ok=True)
    errors: list[str] = []
    app = browser.new_page(viewport={'width': 1280, 'height': 720})
    mock = browser.new_page(viewport={'width': 1280, 'height': 720})
    for p in (app, mock):
        p.on('pageerror', lambda e: errors.append(str(e)))
    app.goto(url)
    app.wait_for_selector('nav button.on, #view-open:not([hidden])', timeout=20000)
    for view_name, view, address in COMPARE_VIEWS:
        name = f'{setup}_{view_name}'
        if view == 'imu' and not app.is_enabled('#tab-imu'):
            continue  # one camera without IMU data: no tab 2, as in the mockup
        if view == 'browse':
            go(app, 'open')
            app.click('#b-dataset')
            app.wait_for_selector('#files .rec', timeout=10000)
        else:
            go(app, 'cam' if view == 'options' else view)
            if view == 'options' and not app.is_visible('#opt-cam'):
                app.click('#d-options summary')
        app.wait_for_timeout(600)
        mock.goto(mockup.resolve().as_uri() + '#' + address.format(setup=MOCKUP_SETUPS[setup]))
        # WHY: the mockup keeps open sections across address changes, so one
        # view's open Options showed in the next.
        mock.reload()
        mock.add_style_tag(content='#mock{display:none!important}')
        mock.wait_for_timeout(600)
        if view == 'browse':
            mock.click('[data-browse=open]')
            mock.wait_for_timeout(300)
        if view == 'options':
            mock.click('[data-det=options] summary')
            mock.wait_for_timeout(300)
        compare_landmarks(name, view, app.evaluate(LANDMARKS_JS), mock.evaluate(LANDMARKS_JS), problems)
        side_by_side(browser, app.screenshot(), mock.screenshot(), out, name)
        if view == 'browse':
            app.click('#dlg-cancel')
        if view == 'options':
            app.click('#d-options summary')
    app.close()
    mock.close()
    problems.extend(f'compare: page error: {e}' for e in errors)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('url', nargs='?', default=os.environ.get('BASALT_CALIB_URL'),
                    help='the address the app printed; BASALT_CALIB_URL keeps the token out of the process list')
    ap.add_argument('--shots', type=Path)
    ap.add_argument('--run', choices=['all', 'camera', 'imu'])
    ap.add_argument('--sizes', default='1280x720,640x480,1600x1000,4920x1920')
    ap.add_argument('--image-view', action='store_true',
                    help='check the pictures and marks of each tab whose step has run in this app')
    ap.add_argument('--plots', action='store_true',
                    help='check the plots "Error by angle" and "Error by direction" of a camera step run in this app, '
                         'with "Fit vignette" and its plot (which writes vingette_<n>.png into the result folder), and the four motion plots of tab 2 when it also holds a solved IMU step')
    ap.add_argument('--single', action='store_true',
                    help='press the "Single steps" buttons of tab 1 in order, after every other check: the recording '
                         'is loaded again and the camera step then reads not run')
    ap.add_argument('--options', action='store_true',
                    help='check the tick boxes of "Drop corners above" and "Hold out every Nth frame", and "Lens model"')
    ap.add_argument('--frame-ms', type=float, default=100.0, help='longest time one frame may take, ms')
    ap.add_argument('--banner', help='text the Cameras tab banner must hold after --run')
    ap.add_argument('--banner-without', help='text the Cameras tab banner must not hold after --run')
    ap.add_argument('--mockup', type=Path, help='the approved mockup page, for --compare')
    ap.add_argument('--compare', type=Path, help='folder for the side-by-side pictures')
    ap.add_argument('--setup', choices=sorted(MOCKUP_SETUPS), default='two',
                    help="the mockup's recording to compare with: two cameras and IMU, or one camera")
    args = ap.parse_args()
    if not args.url:
        ap.error('give the address, or set BASALT_CALIB_URL')
    if (args.banner is not None or args.banner_without is not None) and not args.run:
        ap.error('--banner and --banner-without need --run')
    if bool(args.mockup) != bool(args.compare):
        ap.error('--mockup and --compare go together')
    if args.shots:
        args.shots.mkdir(parents=True, exist_ok=True)
    problems: list[str] = []
    result = None
    image_view: dict = {}
    plots: dict = {}
    during_run: dict = {}
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel='chrome', headless=True)
        for size in args.sizes.split(','):
            w, h = (int(v) for v in size.split('x'))
            page = browser.new_page(viewport={'width': w, 'height': h})
            errors: list[str] = []
            page.on('pageerror', lambda e, errors=errors: errors.append(str(e)))
            page.on('console', lambda m, errors=errors: errors.append(m.text) if m.type == 'error' else None)
            # The page must work offline: every request goes to the app itself.
            app_host = urllib.parse.urlsplit(args.url).netloc
            page.on('request', lambda r, errors=errors, app_host=app_host:
                    None if r.url.startswith('data:') or urllib.parse.urlsplit(r.url).netloc == app_host
                    else errors.append('outside request: ' + r.url))
            page.goto(args.url)
            page.wait_for_selector('nav button.on, #view-open:not([hidden])', timeout=20000)
            check_views(page, size, args.shots, errors, problems)
            if args.options:
                check_option_boxes(page, problems)
                go(page, 'cam')
                page.evaluate("document.getElementById('d-options').open = true")
                check_layout(page, f'{size} options open', errors, problems)
                shot(page, args.shots, f'{size}_options')
            if args.run and size == args.sizes.split(',')[0]:
                result = run_from_page(page, args.run, args.shots, problems, during_run if args.image_view else None,
                                       args.options)
                check_layout(page, f'{size} after run', errors, problems)
                check_banner(page, args.banner, args.banner_without, problems)
            if args.run:
                # The result stays for the later sizes, so the table is checked at each.
                check_camera_table(page, size, problems)
                shot(page, args.shots, f'{size}_camera_table')
            if args.image_view and size == args.sizes.split(',')[0]:
                for step in ('camera', 'imu'):
                    checked = check_image_view(page, problems, args.frame_ms, step)
                    if not checked:
                        continue
                    image_view[step] = checked
                    check_layout(page, f'{size} image view, {step} step', errors, problems)
                    shot(page, args.shots, f'{size}_image_view_{step}')
                if not image_view:
                    problems.append('image view: the app holds no pictures; run a step first (--run)')
            if args.plots and size == args.sizes.split(',')[0]:
                plots = check_angle_plots(page, problems, args.shots, size)
                check_layout(page, f'{size} plots', errors, problems)
                vignette = check_vignette_plot(page, problems, args.shots, size)
                if vignette:
                    plots.update(vignette)
                    check_layout(page, f'{size} vignette plot', errors, problems)
                motion = check_motion_plots(page, problems, args.shots, size)
                if motion:
                    plots.update(motion)
                    check_layout(page, f'{size} motion plots', errors, problems)
            if args.single and size == args.sizes.split(',')[0]:
                check_single_steps(page, problems)
                check_layout(page, f'{size} single steps', errors, problems)
                shot(page, args.shots, f'{size}_single_steps')
            page.close()
        if args.mockup:
            compare_with_mockup(browser, args.url, args.mockup, args.compare, args.setup, problems)
        browser.close()
    report: dict = {'problems': problems}
    if image_view:
        report['image_view'] = image_view
    if plots:
        report['plots'] = plots
    if during_run:
        report['image_view_during_solve'] = during_run
        for step, timed in during_run.items():
            if timed['slowest_ms'] > args.frame_ms:
                problems.append(f"image view: a frame took {timed['slowest_ms']:.0f} ms during the {step} solve, over {args.frame_ms:.0f} ms")
    if result:
        report['progress'] = {k: result['progress'][k] for k in ('job', 'camera_state', 'imu_state', 'exit_code', 'stopped_reason', 'last_error')}
        report['results'] = {k: (v['grade'] if v else None) for k, v in result['results'].items()}
    print(json.dumps(report, indent=1))
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
