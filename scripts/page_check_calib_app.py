"""Browser check of the calibration app page, with Playwright and the installed Chrome.

Not a pytest module, so the normal script tests never need Playwright. Run it
against an app that is already running:

    BASALT_CALIB_URL=URL dev/scratch/playwright_venv/bin/python scripts/page_check_calib_app.py \
        [--shots DIR] [--run all|camera|imu] [--sizes 1280x720,640x480] \
        [--mockup MOCKUP.html --compare DIR]

It fails, with exit 1, on a page error, a control outside its panel or the
window and not reachable by scrolling, two controls overlapping, a page that
scrolls as a whole, a camera count written as "camera(s)", or (with --run) a
run that does not end saved.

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
from pathlib import Path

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


def run_from_page(page: Page, step: str, shots: Path | None, problems: list[str]) -> dict:
    go(page, 'open')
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
        if time.monotonic() > deadline:
            problems.append('run did not end')
            return s
        time.sleep(2)
    page.wait_for_timeout(1500)
    shot(page, shots, f'run_{step}_end')
    go(page, 'cam')
    shot(page, shots, f'run_{step}_cameras')
    if page.is_enabled('#tab-imu'):
        go(page, 'imu')
        shot(page, shots, f'run_{step}_imu')
    return s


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
    ap.add_argument('--mockup', type=Path, help='the approved mockup page, for --compare')
    ap.add_argument('--compare', type=Path, help='folder for the side-by-side pictures')
    ap.add_argument('--setup', choices=sorted(MOCKUP_SETUPS), default='two',
                    help="the mockup's recording to compare with: two cameras and IMU, or one camera")
    args = ap.parse_args()
    if not args.url:
        ap.error('give the address, or set BASALT_CALIB_URL')
    if bool(args.mockup) != bool(args.compare):
        ap.error('--mockup and --compare go together')
    if args.shots:
        args.shots.mkdir(parents=True, exist_ok=True)
    problems: list[str] = []
    result = None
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
            if args.run and size == args.sizes.split(',')[0]:
                result = run_from_page(page, args.run, args.shots, problems)
                check_layout(page, f'{size} after run', errors, problems)
            page.close()
        if args.mockup:
            compare_with_mockup(browser, args.url, args.mockup, args.compare, args.setup, problems)
        browser.close()
    report = {'problems': problems}
    if result:
        report['progress'] = {k: result['progress'][k] for k in ('job', 'camera_state', 'imu_state', 'exit_code', 'stopped_reason', 'last_error')}
        report['results'] = {k: (v['grade'] if v else None) for k, v in result['results'].items()}
    print(json.dumps(report, indent=1))
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
