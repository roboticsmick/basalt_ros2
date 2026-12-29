// ORCA calibration app page. Talks only to the program that served it, with
// the token from the page address. Text from the server is always set with
// textContent, never as HTML. Layout follows the approved mockup.
'use strict';

// NOTE: the token stays in the address: the page itself needs it, so
// removing it would make a reload fail.
const TOKEN = new URLSearchParams(location.search).get('t') || '';
const $ = (id) => document.getElementById(id);
const MAX_LOG = 2000;

let S = null;          // last state from the server
let tab = null;        // 'open', 'cam' or 'imu'
let rec = null;        // the inspected recording
let gridInfo = null;   // the inspected grid
let folder = null;     // folder listed under Open recording
let formLoaded = false;
let plotKind = { cam: 'solver', imu: 'solver' };
let plot = null;
let report = null;     // per-image errors of the camera step
let reportTime = null;
// Plots the app works out for a step: error by angle and by direction for
// the camera step, readings against the fitted motion for the IMU step.
// id is the plotsId() data was fetched for, wait the request under way.
const stepPlots = { camera: { data: null, id: -1, wait: null }, imu: { data: null, id: -1, wait: null } };
// The camera + IMU step's motion plots: name and unit.
const MOTION_PLOTS = { accel: ['Accel', 'm/s²'], gyro: ['Gyro', 'rad/s'], pos: ['Position', 'm'], rot: ['Rotation error', 'degrees'] };
let plotDrawn = null;  // { step, kind, id } of the step plot on screen
const histories = { camera: [], imu: [] };
const logLines = [];
let lastEvent = Date.now();
// WHY: every form change resent one lens model for all cameras and the
// recording's topic order, which replaced a mixed --cam-types or a
// --cam-topics order from the command line. Sent only after a change here.
let camerasTouched = false;
let drawSeq = 0;

/** Make an element; children are nodes or text. */
function el(tag, attrs, ...children) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (k === 'class') e.className = v;
    else if (k.startsWith('on')) e.addEventListener(k.slice(2), v);
    else if (v !== false && v !== null && v !== undefined) e.setAttribute(k, v === true ? '' : v);
  }
  for (const c of children) e.append(c instanceof Node ? c : document.createTextNode(String(c)));
  return e;
}

const NO_ANSWER = 'the calibration program did not answer';

async function api(path, body) {
  const opt = { headers: { 'X-Calib-Token': TOKEN } };
  if (body !== undefined) {
    opt.method = 'POST';
    opt.headers['Content-Type'] = 'application/json';
    opt.body = JSON.stringify(body);
  }
  try {
    const r = await fetch(path, opt);
    const j = await r.json();
    if (!r.ok && j.ok === undefined) j.ok = false;
    return j;
  } catch (e) {
    return { ok: false, error: NO_ANSWER };
  }
}

function toast(text) {
  const t = el('div', { class: 'toast' }, text);
  document.body.append(t);
  setTimeout(() => t.remove(), 4000);
}

const gb = (n) => (n / 1e9).toFixed(1) + ' GB';
const fmt = (v, d = 3) => (typeof v === 'number' && isFinite(v) ? v.toFixed(d) : '-');
const baseName = (p) => (p || '').split('/').filter(Boolean).pop() || p || '';
const parentOf = (p) => (p || '').replace(/\/[^/]*\/?$/, '') || '/';
const plural = (n, one, many) => (n === 1 ? '1 ' + one : n + ' ' + many);
const setValue = (id, v) => { if (document.activeElement !== $(id)) $(id).value = v; };

// ---------- state names ----------

const STATE_TEXT = {
  not_run: ['NOT RUN', 's-off'], running: ['RUNNING, NOT SAVED', 's-run'],
  saved: ['SAVED', 's-ok'], saved_missed_limit: ['SAVED, MISSED A LIMIT', 's-warn'],
  finished_not_saved: ['FINISHED, NOT SAVED', 's-warn'], failed: ['FAILED', 's-err'],
  cancelled: ['CANCELLED, NOT SAVED', 's-warn'], earlier: ['SAVED EARLIER', 's-ok'],
};
const TAB_BADGE = { saved: ['SAVED', 's-ok'], earlier: ['SAVED', 's-ok'], running: ['RUNNING', 's-run'],
  failed: ['FAILED', 's-err'], finished_not_saved: ['NOT SAVED', 's-warn'], saved_missed_limit: ['CHECK', 's-warn'] };

/** State of a step, counting a result already on disk from an earlier run. */
function stepState(step) {
  const p = S.progress;
  const st = p[step + '_state'];
  if (st === 'not_run' && S.results[step === 'camera' ? 'camera' : 'imu']) return 'earlier';
  return st;
}

// ---------- tabs ----------

function setTab(t) {
  tab = t;
  for (const b of document.querySelectorAll('nav button')) b.classList.toggle('on', b.dataset.tab === t);
  $('view-open').hidden = t !== 'open';
  $('view-step').hidden = t === 'open';
  if (t === 'open' && folder === null) loadFolder(S.config.dataset_path ? parentOf(S.config.dataset_path) : '');
  render();
  if (t !== 'open') drawPlot();
}

function imuTabBlock() {
  if (rec && !rec.has_imu) return 'This recording has no IMU data';
  return '';
}

/** Cameras the run uses: ticked topics, or every usable one. */
function cameraNames() {
  if (!rec) return S.config.cam_topics.length ? S.config.cam_topics : S.config.cam_types.map((_, i) => 'cam' + i);
  const usable = rec.image_topics.filter((t) => t.usable).map((t) => t.name);
  const chosen = S.config.cam_topics;
  return rec.dataset_type === 'euroc' || !chosen.length ? usable : usable.filter((n) => chosen.includes(n));
}

function frameCount() {
  return rec ? Math.max(0, ...rec.image_topics.filter((t) => t.usable).map((t) => t.count)) : 0;
}

// ---------- the open-recording form ----------

function fillForm() {
  const c = S.config;
  $('f-grid').textContent = c.aprilgrid_path || 'none chosen';
  $('f-grid').title = c.aprilgrid_path;
  setValue('f-result', c.result_path);
  $('f-result').title = c.result_path;
  $('f-gridok').checked = c.grid_confirmed;
  $('f-yaml').checked = c.save_yaml;
  $('f-continue').checked = c.continue_to_imu;
  $('f-terms').value = String(c.radtan8_terms);
  if (c.cam_types.length) { $('f-lens').value = c.cam_types[0]; $('o-lens').value = c.cam_types[0]; }
  // The lists show the first camera's model; say so when the others differ.
  const mixed = new Set(c.cam_types).size > 1;
  for (const id of ['f-lens', 'o-lens']) $(id).title = mixed ? `The cameras have ${c.cam_types.join(', ')}; a choice here sets every camera.` : '';
  c.imu_noise.forEach((v, i) => { setValue('n' + i, v); setValue('s' + i, v); });
  setValue('o-reject', c.reject_px || '');
  setValue('o-holdout', c.holdout_every || '');
  for (const [id, on] of [['o-reject', c.reject_on], ['o-holdout', c.holdout_on]]) {
    $(id + '-on').checked = on;
    $(id).classList.toggle('unused', !on);
  }
  $('o-terms').value = String(c.radtan8_terms);
  $('o-readmit').checked = c.readmit_frames;
}

// A topic's message count with its mean rate over the recording, where the
// recording gives a duration (a photo folder does not).
function countAndRate(n) {
  return rec && rec.duration_s > 0 ? `${n}, ${(n / rec.duration_s).toFixed(1)} Hz` : String(n);
}

function renderTopics() {
  const box = $('f-topics');
  box.replaceChildren();
  if (!rec) { box.append(el('span', { class: 'dim' }, '-')); return; }
  const chosen = S.config.cam_topics;
  for (const t of rec.image_topics) {
    const euroc = rec.dataset_type === 'euroc';
    const on = t.usable && (euroc || chosen.length === 0 || chosen.includes(t.name));
    const tick = el('input', { type: 'checkbox', 'data-topic': t.name, disabled: !t.usable || euroc, onchange: () => { camerasTouched = true; sendForm(); } });
    tick.checked = on;
    const name = t.usable ? el('span', { class: 'cut' }, t.name)
      : el('span', {}, el('span', { class: 'cut block' }, t.name), el('span', { class: 'note' }, t.why));
    box.append(el('label', { class: 'topic' + (t.usable ? '' : ' off'), title: t.why || t.type }, tick, name, el('span', { class: 'num dim' }, countAndRate(t.count))));
  }
  if (!rec.image_topics.length) box.append(el('span', { class: 'note warn' }, 'No image topics in this recording.'));
}

function renderRecInfo() {
  const c = S.config;
  $('f-name').textContent = c.dataset_path ? baseName(c.dataset_path) : 'No recording chosen';
  $('f-name').title = c.dataset_path;
  const imu = $('f-imu');
  imu.replaceChildren();
  if (!rec) {
    $('f-recinfo').textContent = c.dataset_path ? 'Cannot read this recording.' : 'Choose one on the left, or Browse.';
    imu.append(el('span', { class: 'dim' }, '-'));
  } else {
    const dur = rec.duration_s ? `, ${rec.duration_s.toFixed(0)} s` : '';
    const unit = rec.dataset_type === 'euroc' ? 'images' : 'frames';
    $('f-recinfo').textContent = `${frameCount()} ${unit}${dur}, ${gb(rec.size_bytes)}`;
    const several = (rec.imu_topics || []).length > 1;
    if (rec.has_imu && several) {
      const pick = el('select', { id: 'f-imutopic', class: 'grow', 'aria-label': 'IMU topic' },
        ...rec.imu_topics.map((t) => el('option', { value: t.name }, `${t.name} (${countAndRate(t.count)})`)));
      pick.value = c.imu_topic || rec.imu_topic;
      pick.onchange = () => sendSide({ imu_topic: pick.value });
      imu.append(pick);
    } else if (rec.has_imu) imu.append(el('span', { class: 'cut' }, rec.imu_topic), el('span', { class: 'num dim' }, countAndRate(rec.imu_count)));
    else imu.append(el('span', { class: 'dim' }, 'None in this recording. Only the camera step will run.'));
  }
  const noImu = !!rec && !rec.has_imu;
  $('line-noise').hidden = noImu;
  $('l-continue').hidden = noImu || !rec;
}

function renderGridInfo() {
  const mm = gridInfo ? gridInfo.tag_size_mm.toFixed(1) : '';
  $('f-tag').textContent = gridInfo ? mm + ' mm tags' : '';
  $('f-gridinfo').textContent = gridInfo ? `${gridInfo.tag_cols} x ${gridInfo.tag_rows} tags, spacing ${gridInfo.tag_spacing}` : '';
  $('f-gridok-text').textContent = gridInfo ? `This is the board I filmed, and one tag measures ${mm} mm` : 'This is the board I filmed';
}

function renderRam() {
  const r = S.ram || {};
  const box = $('f-ram');
  box.classList.toggle('s-warn', !!r.known && r.needed > r.available);
  if (!S.config.dataset_path) box.textContent = '-';
  else if (S.view.preview) { box.textContent = 'recording loaded by the preview'; box.classList.remove('s-warn'); }
  else if (!r.known) box.textContent = 'cannot estimate this recording; it is treated as a large run';
  else box.textContent = `needs about ${gb(r.needed)}, ${gb(r.available)} free` + (r.needed > r.available ? '. Close other programs first.' : '');
  $('f-resultnote').textContent = S.results.camera ? 'This folder has earlier results. Each new run gets its own folder inside it.' : '';
}

/** The form as settings for the server. */
function formConfig() {
  const c = { grid_confirmed: $('f-gridok').checked, save_yaml: $('f-yaml').checked,
    continue_to_imu: $('f-continue').checked, radtan8_terms: Number($('f-terms').value),
    imu_noise: [0, 1, 2, 3].map((i) => Number($('n' + i).value)) };
  if (rec && camerasTouched) {
    const boxes = [...document.querySelectorAll('#f-topics input')];
    const ticked = boxes.filter((b) => b.checked).map((b) => b.dataset.topic);
    const usable = rec.image_topics.filter((t) => t.usable).map((t) => t.name);
    // Every usable topic ticked is the programs' default, an empty list.
    c.cam_topics = rec.dataset_type === 'euroc' || ticked.length === usable.length ? [] : ticked;
    c.cam_types = ticked.map(() => $('f-lens').value);
  }
  return c;
}

async function sendForm() {
  const r = await api('/api/config', formConfig());
  if (!r.ok) toast(r.error);
  await refresh();
  return r.ok;
}

let sideSends = Promise.resolve();

/**
 * Settings from the step view's sidebar.
 * @param {object} fields the settings to change
 * @returns {Promise<void>} done when the page shows the new settings
 */
function sendSide(fields) {
  // WHY: the server answers requests on several threads, so two sends made
  // close together (a number typed, then its box clicked) could be applied
  // in the other order. Each waits for the one before, failed or not.
  const send = sideSends.then(async () => {
    const r = await api('/api/config', fields);
    if (!r.ok) toast(r.error);
    await refresh();
  });
  sideSends = send.catch(() => {});
  return send;
}

/**
 * Sends an option's tick box and number together.
 * @param {string} id the number field; its tick box is id + '-on'
 * @param {string} numberKey the setting that holds the number
 * @param {string} onKey the setting that holds the tick box
 */
function sendOption(id, numberKey, onKey) {
  const box = $(id + '-on');
  const n = Number($(id).value) || 0;
  // WHY: the server refuses a ticked box without a number, and its error
  // names the setting, not the field.
  if (box.checked && !n) {
    box.checked = false;
    toast(`"${box.parentElement.textContent}" needs a number; its box is off.`);
    $(id).focus();
  }
  sendSide({ [numberKey]: n, [onKey]: box.checked });
}

/** Why RUN ALL cannot start yet, or '' when it can. */
function goBlock() {
  const c = formConfig();
  if (!S.config.dataset_path) return 'Choose a recording.';
  if (rec && camerasTouched && !c.cam_types.length) return 'Tick at least one camera.';
  if (!S.config.aprilgrid_path) return 'Choose the grid.';
  if (!S.config.grid_confirmed) return 'Tick the grid box to confirm the board you filmed: the wrong one scales the baseline with no error.';
  if (!S.config.result_path) return 'Choose where to save.';
  if (S.config.radtan8_terms === 4 && S.config.cam_types.some((t) => t !== 'pinhole-radtan8')) {
    return 'Lens terms 4 needs the pinhole-radtan8 lens model: choose 8 terms or that model.';
  }
  return '';
}

function renderGo() {
  const why = goBlock();
  $('go-note').textContent = why || 'Ready.';
  $('go-note').classList.toggle('warn', !!why);
  $('b-runall').disabled = !!why || S.running;
  $('b-preview').disabled = S.running || !rec;
}

async function chooseRecording(path) {
  const info = await api('/api/inspect?path=' + encodeURIComponent(path));
  if (info.ok === false) { toast(info.error); return; }
  const r = await api('/api/config', { dataset_path: info.path, dataset_type: info.dataset_type, cam_topics: [], imu_topic: '',
    cam_types: info.image_topics.filter((t) => t.usable).map(() => $('f-lens').value) });
  // WHY: kept from a refused request, rec described another recording than
  // the server's, and the tabs drew its cameras.
  if (!r.ok) { toast(r.error); return; }
  rec = info;
  camerasTouched = false;
  await refresh();
  if (parentOf(info.path) !== folder) await loadFolder(parentOf(info.path));
  else renderFolder();
}

async function chooseGrid(path) {
  const info = await api('/api/grid?path=' + encodeURIComponent(path));
  if (info.ok === false) { toast(info.error); return; }
  gridInfo = info;
  // Another grid clears the confirmation.
  const r = await api('/api/config', { aprilgrid_path: info.path, grid_confirmed: false });
  if (!r.ok) toast(r.error);
  await refresh();
}

async function chooseResult(path, create) {
  const r = await api('/api/result_folder', { path, create });
  if (!r.ok) { toast(r.error); fillForm(); return; }
  const c = await api('/api/config', { result_path: r.path });
  if (!c.ok) toast(c.error);
  await refresh();
}

async function refresh() {
  S = await api('/api/state');
  fillForm();
  renderTopics();
  renderRecInfo();
  renderGridInfo();
  render();
}

// ---------- recordings list ----------

const RECORDING_KINDS = ['bag', 'mcap', 'db3', 'euroc'];
let folderEntries = [];
let recentPaths = [];

async function loadFolder(path) {
  const list = await api('/api/browse?path=' + encodeURIComponent(path || ''));
  if (list.ok === false) { toast(list.error); return; }
  folder = list.path;
  folderEntries = list.entries.filter((e) => RECORDING_KINDS.includes(e.kind));
  renderFolder();
}

function recButton(path, size) {
  return el('button', { class: 'rec' + (path === S.config.dataset_path ? ' on' : ''), title: path, onclick: () => chooseRecording(path) },
    el('span', { class: 'cut' }, baseName(path)), el('span', { class: 'dim num' }, size));
}

/** Re-read the recent recordings; a run adds its recording to them. */
async function loadRecent() {
  const places = await api('/api/places');
  if (places.ok === false) return;
  recentPaths = places.recent || [];
  renderFolder();
}

function renderFolder() {
  $('f-folder').value = folder || '';
  $('f-folder').title = folder || '';
  const join = (n) => (folder === '/' ? '' : folder) + '/' + n;
  const rows = folderEntries.map((e) => recButton(join(e.name), e.size ? gb(e.size) : e.kind));
  $('folder-list').replaceChildren(...(rows.length ? rows : [el('div', { class: 'note pad' }, 'No recordings in this folder.')]));
  const recent = recentPaths.map((p) => recButton(p, ''));
  $('recent').replaceChildren(...(recent.length ? recent : [el('div', { class: 'note pad' }, 'None yet.')]));
}

// ---------- step view ----------

const CAM_STEPS = [['load', 'Load'], ['detect', 'Detect'], ['init', 'Initialise'], ['solve', 'Solve'], ['save', 'Save']];
const IMU_STEPS = [['load', 'Load'], ['detect', 'Corners'], ['init', 'Camera poses, align IMU'], ['solve', 'Solve'], ['save', 'Save']];
const END_WORD = { failed: 'failed', finished_not_saved: 'not saved', cancelled: 'cancelled' };

function stepNote(key, step) {
  const p = S.progress;
  if (p.step !== step) return '';
  if (key === 'detect' && p.corners_reused) return 'reused';
  if (key === 'detect' && S.running && p.stage === 'detect' && p.detect_total) return `${p.detect_done} / ${p.detect_total}`;
  if (key === 'solve' && p.iteration) return `${p.pass === 2 ? 'pass 2, ' : ''}iter ${p.iteration}`;
  return '';
}

function renderSteps(step) {
  const p = S.progress;
  const list = step === 'camera' ? CAM_STEPS : IMU_STEPS;
  const live = p.step === step && S.running && isStepJob(p);
  const st = stepState(step);
  const at = list.findIndex(([k]) => k === p.stage);
  const ul = $('steps');
  ul.replaceChildren();
  list.forEach(([key, name], i) => {
    let word = '-', cls = '';
    const last = i === list.length - 1;
    if (live) {
      if (i < at) word = 'done';
      else if (i === at) { word = 'running'; cls = 'now'; }
    } else if (st === 'saved' || st === 'saved_missed_limit' || st === 'earlier') word = 'done';
    else if (END_WORD[st] && p.step === step) { word = last ? END_WORD[st] : 'done'; cls = last ? 'bad' : ''; }
    const note = stepNote(key, step);
    ul.append(el('li', { class: cls }, el('span', {}, i + 1), el('span', {}, name), el('span', { class: 'num' }, note || word)));
    if (cls === 'now' && key === 'detect' && p.detect_total) {
      ul.append(el('div', { class: 'bar' }, el('i', { style: `width:${Math.min(100, (100 * p.detect_done) / p.detect_total)}%` })));
    }
  });
}

function resultRows(step) {
  const r = S.results[step];
  const rows = [];
  if (!r) return rows;
  for (const g of r.grade.rows) {
    const value = g.name === 'Converged' ? (g.value ? 'yes' : 'no')
      : g.unit === 'corners' ? String(g.value ?? '-') + ' corners'
      : fmt(g.value, g.unit === 'px' ? 3 : 2) + ' ' + g.unit;
    rows.push([g.name, g.note ? [value, g.note] : value, g.target, g.grade]);
  }
  const cal = r.calibration;
  if (cal) {
    if (step !== 'camera') {
      cal.T_imu_cam_mm.forEach((t, i) => rows.push([`Camera ${i} to IMU`, xyzText(t) + ' mm', 'Verify payload dimensions', 'measure']));
      rows.push(['Time offset', fmt(cal.cam_time_offset_ns / 1e6, 3) + ' ms', '', 'info']);
    }
  }
  rows.push(['Saved', new Date(r.time * 1000).toLocaleString([], { dateStyle: 'short', timeStyle: 'short' }), r.folder, 'folder']);
  return rows;
}

/** Three distances with the axis each lies along, as "x: 1.0 y: 2.0 z: 3.0". */
function xyzText(v) { return ['x', 'y', 'z'].map((axis, i) => `${axis}: ${v[i].toFixed(1)}`).join(' '); }

/** One line for each camera of the camera result: its error, its lens and where it sits from cam 0. */
function cameraRows() {
  const r = S.results.camera;
  if (!r || !r.calibration) return [];
  // The topics the result was made from; the page's own list can have changed since.
  const topics = r.topics || [];
  const two = (top, under) => [top, el('span', { class: 'why' }, under)];
  return r.calibration.cameras.map((c, i) => {
    const per = r.per_camera && r.per_camera[i];
    const k = c.intrinsics;
    const at = r.calibration.from_cam0_mm[i];
    return el('tr', {},
      el('td', { title: topics[i] || '' }, ...(topics.length === r.calibration.cameras.length ? two(`cam ${i}`, topics[i]) : [`cam ${i}`])),
      el('td', { class: 'num' }, ...(per && per.mean_px !== null ? two(fmt(per.mean_px, 3) + ' px', `${per.frames} ${S.config.dataset_type === 'euroc' ? 'images' : 'frames'}`) : ['-'])),
      el('td', { class: 'num' }, ...two(`fx ${fmt(k.fx, 1)} fy ${fmt(k.fy, 1)}`, `${c.resolution.join(' x ')}, ${c.type.replace('pinhole-', '')}`)),
      // The distance to check on the rig; a wrong grid size shows up here.
      el('td', { class: i ? 'num' : 'dim' }, ...(i ? two(fmt(Math.hypot(...at), 2) + ' mm', xyzText(at)) : ['-'])),
      el('td', { class: i ? VERDICT.measure[1] + ' verdict' : 'dim verdict' }, i ? VERDICT.measure[0] : ''));
  });
}

const VERDICT = { pass: ['\u2713 PASS', 's-ok'], amber: ['! CHECK', 's-warn'], fail: ['\u2715 FAIL', 's-err'], measure: ['CHECK', 's-warn'], info: ['', 'dim'] };

function renderResults(step) {
  const body = $('results');
  body.replaceChildren();
  const cams = step === 'camera' ? cameraRows() : [];
  $('cam-table').hidden = !cams.length;
  $('cam-rows').replaceChildren(...cams);
  const rows = resultRows(step);
  if (!rows.length) {
    const st = stepState(step);
    const text = st === 'running' ? 'Numbers appear when the step ends.' : st === 'failed' ? 'No result from this run.' : `Press ${step === 'imu' ? 'RUN IMU STEP' : 'RUN ALL'} to start.`;
    body.append(el('tr', {}, el('td', { colspan: 4, class: 'dim' }, text)));
  }
  for (const [name, value, target, grade] of rows) {
    const [w, cls] = VERDICT[grade] || ['', ''];
    // A value may carry a second, smaller line.
    const cell = Array.isArray(value) ? [value[0], el('span', { class: 'why' }, value[1])] : [value];
    const last = grade === 'folder' ? [el('td', { class: 'dim path', colspan: 2 }, target)]
      : [el('td', { class: 'dim' }, target), el('td', { class: cls + ' verdict' }, w)];
    body.append(el('tr', {}, el('td', {}, name), el('td', { class: 'num' }, ...cell), ...last));
  }
}

function renderBanner(step) {
  const p = S.progress;
  const st = stepState(step);
  let title = '', text = '', warn = true, info = false;
  if (step === 'camera' && st === 'saved_missed_limit') {
    // WHY: this banner named no limit, and spoke of the IMU step for
    // recordings that have no IMU data.
    const missed = (S.results.camera && S.results.camera.grade.missed) || [];
    title = 'Saved, but a limit was missed';
    text = missed.length ? 'Missed: ' + missed.join('; ') + '.' : 'Check the results.';
    // NOTE: has_imu and imu_step_skipped describe the last camera run, so
    // they count only for the recording chosen now and until the camera + IMU step has run.
    const imuOpen = !imuTabBlock() && p.imu_state === 'not_run';
    if (imuOpen && p.imu_step_skipped) text += ' RUN ALL stopped before the IMU step; you can still run it on the Camera + IMU calibration tab.';
    else if (imuOpen && p.has_imu) text += ' You can still run the IMU step on the Camera + IMU calibration tab.';
  }
  else if (step === 'imu' && st === 'finished_not_saved' && p.job === 'failed' && p.what === 'save' && p.last_error) { title = 'SAVE did not save'; text = p.last_error; warn = false; }
  else if (step === 'imu' && st === 'finished_not_saved') {
    title = 'The IMU step did not converge; nothing was saved';
    text = 'The camera result is unchanged. SAVE keeps this result, marked not converged; ' + (p.pass === 2
      ? 'the second solve, which frees the camera time offset, stopped before converging.'
      : 'its camera time offset is the starting value, because the second solve runs only after the first converges.');
    warn = false;
  }
  else if (st === 'failed' && p.step === step) { title = 'The step failed'; text = p.last_error || 'See the log.'; warn = false; }
  else if (st === 'cancelled' && p.step === step) { title = 'Cancelled'; text = 'Nothing was saved by this step.'; }
  else if (step === 'camera' && p.stopped_reason === 'the recording has no IMU data' && !S.running) { title = 'Done: this recording has no IMU data'; text = 'There is no camera + IMU step for it.'; warn = false; info = true; }
  else if (step === 'camera' && p.stopped_reason && !S.running) { title = 'RUN ALL stopped after the cameras'; text = 'Because ' + p.stopped_reason + '.'; }
  else if (step === 'imu' && imuTabBlock()) { title = imuTabBlock(); text = 'This tab needs a recording with IMU samples.'; }
  $('banner').hidden = !title;
  $('banner').classList.toggle('warn', warn);
  $('banner').classList.toggle('info', info);
  $('banner-title').textContent = title;
  $('banner-text').textContent = text;
}

function renderSideTop(step) {
  const c = S.config;
  if (step === 'camera') {
    $('side-title').textContent = 'Recording';
    $('side-rec').textContent = c.dataset_path ? baseName(c.dataset_path) : 'No recording chosen';
    $('side-rec').title = c.dataset_path;
    // WHY: with no recording chosen there are no cameras and no lens model,
    // and this line read "0 camera(s), ".
    const n = cameraNames().length;
    $('side-recinfo').textContent = !c.dataset_path ? 'Choose one on Open recording.'
      : rec ? `${plural(n, 'camera', 'cameras')}, ${frameCount()} ${rec.dataset_type === 'euroc' ? 'images' : 'frames'}`
        : plural(n, 'camera', 'cameras');
  } else {
    const cam = S.results.camera;
    $('side-title').textContent = 'Starts from';
    $('side-rec').textContent = cam ? 'Camera run ' + new Date(cam.time * 1000).toLocaleString([], { dateStyle: 'short', timeStyle: 'short' }) : 'No camera result yet';
    $('side-rec').title = c.result_path;
    // WHY: the lens model is that of the camera result this step starts
    // from. The settings of the page can differ from it, and their lens
    // terms said "8-term lens" of a pinhole result.
    // A radtan8 lens fitted with 4 terms has k3 to k6 at exactly 0.
    const lensName = (k) => (k.type !== 'pinhole-radtan8' ? k.type
      : `${k.type}, ${['k3', 'k4', 'k5', 'k6'].every((n) => k.intrinsics[n] === 0) ? 4 : 8} terms`);
    const lenses = cam && cam.calibration ? [...new Set(cam.calibration.cameras.map(lensName))].join('; ') : '';
    $('side-recinfo').textContent = !cam ? 'Run Camera calibration first.' : lenses ? `Lens model ${lenses}` : '';
  }
}

// Below this share of frames with every camera the count is shown as a
// warning. A few frames lost by a camera do not matter; cameras that are not
// triggered together lose most.
const PAIRED_WARN_SHARE = 0.9;

/** How many frames hold a picture of every camera, once a bag is loaded. */
function renderPairs(step) {
  const v = S.view.camera;
  const paired = S.view.paired_frames;
  const box = $('side-pairs');
  box.hidden = step !== 'camera' || !v || v.cams < 2 || paired === null;
  if (box.hidden) return;
  const poor = paired < PAIRED_WARN_SHARE * v.frames;
  box.textContent = `${paired} of ${v.frames} frames have ${v.cams === 2 ? 'both' : `all ${v.cams}`} cameras` + (poor ? '. The cameras do not look synchronised.' : '');
  box.classList.toggle('warn', poor);
}

function renderSide(step) {
  renderSideTop(step);
  renderPairs(step);
  const why = step === 'camera' ? goBlock() : '';
  const run = $('b-run');
  run.textContent = step === 'camera' ? 'RUN ALL' : 'RUN IMU STEP';
  run.disabled = S.running || !!why || (step === 'imu' && (!!imuTabBlock() || !S.results.camera));
  // The vignette fit and a preview have no place to stop at.
  $('b-cancel').disabled = !S.running || ['vignette', 'press:camera:compute_vign', 'preview'].includes(S.progress.what);
  $('b-save').hidden = step !== 'imu' || S.running || stepState('imu') !== 'finished_not_saved';
  const p = S.progress;
  $('side-note').textContent = S.running && isStepJob(p) && p.step === step && p.mean_px !== null ? `Mean reprojection ${fmt(p.mean_px, 4)} px` : why;
  $('side-note').classList.toggle('warn', !S.running && !!why);
  $('opt-cam').hidden = step !== 'camera';
  $('opt-imu').hidden = step !== 'imu';
  for (const id of ['o-reject', 'o-reject-on', 'o-holdout', 'o-holdout-on', 'o-readmit', 'o-terms', 's0', 's1', 's2', 's3']) $(id).disabled = S.running;
  // Without a camera list there is nothing to give the lens model to.
  $('o-lens').disabled = S.running || !S.config.cam_types.length;
  renderSingle(step);
}

/** True while or after a job that runs a step: RUN ALL, a step, or SAVE. A vignette fit and a single press are not. */
function isStepJob(p) {
  return ['camera', 'imu', 'all', 'save'].includes(p.what);
}

const SINGLE_STATE = { running: 'running', done: 'done', failed: 'failed', not_converged: 'did not converge', cancelled: 'cancelled' };

/** The "Single steps" panel: each button presses one button of the step's calibrator. */
function renderSingle(step) {
  const box = $('single-btns');
  if (box.dataset.step !== step) {
    box.dataset.step = step;
    box.replaceChildren(...S.single[step].map((name, i) => el('button', { 'data-single': name, onclick: async () => {
      const r = await api('/api/run', { step: `press:${step}:${name}` });
      if (!r.ok) toast(r.error || 'The step could not be started');
    } }, `${i + 1}. ${name}`)));
  }
  // Blocked by what blocks RUN: no recording or unconfirmed grid for the camera step, no IMU data for the camera + IMU step.
  const blocked = step === 'camera' ? goBlock() : imuTabBlock();
  for (const b of box.children) { b.disabled = S.running || !!blocked; b.title = blocked || ''; }
  const p = S.progress;
  const last = p.press && p.press.step === step ? p.press : null;
  $('single-note').textContent = !last ? ''
    : `${last.button}: ${SINGLE_STATE[last.state] || last.state}` + (last.state === 'failed' && p.press_error ? `. ${p.press_error}` : '');
  $('single-note').classList.toggle('warn', !!last && (last.state === 'failed' || last.state === 'not_converged'));
  $('single-help').textContent = (step === 'camera' ? 'One iteration for each press of optimize. ' : 'optimize runs until it converges. ')
    + 'A press grades nothing and the table shows only what is saved; RUN ALL gives a graded result.';
}

// ---------- image view ----------

// Shapes and colours of the marks, as the approved mockup. Each kind differs
// by shape as well as colour.
const MARK_COLOUR = { used: '#0CFFE1', held: '#ffb000', rej: '#ff6b6b', nopose: '#ffd93d',
  solve: '#ffffff', detector: '#ff0083', init: '#785ef0' };
const LEGEND = [['used', 'used'], ['solve', 'solved'], ['held', 'held out'], ['rej', 'rejected'],
  ['detector', 'refused by the detector'], ['nopose', 'no pose'], ['init', 'first guess']];
// The View tick box that draws each kind of mark.
const MARK_BOX = { used: 'corners', held: 'corners', nopose: 'corners', rej: 'rejected', detector: 'rejected',
  solve: 'solve', init: 'init' };
// Size of a mark against the size of a corner's mark.
const MARK_SIZE = { solve: 0.6, init: 0.6 };
const MAX_ZOOM = 40;
const SHOW_IDS = { corners: 'v-corners', solve: 'v-solve', rejected: 'v-rejected', init: 'v-init', ids: 'v-ids' };

let imagesKey = '';
let viewFrame = 0;       // frame number shown
let viewLoading = false; // a frame is being fetched
let viewWanted = null;   // frame asked for while another was loading
let viewShownId = -1;    // S.view.id the pictures belong to
let viewCams = [];       // per camera: { canvas, info, picture, marks, fullW, fullH, shown, zoom, cx, cy }
let viewLastMs = 0;      // time the last frame took from the request to the drawing

/** Draw one mark of size s at (x, y). */
function drawMark(g, kind, x, y, s) {
  g.strokeStyle = MARK_COLOUR[kind];
  g.beginPath();
  if (kind === 'used') g.arc(x, y, s, 0, 7);
  else if (kind === 'held') g.rect(x - s, y - s, 2 * s, 2 * s);
  else if (kind === 'nopose') { g.moveTo(x, y - s * 1.2); g.lineTo(x + s * 1.1, y + s * 0.8); g.lineTo(x - s * 1.1, y + s * 0.8); g.closePath(); }
  else if (kind === 'rej') { g.moveTo(x - s, y - s); g.lineTo(x + s, y + s); g.moveTo(x + s, y - s); g.lineTo(x - s, y + s); }
  else if (kind === 'detector') { g.moveTo(x, y - s); g.lineTo(x + s, y); g.lineTo(x, y + s); g.lineTo(x - s, y); g.closePath(); }
  else if (kind === 'solve') { g.moveTo(x - s, y); g.lineTo(x + s, y); g.moveTo(x, y - s); g.lineTo(x, y + s); }
  else { g.arc(x, y, s, 0, 7); g.fillStyle = MARK_COLOUR[kind]; g.fill(); }
  g.stroke();
}

// Marks the camera + IMU step never makes: it holds no frame out and
// rejects no corner.
const CAMERA_ONLY_MARKS = ['held', 'rej'];

function renderLegend() {
  if (!$('legend').children.length) {
    for (const [kind, name] of LEGEND) {
      const c = el('canvas', { width: 24, height: 24 });
      const g = c.getContext('2d');
      g.lineWidth = 3;
      drawMark(g, kind, 12, 12, 8 * (MARK_SIZE[kind] || 1));
      const entry = el('span', {}, c, name);
      entry.dataset.kind = kind;
      $('legend').append(entry);
    }
  }
  for (const entry of $('legend').children) {
    const kind = entry.dataset.kind;
    entry.hidden = !$(SHOW_IDS[MARK_BOX[kind]]).checked || (viewStep() === 'imu' && CAMERA_ONLY_MARKS.includes(kind));
  }
}

/** The step whose marks the tab shows, and what the server holds for it. */
function viewStep() { return tab === 'imu' ? 'imu' : 'camera'; }
function viewInfo() { const v = S && S.view ? S.view[viewStep()] : null; return v && v.frames ? v : null; }

/** The marks of one picture as a list of { kind, x, y }, in image pixels. */
function marksOf(m, show) {
  const out = [];
  if (!m) return out;
  const rejected = new Set(m.rejected);
  m.corners.forEach(([x, y], k) => {
    const bad = m.dropped || rejected.has(k);
    const kind = bad ? 'rej' : m.solved && !m.has_pose ? 'nopose' : m.held_out ? 'held' : 'used';
    if (bad ? show.rejected : show.corners) out.push({ kind, x, y, id: m.ids[k] });
  });
  if (show.rejected) for (const [x, y] of m.detector_rejected) out.push({ kind: 'detector', x, y });
  if (show.init) for (const [x, y] of m.first_guess) out.push({ kind: 'init', x, y });
  if (show.solve && m.solved && m.has_pose) m.solved_points.forEach(([x, y], i) => out.push({ kind: 'solve', x, y, id: m.solved_ids[i] }));
  return out;
}

function captionOf(m, info) {
  if (!m) return info ? 'no picture' : '';
  if (S.view.preview) return '';
  const n = m.corners.length;
  if (!n) return 'no corners found';
  const rej = m.dropped ? n : m.rejected.length;
  let text = plural(n, 'corner', 'corners');
  if (m.dropped) return text + ', frame dropped';
  if (rej) text += `, ${rej} rejected`;
  if (m.solved && !m.has_pose) return text + ', no pose';
  if (m.held_out) text += ', held out';
  if (m.mean_px !== null) text += `, mean ${fmt(m.mean_px, 2)} px`;
  return text;
}

/**
 * Where a camera's picture sits in its canvas of W by H px: the screen
 * place of its top left edge and the screen px to one px of the recording.
 * cam.zoom is 1 for the whole picture; cam.cx, cam.cy is the point of the
 * picture, in px of the recording, held at the middle of the canvas; it
 * is brought back inside the picture here.
 */
function placeCam(cam, W, H) {
  const fit = Math.min(W / cam.fullW, H / cam.fullH);
  const scale = fit * cam.zoom;
  cam.cx = Math.max(0, Math.min(cam.fullW, cam.cx));
  cam.cy = Math.max(0, Math.min(cam.fullH, cam.cy));
  if (cam.zoom === 1) { cam.cx = cam.fullW / 2; cam.cy = cam.fullH / 2; }
  return { x0: W / 2 - cam.cx * scale, y0: H / 2 - cam.cy * scale, scale };
}

/** Zoom a camera's picture by factor, keeping the point under (px, py) of its canvas in place. */
function zoomCam(cam, factor, px, py) {
  if (!cam.picture) return;
  const W = cam.canvas.clientWidth, H = cam.canvas.clientHeight;
  const was = placeCam(cam, W, H);
  const ix = (px - was.x0) / was.scale, iy = (py - was.y0) / was.scale;
  cam.zoom = Math.max(1, Math.min(MAX_ZOOM, cam.zoom * factor));
  const scale = Math.min(W / cam.fullW, H / cam.fullH) * cam.zoom;
  cam.cx = ix - (px - W / 2) / scale;
  cam.cy = iy - (py - H / 2) / scale;
  drawCam(cam);
}

/** Scroll to zoom, drag to move, double click for the whole picture. */
function addZoom(cam) {
  const cv = cam.canvas;
  cv.title = 'Scroll to zoom, drag to move, double click for the whole picture';
  // WHY: offsetX is rounded to a whole px; the half px lost at each step
  // moves the point under the pointer as the zoom grows.
  const at = (e) => { const r = cv.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
  cv.addEventListener('wheel', (e) => {
    // A sideways scroll, and a scroll out of a whole picture, go to the page.
    if (!e.deltaY || (cam.zoom === 1 && e.deltaY > 0)) return;
    e.preventDefault();
    // One notch of a wheel (100) is x1.25; a trackpad sends many small steps.
    zoomCam(cam, 1.25 ** (-Math.max(-100, Math.min(100, e.deltaY)) / 100), ...at(e));
    // WHY: not passive, or preventDefault is ignored and the page scrolls too.
  }, { passive: false });
  let last = null;  // where the pointer was at the last move of a drag
  cv.addEventListener('pointerdown', (e) => {
    if (e.button !== 0 || cam.zoom === 1) return;
    cv.setPointerCapture(e.pointerId);
    last = at(e);
  });
  cv.addEventListener('pointermove', (e) => {
    if (!last || !cam.picture || !cv.hasPointerCapture(e.pointerId)) return;
    const { scale } = placeCam(cam, cv.clientWidth, cv.clientHeight);
    const now = at(e);
    cam.cx -= (now[0] - last[0]) / scale;
    cam.cy -= (now[1] - last[1]) / scale;
    last = now;
    drawCam(cam);
  });
  cv.addEventListener('pointerup', () => { last = null; });
  cv.addEventListener('pointercancel', () => { last = null; });
  cv.addEventListener('dblclick', () => { cam.zoom = 1; drawCam(cam); });
}

function drawCam(cam) {
  const cv = cam.canvas;
  const dpr = window.devicePixelRatio || 1;
  const W = cv.clientWidth, H = cv.clientHeight;
  if (W < 20 || H < 20) return;
  cv.width = Math.round(W * dpr);
  cv.height = Math.round(H * dpr);
  const g = cv.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, W, H);
  cam.drawn = [];
  cam.info.textContent = (cam.shown >= 0 && !cam.picture ? 'no picture in this frame' : captionOf(cam.marks, viewInfo())) + (cam.zoom > 1 ? `, zoom x${fmt(cam.zoom, 1)}` : '');
  cv.style.cursor = cam.zoom > 1 ? 'grab' : '';
  if (!cam.picture) return;
  const { x0, y0, scale } = placeCam(cam, W, H);
  const w = cam.fullW * scale, h = cam.fullH * scale;
  g.imageSmoothingEnabled = scale * dpr * cam.fullW / cam.picture.width < 2;
  g.drawImage(cam.picture, x0, y0, w, h);
  // Solved and first-guess points of corners out of view fall outside the
  // picture; they are not drawn over the panel.
  g.save();
  g.beginPath();
  g.rect(x0, y0, w, h);
  g.clip();
  const s = Math.max(3, Math.min(6, w / 130));
  const show = {};
  for (const [k, id] of Object.entries(SHOW_IDS)) show[k] = $(id).checked;
  g.lineWidth = 1.5;
  g.font = '600 11px sans-serif';
  for (const m of marksOf(cam.marks, show)) {
    // WHY: a corner at (0, 0) is the middle of the first pixel, not its edge.
    const x = x0 + (m.x + 0.5) * scale, y = y0 + (m.y + 0.5) * scale;
    drawMark(g, m.kind, x, y, s * (MARK_SIZE[m.kind] || 1));
    if (show.ids && m.id !== undefined && m.kind !== 'solve') { g.fillStyle = '#fff'; g.fillText(m.id, x + s + 1, y - s); }
    cam.drawn.push({ kind: m.kind, x: m.x, y: m.y, px: x, py: y });
  }
  g.restore();
}

/** For the page check: what each camera's picture shows now. */
window.calibMarks = () => viewCams.map((c) => ({ frame: c.shown, loaded: !!c.picture, ms: viewLastMs, fullW: c.fullW, fullH: c.fullH, zoom: c.zoom, cx: c.cx, cy: c.cy, caption: c.info.textContent, marks: c.drawn || [] }));

async function fetchPicture(i, cam) {
  const r = await fetch(`/api/frame?i=${i}&cam=${cam}`, { headers: { 'X-Calib-Token': TOKEN } });
  if (!r.ok) return null;
  const picture = await createImageBitmap(await r.blob());
  return { picture, fullW: Number(r.headers.get('X-Full-Width')), fullH: Number(r.headers.get('X-Full-Height')) };
}

/** Fetch and draw frame i; a newer request made meanwhile is loaded after. */
async function loadFrame(i) {
  if (viewLoading) { viewWanted = i; return; }
  viewLoading = true;
  const step = viewStep();
  const cams = viewCams;
  const began = performance.now();
  try {
    const got = await Promise.all(viewCams.map(async (_, cam) => {
      const [pic, marks] = await Promise.all([fetchPicture(i, cam).catch(() => null),
        api(`/api/overlay?step=${step}&i=${i}&cam=${cam}`)]);
      return { pic, marks: marks.ok === false ? null : marks };
    }));
    // WHY: a load that ended after a tab switch or a new recording wrote its
    // pictures into the new view's slots. Its result is dropped; the request
    // the new view made meanwhile is queued in viewWanted.
    if (cams === viewCams && step === viewStep()) got.forEach((g, cam) => {
      const c = cams[cam];
      c.picture = g.pic ? g.pic.picture : null;
      c.fullW = g.pic ? g.pic.fullW : 0;
      c.fullH = g.pic ? g.pic.fullH : 0;
      c.marks = g.marks;
      c.shown = i;
      drawCam(c);
    });
    viewLastMs = performance.now() - began;
  } finally {
    viewLoading = false;
  }
  // WHY: skipping a queued request for the same frame lost the reload that
  // new marks ask for, so solved points stayed missing until the slider moved.
  if (viewWanted !== null) { const next = viewWanted; viewWanted = null; loadFrame(next); }
}

function setFrame(n) {
  const info = viewInfo();
  if (!info || !info.frames) return;
  viewFrame = Math.max(0, Math.min(info.frames - 1, n));
  $('frame').value = viewFrame;
  $('frameno').textContent = `${viewFrame} / ${info.frames - 1}`;
  loadFrame(viewFrame);
}

/** One picture per camera with its marks, or a note while there is none. */
function renderImages() {
  renderLegend();
  const names = cameraNames();
  const info = viewInfo();
  const step = viewStep();
  const count = info ? info.cams : names.length;
  const st = stepState(step);
  const p = S.progress;
  const why = p.what === 'preview' && S.running ? 'Loading the recording'
    : p.what === 'preview' && p.job === 'failed' ? `The recording could not be shown. ${p.last_error || 'See the log.'}`
      : S.running && p.step === step ? 'corners not detected yet'
        : st === 'earlier' || st === 'saved' || st === 'saved_missed_limit' ? `Pictures show after ${step === 'imu' ? 'RUN IMU STEP' : 'RUN ALL'} has run in this session, or PREVIEW on Open recording`
          : 'No pictures yet. PREVIEW on Open recording shows them.';
  const key = [step, count, info ? info.frames : why, ...names].join('\n');
  if (key !== imagesKey || !$('images').children.length) {
    imagesKey = key;
    viewCams = [];
    const slots = [];
    for (let i = 0; i < Math.max(1, count); i++) {
      const title = count ? 'cam ' + i : 'No camera';
      const cap = el('span', { class: 'dim cut num' }, count ? (info ? '' : names[i] || '') : 'Choose a recording on Open recording');
      const pic = el('div', { class: 'pic' });
      if (info) {
        const canvas = el('canvas', {});
        pic.append(canvas);
        viewCams.push({ canvas, info: cap, picture: null, marks: null, fullW: 0, fullH: 0, drawn: [], shown: -1, zoom: 1, cx: 0, cy: 0 });
        addZoom(viewCams[viewCams.length - 1]);
      } else pic.append(el('div', { class: 'empty' }, why));
      slots.push(el('div', { class: 'panel cam' }, el('div', { class: 'cap' }, el('b', {}, title), cap), pic));
    }
    $('images').replaceChildren(...slots);
    viewShownId = -1;
  }
  const frames = info ? info.frames : 0;
  for (const id of ['frame', 'b-prev', 'b-next']) $(id).disabled = !frames;
  $('frame').max = Math.max(0, frames - 1);
  $('scrub-label').textContent = rec && rec.dataset_type === 'euroc' ? 'Photo' : 'Frame';
  if (!frames) { $('frameno').textContent = '-'; return; }
  // New marks or another recording: draw the frame again.
  if (S.view.id !== viewShownId) {
    viewShownId = S.view.id;
    setFrame(viewFrame);
  }
}

function renderHeader() {
  const step = tab === 'imu' ? 'imu' : 'camera';
  const open = tab === 'open';
  $('nav').hidden = open;
  $('tab-open').hidden = open;
  $('logbar').hidden = open;
  if (open) $('log').hidden = true;
  $('b-log').textContent = $('log').hidden ? 'Show log' : 'Hide log';
  const [text, cls] = STATE_TEXT[stepState(step)] || STATE_TEXT.not_run;
  $('status-text').textContent = open ? 'Open recording' : text;
  $('status-text').className = open ? 'dim' : cls;
  const st = stepState(step);
  $('status-path').textContent = !open && (st === 'saved' || st === 'earlier' || st === 'saved_missed_limit') ? S.config.result_path : '';
  $('status-path').title = $('status-path').textContent;
  const block = imuTabBlock();
  for (const [s, id] of [['camera', 'tab-cam-state'], ['imu', 'tab-imu-state']]) {
    const [word, c] = s === 'imu' && block ? ['NO IMU DATA', 's-off'] : TAB_BADGE[stepState(s)] || ['', ''];
    $(id).textContent = word;
    $(id).className = c;
  }
  $('tab-imu').disabled = !!block;
  $('tab-imu').title = block;
}

function render() {
  if (!S) return;
  renderHeader();
  renderRam();
  if (tab === 'open') { renderGo(); return; }
  const step = tab === 'imu' ? 'imu' : 'camera';
  renderSide(step);
  renderSteps(step);
  renderImages();
  renderResults(step);
  renderBanner(step);
  renderPlotTabs(step);
}

// ---------- plots ----------

function renderPlotTabs(step) {
  const tabs = $('plottabs');
  const kinds = step === 'camera' ? [['solver', 'Solver error'], ['image', 'Error per image'], ['angle', 'Error by angle'], ['dir', 'Error by direction'], ['vign', 'Vignette']] : [['solver', 'Solver error'], ...Object.entries(MOTION_PLOTS).map(([k, v]) => [k, v[0]])];
  updateVignetteButton(step);
  if (tabs.dataset.step === step) return;
  tabs.dataset.step = step;
  tabs.replaceChildren(...kinds.map(([k, name]) => el('button', { 'data-kind': k, class: plotKind[tab] === k ? 'on' : '',
    onclick: () => { plotKind[tab] = k; tabs.dataset.step = ''; render(); drawPlot(); } }, name)));
}

/** State of the views a step's plots are made from: the camera step's also change with the vignette. */
function plotsId(step) {
  if (!S.view) return '';
  return step === 'camera' ? `${S.view.id}:${S.view.vignette_id}` : `${S.view.id}`;
}

/** "Fit vignette" belongs to the Vignette plot of the camera step and needs the camera step of this session. */
function updateVignetteButton(step) {
  const fit = $('b-vignette');
  const solved = !!(S.view && S.view.camera && S.view.camera.solved);
  fit.hidden = !(step === 'camera' && plotKind[tab] === 'vign');
  fit.disabled = S.running || !solved;
  const vs = S.progress.vignette_state;
  // Set at every piece of news: the job changes this text without changing the plot's data.
  $('plot-empty').textContent = !(step === 'camera' && plotKind[tab] === 'vign') ? 'No data yet'
    : vs === 'running' ? 'Fitting the vignette'
      : vs === 'failed' ? `The vignette could not be fitted. ${S.progress.vignette_error || 'See the log.'}`
        : 'Press Fit vignette after the camera step has run in this session';
  fit.title = solved ? 'Fit how each picture darkens towards its edge, and write it as PNG files in the result folder of that camera step' : 'Needs a camera step run in this session';
}

$('b-reset').addEventListener('click', () => drawPlot());
$('b-vignette').addEventListener('click', async () => {
  const r = await api('/api/run', { step: 'vignette' });
  if (!r.ok) toast(r.error || 'The vignette could not be fitted');
});

async function loadReport() {
  const r = S.results.camera;
  if (!r || r.time === reportTime) return;
  const rep = await api('/api/report');
  if (rep.ok === false) return;  // tried again next time
  report = rep;
  reportTime = r.time;
}

/** Fetch a step's plots once for each state of the view. */
async function loadStepPlots(step) {
  const sp = stepPlots[step];
  const id = plotsId(step);
  if (id === sp.id) return;
  // One request for each state of the view, however many draws wait for it.
  if (!sp.wait || sp.wait.id !== id) {
    const v = S.view ? S.view[step] : null;
    // The camera step has plots once it has a solve. The IMU step shows its
    // readings as soon as the recording is read.
    const has = v && (step === 'imu' || v.solved);
    sp.wait = { id, reply: has ? api('/api/plots?step=' + step) : Promise.resolve(null) };
  }
  const wait = sp.wait;
  const p = await wait.reply;
  if (sp.wait !== wait) return;  // a newer state of the view owns the plots
  sp.wait = null;
  sp.data = p && p.ok ? p : null;
  // WHY: only a request the app did not answer is tried again at the next
  // draw. "No plots" stands for this state of the view, or a recording
  // without IMU readings would be asked about at every piece of news.
  if (!p || p.ok || p.error !== NO_ANSWER) sp.id = id;
}

/** True for a plot made from a step's plots and not from the solver's history or the report. */
function isStepPlot(step, kind) {
  return step === 'camera' ? kind === 'angle' || kind === 'dir' || kind === 'vign' : kind in MOTION_PLOTS;
}

/** Data and series of the plot "Vignette", or null when no camera has a sample. */
function vignettePlotData(cams, colours) {
  // A distance without a sample is the curve carried on past the data, and is not drawn.
  const ys = cams.map((c) => c.value.map((v, j) => (c.n[j] > 0 ? v : null)));
  const n = Math.max(...ys.map((y) => y.length));
  const drawn = Array.from({ length: n }, (_, j) => ys.some((y) => y[j] !== null && y[j] !== undefined));
  const first = drawn.indexOf(true);
  if (first < 0) return null;
  const end = drawn.lastIndexOf(true) + 1;
  const x = Array.from({ length: end - first }, (_, j) => first + j);
  return { data: [x, ...ys.map((y) => x.map((j) => (j < y.length ? y[j] : null)))],
    series: [{}, ...cams.map((_, i) => ({ label: 'cam ' + i, stroke: colours[i % 4], width: 2, spanGaps: false }))],
    legend: cams.map((_, i) => [colours[i % 4], 'cam ' + i]), xLabel: 'distance from the optical centre, px', yLabel: 'brightness' };
}

/** Data and series of one of the camera + IMU step's motion plots, or null when there is none. */
function motionPlotData(m, kind, colours) {
  const xyz = ['x', 'y', 'z'].map((axis, i) => [colours[i], axis]);
  const base = { xLabel: 'time, s', yLabel: MOTION_PLOTS[kind][1], legend: xyz };
  if (kind === 'rot') {
    const e = m.pose.rotation_error_deg;
    if (!e.some((v) => v !== null)) return null;
    return { ...base, legend: [[colours[0], 'angle between the solved motion and the pose from the grid']], data: [m.pose.t, e], series: [{}, { label: 'fitted against measured', stroke: colours[0], width: 2, spanGaps: false }] };
  }
  // Dots are what was measured, lines what the solved motion gives.
  const [t, dots, lines, dotName] = kind === 'pos' ? [m.pose.t, m.pose.measured, m.pose.fit, 'from the grid'] : [m.imu.t, m.imu[kind].raw, m.imu[kind].fit, 'reading'];
  if (!t.length) return null;
  const series = [{}];
  const data = [t];
  ['x', 'y', 'z'].forEach((axis, i) => {
    data.push(dots[i]);
    series.push({ label: `${axis} ${dotName}`, stroke: colours[i], width: 0, points: { show: true, size: 3, fill: colours[i], stroke: colours[i] } });
  });
  // A line is listed only when the motion has a value, so the readings alone show before a solve.
  // WHY: the fit keeps a colour of its own. In the dots' colour the two
  // run together and the plot cannot show a bad fit.
  ['x', 'y', 'z'].forEach((axis, i) => {
    if (!lines[i].some((v) => v !== null)) return;
    data.push(lines[i]);
    series.push({ label: `${axis} fitted`, stroke: '#ffffff', width: 1, spanGaps: false, points: { show: false } });
  });
  const dotsAre = kind === 'pos' ? 'camera 0 from the grid' : 'IMU readings';
  return { ...base, data, series, note: data.length > 4 ? `dots: ${dotsAre}, white: solved fit` : `dots: ${dotsAre}` };
}

// A bin with fewer corners than this is not drawn: its mean is noise.
const MIN_BIN_CORNERS = 4;

/** Data and series for the chosen plot, or null when there is none. */
async function plotData(step) {
  const colours = ['#3399f3', '#ff0083', '#0CFFE1', '#ffd93d'];
  if (step === 'imu' && isStepPlot(step, plotKind[tab])) {
    await loadStepPlots('imu');
    return stepPlots.imu.data ? motionPlotData(stepPlots.imu.data, plotKind[tab], colours) : null;
  }
  if (step === 'camera' && isStepPlot(step, plotKind[tab])) {
    await loadStepPlots('camera');
    const anglePlots = stepPlots.camera.data;
    if (plotKind[tab] === 'vign') return anglePlots && anglePlots.vignette ? vignettePlotData(anglePlots.vignette, colours) : null;
    if (!anglePlots || !anglePlots.cams.length) return null;
    const key = plotKind[tab] === 'angle' ? 'angle' : 'direction';
    const x = anglePlots.cams[0][key].x;
    const series = [{}];
    const ys = anglePlots.cams.map((c, i) => {
      series.push({ label: 'cam ' + i, stroke: colours[i % 4], width: 2, spanGaps: false, points: { show: true, size: 4, fill: colours[i % 4] } });
      return c[key].mean.map((m, j) => (c[key].n[j] >= MIN_BIN_CORNERS ? m : null));
    });
    // Only the part of the axis that has a point is shown, so a narrow lens fills the plot.
    const drawn = x.map((_, j) => ys.some((y) => y[j] !== null));
    const first = drawn.indexOf(true);
    if (first < 0) return null;
    const end = drawn.lastIndexOf(true) + 1;
    return { data: [x, ...ys].map((a) => a.slice(first, end)), series,
      xLabel: key === 'angle' ? 'angle from the centre, degrees' : 'direction around the centre, degrees (0 = down, 90 = right)' };
  }
  if (plotKind[tab] === 'image' && step === 'camera') {
    await loadReport();
    const cams = report && report.cams ? Object.keys(report.cams).sort() : [];
    if (!cams.length) return null;
    const n = Math.max(...cams.map((c) => report.cams[c].mean_px.length));
    const data = [Array.from({ length: n }, (_, i) => i)];
    const series = [{}];
    cams.forEach((c, i) => {
      const v = report.cams[c].mean_px;
      data.push(Array.from({ length: n }, (_, j) => (j < v.length ? v[j] : null)));
      series.push({ label: 'cam ' + c, stroke: colours[i % 4], width: 0, points: { show: true, size: 3, fill: colours[i % 4] } });
    });
    return { data, series, xLabel: 'image' };
  }
  const h = histories[step];
  if (!h.length) return null;
  return { data: [h.map((p) => p[0]), h.map((p) => p[1])], series: [{}, { label: 'mean reprojection px', stroke: colours[0], width: 2 }], xLabel: 'iteration' };
}

async function drawPlot() {
  if (!S || tab === 'open') return;
  const seq = ++drawSeq;
  const step = tab === 'imu' ? 'imu' : 'camera';
  const kind = plotKind[tab];
  if (plot) { plot.destroy(); plot = null; }
  plotDrawn = null;
  const d = await plotData(step);
  // A newer draw started meanwhile; it owns the plot.
  if (seq !== drawSeq) return;
  if (isStepPlot(step, kind)) plotDrawn = { step, kind, id: stepPlots[step].id };
  $('plot-empty').hidden = !!d;
  updateVignetteButton(step);
  // WHY: uPlot's own legend takes a line for each series and runs out of
  // the box; the colours are named in one line. One series needs no name.
  const names = !d ? null : d.legend || (d.series.length > 2 ? d.series.slice(1).map((s) => [s.stroke, s.label]) : null);
  const legend = $('plot-legend');
  legend.hidden = !names && !(d && d.note);
  legend.replaceChildren(...(names ? names.map(([colour, text]) => {
    const dot = el('i');
    dot.style.background = colour;
    return el('span', {}, dot, text);
  }) : []), ...(d && d.note ? [el('span', {}, d.note)] : []));
  if (!d) return;
  if (plot) { plot.destroy(); plot = null; }
  const rect = $('plot').getBoundingClientRect();
  plot = new uPlot({
    width: Math.max(200, rect.width), height: Math.max(120, rect.height),
    series: d.series, axes: [{ stroke: '#a9adc4', grid: { stroke: '#333344' }, label: d.xLabel }, { stroke: '#a9adc4', grid: { stroke: '#333344' }, label: d.yLabel || 'px' }],
    // Auto range: the axes always hold every point (checklist 12a).
    scales: { x: { time: false }, y: { auto: true } }, legend: { show: false },
  }, d.data, $('plot'));
}

/** Redraw after news from the app, unless the plot on screen is a step plot of the view as it still is. */
function refreshPlot() {
  const step = tab === 'imu' ? 'imu' : 'camera';
  // WHY: a step plot changes only with the view, and the app sends news many
  // times a second while it solves; building a plot of thousands of points
  // each time would stall the page.
  const d = plotDrawn;
  if (d && d.step === step && d.kind === plotKind[tab] && S.view && d.id === plotsId(step)) return;
  drawPlot();
}

new ResizeObserver(() => { if (plot) { const r = $('plot').getBoundingClientRect(); plot.setSize({ width: Math.max(200, r.width), height: Math.max(120, r.height) }); } }).observe($('plot'));

// ---------- folder browser ----------

let dlgMode = null;
let dlgPick = null;

async function openDialog(mode) {
  dlgMode = mode;
  dlgPick = null;
  $('dlg-title').textContent = { recording: 'Choose a folder or recording: a .mcap or .db3 file, a bag folder or a EuRoC folder', grid: 'Choose the grid file', result: 'Choose the folder to save results in' }[mode];
  $('dlg-new').hidden = mode !== 'result';
  $('dlg').hidden = false;
  const places = await api('/api/places');
  $('dlg-places').replaceChildren(el('h3', { class: 'pad' }, 'Go to'), ...(places.places || []).map((p) => el('button', { class: 'rec', onclick: () => browse(p.path) }, p.name)));
  const c = S.config;
  const start = mode === 'recording' ? (folder || c.dataset_path) : mode === 'grid' ? parentOf(c.aprilgrid_path) : c.result_path;
  await browse(start || '');
}

const PICKABLE = { recording: RECORDING_KINDS, grid: ['grid', 'file'], result: [] };

function okText() {
  $('dlg-ok').textContent = dlgMode === 'recording' ? (dlgPick ? 'Open' : 'Use folder') : dlgMode === 'result' ? 'Save here' : 'Use grid';
  $('dlg-ok').disabled = dlgMode === 'grid' && !dlgPick;
}

async function browse(path) {
  const list = await api('/api/browse?path=' + encodeURIComponent(path || ''));
  if (list.ok === false) { $('dlg-note').textContent = list.error; return; }
  $('dlg-path').value = list.path;
  dlgPick = dlgMode === 'result' ? list.path : null;
  const parts = list.path.split('/').filter(Boolean);
  $('crumbs').replaceChildren(el('button', { onclick: () => browse('/') }, '/'),
    ...parts.map((p, i) => el('button', { onclick: () => browse('/' + parts.slice(0, i + 1).join('/')) }, p + '/')));
  const files = $('files');
  files.replaceChildren();
  for (const e of list.entries) {
    const full = list.path.replace(/\/$/, '') + '/' + e.name;
    const pick = PICKABLE[dlgMode].includes(e.kind) && !(dlgMode === 'grid' && !e.name.endsWith('.json'));
    const enter = e.kind === 'dir' || e.kind === 'bag' || e.kind === 'euroc';
    if (!pick && !enter && dlgMode !== 'grid') continue;
    const label = el('button', { class: 'rec', disabled: !pick && !enter, onclick: () => {
      if (pick) { dlgPick = full; $('dlg-path').value = full; $('dlg-note').textContent = 'Chosen: ' + e.name; okText(); }
      else browse(full);
    }, ondblclick: () => { if (enter) browse(full); } }, el('span', { class: 'cut' }, e.name + (enter ? '/' : '')), el('span', { class: 'dim num' }, e.kind === 'dir' ? '' : e.kind === 'file' ? gb(e.size) : e.kind));
    files.append(el('div', { class: 'file' + (pick && enter ? '' : ' flat') }, label,
      ...(pick && enter ? [el('button', { class: 'into', title: 'open folder', onclick: () => browse(full) }, '>')] : [])));
  }
  if (list.truncated) files.append(el('div', { class: 'note' }, 'Folder cut at 5000 entries.'));
  $('dlg-note').textContent = dlgMode === 'result' ? 'Results go in ' + list.path : '';
  okText();
}

$('dlg-path').addEventListener('keydown', (e) => { if (e.key === 'Enter') { if (dlgMode === 'result') dlgPick = $('dlg-path').value; else browse($('dlg-path').value); } });
$('dlg-cancel').onclick = () => { $('dlg').hidden = true; };
$('dlg-new').onclick = () => { dlgPick = $('dlg-path').value; $('dlg-note').textContent = 'Will be made: ' + dlgPick; };
$('dlg-ok').onclick = async () => {
  const pick = dlgPick || $('dlg-path').value;
  $('dlg').hidden = true;
  if (dlgMode === 'recording' && !dlgPick) await loadFolder(pick);
  else if (dlgMode === 'recording') await chooseRecording(pick);
  else if (dlgMode === 'grid') await chooseGrid(pick);
  else await chooseResult(pick, true);
};

// ---------- runs ----------

async function run(step) {
  // WHY: a field left by the click on RUN has its send still in the queue;
  // the run would start with the setting from before it.
  await sideSends;
  if (tab === 'open' && !(await sendForm())) return;
  const r = await api('/api/run', { step });
  if (!r.ok) { toast(r.error); return; }
  if (step !== 'save') { histories.camera = []; histories.imu = []; }
  setTab(step === 'imu' || step === 'save' ? 'imu' : 'cam');
}

$('b-runall').onclick = () => run('all');
$('b-open').onclick = () => setTab('cam');
$('b-preview').onclick = async () => {
  // There is no solve to plot; the IMU tab opens on the readings.
  plotKind.imu = 'accel';
  $('plottabs').dataset.step = '';
  await run('preview');
};
$('b-run').onclick = () => run(tab === 'imu' ? 'imu' : 'all');
$('b-save').onclick = () => run('save');
$('b-cancel').onclick = async () => { await api('/api/cancel', {}); toast('Cancelling: the run stops after the current frame or iteration and saves nothing.'); };
$('b-dataset').onclick = () => openDialog('recording');
$('b-grid').onclick = () => openDialog('grid');
$('b-result').onclick = () => openDialog('result');
$('f-result').addEventListener('change', () => chooseResult($('f-result').value, false));
$('f-lens').addEventListener('change', () => { camerasTouched = true; });
for (const id of ['f-gridok', 'f-yaml', 'f-continue', 'f-terms', 'f-lens', 'n0', 'n1', 'n2', 'n3']) $(id).addEventListener('change', sendForm);
for (const [id, numberKey, onKey] of [['o-reject', 'reject_px', 'reject_on'], ['o-holdout', 'holdout_every', 'holdout_on']]) {
  $(id).addEventListener('change', () => sendOption(id, numberKey, onKey));
  $(id + '-on').addEventListener('change', () => sendOption(id, numberKey, onKey));
}
// One lens model for every camera of the run, as on Open recording.
$('o-lens').addEventListener('change', () => sendSide({ cam_types: S.config.cam_types.map(() => $('o-lens').value) }));
$('o-terms').addEventListener('change', () => sendSide({ radtan8_terms: Number($('o-terms').value) }));
$('o-readmit').addEventListener('change', () => sendSide({ readmit_frames: $('o-readmit').checked }));
for (const i of [0, 1, 2, 3]) $('s' + i).addEventListener('change', () => sendSide({ imu_noise: [0, 1, 2, 3].map((k) => Number($('s' + k).value)) }));
for (const b of document.querySelectorAll('[data-tab]')) b.addEventListener('click', () => setTab(b.dataset.tab));
$('frame').addEventListener('input', () => setFrame(Number($('frame').value)));
$('b-prev').onclick = () => setFrame(viewFrame - 1);
$('b-next').onclick = () => setFrame(viewFrame + 1);
for (const id of Object.values(SHOW_IDS)) $(id).addEventListener('change', () => { renderLegend(); viewCams.forEach(drawCam); });
new ResizeObserver(() => viewCams.forEach(drawCam)).observe($('images'));
$('b-log').onclick = () => { $('log').hidden = !$('log').hidden; $('b-log').textContent = $('log').hidden ? 'Show log' : 'Hide log'; if (!$('log').hidden) addLog([]); };

// ---------- events ----------

function addLog(lines) {
  if (lines && lines.length) {
    logLines.push(...lines);
    if (logLines.length > MAX_LOG) logLines.splice(0, logLines.length - MAX_LOG);
    $('lastline').textContent = 'Last: ' + logLines[logLines.length - 1];
  }
  if (!$('log').hidden) { $('log').textContent = logLines.join('\n'); $('log').scrollTop = 1e9; }
}

function onState(s) {
  const prevRunning = S && S.running;
  const prevPlotsId = S ? plotsId('camera') : '';
  S = s;
  lastEvent = Date.now();
  $('lost').hidden = true;
  addLog(s.log);
  const p = s.progress;
  if (p.step && p.history) histories[p.step] = p.history;
  if (!formLoaded) { formLoaded = true; fillForm(); }
  render();
  // WHY: a job can start and end between two pieces of news (the vignette of
  // a small recording does); the page then never saw it running, and the
  // plot kept showing the view from before.
  const viewChanged = plotsId('camera') !== prevPlotsId;
  if (tab !== 'open' && (S.running || prevRunning || viewChanged)) refreshPlot();
  if (prevRunning && !S.running) loadRecent();
  if (prevRunning && !S.running && p.job === 'done' && p.step === 'imu' && isStepJob(p)) setTab('imu');
}

function connect() {
  const es = new EventSource('/api/events?t=' + encodeURIComponent(TOKEN));
  es.onmessage = (e) => onState(JSON.parse(e.data));
  es.onerror = () => {
    // EventSource retries by itself; a long silence means the program is gone.
    setTimeout(async () => {
      if (Date.now() - lastEvent < 8000) return;
      const ping = await api('/api/ping');
      if (ping.ok) return;
      $('lost-log').textContent = logLines.slice(-30).join('\n') || '(no output received)';
      $('lost').hidden = false;
    }, 8000);
  };
}

async function start() {
  if (!TOKEN) { document.body.textContent = 'Open the address the calibration program printed; it holds the token.'; return; }
  S = await api('/api/state');
  if (S.ok === false) { document.body.textContent = S.error; return; }
  formLoaded = true;
  fillForm();
  if (S.config.dataset_path) {
    const info = await api('/api/inspect?path=' + encodeURIComponent(S.config.dataset_path));
    if (info.ok !== false) rec = info;
  }
  if (S.config.aprilgrid_path) {
    const g = await api('/api/grid?path=' + encodeURIComponent(S.config.aprilgrid_path));
    if (g.ok !== false) gridInfo = g;
  }
  renderTopics();
  renderRecInfo();
  renderGridInfo();
  const places = await api('/api/places');
  recentPaths = places.recent || [];
  renderFolder();
  setTab(S.config.start_tab === 2 && !imuTabBlock() ? 'imu' : S.results.camera ? 'cam' : 'open');
  connect();
}

start();
