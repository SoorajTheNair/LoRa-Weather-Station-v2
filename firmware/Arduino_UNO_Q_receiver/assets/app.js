const ui = new WebUI();

const MAX_POINTS = 600;
const SERIES = ['temperature', 'humidity', 'pressure', 'light', 'ph', 'wind_speed', 'rain_mm', 'rssi', 'snr'];

// series name -> [{ts, value}]
const data = {};
SERIES.forEach(name => (data[name] = []));

const el = id => document.getElementById(id);

/* ------------------------------- charts -------------------------------- */

const charts = [...document.querySelectorAll('canvas[data-series]')].map(canvas => ({
  canvas,
  ctx: canvas.getContext('2d'),
  series: canvas.dataset.series,
  colorVar: canvas.dataset.color, // a CSS custom property name, e.g. --series-temperature
  unit: canvas.dataset.unit || '',
  hover: null, // index of the point under the pointer
  geom: null, // {x(ts), y(v), points, plot rect} filled in by draw()
}));

const tooltip = el('tooltip');

// Resolved once per draw so a light/dark scheme switch recolors charts immediately.
function cssVar(name) {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
}

window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', drawAll);

function resize(chart) {
  const ratio = window.devicePixelRatio || 1;
  const w = chart.canvas.clientWidth;
  const h = chart.canvas.clientHeight;
  if (!w || !h) return false;
  if (chart.canvas.width !== w * ratio || chart.canvas.height !== h * ratio) {
    chart.canvas.width = w * ratio;
    chart.canvas.height = h * ratio;
  }
  chart.ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  return true;
}

function niceTime(ts) {
  return new Date(ts).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' });
}

function fullTime(ts) {
  return new Date(ts).toLocaleString([], {
    month: 'short',
    day: '2-digit',
    hour: '2-digit',
    minute: '2-digit',
    second: '2-digit',
  });
}

function draw(chart) {
  if (!resize(chart)) return;

  const ctx = chart.ctx;
  const w = chart.canvas.clientWidth;
  const h = chart.canvas.clientHeight;
  const padL = 46, padR = 10, padT = 10, padB = 22;
  const plotW = w - padL - padR;
  const plotH = h - padT - padB;

  const color = cssVar(chart.colorVar);
  const surface = cssVar('--surface');
  const gridline = cssVar('--gridline');
  const muted = cssVar('--muted');
  const baseline = cssVar('--baseline');

  ctx.clearRect(0, 0, w, h);

  const points = data[chart.series];
  if (!points || points.length === 0) {
    chart.geom = null;
    ctx.fillStyle = muted;
    ctx.font = '13px system-ui, sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('No data yet', w / 2, h / 2);
    return;
  }

  let min = Math.min(...points.map(p => p.value));
  let max = Math.max(...points.map(p => p.value));
  if (min === max) {
    min -= 1;
    max += 1;
  }
  const span = max - min;
  min -= span * 0.08;
  max += span * 0.08;

  const t0 = points[0].ts;
  const t1 = points[points.length - 1].ts;
  const tSpan = Math.max(t1 - t0, 1);

  const x = ts => padL + ((ts - t0) / tSpan) * plotW;
  const y = v => padT + (1 - (v - min) / (max - min)) * plotH;
  chart.geom = { x, y, points, padL, padT, plotW, plotH, t0, t1, tSpan };

  // grid + y labels
  ctx.strokeStyle = gridline;
  ctx.fillStyle = muted;
  ctx.font = '11px system-ui, sans-serif';
  ctx.textAlign = 'right';
  ctx.lineWidth = 1;
  const decimals = Math.abs(max - min) < 5 ? 2 : 0;
  for (let i = 0; i <= 4; i++) {
    const v = min + ((max - min) * i) / 4;
    const yy = Math.round(y(v)) + 0.5;
    ctx.beginPath();
    ctx.moveTo(padL, yy);
    ctx.lineTo(w - padR, yy);
    ctx.stroke();
    ctx.fillText(v.toFixed(decimals), padL - 6, yy + 4);
  }

  // x labels
  ctx.textAlign = 'center';
  ctx.fillText(niceTime(t0), padL + 18, h - 6);
  if (points.length > 1) ctx.fillText(niceTime(t1), w - padR - 18, h - 6);

  // area + line
  ctx.beginPath();
  points.forEach((p, i) => (i ? ctx.lineTo(x(p.ts), y(p.value)) : ctx.moveTo(x(p.ts), y(p.value))));
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  ctx.lineJoin = 'round';
  ctx.lineCap = 'round';
  ctx.stroke();

  ctx.lineTo(x(t1), padT + plotH);
  ctx.lineTo(x(t0), padT + plotH);
  ctx.closePath();
  ctx.fillStyle = color + '1a'; // ~10% wash, never a saturated block
  ctx.fill();

  // last point marker: filled dot (r >= 4) with a surface-color ring so it
  // stays legible where it crosses the line
  const last = points[points.length - 1];
  const lastX = x(last.ts), lastY = y(last.value);
  ctx.beginPath();
  ctx.arc(lastX, lastY, 6, 0, Math.PI * 2);
  ctx.fillStyle = surface;
  ctx.fill();
  ctx.beginPath();
  ctx.arc(lastX, lastY, 4, 0, Math.PI * 2);
  ctx.fillStyle = color;
  ctx.fill();

  // hover crosshair
  if (chart.hover !== null && points[chart.hover]) {
    const p = points[chart.hover];
    const px = x(p.ts);
    const py = y(p.value);

    ctx.beginPath();
    ctx.setLineDash([4, 3]);
    ctx.moveTo(px, padT);
    ctx.lineTo(px, padT + plotH);
    ctx.strokeStyle = baseline;
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.beginPath();
    ctx.arc(px, py, 5, 0, Math.PI * 2);
    ctx.fillStyle = surface;
    ctx.fill();
    ctx.lineWidth = 2.5;
    ctx.strokeStyle = color;
    ctx.stroke();
  }
}

function drawAll() {
  charts.forEach(draw);
}

window.addEventListener('resize', drawAll);

/* ------------------------------ hover tooltip -------------------------- */

function nearestIndex(chart, offsetX) {
  const { points, x } = chart.geom;
  let best = 0;
  let bestDist = Infinity;
  for (let i = 0; i < points.length; i++) {
    const d = Math.abs(x(points[i].ts) - offsetX);
    if (d < bestDist) {
      bestDist = d;
      best = i;
    }
  }
  return best;
}

function showTooltip(chart, event) {
  if (!chart.geom) return;
  const rect = chart.canvas.getBoundingClientRect();
  const offsetX = event.clientX - rect.left;
  const index = nearestIndex(chart, offsetX);
  if (index !== chart.hover) {
    chart.hover = index;
    draw(chart);
  }

  const point = chart.geom.points[index];
  const decimals = Math.abs(point.value) < 100 ? 2 : 1;
  tooltip.innerHTML =
    '<strong>' + point.value.toFixed(decimals) + ' ' + chart.unit + '</strong>' +
    '<span>' + fullTime(point.ts) + '</span>';
  tooltip.classList.add('visible');

  // Keep the tooltip inside the window.
  const tw = tooltip.offsetWidth;
  const th = tooltip.offsetHeight;
  let left = rect.left + chart.geom.x(point.ts) + 14;
  let top = rect.top + chart.geom.y(point.value) - th - 10;
  if (left + tw > window.innerWidth - 8) left = rect.left + chart.geom.x(point.ts) - tw - 14;
  if (top < 8) top = rect.top + chart.geom.y(point.value) + 14;
  tooltip.style.left = left + window.scrollX + 'px';
  tooltip.style.top = top + window.scrollY + 'px';
}

function hideTooltip(chart) {
  tooltip.classList.remove('visible');
  if (chart.hover !== null) {
    chart.hover = null;
    draw(chart);
  }
}

charts.forEach(chart => {
  chart.canvas.addEventListener('mousemove', e => showTooltip(chart, e));
  chart.canvas.addEventListener('mouseleave', () => hideTooltip(chart));
});

/* ------------------------------ live values ---------------------------- */

function rssiQuality(rssi) {
  if (rssi >= -70) return 'excellent';
  if (rssi >= -90) return 'good';
  if (rssi >= -110) return 'weak';
  return 'very weak';
}

function setNum(id, value, decimals) {
  if (typeof value !== 'number') return;
  el(id).textContent = value.toFixed(decimals);
}

function applyReading(reading, push) {
  setNum('v-temperature', reading.temperature, 1);
  setNum('v-humidity', reading.humidity, 1);
  setNum('v-pressure', reading.pressure, 1);
  if (typeof reading.light === 'number') el('v-light').textContent = Math.round(reading.light);
  setNum('v-ph', reading.ph, 2);
  setNum('v-wind_speed', reading.wind_speed, 2);
  setNum('v-rain_mm', reading.rain_mm, 2);

  setNum('v-rssi', reading.rssi, 1);
  setNum('v-snr', reading.snr, 1);
  if (typeof reading.rssi === 'number') el('rssi-quality').textContent = rssiQuality(reading.rssi);

  if (typeof reading.flags === 'number') {
    const fast = (reading.flags & 0x01) !== 0;
    el('v-mode').textContent = (fast ? 'FAST (10 s)' : 'NORMAL (30 s)') +
      (typeof reading.seq === 'number' ? ' · seq ' + reading.seq : '');
  }

  el('last-seen').textContent = 'last packet ' + new Date(reading.ts_ms).toLocaleTimeString();

  if (push) {
    SERIES.forEach(name => {
      const value = reading[name];
      if (typeof value !== 'number') return;
      const arr = data[name];
      arr.push({ ts: reading.ts_ms, value });
      if (arr.length > MAX_POINTS) arr.shift();
    });
  }
}

function applyStatusPayload(status) {
  if (typeof status.packets === 'number') el('v-packets').textContent = status.packets;
  if (typeof status.bad_packets === 'number') el('v-bad').textContent = status.bad_packets;
  if (status.radio) el('radio-status').textContent = status.radio;
}

/* ------------------------------ data loading --------------------------- */

async function getJSON(path) {
  const res = await fetch(`http://${window.location.host}${path}`);
  return res.json();
}

async function loadHistory() {
  const minutes = el('range').value;
  try {
    const body = await getJSON(`/history/${minutes}`);
    SERIES.forEach(name => (data[name] = []));
    (body.readings || []).forEach(r => {
      SERIES.forEach(name => {
        if (typeof r[name] === 'number') data[name].push({ ts: r.ts_ms, value: r[name] });
      });
    });
    SERIES.forEach(name => {
      const arr = data[name];
      if (arr.length > MAX_POINTS) data[name] = arr.slice(arr.length - MAX_POINTS);
    });
    const readings = body.readings || [];
    if (readings.length) applyReading(readings[readings.length - 1], false);
    drawAll();
  } catch (e) {
    console.log('history fetch failed: ' + e.message);
  }
}

async function loadStatus() {
  try {
    const status = await getJSON('/status');
    applyStatusPayload(status);
    if (status.latest) applyReading(status.latest, false);
  } catch (e) {
    console.log('status fetch failed: ' + e.message);
  }
}

/* ------------------------------- database ------------------------------ */

function formatBytes(bytes) {
  if (!bytes) return '0 B';
  const units = ['B', 'kB', 'MB', 'GB'];
  const i = Math.min(Math.floor(Math.log(bytes) / Math.log(1024)), units.length - 1);
  return (bytes / Math.pow(1024, i)).toFixed(i ? 1 : 0) + ' ' + units[i];
}

function applyDbStats(stats) {
  if (!stats) return;
  el('db-rows').textContent = stats.rows != null ? stats.rows.toLocaleString() : '–';
  el('db-size').textContent = formatBytes(stats.size_bytes);
  el('db-first').textContent = stats.first_ts ? fullTime(stats.first_ts) : '–';
  el('db-last').textContent = stats.last_ts ? fullTime(stats.last_ts) : '–';
  if (stats.file) el('db-file').textContent = stats.file;
  if (stats.message) setSqlMessage(stats.message, false);
  if (stats.error) setSqlMessage(stats.error, true);
}

async function loadDbStats() {
  try {
    applyDbStats(await getJSON('/db_stats'));
  } catch (e) {
    console.log('db stats fetch failed: ' + e.message);
  }
}

function setSqlMessage(text, isError) {
  const box = el('sql-message');
  box.textContent = text || '';
  box.className = isError ? 'bad' : 'muted';
}

let lastResult = null;

function renderResult(result) {
  const table = el('sql-table');
  table.innerHTML = '';
  el('btn-result-csv').disabled = true;
  lastResult = null;

  if (result.error) {
    setSqlMessage(result.error, true);
    return;
  }

  const columns = result.columns || [];
  const rows = result.rows || [];
  lastResult = result;
  el('btn-result-csv').disabled = rows.length === 0;

  setSqlMessage(
    rows.length + (rows.length === 1 ? ' row' : ' rows') +
      (result.truncated ? ' (truncated at 1000)' : ''),
    false
  );

  const thead = document.createElement('thead');
  const headRow = document.createElement('tr');
  columns.forEach(c => {
    const th = document.createElement('th');
    th.textContent = c;
    headRow.appendChild(th);
  });
  thead.appendChild(headRow);
  table.appendChild(thead);

  const tbody = document.createElement('tbody');
  rows.forEach(r => {
    const tr = document.createElement('tr');
    r.forEach(cell => {
      const td = document.createElement('td');
      td.textContent = cell === null ? '' : cell;
      tr.appendChild(td);
    });
    tbody.appendChild(tr);
  });
  table.appendChild(tbody);
}

function download(filename, text, type) {
  const blob = new Blob([text], { type });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(url);
}

function toCSV(columns, rows) {
  const escape = v => {
    if (v === null || v === undefined) return '';
    const s = String(v);
    return /[",\n]/.test(s) ? '"' + s.replace(/"/g, '""') + '"' : s;
  };
  return [columns.join(','), ...rows.map(r => r.map(escape).join(','))].join('\n');
}

function stamp() {
  return new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-');
}

async function exportReadings(format) {
  const range = el('export-range').value;
  el('export-note').textContent = 'preparing…';
  try {
    const body = await getJSON(`/history/${range}`);
    const readings = body.readings || [];
    if (!readings.length) {
      el('export-note').textContent = 'nothing to export for this range';
      return;
    }
    if (format === 'json') {
      download(`weather-${stamp()}.json`, JSON.stringify(readings, null, 2), 'application/json');
    } else {
      const columns = Object.keys(readings[0]);
      const rows = readings.map(r => columns.map(c => r[c]));
      download(`weather-${stamp()}.csv`, toCSV(columns, rows), 'text/csv');
    }
    el('export-note').textContent = readings.length.toLocaleString() + ' rows exported';
  } catch (e) {
    el('export-note').textContent = 'export failed: ' + e.message;
  }
}

el('btn-csv').addEventListener('click', () => exportReadings('csv'));
el('btn-json').addEventListener('click', () => exportReadings('json'));

el('btn-run').addEventListener('click', () => {
  setSqlMessage('running…', false);
  ui.send_message('run_sql', { sql: el('sql').value });
});

el('sql').addEventListener('keydown', e => {
  if ((e.ctrlKey || e.metaKey) && e.key === 'Enter') el('btn-run').click();
});

document.querySelectorAll('.snippet').forEach(btn => {
  btn.addEventListener('click', () => {
    el('sql').value = btn.dataset.sql;
    el('btn-run').click();
  });
});

el('btn-result-csv').addEventListener('click', () => {
  if (!lastResult) return;
  download(`query-${stamp()}.csv`, toCSV(lastResult.columns, lastResult.rows), 'text/csv');
});

el('btn-clear').addEventListener('click', () => {
  if (!confirm('Delete every stored reading? This cannot be undone.')) return;
  ui.send_message('clear_data', {});
});

ui.on_message('sql_result', renderResult);
ui.on_message('db_stats', applyDbStats);

/* -------------------------------- wiring ------------------------------- */

document.querySelectorAll('.tab').forEach(tab => {
  tab.addEventListener('click', () => {
    document.querySelectorAll('.tab').forEach(t => t.classList.remove('active'));
    document.querySelectorAll('.panel').forEach(p => p.classList.remove('active'));
    tab.classList.add('active');
    document.getElementById(tab.dataset.tab).classList.add('active');
    document.querySelector('.range-bar').style.display =
      tab.dataset.tab === 'weather' || tab.dataset.tab === 'link' ? 'flex' : 'none';
    if (tab.dataset.tab === 'database') loadDbStats();
    drawAll();
  });
});

el('range').addEventListener('change', loadHistory);

ui.on_connect(() => {
  el('conn-dot').className = 'dot online';
  el('conn-text').textContent = 'connected';
  loadStatus();
  loadHistory();
});

ui.on_disconnect(() => {
  el('conn-dot').className = 'dot offline';
  el('conn-text').textContent = 'disconnected';
});

ui.on_message('reading', reading => {
  applyReading(reading, true);
  drawAll();
});

ui.on_message('link', payload => applyStatusPayload(payload));

ui.on_message('radio_status', payload => {
  el('radio-status').textContent = payload.text;
  if (typeof payload.bad_packets === 'number') el('v-bad').textContent = payload.bad_packets;
});

loadStatus();
loadHistory();
setInterval(loadStatus, 10000);
