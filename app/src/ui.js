/** h('div.row', {onclick}, 'text', child): text is always text, never markup, because names and words can come from a model. */
export function h(sel, a, ...kids) {
  if (a == null || typeof a !== 'object' || a instanceof Node || Array.isArray(a)) { kids.unshift(a); a = {}; }
  const [t, ...c] = sel.split('.'), e = document.createElement(t || 'div'); if (c.length) e.className = c.join(' ');
  for (const [k, v] of Object.entries(a)) { if (v == null || v === false) continue; if (k.startsWith('on')) e.addEventListener(k.slice(2), v); else if (k in e && k !== 'list' && typeof v !== 'string') e[k] = v; else e.setAttribute(k, v === true ? '' : v); }
  for (const k of kids.flat(9)) if (k != null && k !== false) e.append(k instanceof Node ? k : String(k)); return e;
}
export const pretty = n => String(n).replace(/^scr_/, 'screw ').replace(/_/g, ' ').replace(/^./, c => c.toUpperCase());
/** 'mg90s' -> 'MG90S', 'oled_096_ssd1306' -> 'OLED 096 SSD1306', 's2_mini' -> 'S2 Mini' */
export const partName = id => String(id).split('_').map(w => /\d/.test(w) || /^(oled|mcu|usb|pcb|imu)$/i.test(w) ? w.toUpperCase() : w.replace(/^./, c => c.toUpperCase())).join(' ');
export const usd = x => x == null ? 'no price yet' : '$' + (+x).toFixed(2);
export const safe = u => /^https:\/\//i.test(u || '') ? u : null;
export const grams = g => g == null ? '' : g < 10 ? `${(+g).toFixed(1)} g` : `${Math.round(g)} g`;
export const count = (n, one, many = one + 's') => `${n} ${n === 1 ? one : many}`;
export const slider = (o, on) => { const e = h('input', {type: 'range', min: o.min ?? 0, max: o.max ?? 1, step: o.step ?? .001, 'aria-label': o.label}); e.value = o.value ?? 0; const paint = () => e.style.setProperty('--v', (e.value - e.min) / (e.max - e.min) * 100 + '%'); e.addEventListener('input', () => { paint(); on(+e.value); }); e.set = v => { e.value = v; paint(); }; paint(); return e; };
const TRUST = {measured: 'measured', maker: 'from the maker', two_sources: 'two sources agree', one_source: 'one source', conflict: 'sources disagree', guess: 'a guess'};
export const trust = t => t ? TRUST[t] || String(t).replace(/_/g, ' ') : 'not checked';
export const site = u => { try { return new URL(u).hostname.replace(/^www\./, ''); } catch { return 'shop'; } };
