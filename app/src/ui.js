/** h('div.row', {onclick}, 'text', child): text is always text, never markup, because names and words can come from a model. */
export function h(sel, a, ...kids) {
  if (a == null || typeof a !== 'object' || a instanceof Node || Array.isArray(a)) { kids.unshift(a); a = {}; }
  const [t, ...c] = sel.split('.'), e = document.createElement(t || 'div'); if (c.length) e.className = c.join(' ');
  for (const [k, v] of Object.entries(a)) { if (v == null || v === false) continue; if (k.startsWith('on')) e.addEventListener(k.slice(2), v); else if (k in e && k !== 'list' && typeof v !== 'string') e[k] = v; else e.setAttribute(k, v === true ? '' : v); }
  for (const k of kids.flat(9)) if (k != null && k !== false) e.append(k instanceof Node ? k : String(k)); return e;
}
const LEG = {fl: 'front left', fr: 'front right', rl: 'rear left', rr: 'rear right'};
/** Plain words for names that only the design uses; the same list stands in forge/guide.py. */
const PLAIN = {cove: 'dark wall', horn_pan: 'turning horn', horn_lift: 'lift horn', oled: 'display', oled_glass: 'display glass', buck_legs: 'leg converter', buck_head: 'head converter', esp32: 'controller', imu: 'motion sensor', jack: 'power socket', shot: 'steel shot', buck: '5 V converter', driver: 'motor driver'};
/** 'upper_rl' -> 'Rear left upper leg', 'horn_fl_hip' -> 'Front left hip horn', 'scr_deck_2' -> 'Deck screw 2' */
export const pretty = n => {
  if (PLAIN[n]) return PLAIN[n].replace(/^./, c => c.toUpperCase());
  let w = String(n).replace(/^scr_/, '').split(/[_ ]+/); const scr = /^scr_/.test(n) ? ['screw'] : [], tail = /^\d+$/.test(w.at(-1)) ? [w.pop()] : []; if (w[0] === 'femur') w.splice(0, 1, 'hip', 'joint'); const i = w.findIndex(x => LEG[x]);
  if (i >= 0) { const leg = LEG[w[i]], kind = w.slice(0, i), rest = w.slice(i + 1); w = [leg, ...rest, ...kind]; if (/^(upper|lower)$/.test(kind.at(-1)) && !rest.length) w.push('leg'); if (kind[0] === 'pad') w.splice(-1, 1, 'foot pad'); if (!kind.length && !rest.length) w.push('leg'); }
  return [...w, ...scr, ...tail].join(' ').replace(/^./, c => c.toUpperCase());
};
/** 'Mochi, the shy mint shelf pet' -> ['Mochi', 'The shy mint shelf pet']; 'Pip the Little Red Bear' -> ['Pip', 'The little red bear'] */
export const naming = t => { const m = String(t).match(/^(.{2,18}?)(?:,\s*|\s+(?=the\s))(.+)$/i); return m ? [m[1], m[2].toLowerCase().replace(/^./, c => c.toUpperCase())] : [String(t), '']; };
/** A step's words, one paragraph for each heading in capitals ("FIRMWARE. ..."). */
export const paras = (t, guide) => String(t || '').split(/(?<=[.!?]) (?=[A-Z])/).reduce((o, s) => { if (o.length && o.at(-1).length + s.length < 170) o[o.length - 1] += ' ' + s; else o.push(s); return o; }, []).map(p => { const m = p.match(/^([A-Z]{4,}(?: [A-Z]{4,})*)\. (.*)$/s); return m ? h('p', h('b', m[1][0] + m[1].slice(1).toLowerCase() + '. '), cite(m[2], guide)) : h('p', cite(p, guide)); });
/** Words that name a chapter of the printed guide become links to it. */
const CHAPTER = /(Before you start|Load the firmware|Load the program|How much steel shot|Wiring chart|First power-on|Calibration)/, cite = (t, guide) => guide ? t.split(CHAPTER).map(x => CHAPTER.test(x) ? h('a', {href: `${guide}#${x.toLowerCase().replace(/[^a-z]+/g, '-')}`, target: '_blank'}, x) : x) : t;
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
