// Servo whirr from the real joint speeds. Silent until the person turns it on.
export class Sound {
  constructor() { this.on = false; }
  toggle() { this.on = !this.on; if (this.on && !this.c) this.build(); this.c?.resume(); this.out?.gain.setTargetAtTime(this.on ? .5 : 0, this.c.currentTime, .08); return this.on; }
  build() {
    const c = this.c = new AudioContext(); this.out = c.createGain(); this.out.gain.value = 0; const comp = c.createDynamicsCompressor(); this.out.connect(comp).connect(c.destination);
    this.v = Array.from({length: 10}, (_, i) => { const o = c.createOscillator(), o2 = c.createOscillator(), f = c.createBiquadFilter(), g = c.createGain(), p = c.createStereoPanner(); o.type = 'sawtooth'; o2.type = 'square'; f.type = 'bandpass'; f.Q.value = 2.2; g.gain.value = 0; p.pan.value = (i % 2 ? .35 : -.35); o.connect(f); o2.connect(f); f.connect(g).connect(p).connect(this.out); o.start(); o2.start(); return {o, o2, f, g, i}; });
  }
  servos(speed) { if (!this.on) return; const t = this.c.currentTime; this.v.forEach(({o, o2, f, g, i}) => { const s = Math.abs(speed?.[i] || 0), k = Math.min(s / 8, 1), hz = 95 + 330 * k + i * 4.7; o.frequency.setTargetAtTime(hz, t, .02); o2.frequency.setTargetAtTime(hz * 3.02, t, .02); f.frequency.setTargetAtTime(700 + 1700 * k, t, .03); g.gain.setTargetAtTime(s > .12 ? .012 + .05 * k : 0, t, .025); }); }
  knock(k = 1) { if (!this.on) return; const c = this.c, o = c.createOscillator(), g = c.createGain(), t = c.currentTime; o.frequency.setValueAtTime(210, t); o.frequency.exponentialRampToValueAtTime(70, t + .09); g.gain.setValueAtTime(.35 * k, t); g.gain.exponentialRampToValueAtTime(.001, t + .14); o.connect(g).connect(this.out); o.start(); o.stop(t + .15); }
}
