// The room: black stage, one warm key light, cool rims, a floor that mirrors with blur that grows with height.
import * as THREE from 'three';
import {EffectComposer} from 'three/addons/postprocessing/EffectComposer.js';
import {RenderPass} from 'three/addons/postprocessing/RenderPass.js';
import {ShaderPass} from 'three/addons/postprocessing/ShaderPass.js';
import {UnrealBloomPass} from 'three/addons/postprocessing/UnrealBloomPass.js';

const V = (x, y, z) => new THREE.Vector3(x, y, z);

// Soft boxes seen in every glossy surface. Drawn once into an environment map.
function softboxes(renderer) {
  const s = new THREE.Scene(); s.background = new THREE.Color(0x000000);
  const box = (x, y, z, w, h, c, k) => {
    const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshBasicMaterial({color: new THREE.Color(c).multiplyScalar(k), side: THREE.DoubleSide}));
    m.position.set(x, y, z); m.up.set(0, 0, 1); m.lookAt(0, 0, 0); s.add(m);
  };
  box(3.5, 3.5, 4.5, 3, 3, '#ffd9b0', 4.2);      // key, warm, front left
  box(-5, 1.5, 2.2, 1.0, 5, '#cfe0ff', 10);    // strip behind
  box(-1, -5, 1.8, 5, .8, '#dfe8ff', 7);       // strip right
  box(0, 0, 6, 2.6, 2.6, '#fff3e6', 1.8);      // top
  box(5, -3.5, 1.6, 3.4, 2.2, '#ffe9d6', .55);  // wide weak fill, so black parts keep their shape
  box(6, -2.5, .5, 3, .3, '#ffb27a', 2.4);     // low warm sliver
  const g = new THREE.PMREMGenerator(renderer), t = g.fromScene(s, .035, .1, 30).texture; g.dispose(); return t;
}

const FLOOR_VERT = `varying vec3 vW; varying vec4 vR; uniform mat4 uTex;
`;
const FLOOR_FRAG = `
varying vec3 vW; varying vec4 vR;
uniform sampler2D tRef; uniform highp sampler2D tDep; uniform vec2 uNF; uniform vec2 uRes; uniform float uH, uRough, uGrid, uGlow; uniform vec2 uC; uniform vec3 uEye, uAccent;
float lin(float d){ float z=d*2.-1.; return 2.*uNF.x*uNF.y/(uNF.y+uNF.x-z*(uNF.y-uNF.x)); }
vec3 mirror(){
  vec2 uv=vR.xy/vR.w; float dp=vR.w; float asp=uRes.x/uRes.y;
  float maxR=uRough*uH/dp;                                   // widest blur, in units of picture height
  float rot=6.2831853*fract(52.9829189*fract(dot(gl_FragCoord.xy,vec2(.06711056,.00583715))));
  vec3 sum=vec3(0.); float ws=0.;
  for(int i=0;i<40;i++){
    float f=(float(i)+.5)/40.; float r=f*sqrt(f); float A=f*f; float a=float(i)*2.39996323+rot;
    vec2 o=r*maxR*vec2(cos(a),sin(a)*1.9); vec2 p=uv+o*vec2(1./asp,1.);
    float d=lin(texture2D(tDep,p).x); float h=clamp(d-dp,0.,uH);          // how far the ray went after the floor
    float mine=max(uRough*h/dp,.0012); float hit=1.-smoothstep(mine*.75,mine*1.1,r*maxR);
    float w=A*hit/(mine*mine+maxR*maxR*.004);
    float lod=log2(max(mine*uRes.y/3.6,1.));
    vec3 c=min(textureLod(tRef,p,lod).rgb,vec3(2.2));
    float bg=step(uNF.y*.9,d); sum+=c*w*exp(-h/uH*1.5)*(1.-bg); ws+=mix(w,A/(maxR*maxR),bg);
  }
  return sum/max(ws,1e-5);
}
float rule(vec2 p,float s,float w){ vec2 g=abs(fract(p/s-.5)-.5)*s; vec2 fw=fwidth(p)*.75; vec2 l=1.-smoothstep(vec2(w),vec2(w)+fw,g); l*=clamp(w*2./max(fw,vec2(1e-6)),0.,1.); return max(l.x,l.y); }
`;

const FINISH = {
  uniforms: {tDiffuse: {value: null}, uT: {value: 0}, uFade: {value: 0}, uAsp: {value: 1.6}, uExp: {value: 1}},
  vertexShader: `varying vec2 vUv; void main(){ vUv=uv; gl_Position=vec4(position.xy,0.,1.); }`,
  fragmentShader: `varying vec2 vUv; uniform sampler2D tDiffuse; uniform float uT,uFade,uAsp,uExp;
  // filmic curve (Hable-like by Narkowicz), kept soft in the highlights so orange stays orange
  vec3 film(vec3 x){ x*=.72*uExp; vec3 y=(x*(2.51*x+.03))/(x*(2.43*x+.59)+.14); float m=max(max(x.r,x.g),x.b)+1e-5; float t=(m*(2.51*m+.03))/(m*(2.43*m+.59)+.14); vec3 z=x/m*t; z=mix(z,vec3(t),smoothstep(1.2,9.,m)*.75); return mix(y,z,.5); }
  float h(vec2 p){ return fract(sin(dot(p,vec2(12.9898,78.233))+uT)*43758.5453); }
  void main(){ vec3 c=max(texture2D(tDiffuse,vUv).rgb,0.); vec2 q=(vUv-.5)*vec2(min(uAsp,1.8)/1.3,1.); c*=1.-.42*smoothstep(.25,1.05,length(q));
    c=clamp(film(c),0.,1.); c=mix(12.92*c,1.055*pow(max(c,1e-5),vec3(1./2.4))-.055,step(.0031308,c));
    c+=(h(gl_FragCoord.xy)-.5)*.014; gl_FragColor=vec4(c*uFade,1.); }`,
};

export class Stage {
  constructor(canvas) {
    const r = this.renderer = new THREE.WebGLRenderer({canvas, antialias: false, powerPreference: 'high-performance', stencil: false});
    r.toneMapping = THREE.NoToneMapping; r.outputColorSpace = THREE.LinearSRGBColorSpace; // the last pass does both
    r.shadowMap.enabled = true; r.shadowMap.type = THREE.PCFShadowMap; r.info.autoReset = false;
    const s = this.scene = new THREE.Scene(); s.background = new THREE.Color(0); s.environment = softboxes(r); s.environmentIntensity = .46;
    this.camera = new THREE.PerspectiveCamera(28, 1.6, .01, 30); this.camera.up.set(0, 0, 1);
    this.rig = new THREE.Group(); s.add(this.rig);           // lights follow the machine
    const spot = (c, x, y, z, ang, pen) => { const l = new THREE.SpotLight(c, 1, 0, ang, pen, 2); l.position.set(x, y, z); l.target.position.set(0, 0, .5); this.rig.add(l, l.target); return l; };
    this.key = spot('#ffe0bf', 2.6, 4.2, 5.2, .36, .75); this.key.castShadow = true; this.key.shadow.mapSize.set(...(window.FORGE_LEAN ? [512, 512] : [2048, 2048])); this.key.shadow.radius = 3.2; this.key.shadow.normalBias = .0006; this.key.shadow.bias = -.0002;
    this.rimA = spot('#bcd2ff', -4.6, 2.4, 2.9, .5, .9); this.rimB = spot('#ffd2a6', -3, -4.6, 2.2, .5, .9);
    this.k = {key: 62, rimA: 34, rimB: 20};
    this.floor = this.makeFloor(); s.add(this.floor);
    const rt = new THREE.WebGLRenderTarget(4, 4, {type: THREE.HalfFloatType, samples: window.FORGE_LEAN ? 0 : 4}); this.composer = new EffectComposer(r, rt);
    this.composer.addPass(new RenderPass(s, this.camera));
    this.bloom = new UnrealBloomPass(new THREE.Vector2(4, 4), .07, .4, 1.6); this.composer.addPass(this.bloom);
    this.finish = new ShaderPass(FINISH); this.composer.addPass(this.finish);
    this.fade = 0; this.fadeTo = 0; this.scale = 1; this.slow = 0; this.fast = 0; this.R = .1; this.setSize(.12, .1);
    this.resize(); addEventListener('resize', () => this.resize());
  }

  makeFloor() {
    const u = this.fu = {tRef: {value: null}, tDep: {value: null}, uTex: {value: new THREE.Matrix4()}, uNF: {value: new THREE.Vector2(.01, 30)}, uRes: {value: new THREE.Vector2(1, 1)}, uH: {value: .2}, uRough: {value: .16},
      uGrid: {value: 0}, uGlow: {value: 1}, uC: {value: new THREE.Vector2()}, uEye: {value: V(0, 0, 1)}, uAccent: {value: new THREE.Color('#ff6a1f')}};
    const dt = new THREE.DepthTexture(4, 4, THREE.UnsignedIntType);
    this.mrt = new THREE.WebGLRenderTarget(4, 4, {type: THREE.HalfFloatType, samples: window.FORGE_LEAN ? 0 : 2, generateMipmaps: true, minFilter: THREE.LinearMipmapLinearFilter, depthTexture: dt});
    this.mcam = new THREE.PerspectiveCamera(); u.tRef.value = this.mrt.texture; u.tDep.value = dt;
    const m = new THREE.MeshLambertMaterial({color: '#17161a'});
    m.onBeforeCompile = sh => {
      Object.assign(sh.uniforms, u);
      sh.vertexShader = FLOOR_VERT + sh.vertexShader.replace('#include <project_vertex>', '#include <project_vertex>\n vec4 wp=modelMatrix*vec4(transformed,1.); vW=wp.xyz; vR=uTex*wp;');
      sh.fragmentShader = FLOOR_FRAG + sh.fragmentShader.replace('#include <opaque_fragment>', `
        float rr=length(vW.xy-uC)/uH; float fall=exp(-rr*rr*.22);
        vec3 V0=normalize(uEye-vW); float fr=.10+.62*pow(1.-clamp(V0.z,0.,1.),3.2);
        outgoingLight*=fall*uGlow; outgoingLight+=mirror()*fr;
        if(uGrid>.001){ float g=rule(vW.xy,.1,.00016)*.5+rule(vW.xy,.5,.00032); outgoingLight+=uGrid*g*vec3(.075,.07,.068)*exp(-rr*rr*.05); }
        #include <opaque_fragment>`);
    };
    const f = new THREE.Mesh(new THREE.CircleGeometry(6, 64), m); f.receiveShadow = true; f.name = 'floor'; return f;
  }

  /** Lights, shadow and blur follow the size of the machine (metres): radius and height. */
  setSize(R, H) {
    this.R = R; this.H = H; const g = this.rig; g.scale.setScalar(R); const k = R * R;
    this.key.intensity = this.k.key * k * 3.2; this.rimA.intensity = this.k.rimA * k * 3; this.rimB.intensity = this.k.rimB * k * 3;
    const c = this.key.shadow.camera; c.near = R * 3; c.far = R * 13; c.updateProjectionMatrix(); this.key.shadow.normalBias = R * .006;
    this.fu.uH.value = Math.max(H, R) * 1.9;
  }

  /** The lamps swing round slowly when the camera leaves their good side, so no view is ever unlit. */
  relight(az, dt) {
    const wrap = a => Math.atan2(Math.sin(a), Math.cos(a)), off = wrap(az - .62 - (this.lamp || 0)); this.lampGoal ??= 0;
    if (Math.abs(off) > .42) this.lampGoal = (this.lamp || 0) + off - Math.sign(off) * .42;
    this.lamp = (this.lamp || 0) + (this.lampGoal - (this.lamp || 0)) * (1 - Math.exp(-dt * 2.2)); this.rig.rotation.z = this.lamp; this.scene.environmentIntensity += ((this.fill ?? .46) - this.scene.environmentIntensity) * (1 - Math.exp(-dt * 3)); this.scene.environmentRotation.set(0, 0, this.lamp);
  }

  follow(x, y) { this.rig.position.set(x, y, 0); this.floor.position.set(x, y, 0); this.fu.uC.value.set(x, y); }

  resize() {
    const w = this.w = innerWidth, h = this.h = innerHeight, pr = window.FORGE_LEAN ? .6 : Math.min(Math.max(devicePixelRatio, 1.5), 2) * this.scale;       // lean: tests drawn by the processor
    this.renderer.setPixelRatio(pr); this.renderer.setSize(w, h, false); this.composer.setPixelRatio(pr); this.composer.setSize(w, h);
    this.camera.aspect = w / h; this.camera.updateProjectionMatrix(); this.finish.uniforms.uAsp.value = w / h;
    const mw = Math.round(w * pr * .5), mh = Math.round(h * pr * .5); this.mrt.setSize(mw, mh); this.fu.uRes.value.set(mw, mh);
  }

  mirror() {
    const c = this.camera, m = this.mcam, p = c.getWorldPosition(new THREE.Vector3()), d = c.getWorldDirection(new THREE.Vector3()), up = V(0, 1, 0).applyQuaternion(c.quaternion);
    p.z *= -1; d.z *= -1; up.z *= -1; m.position.copy(p); m.up.copy(up); m.lookAt(p.clone().add(d)); m.near = c.near; m.far = c.far; m.updateMatrixWorld(); m.projectionMatrix.copy(c.projectionMatrix); m.projectionMatrixInverse.copy(c.projectionMatrixInverse);
    this.fu.uTex.value.set(.5, 0, 0, .5, 0, .5, 0, .5, 0, 0, .5, .5, 0, 0, 0, 1).multiply(m.projectionMatrix).multiply(m.matrixWorldInverse);
    this.fu.uNF.value.set(c.near, c.far); this.fu.uEye.value.copy(c.position);
    const r = this.renderer; this.floor.visible = false; r.setRenderTarget(this.mrt); r.clear(); r.render(this.scene, m); r.setRenderTarget(null); this.floor.visible = true;
  }

  render(dt, t) {
    const r = this.renderer; r.info.reset(); this.fade += (this.fadeTo - this.fade) * (1 - Math.exp(-dt * 2.6)); this.finish.uniforms.uFade.value = this.fade; this.finish.uniforms.uT.value = (t * 7) % 10;
    this.camera.updateMatrixWorld(); r.shadowMap.autoUpdate = true; this.mirror(); r.shadowMap.autoUpdate = false; this.composer.render(dt);
    // hold 60: drop resolution one notch when frames are late for a while, never bounce back up
    this.slow = dt > .021 ? this.slow + 1 : Math.max(0, this.slow - 2);
    if (this.slow > 90 && this.scale > .55 && !this.lock) { this.scale *= .85; this.slow = 0; this.resize(); }
  }
}
