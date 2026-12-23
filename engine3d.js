/* SmartEV 3D WebGL Engine — Zero-Dependency, 100% Offline-Ready
 * Renders a sculpted futuristic EV hyper-coupe with dynamic lighting,
 * spinning wheels, brake calipers, suspension dynamics, LiDAR scan fans,
 * V2V lead car + radar waves, pedestrian/obstacle AEB visuals, rain/fog,
 * thermal smoke plumes, regen energy orbs, hexagonal cyber-shield,
 * and a switchable 3D 8x8 A* City Navigation view.
 */
(function (global) {
  "use strict";

  const INITIAL_GRID = [
    [0,0,0,0,0,0,0,0],
    [0,1,1,1,1,0,0,0],
    [0,0,0,0,1,0,0,0],
    [0,0,1,0,1,0,1,0],
    [0,0,1,0,0,0,1,0],
    [0,0,1,1,1,1,0,0],
    [0,0,0,0,0,0,1,0],
    [0,0,0,1,0,0,0,0]
  ];

  // ==================== Minimal Fast Mat4 ====================
  const M4 = {
    create() {
      const m = new Float32Array(16);
      m[0] = 1; m[5] = 1; m[10] = 1; m[15] = 1;
      return m;
    },
    identity(out) {
      out.fill(0);
      out[0] = 1; out[5] = 1; out[10] = 1; out[15] = 1;
      return out;
    },
    copy(out, a) {
      out.set(a);
      return out;
    },
    mul(out, a, b) {
      const a00=a[0],a01=a[1],a02=a[2],a03=a[3];
      const a10=a[4],a11=a[5],a12=a[6],a13=a[7];
      const a20=a[8],a21=a[9],a22=a[10],a23=a[11];
      const a30=a[12],a31=a[13],a32=a[14],a33=a[15];
      let b0=b[0],b1=b[1],b2=b[2],b3=b[3];
      out[0]=b0*a00+b1*a10+b2*a20+b3*a30;
      out[1]=b0*a01+b1*a11+b2*a21+b3*a31;
      out[2]=b0*a02+b1*a12+b2*a22+b3*a32;
      out[3]=b0*a03+b1*a13+b2*a23+b3*a33;
      b0=b[4];b1=b[5];b2=b[6];b3=b[7];
      out[4]=b0*a00+b1*a10+b2*a20+b3*a30;
      out[5]=b0*a01+b1*a11+b2*a21+b3*a31;
      out[6]=b0*a02+b1*a12+b2*a22+b3*a32;
      out[7]=b0*a03+b1*a13+b2*a23+b3*a33;
      b0=b[8];b1=b[9];b2=b[10];b3=b[11];
      out[8]=b0*a00+b1*a10+b2*a20+b3*a30;
      out[9]=b0*a01+b1*a11+b2*a21+b3*a31;
      out[10]=b0*a02+b1*a12+b2*a22+b3*a32;
      out[11]=b0*a03+b1*a13+b2*a23+b3*a33;
      b0=b[12];b1=b[13];b2=b[14];b3=b[15];
      out[12]=b0*a00+b1*a10+b2*a20+b3*a30;
      out[13]=b0*a01+b1*a11+b2*a21+b3*a31;
      out[14]=b0*a02+b1*a12+b2*a22+b3*a32;
      out[15]=b0*a03+b1*a13+b2*a23+b3*a33;
      return out;
    },
    translate(out, a, x, y, z) {
      if (out !== a) out.set(a);
      out[12] = a[0]*x + a[4]*y + a[8]*z + a[12];
      out[13] = a[1]*x + a[5]*y + a[9]*z + a[13];
      out[14] = a[2]*x + a[6]*y + a[10]*z + a[14];
      out[15] = a[3]*x + a[7]*y + a[11]*z + a[15];
      return out;
    },
    scale(out, a, x, y, z) {
      out[0]=a[0]*x; out[1]=a[1]*x; out[2]=a[2]*x; out[3]=a[3]*x;
      out[4]=a[4]*y; out[5]=a[5]*y; out[6]=a[6]*y; out[7]=a[7]*y;
      out[8]=a[8]*z; out[9]=a[9]*z; out[10]=a[10]*z; out[11]=a[11]*z;
      out[12]=a[12]; out[13]=a[13]; out[14]=a[14]; out[15]=a[15];
      return out;
    },
    rotateX(out, a, rad) {
      const s = Math.sin(rad), c = Math.cos(rad);
      const a10=a[4],a11=a[5],a12=a[6],a13=a[7];
      const a20=a[8],a21=a[9],a22=a[10],a23=a[11];
      if (out !== a) {
        out[0]=a[0];out[1]=a[1];out[2]=a[2];out[3]=a[3];
        out[12]=a[12];out[13]=a[13];out[14]=a[14];out[15]=a[15];
      }
      out[4]=a10*c+a20*s; out[5]=a11*c+a21*s; out[6]=a12*c+a22*s; out[7]=a13*c+a23*s;
      out[8]=a20*c-a10*s; out[9]=a21*c-a11*s; out[10]=a22*c-a12*s; out[11]=a23*c-a13*s;
      return out;
    },
    rotateY(out, a, rad) {
      const s = Math.sin(rad), c = Math.cos(rad);
      const a00=a[0],a01=a[1],a02=a[2],a03=a[3];
      const a20=a[8],a21=a[9],a22=a[10],a23=a[11];
      if (out !== a) {
        out[4]=a[4];out[5]=a[5];out[6]=a[6];out[7]=a[7];
        out[12]=a[12];out[13]=a[13];out[14]=a[14];out[15]=a[15];
      }
      out[0]=a00*c-a20*s; out[1]=a01*c-a21*s; out[2]=a02*c-a22*s; out[3]=a03*c-a23*s;
      out[8]=a00*s+a20*c; out[9]=a01*s+a21*c; out[10]=a02*s+a22*c; out[11]=a03*s+a23*c;
      return out;
    },
    rotateZ(out, a, rad) {
      const s = Math.sin(rad), c = Math.cos(rad);
      const a00=a[0],a01=a[1],a02=a[2],a03=a[3];
      const a10=a[4],a11=a[5],a12=a[6],a13=a[7];
      if (out !== a) {
        out[8]=a[8];out[9]=a[9];out[10]=a[10];out[11]=a[11];
        out[12]=a[12];out[13]=a[13];out[14]=a[14];out[15]=a[15];
      }
      out[0]=a00*c+a10*s; out[1]=a01*c+a11*s; out[2]=a02*c+a12*s; out[3]=a03*c+a13*s;
      out[4]=a10*c-a00*s; out[5]=a11*c-a01*s; out[6]=a12*c-a02*s; out[7]=a13*c-a03*s;
      return out;
    },
    perspective(out, fovy, aspect, near, far) {
      const f = 1.0 / Math.tan(fovy / 2);
      const nf = 1 / (near - far);
      out.fill(0);
      out[0] = f / aspect;
      out[5] = f;
      out[10] = (far + near) * nf;
      out[11] = -1;
      out[14] = (2 * far * near) * nf;
      return out;
    },
    lookAt(out, eye, center, up) {
      let zx = eye[0]-center[0], zy = eye[1]-center[1], zz = eye[2]-center[2];
      let len = Math.hypot(zx, zy, zz) || 1;
      zx/=len; zy/=len; zz/=len;
      let xx = up[1]*zz - up[2]*zy;
      let xy = up[2]*zx - up[0]*zz;
      let xz = up[0]*zy - up[1]*zx;
      len = Math.hypot(xx, xy, xz) || 1;
      xx/=len; xy/=len; xz/=len;
      const yx = zy*xz - zz*xy;
      const yy = zz*xx - zx*xz;
      const yz = zx*xy - zy*xx;
      out[0]=xx; out[1]=yx; out[2]=zx; out[3]=0;
      out[4]=xy; out[5]=yy; out[6]=zy; out[7]=0;
      out[8]=xz; out[9]=yz; out[10]=zz; out[11]=0;
      out[12]=-(xx*eye[0]+xy*eye[1]+xz*eye[2]);
      out[13]=-(yx*eye[0]+yy*eye[1]+yz*eye[2]);
      out[14]=-(zx*eye[0]+zy*eye[1]+zz*eye[2]);
      out[15]=1;
      return out;
    }
  };

  // ==================== Shaders ====================
  const VS_SRC = `
    attribute vec3 aPos;
    attribute vec3 aNorm;
    uniform mat4 uModel;
    uniform mat4 uViewProj;
    varying vec3 vWorldPos;
    varying vec3 vNorm;
    void main() {
      vec4 wp = uModel * vec4(aPos, 1.0);
      vWorldPos = wp.xyz;
      vNorm = normalize(mat3(uModel) * aNorm);
      gl_Position = uViewProj * wp;
    }
  `;

  const FS_SRC = `
    precision mediump float;
    varying vec3 vWorldPos;
    varying vec3 vNorm;
    uniform vec3 uCamPos;
    uniform vec3 uColor;
    uniform vec3 uEmissive;
    uniform float uAlpha;
    uniform float uSpec;
    uniform float uShine;
    uniform vec3 uRimColor;
    uniform float uRimStrength;
    uniform vec3 uFogColor;
    uniform float uFogDensity;
    uniform vec3 uLightDir;
    uniform vec3 uGlowPos;
    uniform vec3 uGlowColor;
    uniform float uGlowStrength;
    uniform float uUnlit;

    void main() {
      vec3 N = normalize(vNorm);
      vec3 V = normalize(uCamPos - vWorldPos);
      vec3 col;
      if (uUnlit > 0.5) {
        col = uColor + uEmissive;
      } else {
        vec3 L = normalize(uLightDir);
        float diff = max(dot(N, L), 0.0);
        // Subtle secondary cool fill from opposite rear
        vec3 L2 = normalize(vec3(-0.6, 0.45, -0.7));
        float fill = max(dot(N, L2), 0.0) * 0.35;
        // Ground bounce
        float hemi = N.y * 0.5 + 0.5;
        vec3 ambient = mix(vec3(0.08, 0.11, 0.18), vec3(0.24, 0.30, 0.42), hemi);

        // Blinn-Phong specular
        vec3 H = normalize(L + V);
        float spec = pow(max(dot(N, H), 0.0), uShine) * uSpec;
        vec3 H2 = normalize(L2 + V);
        float spec2 = pow(max(dot(N, H2), 0.0), uShine * 0.7) * uSpec * 0.55;

        // Dynamic local glow (brake light / underglow / overheat / headlights)
        vec3 toG = uGlowPos - vWorldPos;
        float distG = length(toG);
        float att = uGlowStrength / (1.0 + distG * distG * 0.22);
        float gDiff = max(dot(N, normalize(toG + vec3(0.0001))), 0.15);

        // Fresnel Rim lighting (gives glossy metallic car silhouette pop!)
        float fres = pow(1.0 - max(dot(N, V), 0.0), 2.8);
        vec3 rim = uRimColor * fres * uRimStrength;

        col = uColor * (ambient + diff * 0.95 + fill)
            + vec3(0.82, 0.91, 1.0) * spec
            + vec3(0.28, 0.78, 1.0) * spec2
            + uGlowColor * att * gDiff
            + rim
            + uEmissive;
      }

      // Exponential atmospheric fog
      float dist = length(uCamPos - vWorldPos);
      float fog = clamp(1.0 - exp(-pow(dist * uFogDensity, 1.65)), 0.0, 1.0);
      col = mix(col, uFogColor, fog);

      gl_FragColor = vec4(col, uAlpha);
    }
  `;

  // ==================== Mesh Builders ====================
  function pushTri(pos, norm, a, b, c) {
    const ux = b[0]-a[0], uy = b[1]-a[1], uz = b[2]-a[2];
    const vx = c[0]-a[0], vy = c[1]-a[1], vz = c[2]-a[2];
    let nx = uy*vz - uz*vy, ny = uz*vx - ux*vz, nz = ux*vy - uy*vx;
    const len = Math.hypot(nx, ny, nz) || 1;
    nx/=len; ny/=len; nz/=len;
    pos.push(a[0],a[1],a[2], b[0],b[1],b[2], c[0],c[1],c[2]);
    norm.push(nx,ny,nz, nx,ny,nz, nx,ny,nz);
  }
  function pushQuad(pos, norm, a, b, c, d) {
    pushTri(pos, norm, a, b, c);
    pushTri(pos, norm, a, c, d);
  }

  function buildMesh(gl, pos, norm, mode) {
    const pb = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, pb);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(pos), gl.STATIC_DRAW);
    const nb = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, nb);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(norm), gl.STATIC_DRAW);
    return { pb, nb, count: pos.length / 3, mode: mode || gl.TRIANGLES };
  }

  function createBox(gl) {
    const p = [], n = [];
    const h = 0.5;
    const v = [
      [-h,-h, h],[ h,-h, h],[ h, h, h],[-h, h, h],
      [-h,-h,-h],[ h,-h,-h],[ h, h,-h],[-h, h,-h]
    ];
    pushQuad(p,n, v[0],v[1],v[2],v[3]); // front +Z
    pushQuad(p,n, v[5],v[4],v[7],v[6]); // back -Z
    pushQuad(p,n, v[3],v[2],v[6],v[7]); // top +Y
    pushQuad(p,n, v[4],v[5],v[1],v[0]); // bottom -Y
    pushQuad(p,n, v[1],v[5],v[6],v[2]); // right +X
    pushQuad(p,n, v[4],v[0],v[3],v[7]); // left -X
    return buildMesh(gl, p, n);
  }

  function createCylinder(gl, segs, axis) {
    const p = [], n = [];
    const r = 0.5, hl = 0.5;
    const pt = (ang, y) => {
      const c = Math.cos(ang)*r, s = Math.sin(ang)*r;
      return axis === "x" ? [y, c, s] : [c, y, s];
    };
    const nrm = (ang) => {
      const c = Math.cos(ang), s = Math.sin(ang);
      return axis === "x" ? [0, c, s] : [c, 0, s];
    };
    const capA = axis === "x" ? [ hl,0,0] : [0, hl,0];
    const capB = axis === "x" ? [-hl,0,0] : [0,-hl,0];
    const capNA = axis === "x" ? [ 1,0,0] : [0, 1,0];
    const capNB = axis === "x" ? [-1,0,0] : [0,-1,0];
    for (let i = 0; i < segs; i++) {
      const a0 = (i/segs)*Math.PI*2;
      const a1 = ((i+1)/segs)*Math.PI*2;
      const p0=pt(a0, hl), p1=pt(a1, hl), p2=pt(a1,-hl), p3=pt(a0,-hl);
      const n0=nrm(a0), n1=nrm(a1);
      // Side smooth normals
      p.push(...p0, ...p3, ...p2, ...p0, ...p2, ...p1);
      n.push(...n0, ...n0, ...n1, ...n0, ...n1, ...n1);
      // Caps
      p.push(...capA, ...p0, ...p1);
      n.push(...capNA, ...capNA, ...capNA);
      p.push(...capB, ...p2, ...p3);
      n.push(...capNB, ...capNB, ...capNB);
    }
    return buildMesh(gl, p, n);
  }

  function createSphere(gl, lat, lon) {
    const p = [], n = [];
    const sph = (u, v) => {
      const th = u * Math.PI * 2;
      const ph = v * Math.PI;
      return [Math.sin(ph)*Math.cos(th), Math.cos(ph), Math.sin(ph)*Math.sin(th)];
    };
    for (let i = 0; i < lat; i++) {
      for (let j = 0; j < lon; j++) {
        const a = sph(j/lon, i/lat);
        const b = sph((j+1)/lon, i/lat);
        const c = sph((j+1)/lon, (i+1)/lat);
        const d = sph(j/lon, (i+1)/lat);
        p.push(...a, ...c, ...b, ...a, ...d, ...c);
        n.push(...a, ...c, ...b, ...a, ...d, ...c);
      }
    }
    return buildMesh(gl, p, n);
  }

  // Sculpted side-profile extruder along X (creates real sports-car coupe silhouette!)
  function createExtrudedProfile(gl, pts2d, halfWidth) {
    // pts2d = array of [z, y] in CCW order
    const p = [], n = [];
    const k = pts2d.length;
    // Centroid for caps
    let cz = 0, cy = 0;
    for (const [z, y] of pts2d) { cz += z; cy += y; }
    cz /= k; cy /= k;
    for (let i = 0; i < k; i++) {
      const [z0, y0] = pts2d[i];
      const [z1, y1] = pts2d[(i + 1) % k];
      // Outer skirt strip (outward winding for CW (z,y) coupe profiles!)
      pushQuad(p, n, [-halfWidth, y0, z0], [-halfWidth, y1, z1], [halfWidth, y1, z1], [halfWidth, y0, z0]);
      // +X cap (outward +X normal)
      pushTri(p, n, [halfWidth, cy, cz], [halfWidth, y0, z0], [halfWidth, y1, z1]);
      // -X cap (outward -X normal)
      pushTri(p, n, [-halfWidth, cy, cz], [-halfWidth, y1, z1], [-halfWidth, y0, z0]);
    }
    return buildMesh(gl, p, n);
  }

  // Flat ring on XZ plane (LiDAR scan rings, V2V radar waves, wheel halos)
  function createRing(gl, innerR, outerR, segs) {
    const p = [], n = [];
    for (let i = 0; i < segs; i++) {
      const a0 = (i/segs)*Math.PI*2;
      const a1 = ((i+1)/segs)*Math.PI*2;
      const c0=Math.cos(a0), s0=Math.sin(a0), c1=Math.cos(a1), s1=Math.sin(a1);
      p.push(
        c0*innerR, 0, s0*innerR,  c0*outerR, 0, s0*outerR,  c1*outerR, 0, s1*outerR,
        c0*innerR, 0, s0*innerR,  c1*outerR, 0, s1*outerR,  c1*innerR, 0, s1*innerR
      );
      for (let t = 0; t < 6; t++) n.push(0, 1, 0);
    }
    return buildMesh(gl, p, n);
  }

  // Translucent wedge cone along +Z (for headlights & LiDAR scan fan)
  function createConeWedge(gl, angleRad, length, yHalf, segs) {
    const p = [], n = [];
    for (let i = 0; i < segs; i++) {
      const a0 = -angleRad/2 + (i/segs)*angleRad;
      const a1 = -angleRad/2 + ((i+1)/segs)*angleRad;
      const x0 = Math.sin(a0)*length, z0 = Math.cos(a0)*length;
      const x1 = Math.sin(a1)*length, z1 = Math.cos(a1)*length;
      pushTri(p, n, [0, 0, 0], [x0, yHalf, z0], [x1, yHalf, z1]);
      if (yHalf > 0.001) {
        pushTri(p, n, [0, 0, 0], [x1, -yHalf, z1], [x0, -yHalf, z0]);
      }
    }
    return buildMesh(gl, p, n);
  }

  // Wireframe geodesic-style hex sphere lines for the Cyber-Shield
  function createShieldLines(gl) {
    const p = [], n = [];
    const rings = 7, segs = 12;
    for (let i = 1; i < rings; i++) {
      const ph = (i / rings) * Math.PI;
      const r = Math.sin(ph), y = Math.cos(ph);
      for (let j = 0; j < segs; j++) {
        const t0 = (j/segs)*Math.PI*2, t1 = ((j+1)/segs)*Math.PI*2;
        p.push(Math.cos(t0)*r, y, Math.sin(t0)*r, Math.cos(t1)*r, y, Math.sin(t1)*r);
        n.push(0,1,0, 0,1,0);
      }
    }
    for (let j = 0; j < segs; j++) {
      const t = (j/segs)*Math.PI*2;
      for (let i = 0; i < rings; i++) {
        const p0 = (i/rings)*Math.PI, p1 = ((i+1)/rings)*Math.PI;
        p.push(
          Math.sin(p0)*Math.cos(t), Math.cos(p0), Math.sin(p0)*Math.sin(t),
          Math.sin(p1)*Math.cos(t), Math.cos(p1), Math.sin(p1)*Math.sin(t)
        );
        n.push(0,1,0, 0,1,0);
      }
    }
    return buildMesh(gl, p, n, gl.LINES);
  }

  function createPlane(gl) {
    const p = [], n = [];
    p.push(-0.5,0,-0.5, -0.5,0,0.5, 0.5,0,0.5, -0.5,0,-0.5, 0.5,0,0.5, 0.5,0,-0.5);
    for (let i = 0; i < 6; i++) n.push(0,1,0);
    return buildMesh(gl, p, n);
  }

  // ==================== Engine Class ====================
  class SmartEV3D {
    constructor(canvas) {
      this.canvas = canvas;
      const gl = canvas.getContext("webgl", { antialias: true, alpha: false, powerPreference: "high-performance" });
      if (!gl) {
        this.failed = true;
        return;
      }
      this.gl = gl;
      this.initShaders();
      this.initMeshes();
      this.initEnvironmentData();
      this.initCamera();
      this.bindInputs();

      this.viewMode = "city"; // Default to full A* synced 3D City driving!
      this.state = {
        t: 0, state: "STOPPED", spd: 0, tgt: 0, pwm: 0, soc: 80, regen: 0,
        cool: 70, batt: 35, fan: false, haz: false, mus: true, mute: false,
        obst: false, lidar: 999, cam: 999, fused: 999, ttc: 999,
        r: 0, c: 0, repl: 0, closed47: false, dtc: false, warn: "NONE",
        unk: 0, len: 0, fld: 0, cs: 0, rpl: 0, rng: 0, diag: 0,
        v2va: 0, v2vd: 0, v2vf: 0,
        wmode: 0, wint: 0, tpms: 34, tpmsLow: false, grade: 0,
        ped: false, drowsy: false, steer: 0, dtcC: false
      };
      this.visitedCells = [];
      this.currentPath = [];
      this.navInfo = { r: 0, c: 0, targetR: 0, targetC: 0, headingRad: Math.PI / 2, turn: "STRAIGHT", compass: "E" };

      // Smooth animation state
      this.time = 0;
      this.lastTs = performance.now();
      this.roadScroll = 0;
      this.wheelAngle = 0;
      this.lidarAngle = 0;
      this.fanAngle = 0;
      this.smoothSpeed = 0;
      this.smoothPitch = 0;
      this.smoothRoll = 0;
      this.smoothGrade = 0;
      this.smoothSteer = 0;
      this.smoothCarPos = [(-7 * 2.4 * 0.5), (-7 * 2.4 * 0.5)];
      this.smoothHeading = Math.PI / 2; // East (+X) along Row 0
      this.cityFollow = true;
      this.shieldFlash = 0;
      this.lastAtkSum = 0;
      this.shakeMag = 0;
      this.attackDarts = [];
      this.smokeParticles = [];
      this.regenOrbs = [];
      this.rainDrops = [];
      for (let i = 0; i < 150; i++) {
        this.rainDrops.push({
          x: (Math.random()-0.5)*28,
          y: Math.random()*14,
          z: (Math.random()-0.5)*34 + 6,
          s: 16 + Math.random()*14
        });
      }

      // Reusable temp matrices
      this.matVP = M4.create();
      this.matP = M4.create();
      this.matV = M4.create();
      this.matM = M4.create();
      this.matCar = M4.create();
      this.matTmp = M4.create();
      this.matTmp2 = M4.create();

      this.resize();
      this._onResize = () => this.resize();
      window.addEventListener("resize", this._onResize);
      this._loop = (ts) => this.frame(ts);
      requestAnimationFrame(this._loop);
    }

    initShaders() {
      const gl = this.gl;
      const compile = (type, src) => {
        const s = gl.createShader(type);
        gl.shaderSource(s, src);
        gl.compileShader(s);
        if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
          console.error("Shader error:", gl.getShaderInfoLog(s));
        }
        return s;
      };
      const prog = gl.createProgram();
      gl.attachShader(prog, compile(gl.VERTEX_SHADER, VS_SRC));
      gl.attachShader(prog, compile(gl.FRAGMENT_SHADER, FS_SRC));
      gl.linkProgram(prog);
      if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
        console.error("Link error:", gl.getProgramInfoLog(prog));
      }
      gl.useProgram(prog);
      this.prog = prog;
      this.loc = {
        aPos: gl.getAttribLocation(prog, "aPos"),
        aNorm: gl.getAttribLocation(prog, "aNorm"),
        uModel: gl.getUniformLocation(prog, "uModel"),
        uViewProj: gl.getUniformLocation(prog, "uViewProj"),
        uCamPos: gl.getUniformLocation(prog, "uCamPos"),
        uColor: gl.getUniformLocation(prog, "uColor"),
        uEmissive: gl.getUniformLocation(prog, "uEmissive"),
        uAlpha: gl.getUniformLocation(prog, "uAlpha"),
        uSpec: gl.getUniformLocation(prog, "uSpec"),
        uShine: gl.getUniformLocation(prog, "uShine"),
        uRimColor: gl.getUniformLocation(prog, "uRimColor"),
        uRimStrength: gl.getUniformLocation(prog, "uRimStrength"),
        uFogColor: gl.getUniformLocation(prog, "uFogColor"),
        uFogDensity: gl.getUniformLocation(prog, "uFogDensity"),
        uLightDir: gl.getUniformLocation(prog, "uLightDir"),
        uGlowPos: gl.getUniformLocation(prog, "uGlowPos"),
        uGlowColor: gl.getUniformLocation(prog, "uGlowColor"),
        uGlowStrength: gl.getUniformLocation(prog, "uGlowStrength"),
        uUnlit: gl.getUniformLocation(prog, "uUnlit")
      };
      gl.enableVertexAttribArray(this.loc.aPos);
      gl.enableVertexAttribArray(this.loc.aNorm);
      gl.enable(gl.DEPTH_TEST);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    }

    initMeshes() {
      const gl = this.gl;
      this.mBox = createBox(gl);
      this.mCylX = createCylinder(gl, 22, "x");
      this.mCylY = createCylinder(gl, 16, "y");
      this.mSphere = createSphere(gl, 12, 16);
      this.mPlane = createPlane(gl);
      this.mRing = createRing(gl, 0.86, 1.0, 36);
      this.mWideRing = createRing(gl, 0.55, 1.0, 28);
      this.mLidarFan = createConeWedge(gl, 0.95, 13.5, 0.0, 14);
      this.mHeadCone = createConeWedge(gl, 0.34, 15.0, 0.16, 10);
      this.mShield = createShieldLines(gl);

      // Sculpted SmartEV Hyper-Coupe Lower Body (side profile [z, y])
      this.mCarBody = createExtrudedProfile(gl, [
        [-2.25, 0.18], [-2.12, 0.72], [-1.70, 0.84], [-0.90, 0.88],
        [ 0.95, 0.84], [ 1.72, 0.72], [ 2.26, 0.52], [ 2.34, 0.24],
        [ 2.18, 0.16], [-2.05, 0.16]
      ], 0.96);

      // Sculpted Fastback Cabin / Glass Canopy
      this.mCarCabin = createExtrudedProfile(gl, [
        [-1.62, 0.82], [-1.05, 1.24], [-0.28, 1.38], [0.46, 1.32],
        [ 1.24, 0.84]
      ], 0.76);

      // Tapered Aerodynamic Nose Hood
      this.mCarHood = createExtrudedProfile(gl, [
        [0.90, 0.82], [1.76, 0.76], [2.28, 0.56], [2.10, 0.42], [0.90, 0.48]
      ], 0.84);

      // Sport Rear Haunch / Fender Flare
      this.mCarRear = createExtrudedProfile(gl, [
        [-2.26, 0.54], [-2.10, 0.86], [-1.15, 0.94], [-0.90, 0.84], [-2.22, 0.46]
      ], 1.03);
    }

    initEnvironmentData() {
      // Deterministic city skyline buildings flanking highway
      this.buildings = [];
      for (let i = 0; i < 28; i++) {
        const side = i % 2 === 0 ? -1 : 1;
        const z = -22 + Math.floor(i / 2) * 9.5;
        const dist = 12.5 + (i * 7 % 11);
        const h = 6 + (i * 13 % 22);
        const w = 3.2 + (i * 5 % 4.5);
        const d = 3.8 + (i * 3 % 4.2);
        const accent = i % 3 === 0 ? [0.18, 0.78, 1.0] : (i % 3 === 1 ? [0.68, 0.32, 1.0] : [0.15, 0.95, 0.72]);
        this.buildings.push({ x: side * dist, z, w, h, d, accent });
      }
    }

    initCamera() {
      this.camPresets = {
        hero:   { yaw: -0.62, pitch: 0.28, dist: 7.4, target: [0, 0.72, 0.3], follow: false },
        chase:  { yaw:  3.14, pitch: 0.22, dist: 7.8, target: [0, 1.0, 2.2], follow: true },
        low:    { yaw: -0.95, pitch: 0.11, dist: 5.9, target: [0, 0.52, 0.5], follow: true },
        hood:   { yaw:  3.14, pitch: 0.08, dist: 1.9, target: [0, 1.26, 7.5], follow: true },
        drone:  { yaw: -0.45, pitch: 0.72, dist: 12.5, target: [0, 0.5, 1.5], follow: false },
        top:    { yaw:  0.00, pitch: 1.42, dist: 21.5, target: [0, 0.0, 0.0], follow: false },
        city:   { yaw: -0.58, pitch: 0.74, dist: 18.5, target: [0, 0.2, 0.0], follow: false }
      };
      this.camYaw = this.camPresets.city.yaw;
      this.camPitch = this.camPresets.city.pitch;
      this.camDist = this.camPresets.city.dist;
      this.camTarget = [...this.camPresets.city.target];
      this.goalYaw = this.camYaw;
      this.goalPitch = this.camPitch;
      this.goalDist = this.camDist;
      this.goalTarget = [...this.camTarget];
      this.autoOrbit = false;
      this.dragging = false;
      this.lastX = 0; this.lastY = 0;
    }

    setCameraPreset(name) {
      const p = this.camPresets[name];
      if (!p) return;
      if (this.viewMode === "city") {
        this.cityFollow = !!p.follow;
        if (name === "chase") { this.goalDist = 6.2; this.goalPitch = 0.34; }
        else if (name === "low") { this.goalDist = 4.6; this.goalPitch = 0.16; }
        else if (name === "hood") { this.goalDist = 1.6; this.goalPitch = 0.12; }
        else if (name === "hero") { this.cityFollow = true; this.goalDist = 6.8; this.goalPitch = 0.42; }
        else { this.goalYaw = p.yaw; this.goalPitch = p.pitch; this.goalDist = p.dist; this.goalTarget = [...p.target]; }
      } else {
        this.goalYaw = p.yaw;
        this.goalPitch = p.pitch;
        this.goalDist = p.dist;
        this.goalTarget = [...p.target];
        this.autoOrbit = (name === "hero");
      }
    }

    setViewMode(mode) {
      this.viewMode = mode;
      if (mode === "city") {
        this.cityFollow = false;
        this.setCameraPreset("city");
        this.autoOrbit = false;
      } else {
        this.setCameraPreset("hero");
        this.autoOrbit = true;
      }
    }

    bindInputs() {
      const c = this.canvas;
      c.addEventListener("pointerdown", (e) => {
        this.dragging = true;
        this.autoOrbit = false;
        this.lastX = e.clientX;
        this.lastY = e.clientY;
        c.setPointerCapture(e.pointerId);
      });
      c.addEventListener("pointermove", (e) => {
        if (!this.dragging) return;
        const dx = e.clientX - this.lastX;
        const dy = e.clientY - this.lastY;
        this.lastX = e.clientX;
        this.lastY = e.clientY;
        this.goalYaw -= dx * 0.008;
        this.goalPitch = Math.max(0.06, Math.min(1.48, this.goalPitch + dy * 0.007));
      });
      const up = () => { this.dragging = false; };
      c.addEventListener("pointerup", up);
      c.addEventListener("pointercancel", up);
      c.addEventListener("wheel", (e) => {
        e.preventDefault();
        this.goalDist = Math.max(2.6, Math.min(28.0, this.goalDist + e.deltaY * 0.01));
      }, { passive: false });
      c.addEventListener("dblclick", () => {
        this.autoOrbit = true;
        this.setCameraPreset(this.viewMode === "city" ? "city" : "hero");
      });
    }

    resize() {
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const w = Math.max(1, this.canvas.clientWidth);
      const h = Math.max(1, this.canvas.clientHeight);
      if (this.canvas.width !== Math.round(w * dpr) || this.canvas.height !== Math.round(h * dpr)) {
        this.canvas.width = Math.round(w * dpr);
        this.canvas.height = Math.round(h * dpr);
      }
      this.gl.viewport(0, 0, this.canvas.width, this.canvas.height);
    }

    updateTelemetry(snap, visitedSet, pathArr, navInfo) {
      const prevSum = this.lastAtkSum;
      const newSum = (snap.unk||0)+(snap.len||0)+(snap.fld||0)+(snap.cs||0)+(snap.rpl||0)+(snap.rng||0)+(snap.diag||0)+(snap.v2vf||0);
      if (newSum > prevSum && prevSum >= 0) {
        this.shieldFlash = 1.0;
        this.shakeMag = Math.max(this.shakeMag, 0.16);
        const count = Math.min(6, newSum - prevSum + 2);
        for (let i = 0; i < count; i++) {
          const ang = Math.random() * Math.PI * 2;
          const r = 10 + Math.random() * 6;
          this.attackDarts.push({
            x: Math.cos(ang)*r, y: 2.2 + Math.random()*3.0, z: Math.sin(ang)*r,
            life: 1.0
          });
        }
      }
      this.lastAtkSum = newSum;
      if (snap.state === "BRAKE" && this.state.state !== "BRAKE") {
        this.shakeMag = Math.max(this.shakeMag, 0.22);
      }
      this.state = snap;
      if (visitedSet) this.visitedCells = visitedSet;
      if (pathArr) this.currentPath = pathArr;
      if (navInfo) this.navInfo = navInfo;
    }

    drawMesh(mesh, model, opts) {
      const gl = this.gl;
      const L = this.loc;
      gl.uniformMatrix4fv(L.uModel, false, model);
      gl.uniform3fv(L.uColor, opts.color);
      gl.uniform3fv(L.uEmissive, opts.emissive || [0,0,0]);
      gl.uniform1f(L.uAlpha, opts.alpha !== undefined ? opts.alpha : 1.0);
      gl.uniform1f(L.uSpec, opts.spec !== undefined ? opts.spec : 0.45);
      gl.uniform1f(L.uShine, opts.shine !== undefined ? opts.shine : 42.0);
      gl.uniform3fv(L.uRimColor, opts.rimColor || [0.22, 0.72, 1.0]);
      gl.uniform1f(L.uRimStrength, opts.rimStrength !== undefined ? opts.rimStrength : 0.35);
      gl.uniform1f(L.uUnlit, opts.unlit ? 1.0 : 0.0);

      gl.bindBuffer(gl.ARRAY_BUFFER, mesh.pb);
      gl.vertexAttribPointer(L.aPos, 3, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, mesh.nb);
      gl.vertexAttribPointer(L.aNorm, 3, gl.FLOAT, false, 0, 0);
      gl.drawArrays(mesh.mode, 0, mesh.count);
    }

    drawBoxAt(parent, x, y, z, sx, sy, sz, opts, rx, ry, rz) {
      M4.copy(this.matM, parent);
      M4.translate(this.matM, this.matM, x, y, z);
      if (ry) M4.rotateY(this.matM, this.matM, ry);
      if (rx) M4.rotateX(this.matM, this.matM, rx);
      if (rz) M4.rotateZ(this.matM, this.matM, rz);
      M4.scale(this.matM, this.matM, sx, sy, sz);
      this.drawMesh(this.mBox, this.matM, opts);
    }

    drawSmartEV(carMatrix, dt, steerOverrideDeg) {
      const s = this.state;
      const isBrake = s.state === "BRAKE" || s.state === "STOPPED";
      const isSlow = s.state === "SLOW";
      const hazOn = s.haz && Math.sin(this.time * 9.5) > 0;
      const isHot = s.batt > 58 || s.dtc;
      const isWarm = s.batt > 45;
      const isRegen = s.state === "BRAKE" || (s.grade < -2.0 && s.spd > 2);

      // Dynamic state accent color (restrained luxury palette!)
      let accent = [0.76, 0.86, 0.96]; // crisp platinum ice in CRUISE
      if (isBrake) accent = [0.96, 0.24, 0.32]; // ruby crimson
      else if (isSlow) accent = [0.96, 0.68, 0.22]; // refined warm amber
      else if (s.spd > 80) accent = [0.92, 0.96, 1.0]; // pure ice white high-speed
      if (hazOn) accent = [0.98, 0.58, 0.14];

      // Body paint: bespoke liquid gunmetal-titanium metallic finish
      const bodyPaint = {
        color: isHot ? [0.24, 0.17, 0.19] : [0.19, 0.22, 0.27],
        spec: 1.35, shine: 88,
        rimColor: isHot ? [0.98, 0.28, 0.26] : [0.80, 0.88, 0.98],
        rimStrength: 0.72,
        emissive: isHot ? [0.12 * (0.5+0.5*Math.sin(this.time*7)), 0.015, 0.02] : [0.008, 0.01, 0.015]
      };

      // Main sculpted body shell
      this.drawMesh(this.mCarBody, carMatrix, bodyPaint);
      this.drawMesh(this.mCarHood, carMatrix, {
        color: [0.22, 0.25, 0.31], spec: 1.45, shine: 102, rimColor: [0.85, 0.91, 0.98], rimStrength: 0.68
      });
      this.drawMesh(this.mCarRear, carMatrix, bodyPaint);

      // Tinted piano-black fastback glass canopy
      this.drawMesh(this.mCarCabin, carMatrix, {
        color: [0.03, 0.04, 0.06], spec: 1.6, shine: 140,
        rimColor: [0.68, 0.78, 0.90], rimStrength: 0.82,
        emissive: [0.006, 0.01, 0.018]
      });

      // Carbon fiber front splitter & aggressive rear diffuser
      this.drawBoxAt(carMatrix, 0, 0.14, 2.26, 1.98, 0.06, 0.34, { color: [0.07, 0.08, 0.10], spec: 0.6, shine: 40 });
      this.drawBoxAt(carMatrix, 0, 0.19, -2.26, 1.92, 0.14, 0.22, { color: [0.05, 0.06, 0.08], spec: 0.4, shine: 25 });
      // Diffuser fins
      for (const fx of [-0.62, -0.22, 0.22, 0.62]) {
        this.drawBoxAt(carMatrix, fx, 0.18, -2.35, 0.04, 0.18, 0.16, { color: [0.12, 0.14, 0.18], emissive: accent.map(v=>v*0.25) });
      }

      // Rear GT Wing Spoiler
      this.drawBoxAt(carMatrix, -0.58, 0.98, -2.02, 0.06, 0.28, 0.24, { color: [0.08,0.1,0.14] });
      this.drawBoxAt(carMatrix,  0.58, 0.98, -2.02, 0.06, 0.28, 0.24, { color: [0.08,0.1,0.14] });
      this.drawBoxAt(carMatrix,  0.00, 1.13, -2.08, 1.96, 0.05, 0.38, {
        color: [0.09, 0.12, 0.18], spec: 1.0, shine: 64, rimColor: accent, rimStrength: 0.9
      });
      // Wing tip subtle satin endplates
      this.drawBoxAt(carMatrix, -0.99, 1.13, -2.08, 0.035, 0.14, 0.40, { color: [0.12, 0.14, 0.18], rimColor: accent, rimStrength: 0.7 });
      this.drawBoxAt(carMatrix,  0.99, 1.13, -2.08, 0.035, 0.14, 0.40, { color: [0.12, 0.14, 0.18], rimColor: accent, rimStrength: 0.7 });

      // Side Mirrors
      this.drawBoxAt(carMatrix, -0.96, 0.90, 0.66, 0.24, 0.08, 0.16, bodyPaint);
      this.drawBoxAt(carMatrix,  0.96, 0.90, 0.66, 0.24, 0.08, 0.16, bodyPaint);

      // Subtle Side Skirt Ambient Light Strips (refined, not garish!)
      const underEm = isRegen ? [0.22, 0.85, 0.62] : accent;
      this.drawBoxAt(carMatrix, -0.96, 0.16, 0.0, 0.04, 0.035, 2.25, { color: underEm, emissive: underEm.map(v=>v*0.5), unlit: true });
      this.drawBoxAt(carMatrix,  0.96, 0.16, 0.0, 0.04, 0.035, 2.25, { color: underEm, emissive: underEm.map(v=>v*0.5), unlit: true });
      // Underbody battery pack thermal plate
      let battCol = [0.20, 0.62, 0.46];
      if (isHot) battCol = [0.96, 0.18 + 0.12*Math.sin(this.time*10), 0.16];
      else if (isWarm) battCol = [0.90, 0.56, 0.14];
      else if (isRegen) battCol = [0.22, 0.85, 0.60];
      this.drawBoxAt(carMatrix, 0, 0.13, 0.0, 1.44, 0.035, 2.1, { color: battCol, emissive: battCol.map(v=>v*0.75), unlit: true });

      // Active Front Radiator Cooling Fan Glow (Mission 6)
      if (s.fan) {
        this.fanAngle += dt * 18.0;
        this.drawBoxAt(carMatrix, 0, 0.36, 2.30, 1.15, 0.22, 0.05, {
          color: [0.1, 0.78, 1.0], emissive: [0.1, 0.9, 1.0], unlit: true
        });
        for (let b = 0; b < 4; b++) {
          M4.copy(this.matTmp, carMatrix);
          M4.translate(this.matTmp, this.matTmp, 0, 0.36, 2.32);
          M4.rotateZ(this.matTmp, this.matTmp, this.fanAngle + b * Math.PI/2);
          M4.scale(this.matTmp, this.matTmp, 0.20, 0.04, 0.04);
          this.drawMesh(this.mBox, this.matTmp, { color: [0.05, 0.1, 0.18], unlit: true });
        }
      } else {
        this.drawBoxAt(carMatrix, 0, 0.36, 2.28, 1.10, 0.18, 0.04, { color: [0.05, 0.07, 0.10] });
      }

      // Twin Laser DRL Headlights + Front LED Signature Bar
      const hlCol = [0.85, 0.96, 1.0];
      this.drawBoxAt(carMatrix, -0.66, 0.56, 2.25, 0.42, 0.07, 0.08, { color: hlCol, emissive: [0.7, 0.95, 1.0], unlit: true });
      this.drawBoxAt(carMatrix,  0.66, 0.56, 2.25, 0.42, 0.07, 0.08, { color: hlCol, emissive: [0.7, 0.95, 1.0], unlit: true });
      this.drawBoxAt(carMatrix,  0.00, 0.56, 2.27, 0.92, 0.03, 0.05, { color: accent, emissive: accent, unlit: true });

      // Full-Width Cyberpunk Rear Brake LED Lightbar
      const brakeGlow = isBrake ? [1.0, 0.08, 0.10] : [0.55, 0.06, 0.09];
      this.drawBoxAt(carMatrix, 0, 0.72, -2.23, 1.76, isBrake ? 0.11 : 0.07, 0.08, {
        color: brakeGlow, emissive: isBrake ? [1.0, 0.12, 0.12] : [0.45, 0.04, 0.06], unlit: true
      });
      // Vertical brake accent fangs
      this.drawBoxAt(carMatrix, -0.82, 0.64, -2.23, 0.07, 0.22, 0.08, { color: brakeGlow, emissive: brakeGlow, unlit: true });
      this.drawBoxAt(carMatrix,  0.82, 0.64, -2.23, 0.07, 0.22, 0.08, { color: brakeGlow, emissive: brakeGlow, unlit: true });

      // Flashing Amber Hazard Indicators
      if (hazOn) {
        const hz = { color: [1.0, 0.62, 0.02], emissive: [1.0, 0.55, 0.0], unlit: true };
        this.drawBoxAt(carMatrix, -0.88, 0.56,  2.18, 0.14, 0.09, 0.14, hz);
        this.drawBoxAt(carMatrix,  0.88, 0.56,  2.18, 0.14, 0.09, 0.14, hz);
        this.drawBoxAt(carMatrix, -0.88, 0.72, -2.18, 0.16, 0.10, 0.12, hz);
        this.drawBoxAt(carMatrix,  0.88, 0.72, -2.18, 0.16, 0.10, 0.12, hz);
      }

      // Roof 360° Spinning LiDAR Turret
      this.drawBoxAt(carMatrix, 0, 1.40, -0.10, 0.42, 0.08, 0.46, { color: [0.09, 0.12, 0.18], spec: 0.9, shine: 60 });
      M4.copy(this.matTmp, carMatrix);
      M4.translate(this.matTmp, this.matTmp, 0, 1.50, -0.10);
      M4.rotateY(this.matTmp, this.matTmp, this.lidarAngle);
      M4.scale(this.matTmp, this.matTmp, 0.30, 0.15, 0.30);
      this.drawMesh(this.mCylY, this.matTmp, {
        color: [0.06, 0.08, 0.14], spec: 1.2, shine: 90,
        rimColor: s.obst ? [1.0, 0.18, 0.18] : [0.0, 0.95, 1.0], rimStrength: 1.2
      });
      // Glowing laser eye on turret
      M4.copy(this.matTmp, carMatrix);
      M4.translate(this.matTmp, this.matTmp, 0, 1.50, -0.10);
      M4.rotateY(this.matTmp, this.matTmp, this.lidarAngle);
      M4.translate(this.matTmp, this.matTmp, 0, 0, 0.14);
      M4.scale(this.matTmp, this.matTmp, 0.14, 0.05, 0.06);
      const lidCol = s.obst ? [1.0, 0.15, 0.2] : [0.05, 0.95, 1.0];
      this.drawMesh(this.mBox, this.matTmp, { color: lidCol, emissive: lidCol, unlit: true });

      // 4 Detailed Wheels (Rubber Tire + 5-Spoke Metallic Rim + Glowing Brake Caliper!)
      const wheels = [
        { x: -0.98, z:  1.42, front: true,  idx: 0 },
        { x:  0.98, z:  1.42, front: true,  idx: 1 },
        { x: -1.01, z: -1.36, front: false, idx: 2 },
        { x:  1.01, z: -1.36, front: false, idx: 3 }
      ];
      for (const w of wheels) {
        const effWheelSteer = steerOverrideDeg !== undefined ? steerOverrideDeg : this.smoothSteer;
        const steerRad = w.front ? (effWheelSteer * Math.PI / 180) * 0.55 : 0;
        const isFlatTire = s.tpmsLow && w.idx === 2; // RL tire matches Mission 10 (wheel #2)
        M4.copy(this.matTmp, carMatrix);
        M4.translate(this.matTmp, this.matTmp, w.x, isFlatTire ? 0.34 : 0.38, w.z);
        M4.rotateY(this.matTmp, this.matTmp, steerRad);

        // Tire
        M4.copy(this.matTmp2, this.matTmp);
        M4.rotateX(this.matTmp2, this.matTmp2, this.wheelAngle);
        M4.scale(this.matTmp2, this.matTmp2, 0.34, isFlatTire ? 0.72 : 0.78, 0.78);
        this.drawMesh(this.mCylX, this.matTmp2, {
          color: isFlatTire ? [0.22, 0.10, 0.10] : [0.07, 0.08, 0.10],
          spec: 0.3, shine: 16,
          rimColor: isFlatTire ? [1.0, 0.2, 0.15] : [0.25, 0.3, 0.4],
          rimStrength: isFlatTire ? 1.2 : 0.25
        });

        // Metallic Rim Hub
        M4.copy(this.matTmp2, this.matTmp);
        M4.rotateX(this.matTmp2, this.matTmp2, this.wheelAngle);
        M4.scale(this.matTmp2, this.matTmp2, 0.37, 0.52, 0.52);
        this.drawMesh(this.mCylX, this.matTmp2, {
          color: [0.46, 0.54, 0.66], spec: 1.4, shine: 90, rimColor: accent, rimStrength: 0.55
        });

        // 5 Spinning Turbine Spokes
        for (let sp = 0; sp < 5; sp++) {
          M4.copy(this.matTmp2, this.matTmp);
          M4.translate(this.matTmp2, this.matTmp2, w.x < 0 ? -0.17 : 0.17, 0, 0);
          M4.rotateX(this.matTmp2, this.matTmp2, this.wheelAngle + (sp / 5) * Math.PI * 2);
          M4.scale(this.matTmp2, this.matTmp2, 0.05, 0.48, 0.055);
          this.drawMesh(this.mBox, this.matTmp2, {
            color: [0.80, 0.88, 0.96], spec: 1.3, shine: 100
          });
        }

        // Glowing Brake Caliper (stays upright, ignites fiery orange-red during braking!)
        const calCol = isBrake ? [1.0, 0.28, 0.05] : [0.15, 0.62, 0.95];
        M4.copy(this.matTmp2, this.matTmp);
        M4.translate(this.matTmp2, this.matTmp2, w.x < 0 ? -0.10 : 0.10, 0.08, -0.14);
        M4.scale(this.matTmp2, this.matTmp2, 0.12, 0.18, 0.14);
        this.drawMesh(this.mBox, this.matTmp2, { color: calCol, emissive: isBrake ? calCol : [0,0,0], unlit: isBrake });

        // Flat Tire TPMS Warning Ring on ground
        if (isFlatTire) {
          const pulse = 1.0 + 0.18 * Math.sin(this.time * 10);
          M4.copy(this.matTmp2, carMatrix);
          M4.translate(this.matTmp2, this.matTmp2, w.x, 0.04, w.z);
          M4.scale(this.matTmp2, this.matTmp2, 0.72 * pulse, 1, 0.72 * pulse);
          this.drawMesh(this.mRing, this.matTmp2, { color: [1.0, 0.18, 0.12], alpha: 0.85, unlit: true });
        }
      }

      // Ground contact glow pool beneath EV
      M4.copy(this.matTmp, carMatrix);
      M4.translate(this.matTmp, this.matTmp, 0, 0.02, 0);
      M4.scale(this.matTmp, this.matTmp, 2.55, 1, 5.1);
      this.drawMesh(this.mPlane, this.matTmp, {
        color: isHot ? [1.0, 0.15, 0.08] : underEm, alpha: 0.20, unlit: true
      });
    }

    drawVolumetricEffects(carMatrix, dt) {
      const gl = this.gl;
      const s = this.state;

      // Enable additive-like glow for cones, scan fans & shield
      gl.depthMask(false);

      // Headlight volumetric cones
      const beamCol = s.wmode === 2 ? [0.95, 0.90, 0.72] : [0.58, 0.86, 1.0];
      for (const hx of [-0.62, 0.62]) {
        M4.copy(this.matM, carMatrix);
        M4.translate(this.matM, this.matM, hx, 0.52, 2.26);
        M4.rotateX(this.matM, this.matM, 0.05);
        this.drawMesh(this.mHeadCone, this.matM, {
          color: beamCol, alpha: s.wmode === 2 ? 0.19 : 0.10, unlit: true
        });
      }

      // Rotating LiDAR Scan Fan (turns crimson on obstacle / mismatch!)
      const scanCol = s.obst ? [1.0, 0.18, 0.22] : [0.0, 0.92, 1.0];
      M4.copy(this.matM, carMatrix);
      M4.translate(this.matM, this.matM, 0, 1.48, -0.10);
      M4.rotateY(this.matM, this.matM, Math.sin(this.time * 2.1) * 0.42);
      this.drawMesh(this.mLidarFan, this.matM, {
        color: scanCol, alpha: s.obst ? 0.24 : 0.11, unlit: true
      });
      // Expanding ground sonar rings around EV
      const ringOx = this.viewMode === "city" ? this.smoothCarPos[0] : 0;
      const ringOz = this.viewMode === "city" ? this.smoothCarPos[1] : 0;
      const ringSc = this.viewMode === "city" ? 0.36 : 1.0;
      for (let r = 0; r < 2; r++) {
        const ph = (this.time * 0.75 + r * 0.5) % 1.0;
        const rad = (2.6 + ph * 10.5) * ringSc;
        M4.identity(this.matM);
        M4.translate(this.matM, this.matM, ringOx, 0.07, ringOz);
        M4.scale(this.matM, this.matM, rad, 1, rad);
        this.drawMesh(this.mRing, this.matM, {
          color: scanCol, alpha: (1.0 - ph) * 0.28, unlit: true
        });
      }

      // Regen Energy Orbs flowing into the battery pack!
      if (s.state === "BRAKE" || (s.grade < -2.0 && s.spd > 2)) {
        if (Math.random() < 0.65) {
          this.regenOrbs.push({
            x: (Math.random() < 0.5 ? -1 : 1) * (1.05 + Math.random()*0.4),
            y: 0.25 + Math.random()*0.4,
            z: (Math.random() < 0.5 ? -1.4 : 1.4) + (Math.random()-0.5)*0.4,
            life: 1.0
          });
        }
      }
      for (let i = this.regenOrbs.length - 1; i >= 0; i--) {
        const o = this.regenOrbs[i];
        o.life -= dt * 1.4;
        o.x *= 0.90;
        o.z *= 0.92;
        o.y += (0.28 - o.y) * 0.12;
        if (o.life <= 0) { this.regenOrbs.splice(i, 1); continue; }
        M4.copy(this.matM, carMatrix);
        M4.translate(this.matM, this.matM, o.x, o.y, o.z);
        const sc = 0.09 * o.life + 0.04;
        M4.scale(this.matM, this.matM, sc, sc, sc);
        this.drawMesh(this.mSphere, this.matM, { color: [0.1, 1.0, 0.58], alpha: o.life * 0.9, unlit: true });
      }

      // Thermal Steam / Overheat Smoke Plumes (Mission 6)
      if (s.batt > 55 || s.cool >= 90 || s.dtc) {
        if (Math.random() < 0.55) {
          this.smokeParticles.push({
            x: (Math.random()-0.5)*1.4,
            y: 0.35,
            z: s.cool >= 90 ? 1.9 + (Math.random()-0.5)*0.5 : (Math.random()-0.5)*1.6,
            vy: 1.4 + Math.random()*1.2,
            vz: -this.smoothSpeed * 0.045,
            sz: 0.25,
            hot: s.batt > 58 || s.dtc,
            life: 1.0
          });
        }
      }
      for (let i = this.smokeParticles.length - 1; i >= 0; i--) {
        const p = this.smokeParticles[i];
        p.life -= dt * 0.85;
        p.y += p.vy * dt;
        p.z += p.vz * dt;
        p.sz += dt * 0.65;
        if (p.life <= 0) { this.smokeParticles.splice(i, 1); continue; }
        M4.identity(this.matM);
        M4.translate(this.matM, this.matM, ringOx + p.x * ringSc, p.y * (this.viewMode === "city" ? 0.6 : 1.0), ringOz + p.z * ringSc);
        const sps = p.sz * (this.viewMode === "city" ? 0.55 : 1.0);
        M4.scale(this.matM, this.matM, sps, sps, sps);
        this.drawMesh(this.mSphere, this.matM, {
          color: p.hot ? [1.0, 0.32, 0.14] : [0.76, 0.84, 0.92],
          alpha: p.life * 0.42, unlit: true
        });
      }

      // Cyber-Shield Hex Dome & Attack Laser Darts (Mission 7 & Cyber Warfare)
      if (this.shieldFlash > 0.01) {
        this.shieldFlash = Math.max(0, this.shieldFlash - dt * 0.9);
        M4.copy(this.matM, carMatrix);
        M4.translate(this.matM, this.matM, 0, 0.72, 0);
        M4.rotateY(this.matM, this.matM, this.time * 0.9);
        M4.scale(this.matM, this.matM, 2.05, 1.45, 3.05);
        this.drawMesh(this.mShield, this.matM, {
          color: [1.0, 0.16, 0.30], alpha: this.shieldFlash * 0.85, unlit: true
        });
      }
      for (let i = this.attackDarts.length - 1; i >= 0; i--) {
        const d = this.attackDarts[i];
        d.life -= dt * 1.8;
        d.x *= 0.88; d.y = 0.9 + (d.y - 0.9)*0.88; d.z *= 0.88;
        if (d.life <= 0) { this.attackDarts.splice(i, 1); continue; }
        M4.identity(this.matM);
        const dsc = this.viewMode === "city" ? 0.55 : 1.0;
        M4.translate(this.matM, this.matM, ringOx + d.x * dsc, d.y * dsc, ringOz + d.z * dsc);
        M4.scale(this.matM, this.matM, 0.22 * dsc, 0.22 * dsc, 0.65 * dsc);
        this.drawMesh(this.mSphere, this.matM, { color: [1.0, 0.12, 0.28], alpha: d.life, unlit: true });
      }

      // Rain Streaks (Mission 8 / Monsoon Night)
      if (s.wmode === 1) {
        for (const r of this.rainDrops) {
          r.y -= r.s * dt;
          r.z -= this.smoothSpeed * 0.18 * dt;
          if (r.y < 0 || r.z < -12) {
            r.y = 12 + Math.random()*3;
            r.z = (Math.random()-0.5)*34 + 8;
          }
          M4.identity(this.matM);
          if (this.viewMode === "city") {
            M4.translate(this.matM, this.matM, this.smoothCarPos[0] + r.x * 0.65, r.y, this.smoothCarPos[1] + (r.z - 6) * 0.65);
          } else {
            M4.translate(this.matM, this.matM, r.x, r.y, r.z);
          }
          M4.rotateX(this.matM, this.matM, 0.18);
          M4.scale(this.matM, this.matM, 0.025, 0.72, 0.025);
          this.drawMesh(this.mBox, this.matM, { color: [0.65, 0.84, 1.0], alpha: 0.42, unlit: true });
        }
      }

      gl.depthMask(true);
    }

    drawRoadHazardAndV2V(parentMat, distScale) {
      const s = this.state;
      // Mission 3 / 8: Obstacle or Mission 11 Pedestrian ahead along the car's exact heading!
      if (s.obst) {
        const dz = Math.max(3.6, Math.min(18.0, (s.fused < 100 ? s.fused : 12.0) * 0.62)) * distScale;
        if (s.ped) {
          for (let x = -1.6; x <= 1.6; x += 0.65) {
            this.drawBoxAt(parentMat, x, 0.04, dz, 0.34, 0.02, 1.4, { color: [0.95, 0.96, 1.0], alpha: 0.78, unlit: true });
          }
          const px = Math.sin(this.time * 1.4) * 1.1;
          this.drawBoxAt(parentMat, px, 1.05, dz, 0.44, 0.78, 0.26, { color: [1.0, 0.28, 0.18], emissive: [0.6, 0.1, 0.05] });
          M4.copy(this.matM, parentMat);
          M4.translate(this.matM, this.matM, px, 1.62, dz);
          M4.scale(this.matM, this.matM, 0.20, 0.20, 0.20);
          this.drawMesh(this.mSphere, this.matM, { color: [1.0, 0.76, 0.58] });
          this.drawBoxAt(parentMat, px - 0.11, 0.36, dz, 0.16, 0.72, 0.18, { color: [0.18, 0.22, 0.30] });
          this.drawBoxAt(parentMat, px + 0.11, 0.36, dz, 0.16, 0.72, 0.18, { color: [0.18, 0.22, 0.30] });
        } else {
          const barCol = Math.sin(this.time * 11) > 0 ? [1.0, 0.18, 0.12] : [1.0, 0.62, 0.06];
          this.drawBoxAt(parentMat, 0, 0.65, dz, 2.8, 0.55, 0.45, { color: barCol, emissive: barCol.map(v=>v*0.55) });
          this.drawBoxAt(parentMat, -1.1, 0.3, dz, 0.20, 0.60, 0.55, { color: [0.16, 0.18, 0.22] });
          this.drawBoxAt(parentMat,  1.1, 0.3, dz, 0.20, 0.60, 0.55, { color: [0.16, 0.18, 0.22] });
        }
      }
      // Mission 5: V2V Lead Vehicle ahead along the exact heading!
      if ((s.warn || "").includes("V2V_BRK")) {
        const lz = 8.4 * distScale + Math.sin(this.time * 2.0) * 0.25;
        M4.copy(this.matTmp, parentMat);
        M4.translate(this.matTmp, this.matTmp, 0, 0, lz);
        this.drawBoxAt(this.matTmp, 0, 0.55, 0, 1.85, 0.72, 3.8, { color: [0.22, 0.28, 0.38], spec: 0.9, shine: 60, rimColor: [1.0, 0.65, 0.1], rimStrength: 0.8 });
        this.drawBoxAt(this.matTmp, 0, 1.04, -0.15, 1.45, 0.44, 2.0, { color: [0.06, 0.09, 0.14], spec: 1.2, shine: 90 });
        this.drawBoxAt(this.matTmp, 0, 0.62, -1.92, 1.65, 0.12, 0.06, { color: [1.0, 0.12, 0.10], emissive: [1.0,0.12,0.10], unlit: true });
        for (let w = 0; w < 3; w++) {
          const ph = (this.time * 1.1 + w * 0.33) % 1.0;
          M4.copy(this.matM, parentMat);
          M4.translate(this.matM, this.matM, 0, 0.65, lz - 1.8 - ph * 5.2);
          M4.scale(this.matM, this.matM, 0.9 + ph * 1.9, 1, 0.9 + ph * 1.2);
          this.drawMesh(this.mRing, this.matM, { color: [1.0, 0.68, 0.08], alpha: (1.0 - ph) * 0.78, unlit: true });
        }
      }
    }

    drawHighwayScene(dt) {
      const s = this.state;
      const nav = this.navInfo || { turn: "STRAIGHT", compass: "E" };
      const worldMat = M4.create();
      M4.rotateX(worldMat, worldMat, -this.smoothGrade * 0.011);

      // Steer road yaw indicator toward actual A* upcoming turn (+X is LEFT from chase cam!)
      const turnSteer = nav.turn === "LEFT" ? 16 : (nav.turn === "RIGHT" ? -16 : (nav.turn === "U-TURN" ? 26 : 0));
      const effSteer = Math.abs(this.smoothSteer) > 0.5 ? this.smoothSteer : turnSteer;

      // Wet reflective asphalt road
      M4.copy(this.matM, worldMat);
      M4.translate(this.matM, this.matM, 0, -0.02, 20);
      M4.scale(this.matM, this.matM, 12.0, 1, 140);
      this.drawMesh(this.mPlane, this.matM, {
        color: s.wmode === 1 ? [0.06, 0.09, 0.14] : [0.07, 0.09, 0.12],
        spec: s.wmode === 1 ? 1.3 : 0.7, shine: s.wmode === 1 ? 90 : 40
      });

      // Side ground aprons
      M4.copy(this.matM, worldMat);
      M4.translate(this.matM, this.matM, 0, -0.06, 20);
      M4.scale(this.matM, this.matM, 110, 1, 150);
      this.drawMesh(this.mPlane, this.matM, { color: [0.03, 0.05, 0.09], spec: 0.2, shine: 12 });

      // Architectural monochrome neon road edge curbs
      const curbCol = s.state === "BRAKE" ? [0.92, 0.24, 0.30] : [0.56, 0.64, 0.76];
      this.drawBoxAt(worldMat, -5.85, 0.07, 20, 0.22, 0.14, 130, { color: curbCol, emissive: curbCol.map(v=>v*0.28) });
      this.drawBoxAt(worldMat,  5.85, 0.07, 20, 0.22, 0.14, 130, { color: curbCol, emissive: curbCol.map(v=>v*0.28) });

      // Scrolling dashed lane markings
      const dashLen = 3.2, dashGap = 6.5;
      const offset = this.roadScroll % dashGap;
      for (let i = -3; i < 16; i++) {
        const z = i * dashGap - offset;
        this.drawBoxAt(worldMat, -2.0, 0.005, z, 0.14, 0.02, dashLen, { color: [0.76, 0.85, 0.96], emissive: [0.18,0.22,0.28], unlit: true });
        this.drawBoxAt(worldMat,  2.0, 0.005, z, 0.14, 0.02, dashLen, { color: [0.76, 0.85, 0.96], emissive: [0.18,0.22,0.28], unlit: true });
      }

      // 3D AR A* Turn-by-Turn Chevron floating on the lane ahead!
      const chevCol = nav.turn === "U-TURN" ? [1.0, 0.22, 0.22] :
                      (nav.turn === "LEFT" || nav.turn === "RIGHT") ? [1.0, 0.72, 0.08] :
                      nav.turn === "ARRIVED" ? [0.12, 1.0, 0.55] : [0.08, 0.88, 1.0];
      const chevYaw = nav.turn === "LEFT" ? 1.15 : (nav.turn === "RIGHT" ? -1.15 : (nav.turn === "U-TURN" ? Math.PI : 0));
      for (let k = 0; k < 2; k++) {
        const cz = 5.4 + k * 2.2 + ((this.time * 2.5) % 1.2);
        M4.copy(this.matTmp, worldMat);
        M4.translate(this.matTmp, this.matTmp, 0, 0.06, cz);
        M4.rotateY(this.matTmp, this.matTmp, chevYaw);
        this.drawBoxAt(this.matTmp, -0.45, 0, -0.25, 0.16, 0.03, 1.0, { color: chevCol, emissive: chevCol, alpha: 0.78, unlit: true }, 0, 0.75);
        this.drawBoxAt(this.matTmp,  0.45, 0, -0.25, 0.16, 0.03, 1.0, { color: chevCol, emissive: chevCol, alpha: 0.78, unlit: true }, 0, -0.75);
      }

      // Scrolling Architectural Dusk Skyline (refined obsidian + soft ice edge)
      const bSpan = 133;
      for (const b of this.buildings) {
        let z = ((b.z - this.roadScroll) % bSpan);
        if (z < -26) z += bSpan;
        const archEdge = [0.60, 0.68, 0.80];
        this.drawBoxAt(worldMat, b.x, b.h * 0.5, z, b.w, b.h, b.d, {
          color: [0.045, 0.055, 0.075], spec: 0.55, shine: 42,
          rimColor: archEdge, rimStrength: 0.26
        });
        this.drawBoxAt(worldMat, b.x - Math.sign(b.x)*b.w*0.505, b.h * 0.5, z, 0.07, b.h * 0.86, 0.09, {
          color: [0.80, 0.86, 0.94], emissive: [0.28, 0.34, 0.42], unlit: true
        });
      }

      // Overhead Highway Gantries passing at speed
      const gGap = 28;
      const gOff = this.roadScroll % gGap;
      for (let i = 0; i < 4; i++) {
        const gz = i * gGap - gOff + 4;
        this.drawBoxAt(worldMat, -6.4, 3.6, gz, 0.25, 7.2, 0.25, { color: [0.12, 0.16, 0.24] });
        this.drawBoxAt(worldMat,  6.4, 3.6, gz, 0.25, 7.2, 0.25, { color: [0.12, 0.16, 0.24] });
        this.drawBoxAt(worldMat,  0.0, 7.1, gz, 13.0, 0.22, 0.3, { color: [0.14, 0.18, 0.28] });
        this.drawBoxAt(worldMat,  0.0, 6.95, gz, 10.6, 0.08, 0.12, { color: curbCol, emissive: curbCol, unlit: true });
      }

      // Build Hero SmartEV transform synced to steering / upcoming A* turn!
      M4.copy(this.matCar, worldMat);
      M4.translate(this.matCar, this.matCar, effSteer * 0.02, 0, 0);
      M4.rotateY(this.matCar, this.matCar, effSteer * 0.0085);
      M4.rotateX(this.matCar, this.matCar, this.smoothPitch);
      M4.rotateZ(this.matCar, this.matCar, effSteer * 0.0022);
      if (this.smoothSpeed > 1) {
        M4.translate(this.matCar, this.matCar, 0, Math.sin(this.time * 24) * 0.008 * Math.min(1, this.smoothSpeed / 60), 0);
      }

      this.drawRoadHazardAndV2V(worldMat, 1.0);
      this.drawSmartEV(this.matCar, dt, effSteer);
      this.drawVolumetricEffects(this.matCar, dt);
    }

    drawCityGridScene(dt) {
      const s = this.state;
      const nav = this.navInfo || { r: s.r, c: s.c, targetR: s.r, targetC: s.c, headingRad: Math.PI / 2, turn: "STRAIGHT" };
      const cellSz = 2.4;
      const half = (8 - 1) * cellSz * 0.5;
      const toW = (r, c) => [(c * cellSz) - half, (r * cellSz) - half];

      // Dark wet city ground plane
      M4.identity(this.matM);
      M4.translate(this.matM, this.matM, 0, -0.06, 0);
      M4.scale(this.matM, this.matM, 44, 1, 44);
      this.drawMesh(this.mPlane, this.matM, {
        color: s.wmode === 1 ? [0.04, 0.07, 0.12] : [0.035, 0.055, 0.095],
        spec: s.wmode === 1 ? 1.1 : 0.4, shine: 60
      });

      const visitedSet = new Set(this.visitedCells);
      const pathArr = this.currentPath || [];
      const pathSet = new Set(pathArr.map(p => `${p[0]},${p[1]}`));

      for (let r = 0; r < 8; r++) {
        for (let c = 0; c < 8; c++) {
          const [wx, wz] = toW(r, c);
          const key = `${r},${c}`;
          const isClosed47 = (r === 4 && c === 7 && s.closed47);
          const isBlock = INITIAL_GRID[r][c] === 1;
          const isGoal = (r === 7 && c === 7);
          const isVis = visitedSet.has(key);
          const isPlan = pathSet.has(key);

          // Architectural Road Tile Pad
          let tileCol = [0.075, 0.088, 0.112];
          let tileEm = [0, 0, 0];
          if (isVis) { tileCol = [0.11, 0.14, 0.19]; tileEm = [0.015, 0.025, 0.04]; }
          if (isPlan) { tileCol = [0.12, 0.19, 0.26]; tileEm = [0.02, 0.06, 0.10]; }
          if (isGoal) { tileCol = [0.09, 0.38, 0.28]; tileEm = [0.04, 0.22, 0.15]; }
          if (isClosed47) { tileCol = [0.46, 0.10, 0.13]; tileEm = [0.32, 0.05, 0.06]; }

          M4.identity(this.matM);
          this.drawBoxAt(this.matM, wx, 0.01, wz, cellSz * 0.94, 0.04, cellSz * 0.94, { color: tileCol, emissive: tileEm });

          if (isBlock) {
            const h = 1.55 + ((r * 7 + c * 5) % 4) * 0.72;
            const edge = [0.58, 0.66, 0.78];
            this.drawBoxAt(this.matM, wx, h * 0.5, wz, cellSz * 0.76, h, cellSz * 0.76, {
              color: [0.06, 0.072, 0.094], spec: 0.72, shine: 58,
              rimColor: edge, rimStrength: 0.34
            });
            // Subtle champagne-ice rooftop trim
            this.drawBoxAt(this.matM, wx, h + 0.03, wz, cellSz * 0.72, 0.04, cellSz * 0.72, {
              color: [0.76, 0.82, 0.90], emissive: [0.18, 0.22, 0.28], unlit: true
            });
          } else if (isClosed47) {
            // Glowing red laser X roadblock barrier
            const pulse = 0.75 + 0.25 * Math.sin(this.time * 10);
            this.drawBoxAt(this.matM, wx, 0.62, wz, 1.9, 0.24, 0.24, { color: [1,0.12*pulse,0.12], emissive: [1,0.08,0.08], unlit: true }, 0, 0.78);
            this.drawBoxAt(this.matM, wx, 0.62, wz, 1.9, 0.24, 0.24, { color: [1,0.12*pulse,0.12], emissive: [1,0.08,0.08], unlit: true }, 0, -0.78);
          } else if (isGoal) {
            const pulse = 0.8 + 0.2 * Math.sin(this.time * 4.5);
            this.drawBoxAt(this.matM, wx, 2.2, wz, 0.28, 4.4, 0.28, { color: [0.1, 1.0, 0.55], emissive: [0.05, 0.9, 0.45], alpha: 0.72 * pulse, unlit: true });
            M4.identity(this.matTmp);
            M4.translate(this.matTmp, this.matTmp, wx, 0.08, wz);
            M4.scale(this.matTmp, this.matTmp, 1.05 * pulse, 1, 1.05 * pulse);
            this.drawMesh(this.mRing, this.matTmp, { color: [0.1, 1.0, 0.55], alpha: 0.85, unlit: true });
          }
        }
      }

      // Draw sleek hairline planned A* path ribbon connecting every cell
      for (let i = 0; i < pathArr.length - 1; i++) {
        const [r0, c0] = pathArr[i];
        const [r1, c1] = pathArr[i + 1];
        const [x0, z0] = toW(r0, c0);
        const [x1, z1] = toW(r1, c1);
        const mx = (x0 + x1) * 0.5, mz = (z0 + z1) * 0.5;
        const yaw = Math.atan2(x1 - x0, z1 - z0);
        const wave = 0.55 + 0.45 * Math.sin(this.time * 4.2 - i * 0.7);
        M4.identity(this.matM);
        this.drawBoxAt(this.matM, mx, 0.055, mz, 0.16, 0.03, cellSz + 0.04, {
          color: [0.56, 0.84, 0.98], emissive: [0.30 * wave, 0.62 * wave, 0.82 * wave], alpha: 0.88, unlit: true
        }, 0, yaw);
      }

      // Smoothly move SmartEV along exact continuous A* path coordinates!
      const [tx, tz] = toW(nav.r, nav.c);
      const dx = tx - this.smoothCarPos[0], dz = tz - this.smoothCarPos[1];
      const stepFactor = Math.min(1, dt * 6.5);
      this.smoothCarPos[0] += dx * stepFactor;
      this.smoothCarPos[1] += dz * stepFactor;

      // Shortest-angle smooth heading wrap (handles 180° U-turn at (0,5) cleanly!)
      const wrap = (a) => {
        while (a > Math.PI) a -= Math.PI * 2;
        while (a < -Math.PI) a += Math.PI * 2;
        return a;
      };
      const diffAng = wrap(nav.headingRad - this.smoothHeading);
      this.smoothHeading = wrap(this.smoothHeading + diffAng * Math.min(1, dt * 5.5));

      // Compute realistic front-wheel steering angle from actual turn rate!
      const autoSteer = Math.max(-32, Math.min(32, diffAng * 42));
      const carSteer = Math.abs(this.smoothSteer) > 0.5 ? this.smoothSteer : autoSteer;

      // Build Hero SmartEV matrix in exact 3D City World coordinates
      M4.identity(this.matCar);
      M4.translate(this.matCar, this.matCar, this.smoothCarPos[0], 0.03, this.smoothCarPos[1]);
      M4.rotateY(this.matCar, this.matCar, this.smoothHeading);
      M4.rotateX(this.matCar, this.matCar, this.smoothPitch - this.smoothGrade * 0.008);
      M4.rotateZ(this.matCar, this.matCar, carSteer * 0.002);
      const sc = 0.44;
      M4.scale(this.matCar, this.matCar, sc, sc, sc);

      this.drawSmartEV(this.matCar, dt, carSteer);
      this.drawRoadHazardAndV2V(this.matCar, 0.72);
      this.drawVolumetricEffects(this.matCar, dt);
    }

    frame(ts) {
      requestAnimationFrame(this._loop);
      if (this.failed) return;
      const dt = Math.min(0.05, (ts - this.lastTs) / 1000);
      this.lastTs = ts;
      this.time += dt;
      const s = this.state;

      // Smooth physics interpolation
      this.smoothSpeed += (s.spd - this.smoothSpeed) * Math.min(1, dt * 6);
      this.smoothGrade += (s.grade - this.smoothGrade) * Math.min(1, dt * 3);
      this.smoothSteer += (s.steer - this.smoothSteer) * Math.min(1, dt * 5);

      const targetPitch = s.state === "BRAKE" ? 0.055 : (s.pwm > 65 ? -0.042 : 0.0);
      this.smoothPitch += (targetPitch - this.smoothPitch) * Math.min(1, dt * 7);
      const targetRoll = this.smoothSteer * 0.0028;
      this.smoothRoll += (targetRoll - this.smoothRoll) * Math.min(1, dt * 7);

      this.roadScroll += this.smoothSpeed * 0.34 * dt;
      this.wheelAngle += this.smoothSpeed * 0.24 * dt;
      this.lidarAngle += dt * (s.obst ? 14.0 : 5.5);

      // Camera smooth orbit + auto-showcase drift / City Follow Cam
      if (this.viewMode === "city" && this.cityFollow && !this.dragging) {
        this.goalTarget = [this.smoothCarPos[0], 0.55, this.smoothCarPos[1]];
        this.goalYaw = this.smoothHeading + Math.PI;
      } else if (this.autoOrbit && this.viewMode === "highway") {
        this.goalYaw = -0.58 + Math.sin(this.time * 0.22) * 0.42;
      }
      const wrapAng = (a) => {
        while (a > Math.PI) a -= Math.PI * 2;
        while (a < -Math.PI) a += Math.PI * 2;
        return a;
      };
      this.camYaw = wrapAng(this.camYaw + wrapAng(this.goalYaw - this.camYaw) * Math.min(1, dt * 5.5));
      this.camPitch += (this.goalPitch - this.camPitch) * Math.min(1, dt * 6);
      this.camDist += (this.goalDist - this.camDist) * Math.min(1, dt * 6);
      for (let i = 0; i < 3; i++) {
        this.camTarget[i] += (this.goalTarget[i] - this.camTarget[i]) * Math.min(1, dt * 6);
      }

      // Micro screen shake on AEB / cyber hit
      this.shakeMag = Math.max(0, this.shakeMag - dt * 0.9);
      const sx = (Math.random()-0.5) * this.shakeMag;
      const sy = (Math.random()-0.5) * this.shakeMag;

      const cx = this.camTarget[0] + Math.sin(this.camYaw) * Math.cos(this.camPitch) * this.camDist + sx;
      const cy = this.camTarget[1] + Math.sin(this.camPitch) * this.camDist + sy;
      const cz = this.camTarget[2] + Math.cos(this.camYaw) * Math.cos(this.camPitch) * this.camDist;

      // Dynamic Architectural Obsidian Dusk Atmosphere
      let fogCol = [0.035, 0.042, 0.056];
      let fogDen = 0.015;
      if (s.wmode === 1) { fogCol = [0.038, 0.050, 0.072]; fogDen = 0.022; }
      else if (s.wmode === 2) { fogCol = [0.14, 0.16, 0.19]; fogDen = 0.044; }
      if (s.batt > 60 || s.dtc) { fogCol = [0.095, 0.035, 0.044]; }
      if (this.shieldFlash > 0.25) { fogCol[0] += this.shieldFlash * 0.06; }

      const gl = this.gl;
      gl.clearColor(fogCol[0], fogCol[1], fogCol[2], 1.0);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

      const aspect = Math.max(0.5, this.canvas.width / Math.max(1, this.canvas.height));
      M4.perspective(this.matP, 0.80, aspect, 0.1, 200);
      M4.lookAt(this.matV, [cx, Math.max(0.35, cy), cz], this.camTarget, [0, 1, 0]);
      M4.mul(this.matVP, this.matP, this.matV);

      const L = this.loc;
      gl.uniformMatrix4fv(L.uViewProj, false, this.matVP);
      gl.uniform3fv(L.uCamPos, [cx, cy, cz]);
      gl.uniform3fv(L.uFogColor, fogCol);
      gl.uniform1f(L.uFogDensity, fogDen);
      gl.uniform3fv(L.uLightDir, [0.45, 0.88, 0.42]);

      // Dynamic local glow source (red brake glow / overheat / cyan cruise)
      const isBrake = s.state === "BRAKE" || s.state === "STOPPED";
      if (isBrake) {
        gl.uniform3fv(L.uGlowPos, [0, 0.65, -2.5]);
        gl.uniform3fv(L.uGlowColor, [1.0, 0.12, 0.12]);
        gl.uniform1f(L.uGlowStrength, 3.2);
      } else {
        gl.uniform3fv(L.uGlowPos, [0, 0.55, 2.8]);
        gl.uniform3fv(L.uGlowColor, [0.12, 0.85, 1.0]);
        gl.uniform1f(L.uGlowStrength, 2.2);
      }

      if (this.viewMode === "city") {
        this.drawCityGridScene(dt);
      } else {
        this.drawHighwayScene(dt);
      }
    }
  }

  global.SmartEV3D = SmartEV3D;
})(window);
