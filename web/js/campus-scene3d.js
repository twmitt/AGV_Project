/* 三维菜鸟驿站室内场景视图（Vue MVVM 中的 View 层）
 * 数据来自 js/campus-data.js（成员A 20x20 室内地图 + 真实仿真轨迹）。
 * 世界坐标：地面为 XZ 平面、Y 轴向上；格(x,y) -> (x+0.5, 0, -(y+0.5))；
 * 米坐标(x_m,y_m) -> (x_m/res, 0, -y_m/res)，AGV 航向 rotation.y = theta_rad。
 */
class CampusScene3D {
  constructor(container, data) {
    this.data = data;
    this.cfg = data.cfg;
    this.n = this.cfg.size;
    this.res = this.cfg.resolution_m;
    this.container = container;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0xdce8f5);
    this.scene.fog = new THREE.Fog(0xdce8f5, 55, 110);

    this.cam = new THREE.PerspectiveCamera(45, 1, 0.1, 300);
    this.camMode = 'oblique';
    this.follow = false;

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
    this.renderer.shadowMap.enabled = false;   // 无头/低端设备也能流畅预览
    container.appendChild(this.renderer.domElement);

    this.scene.add(new THREE.AmbientLight(0xffffff, 0.72));
    const sun = new THREE.DirectionalLight(0xfff6e5, 0.95);
    sun.position.set(18, 36, 12);
    this.scene.add(sun);

    this._buildGround();
    this._buildInflation();
    this._buildBuildings();
    this._buildDeliveries();
    this._buildPath();
    this._buildAgv();
    this._buildTrail();

    this.setCamera('oblique');
    this.resize();
    window.addEventListener('resize', () => this.resize());
  }

  /* 格中心 -> 世界坐标 */
  wx(gx) { return gx + 0.5; }
  wz(gy) { return -(gy + 0.5); }

  _label(text, x, y, z, color = '#1f2937', scale = 2.4) {
    const cv = document.createElement('canvas');
    cv.width = 256; cv.height = 64;
    const ctx = cv.getContext('2d');
    ctx.fillStyle = 'rgba(255,255,255,0.86)';
    ctx.fillRect(2, 6, 252, 52);
    ctx.strokeStyle = color; ctx.lineWidth = 3;
    ctx.strokeRect(2, 6, 252, 52);
    ctx.fillStyle = color;
    ctx.font = 'bold 28px "Microsoft YaHei", sans-serif';
    ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.fillText(text, 128, 33);
    const sp = new THREE.Sprite(new THREE.SpriteMaterial({
      map: new THREE.CanvasTexture(cv), transparent: true, depthTest: false
    }));
    sp.position.set(x, y, z);
    sp.scale.set(scale, scale / 4, 1);
    this.scene.add(sp);
  }

  _buildGround() {
    const n = this.n, surf = this.data.surface;
    const floor = new THREE.Mesh(
      new THREE.BoxGeometry(n + 1.2, 0.3, n + 1.2),
      new THREE.MeshLambertMaterial({ color: 0xe9edf2 })
    );
    floor.position.set(n / 2, -0.18, -n / 2);
    floor.receiveShadow = true;
    this.scene.add(floor);

    // 按地表类型分组用 InstancedMesh 绘制，减少 draw call
    const colors = {
      floor: 0xecf2f8, outside: 0xf3f4f6, wall: 0x4e5864,
      building: 0x6c84a8, sport: 0xe89e60, start: 0x3b82f6, goal: 0x22c55e,
      campus: 0xcfe8c8, resident: 0xe6e2d8
    };
    const buckets = {};
    for (const k of Object.keys(colors)) buckets[k] = [];
    for (let y = 0; y < n; y++)
      for (let x = 0; x < n; x++)
        buckets[surf[y][x] || 'outside'].push([x, y]);

    const geo = new THREE.BoxGeometry(0.98, 0.06, 0.98);
    const dummy = new THREE.Object3D();
    for (const [type, cells] of Object.entries(buckets)) {
      if (!cells.length) continue;
      const mesh = new THREE.InstancedMesh(geo, new THREE.MeshLambertMaterial({ color: colors[type] }), cells.length);
      mesh.receiveShadow = true;
      cells.forEach(([x, y], i) => {
        dummy.position.set(this.wx(x), 0, this.wz(y));
        dummy.updateMatrix();
        mesh.setMatrixAt(i, dummy.matrix);
      });
      mesh.instanceMatrix.needsUpdate = true;
      this.scene.add(mesh);
    }

    const grid = new THREE.GridHelper(n, n, 0xa8b3c2, 0xbac3cf);
    grid.position.set(n / 2, 0.04, -n / 2);
    this.scene.add(grid);
  }

  _buildInflation() {
    const n = this.n, raw = this.data.raw, inf = this.data.inflated;
    const cells = [];
    for (let y = 0; y < n; y++)
      for (let x = 0; x < n; x++)
        if (raw[y][x] === 0 && inf[y][x] === 1) cells.push([x, y]);
    const geo = new THREE.PlaneGeometry(0.94, 0.94);
    const mesh = new THREE.InstancedMesh(geo, new THREE.MeshBasicMaterial({
      color: 0xf07a8a, transparent: true, opacity: 0.42, side: THREE.DoubleSide
    }), cells.length);
    const dummy = new THREE.Object3D();
    cells.forEach(([x, y], i) => {
      dummy.position.set(this.wx(x), 0.055, this.wz(y));
      dummy.rotation.set(-Math.PI / 2, 0, 0);
      dummy.updateMatrix();
      mesh.setMatrixAt(i, dummy.matrix);
    });
    mesh.instanceMatrix.needsUpdate = true;
    this.scene.add(mesh);
  }

  _buildBuildings() {
    const palette = {
      wall: 0x4e5864,
      storage_shelf: 0x6c84a8,
      pickup_locker: 0x4f8c82,
      workbench: 0xe89e60
    };
    const v = this.data.vertical || { layers: 4, layer_height_m: 0.25 };
    const layerColors = [0x3b82f6, 0x22c55e, 0xf59e0b, 0xa855f7];
    const hLayer = v.layer_height_m / this.res;   // 0.25m / 0.10m = 2.5 世界单位
    const shelfNames = new Set((this.data.deliveries || []).map(d => d.shelf));
    for (const f of this.cfg.features) {
      const w = f.x1 - f.x0 + 1, d = f.y1 - f.y0 + 1;
      const cx = (f.x0 + f.x1) / 2 + 0.5;
      const cz = -((f.y0 + f.y1) / 2 + 0.5);
      if (f.type === 'wall') {
        // 与门洞同排的外墙分段建模，留出南侧 3 格主入口
        const gate = (this.cfg.gates || []).find(g =>
          Math.min(g.y0, g.y1) <= f.y0 && Math.max(g.y0, g.y1) >= f.y1);
        const spans = gate ? [[f.x0, gate.x0 - 1], [gate.x1 + 1, f.x1]] : [[f.x0, f.x1]];
        for (const [a, b] of spans) {
          if (b < a) continue;
          const m = new THREE.Mesh(
            new THREE.BoxGeometry(b - a + 1 - 0.06, 2.0, d - 0.06),
            new THREE.MeshLambertMaterial({ color: palette[f.facility_type] || 0x4e5864 })
          );
          m.position.set((a + b) / 2 + 0.5, 1.03, cz);
          this.scene.add(m);
        }
        continue;
      }
      if (shelfNames.has(f.name)) {
        // 四层货架：每层独立层板 + 四角立柱，层色与投递点严格对应
        const totalH = v.layers * hLayer;
        for (const ox of [-0.46, 0.46]) {
          for (const oz of [-0.46, 0.46]) {
            const post = new THREE.Mesh(
              new THREE.BoxGeometry(0.10, totalH, 0.10),
              new THREE.MeshLambertMaterial({ color: 0x64748b })
            );
            post.position.set(cx + ox * (w - 0.2), totalH / 2 + 0.03, cz + oz * (d - 0.2));
            this.scene.add(post);
          }
        }
        for (let k = 1; k <= v.layers; k++) {
          const y0 = (k - 1) * hLayer + 0.16;
          const th = hLayer - 0.32;
          const slab = new THREE.Mesh(
            new THREE.BoxGeometry(w - 0.14, th, d - 0.14),
            new THREE.MeshLambertMaterial({ color: layerColors[k - 1] || 0x94a3b8 })
          );
          slab.position.set(cx, y0 + th / 2 + 0.03, cz);
          this.scene.add(slab);
          // 层板前沿白色标线
          const trim = new THREE.Mesh(
            new THREE.BoxGeometry(w - 0.14, 0.06, 0.06),
            new THREE.MeshLambertMaterial({ color: 0xf8fafc })
          );
          trim.position.set(cx, y0 + th + 0.03, cz + (d - 0.14) / 2);
          this.scene.add(trim);
        }
        const kind = f.facility_type === 'pickup_locker' ? '交付柜' : '存储货架';
        this._label(f.name + '(' + kind + ') · ' + v.layers + '层', cx, totalH + 1.15, cz,
                    '#1e293b', Math.min(3.6, 1.4 + w * 0.28));
      } else if (f.type === 'building') {
        const m = new THREE.Mesh(
          new THREE.BoxGeometry(w - 0.06, 1.0, d - 0.06),
          new THREE.MeshLambertMaterial({ color: palette[f.facility_type] || 0x8d99aa })
        );
        m.position.set(cx, 0.53, cz);
        this.scene.add(m);
        this._label(f.name, cx, 1.75, cz, '#334155', Math.min(3.6, 1.4 + w * 0.3));
      } else {
        const m = new THREE.Mesh(
          new THREE.BoxGeometry(w - 0.04, 0.12, d - 0.04),
          new THREE.MeshLambertMaterial({ color: 0xf0a45d })
        );
        m.position.set(cx, 0.09, cz);
        this.scene.add(m);
        this._label(f.name, cx, 0.85, cz, '#9a5b1e', 2.2);
      }
    }
    for (const e of this.cfg.ellipses) {
      const outer = new THREE.Mesh(
        new THREE.CylinderGeometry(1, 1, 0.12, 40),
        new THREE.MeshLambertMaterial({ color: 0xe8894c })
      );
      outer.scale.set(e.rx + 0.5, 1, e.ry + 0.5);
      outer.position.set(e.cx + 0.5, 0.09, -(e.cy + 0.5));
      this.scene.add(outer);
      const inner = new THREE.Mesh(
        new THREE.CylinderGeometry(1, 1, 0.14, 40),
        new THREE.MeshLambertMaterial({ color: 0x8cc47c })
      );
      inner.scale.set(Math.max(0.4, e.rx - 0.8), 1, Math.max(0.4, e.ry - 1.2));
      inner.position.set(e.cx + 0.5, 0.1, -(e.cy + 0.5));
      this.scene.add(inner);
      this._label(e.name, e.cx + 0.5, 0.9, -(e.cy + 0.5), '#9a5b1e', 2.6);
    }
  }

  _buildDeliveries() {
    const v = this.data.vertical || { layer_height_m: 0.25 };
    const hLayer = v.layer_height_m / this.res;
    const layerColors = [0x3b82f6, 0x22c55e, 0xf59e0b, 0xa855f7];
    const layerHex = ['#3b82f6', '#22c55e', '#f59e0b', '#a855f7'];
    this.deliveryMarkers = [];
    for (const d of this.data.deliveries || []) {
      const col = layerColors[d.layer - 1] || 0x64748b;
      const [dx, dy] = d.dock_cell, [sx, sy] = d.shelf_cell;
      const dock = new THREE.Vector3(this.wx(dx), 0.10, this.wz(dy));
      const shelf = new THREE.Vector3(this.wx(sx), d.layer * hLayer, this.wz(sy));
      // 停靠点地面圆环
      const ring = new THREE.Mesh(
        new THREE.RingGeometry(0.28, 0.40, 24),
        new THREE.MeshBasicMaterial({ color: col, side: THREE.DoubleSide, transparent: true, opacity: 0.85 })
      );
      ring.rotation.x = -Math.PI / 2;
      ring.position.copy(dock);
      this.scene.add(ring);
      // 目标层格口小球
      const ball = new THREE.Mesh(
        new THREE.SphereGeometry(0.22, 16, 12),
        new THREE.MeshLambertMaterial({ color: col, emissive: col, emissiveIntensity: 0.25 })
      );
      ball.position.copy(shelf);
      this.scene.add(ball);
      // 举升投递方向虚线
      const geo = new THREE.BufferGeometry().setFromPoints([dock.clone().setY(0.2), shelf]);
      const line = new THREE.Line(geo, new THREE.LineDashedMaterial({
        color: col, dashSize: 0.22, gapSize: 0.14, transparent: true, opacity: 0.8
      }));
      line.computeLineDistances();
      this.scene.add(line);
      this._label(d.id + ' · L' + d.layer, shelf.x, shelf.y + 0.65, shelf.z,
                  layerHex[d.layer - 1] || '#334155', 2.2);
      this.deliveryMarkers.push({ ring, ball, line });
    }
  }

  _buildMarkers() {
    const [sx, sy] = this.cfg.start;
    const s = new THREE.Mesh(
      new THREE.CylinderGeometry(0.42, 0.42, 0.9, 24),
      new THREE.MeshLambertMaterial({ color: 0x2563eb })
    );
    s.position.set(this.wx(sx), 0.45, this.wz(sy));
    this.scene.add(s);
    this._label('起 · ' + this.cfg.start_label, this.wx(sx), 1.7, this.wz(sy), '#1d4ed8', 3.4);
    // 南侧 3 格主入口地面标识（膨胀后中心通道 x=9）
    const gate = (this.cfg.gates || [])[0];
    if (gate) {
      const gcx = (gate.x0 + gate.x1) / 2 + 0.5;
      const gcy = (gate.y0 + gate.y1) / 2 + 0.5;
      const pad = new THREE.Mesh(
        new THREE.BoxGeometry(gate.x1 - gate.x0 + 0.8, 0.06, 0.6),
        new THREE.MeshLambertMaterial({ color: 0x60a5fa })
      );
      pad.position.set(gcx, 0.06, this.wz(gcy));
      this.scene.add(pad);
      this._label('入口(3格)', gcx, 1.2, this.wz(gcy) + 0.6, '#1d4ed8', 3.2);
    }
  }

  _buildPath() {
    const deliveries = this.data.deliveries || [];
    if (!deliveries.length) return;
    const layerColors = [0x3b82f6, 0x22c55e, 0xf59e0b, 0xa855f7];
    const geo = new THREE.CylinderGeometry(0.05, 0.05, 1, 8);
    for (const d of deliveries) {
      const mat = new THREE.MeshLambertMaterial({ color: layerColors[d.layer - 1] || 0x7c5cff });
      for (let i = 1; i < d.path.length; i++) {
        const a = new THREE.Vector3(this.wx(d.path[i - 1][0]), 0.11, this.wz(d.path[i - 1][1]));
        const b = new THREE.Vector3(this.wx(d.path[i][0]), 0.11, this.wz(d.path[i][1]));
        const dir = b.clone().sub(a);
        const len = dir.length();
        if (len < 1e-6) continue;
        const seg = new THREE.Mesh(geo, mat);
        seg.scale.set(1, len, 1);
        seg.position.copy(a.clone().add(b).multiplyScalar(0.5));
        seg.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
        this.scene.add(seg);
      }
    }
  }

  _qrTexture() {
    const cv = document.createElement('canvas');
    cv.width = cv.height = 128;
    const ctx = cv.getContext('2d');
    ctx.fillStyle = '#fff'; ctx.fillRect(0, 0, 128, 128);
    ctx.fillStyle = '#111';
    for (let r = 0; r < 13; r++)
      for (let c = 0; c < 13; c++) {
        const corner = (r < 4 && c < 4) || (r < 4 && c > 8) || (r > 8 && c < 4);
        const black = corner ? (r !== 0 && r !== 3 && c !== 0 && c !== 3)
          : ((r * 7 + c * 11 + r * c) % 3 === 0);
        if (black) ctx.fillRect(12 + c * 8, 12 + r * 8, 8, 8);
      }
    return new THREE.CanvasTexture(cv);
  }

  /* 按 agv_params.csv + 爱给网 4848948 组合件 1:1 建模
   * 世界 1 单位 = resolution_m = 0.10 m = 100 mm：
   *   总高 120、轮距 160（轮心 Z=±0.80）、轮径 60（r=0.30）、包络半径 92.5≤100
   *   上箱体 142.64×112.39×60（Y=0.60~1.20，圆弧车头朝 +X），轮组 Y=0~0.60
   */
  _bodyShape(scale = 1) {
    const hw = 0.56195 * scale;          // 半宽 112.39/2 mm
    const rear = -0.7132 * scale;        // 车尾 -142.64/2 mm
    const arcX = 0.7132 * scale - hw;    // 前半圆圆心，车头最前 +0.7132
    const s = new THREE.Shape();
    s.moveTo(rear, -hw);
    s.lineTo(arcX, -hw);
    s.absarc(arcX, 0, hw, -Math.PI / 2, Math.PI / 2, false);
    s.lineTo(rear, hw);
    s.lineTo(rear, -hw);
    return { shape: s, arcX, hw };
  }

  _buildAgv() {
    this.agv = new THREE.Group();
    const arc = this._bodyShape(1);
    const dark = new THREE.MeshLambertMaterial({ color: 0x334155 });
    const rubber = new THREE.MeshLambertMaterial({ color: 0x111827 });
    const silver = new THREE.MeshLambertMaterial({ color: 0xcbd5e1 });

    // 地面投影（包络半径 0.925 世界单位）
    const shadow = new THREE.Mesh(
      new THREE.CircleGeometry(0.93, 28),
      new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity: 0.16 })
    );
    shadow.rotation.x = -Math.PI / 2;
    shadow.position.y = 0.065;
    this.agv.add(shadow);

    // ---- 下半程：外露驱动轮组 Y=0~0.60 ----
    this.wheels = [];
    for (const wz of [-0.80, 0.80]) {
      // 轮架（连接车身侧板与驱动轮）
      const bracket = new THREE.Mesh(new THREE.BoxGeometry(0.40, 0.30, 0.22), dark);
      bracket.position.set(0, 0.45, wz > 0 ? 0.69 : -0.69);
      this.agv.add(bracket);

      const hub = new THREE.Group();
      hub.position.set(0, 0.30, wz);
      const tire = new THREE.Mesh(new THREE.CylinderGeometry(0.30, 0.30, 0.15, 24), rubber);
      tire.rotation.x = Math.PI / 2;   // 轮轴沿 Z
      hub.add(tire);
      const hubcap = new THREE.Mesh(
        new THREE.CylinderGeometry(0.16, 0.16, 0.16, 16), silver);
      hubcap.rotation.x = Math.PI / 2;
      hub.add(hubcap);
      this.agv.add(hub);
      this.wheels.push(hub);
    }
    // 前万向轮 Ø30×10（X=0.55，接地点 Y=0）
    const caster = new THREE.Mesh(new THREE.CylinderGeometry(0.15, 0.15, 0.10, 16), rubber);
    caster.rotation.x = Math.PI / 2;
    caster.position.set(0.55, 0.15, 0);
    this.agv.add(caster);
    const casterFork = new THREE.Mesh(new THREE.BoxGeometry(0.10, 0.32, 0.14), dark);
    casterFork.position.set(0.55, 0.42, 0);
    this.agv.add(casterFork);

    // ---- 上半程：爱给网 4848948 圆弧车头载货箱体 Y=0.60~1.20 ----
    const extrude = (sh, depth, y0, mat) => {
      const g = new THREE.ExtrudeGeometry(sh, { depth, bevelEnabled: false, curveSegments: 24 });
      g.rotateX(-Math.PI / 2);         // 挤出方向 +Z -> +Y
      const m = new THREE.Mesh(g, mat);
      m.position.y = y0;
      return m;
    };
    // 底盘托板
    this.agv.add(extrude(arc.shape, 0.12, 0.60, dark));
    // 载货内箱（浅橙包裹色，略内缩）
    this.agv.add(extrude(this._bodyShape(0.90).shape, 0.42, 0.72,
      new THREE.MeshLambertMaterial({ color: 0xe8a969 })));
    // 顶部围栏压框
    this.agv.add(extrude(arc.shape, 0.06, 1.14, dark));

    // 格栅围栏竖栏（两侧 + 圆弧前脸）
    for (const x of [-0.62, -0.36, -0.10, 0.16]) {
      for (const z of [-0.562, 0.562]) {
        const bar = new THREE.Mesh(new THREE.BoxGeometry(0.045, 0.48, 0.045), dark);
        bar.position.set(x, 0.94, z);
        this.agv.add(bar);
      }
    }
    for (const a of [-0.85, -0.42, 0, 0.42, 0.85]) {
      const bar = new THREE.Mesh(new THREE.BoxGeometry(0.045, 0.48, 0.045), dark);
      bar.position.set(arc.arcX + 0.562 * Math.cos(a), 0.94, 0.562 * Math.sin(a));
      this.agv.add(bar);
    }

    // 车头黄色防撞条（贴合圆弧前脸）
    const bumper = new THREE.Mesh(
      new THREE.CylinderGeometry(0.575, 0.575, 0.10, 24, 1, true, 0, Math.PI),
      new THREE.MeshLambertMaterial({ color: 0xf59e0b, side: THREE.DoubleSide })
    );
    bumper.position.set(arc.arcX, 0.66, 0);
    this.agv.add(bumper);

    // 车头激光雷达 Ø24×18 + 状态灯
    const lidarBox = new THREE.Mesh(new THREE.CylinderGeometry(0.12, 0.12, 0.18, 16),
      new THREE.MeshLambertMaterial({ color: 0x1e293b }));
    lidarBox.position.set(0.56, 0.87, 0);
    this.agv.add(lidarBox);
    const lamp = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.08, 0.22),
      new THREE.MeshLambertMaterial({ color: 0x22c55e, emissive: 0x14532d }));
    lamp.position.set(0.66, 1.02, 0);
    this.agv.add(lamp);

    // 顶部二维码识别板
    const qr = new THREE.Mesh(
      new THREE.PlaneGeometry(0.34, 0.34),
      new THREE.MeshBasicMaterial({ map: this._qrTexture() })
    );
    qr.rotation.x = -Math.PI / 2;
    qr.position.set(-0.18, 1.205, 0);
    this.agv.add(qr);

    // 虚拟激光雷达扇面（对应 B 的 9 射线 / ±60° 传感器）
    this.lidar = new THREE.Group();
    const fan = new THREE.Mesh(
      new THREE.CircleGeometry(1.1, 20, -Math.PI / 3, 2 * Math.PI / 3),
      new THREE.MeshBasicMaterial({
        color: 0x38bdf8, transparent: true, opacity: 0.22,
        side: THREE.DoubleSide, depthWrite: false
      })
    );
    fan.rotation.set(-Math.PI / 2, 0, 0);
    fan.position.y = 0.07;
    this.lidar.add(fan);
    this.agv.add(this.lidar);
    this.lidar.visible = false;

    // 分层投递举升机构（高度维调度抽象，随 lift_z_m 升降包裹到对应货架层）
    this.liftGroup = new THREE.Group();
    this.liftShaft = new THREE.Mesh(
      new THREE.CylinderGeometry(0.05, 0.05, 1, 10), silver);
    this.liftGroup.add(this.liftShaft);
    this.parcel = new THREE.Mesh(
      new THREE.BoxGeometry(0.38, 0.28, 0.38),
      new THREE.MeshLambertMaterial({ color: 0xe8a969 }));
    this.liftGroup.add(this.parcel);
    this.liftGroup.visible = false;
    this.agv.add(this.liftGroup);

    this.scene.add(this.agv);
  }

  _buildTrail() {
    const n = this.data.track.length;
    this.trailPos = new Float32Array(n * 3);
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(this.trailPos, 3));
    geo.setDrawRange(0, 0);
    this.trail = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: 0x06b6d4 }));
    this.scene.add(this.trail);
    this._trailCount = 0;
  }

  setTrail(frames) {
    const k = Math.min(frames, this.data.track.length);
    if (k === this._trailCount) return;
    for (let i = this._trailCount; i < k; i++) {
      const t = this.data.track[i];
      this.trailPos[i * 3] = t[1] / this.res;
      this.trailPos[i * 3 + 1] = 0.14;
      this.trailPos[i * 3 + 2] = -t[2] / this.res;
    }
    this.trail.geometry.attributes.position.needsUpdate = true;
    this.trail.geometry.setDrawRange(0, k);
    this._trailCount = k;
  }

  /* 更新 AGV 位姿（米 + 弧度）；left/right 为左右轮速，lift_z_m 为举升高度(m) */
  setPose(x_m, y_m, theta, left_mps = 0, right_mps = 0, dt = 0, lift_z_m = 0) {
    this.agv.position.set(x_m / this.res, 0, -y_m / this.res);
    this.agv.rotation.y = theta;
    // 2 个 Ø60 驱动轮（半径 0.30 世界单位 = 0.03 m），左右轮速分别驱动
    this.wheels[0].rotation.z -= (left_mps * dt) / 0.30;
    this.wheels[1].rotation.z -= (right_mps * dt) / 0.30;
    if (lift_z_m > 0.01) {
      this.liftGroup.visible = true;
      const wy = lift_z_m / this.res;
      const h = Math.max(0.05, wy - 1.0);
      this.liftShaft.scale.y = h;
      this.liftShaft.position.y = 1.0 + h / 2;
      this.parcel.position.y = wy + 0.14;
    } else {
      this.liftGroup.visible = false;
    }
    if (this.follow) this._applyCamera();
  }

  setLidarVisible(v) { this.lidar.visible = !!v; }
  setFollow(v) { this.follow = !!v; this._applyCamera(); }

  setCamera(mode) {
    this.camMode = mode;
    this._applyCamera();
  }

  _applyCamera() {
    const cx = this.follow ? this.agv.position.x : this.n / 2;
    const cz = this.follow ? this.agv.position.z : -this.n / 2;
    if (this.camMode === 'top') {
      this.cam.position.set(cx, 30, cz + 0.01);
    } else {
      // 斜俯视：从南侧向四层货架室内看
      this.cam.position.set(cx + 4, 22, cz + 18);
    }
    this.cam.lookAt(cx, 1.5, cz);
  }

  resize() {
    const w = this.container.clientWidth || 900;
    const h = this.container.clientHeight || 620;
    this.cam.aspect = w / h;
    this.cam.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  render() { this.renderer.render(this.scene, this.cam); }
}

window.CampusScene3D = CampusScene3D;
