// 렌더링 품질 공용 모듈 (공장용·식당용 공통)
//  - 환경광(PMREM RoomEnvironment) + ACES 톤매핑 → 금속·도장면 반사가 살아남
//  - CAD 부품 이름(glTF 노드 = build123d 라벨)으로 표면 마감 지정 (알루미늄 아노다이징, 연마강, 고무, 도장 …)
//  - 외곽선(EdgesGeometry, 30°) 옵션, 로봇 추종 고해상도 그림자, 피니언 회전 연동
import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

// 이름 규칙 → 마감 (위에서부터 첫 일치). m = metalness, r = roughness, e = 발광 세기
const FINISH = [
  [/lens/, { m: 0.0, r: 0.04, env: 2.0 }],
  [/status_light_(green)/, { m: 0.0, r: 0.25, e: 0.9 }],
  [/status_light_(yellow|red)/, { m: 0.0, r: 0.3, e: 0.06 }],
  [/light_strip/, { m: 0.0, r: 0.3, e: 0.8 }],
  [/tire/, { m: 0.0, r: 0.92 }],
  [/bellows/, { m: 0.0, r: 0.95 }],
  [/(stop_low|stop_high|finger_pad|pad|uhmw|nose_bar|belt|chain|strap_wrap|mast_strap)/, { m: 0.05, r: 0.72 }],
  [/(endcap|seals)/, { m: 0.08, r: 0.42 }],
  [/nipple/, { m: 0.88, r: 0.24 }],
  [/fasteners|_bolts/, { m: 0.72, r: 0.34 }],
  [/la_stage(1|2)_tube/, { m: 0.95, r: 0.16 }],
  [/la_stage[01]_collar/, { m: 0.55, r: 0.35 }],
  [/(la_stage0_tube|lm_fixed_post|lm_fixed_rib|visor_guard)/, { m: 0.78, r: 0.32 }],
  [/(la_turret|la_gearbox|la_base_plate|la_top_plate|lm_base_plate|lm_top_plate|lm_hframe|lm_mid_mast|lm_hood|saddle|portal_inner)/, { m: 0.75, r: 0.38 }],
  [/(la_ball_screw|la_stage1_nut|lm_ball_screw|lm_ball_nut|lm_nut_collar|lm_rail1|lm_rail2|lm_carriage2|lm_sync_roller|lm_roller_pin|lm_sheave_clevis|lm_strap_anchor)/, { m: 0.92, r: 0.20 }],
  [/(lm_block1|lm_block2)/, { m: 0.88, r: 0.24 }],
  [/(camera_post|camera_crossbeam|camera_brace|camera_mast|camera_arm|knee_brace|side_guide|slider_bed|tray_side_guide|pusher_linear_module)/, { m: 0.85, r: 0.34 }],
  [/(servo|motor|rgbd_camera|gearhead|lidar|io_box|ebox|sensor|slip_ring|estop|cable)/, { m: 0.35, r: 0.42 }],
  [/(gear|pinion|screw|shaft|pin_|axle|rail|ext_block|passive_block|carriage|coupling|nut|roller|hub|drum|idler|pulley|bearing|track_|clevis|cross_)/, { m: 0.92, r: 0.26 }],
  [/rim/, { m: 0.9, r: 0.22 }],
  [/slewing/, { m: 0.55, r: 0.32 }],
  [/(arm_A|arm_B|cross_tube|pinion_guard|fence|lip_plate)/, { m: 0.15, r: 0.38 }],     // 분체도장
  [/(plate|turntable|deck|bracket|gusset|foot|frame|conv_)/, { m: 0.75, r: 0.42 }],    // 알루미늄·강판 가공면
  [/ROVERX/, { m: 0.25, r: 0.48 }],
];
const DEFAULT = { m: 0.3, r: 0.5 };

export function setupQuality(renderer, scene, sun, { hemi } = {}) {
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.05;
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  const pm = new THREE.PMREMGenerator(renderer);
  const env = pm.fromScene(new RoomEnvironment(renderer), 0.04).texture;
  scene.environment = env;
  if (hemi) hemi.intensity *= 0.55;                 // 환경광이 들어오므로 반구광 감소
  sun.intensity *= 1.15;
  sun.shadow.mapSize.set(4096, 4096);
  sun.shadow.bias = -0.0002; sun.shadow.normalBias = 0.012;
  sun.shadow.radius = 3;
  if (!sun.target.parent) scene.add(sun.target);
  const off = sun.position.clone();                 // 태양 방향 유지, 로봇 주변 ±5 m 만 고해상도 그림자
  Object.assign(sun.shadow.camera, { left: -5, right: 5, top: 5, bottom: -5, near: 0.5, far: 40 });
  sun.shadow.camera.updateProjectionMatrix();
  const Q = {
    edges: true,
    follow(p) { sun.target.position.set(p.x, 0, p.z); sun.position.copy(off).add(sun.target.position); },
    setEdges(on) { Q.edges = on; for (const l of EDGE_LINES) l.visible = on; },
  };
  return Q;
}

const EDGE_LINES = [];
const EDGE_MAT = new THREE.LineBasicMaterial({ color: 0x0b0d10, transparent: true, opacity: 0.32, depthWrite: false });
const MAT_CACHE = new Map();

function finishFor(name) {
  for (const [re, f] of FINISH) if (re.test(name)) return f;
  return DEFAULT;
}

// GLB 장면(복제 전 원본)에 마감·외곽선 적용 + 같은 재질끼리 형상 병합(드로콜 절감).
// keep: 따로 움직여야 하는 부품 이름(예: 피니언)은 병합하지 않음
export function finishModel(root, { edges = true, edgeAngle = 30, keep = [] } = {}) {
  root.updateMatrixWorld(true);
  const inv = root.matrixWorld.clone().invert();
  const byMat = new Map(), edgeGeos = [], drop = [];
  root.traverse(o => {
    if (!o.isMesh) return;
    o.castShadow = o.receiveShadow = true;
    const nm = o.name || (o.parent && o.parent.name) || '';
    const f = finishFor(nm);
    const col = o.material.color.getHex();
    const key = `${col}|${f.m}|${f.r}|${f.e || 0}|${f.env || 1}`;
    let m = MAT_CACHE.get(key);
    if (!m) {
      m = new THREE.MeshStandardMaterial({ color: col, metalness: f.m, roughness: f.r, envMapIntensity: f.env || 1.0 });
      if (f.e) { m.emissive = new THREE.Color(col); m.emissiveIntensity = f.e; }
      MAT_CACHE.set(key, m);
    }
    o.material = m;
    const isKeep = keep.some(k => nm === k || (o.parent && o.parent.name === k));
    if (isKeep) {
      if (edges) { const l = new THREE.LineSegments(new THREE.EdgesGeometry(o.geometry, edgeAngle), EDGE_MAT); l.userData.edge = true; o.add(l); }
      return;
    }
    const mtx = inv.clone().multiply(o.matrixWorld);
    const g = o.geometry.clone().applyMatrix4(mtx);
    for (const a of Object.keys(g.attributes)) if (a !== 'position' && a !== 'normal') g.deleteAttribute(a);
    if (!g.index) g.setIndex([...Array(g.attributes.position.count).keys()]);
    if (!byMat.has(m)) byMat.set(m, []);
    byMat.get(m).push(g);
    if (edges) edgeGeos.push(new THREE.EdgesGeometry(o.geometry, edgeAngle).applyMatrix4(mtx));
    drop.push(o);
  });
  for (const o of drop) {                     // 원본 메시 제거 (자식이 있으면 그룹으로 남김)
    if (o.children.length) { const gr = new THREE.Group(); gr.name = o.name; gr.position.copy(o.position); gr.quaternion.copy(o.quaternion); gr.scale.copy(o.scale); o.parent.add(gr); [...o.children].forEach(c => gr.add(c)); }
    o.parent.remove(o);
  }
  for (const [m, geos] of byMat) {
    const mg = mergeGeometries(geos, false);
    const mesh = new THREE.Mesh(mg, m); mesh.castShadow = mesh.receiveShadow = true;
    root.add(mesh);
  }
  if (edges && edgeGeos.length) {
    const l = new THREE.LineSegments(mergeGeometries(edgeGeos, false), EDGE_MAT);
    l.userData.edge = true; l.raycast = () => {};
    root.add(l);
  }
  return root;
}

// 복제본 안의 외곽선을 토글 목록에 등록
export function registerEdges(obj) {
  obj.traverse(o => { if (o.isLineSegments && o.userData.edge) EDGE_LINES.push(o); });
}

// 피니언: 메시 중심에 피벗을 만들어 링기어 회전에 맞춰 역회전 (glTF 자식 노드는 CAD Z-up 좌표 → 피벗 로컬 Z축 회전)
export function makeGearPivot(root, name) {
  const obj = root.getObjectByName(name);
  if (!obj) return null;
  let mesh = obj.isMesh ? obj : null;
  obj.traverse(o => { if (!mesh && o.isMesh) mesh = o; });
  if (!mesh) return null;
  mesh.geometry.computeBoundingBox();
  const c = new THREE.Vector3(); mesh.geometry.boundingBox.getCenter(c);
  for (let o = mesh; o !== obj.parent; o = o.parent) { o.updateMatrix(); c.applyMatrix4(o.matrix); }
  c.z = obj.position.z;                                  // 부모(Z-up) 좌표에서 수평 중심만
  const pivot = new THREE.Group(); pivot.position.copy(c);
  obj.parent.add(pivot);
  obj.position.sub(c); pivot.add(obj);
  return pivot;            // pivot.rotation.z = 피니언 각
}

// 분해도(exploded view)용: 부품별 개별 Mesh·Material을 병합하지 않고 보존하여 방사·축방향 분리와 클릭 하이라이트 지원
export function finishModelExploded(root, { edges = true, edgeAngle = 30 } = {}) {
  root.updateMatrixWorld(true);
  const top = root.children.length === 1 && !root.children[0].isMesh && root.children[0].children.length ? root.children[0] : root;
  const parts = [];
  for (const partObj of [...top.children]) {
    const partName = partObj.name || 'part';
    const meshes = [];
    const box = new THREE.Box3();
    partObj.traverse(o => {
      if (!o.isMesh) return;
      o.castShadow = o.receiveShadow = true;
      o.userData.partName = partName;
      const nm = o.name || partName;
      const f = finishFor(nm);
      const col = o.material.color.getHex();
      const mat = new THREE.MeshStandardMaterial({ color: col, metalness: f.m, roughness: f.r, envMapIntensity: f.env || 1.0 });
      if (f.e) { mat.emissive = new THREE.Color(col); mat.emissiveIntensity = f.e; }
      o.userData.origColor = col;
      o.userData.origEmissive = mat.emissive.getHex();
      o.userData.origEmissiveInt = mat.emissiveIntensity;
      o.userData.origMat = mat;
      o.material = mat;
      if (edges) {
        const l = new THREE.LineSegments(new THREE.EdgesGeometry(o.geometry, edgeAngle), EDGE_MAT);
        l.userData.edge = true; l.raycast = () => {};
        o.add(l);
        EDGE_LINES.push(l);
      }
      meshes.push(o);
      box.expandByObject(o);
    });
    const center = new THREE.Vector3();
    if (!box.isEmpty()) box.getCenter(center);
    parts.push({ name: partName, obj: partObj, meshes, basePos: partObj.position.clone(), center });
  }
  return parts;
}
