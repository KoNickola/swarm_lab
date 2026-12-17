import {
  forwardRef,
  useEffect,
  useImperativeHandle,
  useLayoutEffect,
  useMemo,
  useRef,
  useState,
} from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { ARENA_VIEW_MARGIN, DEFAULT_ARENA_LIMITS, inArena, screenToNdc, toFallbackWorld } from "./coordinates";
import { readSceneTheme, type SceneTheme } from "./sceneTheme";
import type {
  InitialPosePreset,
  Layers,
  MotionTarget,
  Point,
  RigidBody,
} from "./types";

interface Props {
  bodies: RigidBody[];
  pointMasses?: boolean;
  selectedId: string;
  view: "2d" | "3d";
  layers: Layers;
  edges: [string, string][];
  target: MotionTarget | null;
  preset?: InitialPosePreset;
  pickMode: boolean;
  arenaLimits?: Point;
  /** The initial view scale is independent of physical field visibility. */
  showArena: boolean;
  positionLimits?: number | Point;
  /** Replay can frame samples beyond the field without enlarging the field. */
  fitLimits?: Point;
  staticObstacles?: { x: number; y: number; radius_m: number }[];
  onSelect: (id: string) => void;
  onTarget: (x: number, y: number) => void;
  dragContext?: string;
  onDragBody?: (id: string, point: Point) => Promise<boolean>;
}
export interface MapHandle {
  fit: () => void;
  zoom: (factor: number) => void;
}

function disposeGroup(group: THREE.Object3D) {
  group.traverse((object) => {
    const mesh = object as THREE.Mesh;
    mesh.geometry?.dispose();
    if (Array.isArray(mesh.material)) mesh.material.forEach((m) => m.dispose());
    else mesh.material?.dispose();
  });
  group.clear();
}
function line(
  points: THREE.Vector3[],
  color: string | number,
  dashed = false,
  opacity = 1,
) {
  const geometry = new THREE.BufferGeometry().setFromPoints(points);
  const material = dashed
    ? new THREE.LineDashedMaterial({
        color,
        dashSize: 0.055,
        gapSize: 0.045,
        transparent: true,
        opacity,
      })
    : new THREE.LineBasicMaterial({ color, transparent: true, opacity });
  const result = new THREE.Line(geometry, material);
  if (dashed) result.computeLineDistances();
  return result;
}
function ring(
  x: number,
  y: number,
  radius: number,
  color: string,
  dashed = false,
) {
  const points = Array.from(
    { length: 65 },
    (_, i) =>
      new THREE.Vector3(
        x + Math.cos((i * Math.PI) / 32) * radius,
        y + Math.sin((i * Math.PI) / 32) * radius,
        0.025,
      ),
  );
  return line(points, color, dashed, dashed ? 0.45 : 0.9);
}
// Marker dimensions are visual only, independent of the collision radius.
const pointRadius = 0.095;
const selectionRadius = 0.15;

function pointMass(body: RigidBody, selected: boolean, view: Props["view"]) {
  const group = new THREE.Group();
  group.position.set(body.x, body.y, body.z);
  const spatial = view === "3d";
  const marker = spatial
    ? new THREE.Mesh(new THREE.SphereGeometry(pointRadius, 32, 20),
        new THREE.MeshStandardMaterial({ color: body.color, roughness: 0.55 }))
    : new THREE.Mesh(new THREE.CircleGeometry(pointRadius, 48),
        new THREE.MeshBasicMaterial({ color: body.color }));
  marker.position.z = spatial ? pointRadius : 0.04;
  marker.userData.vehicleId = body.id;
  group.add(marker);
  if (selected) group.add(ring(0, 0, selectionRadius, body.color));
  return group;
}

const chassis = new THREE.Shape([
  new THREE.Vector2(-0.115, -0.06), new THREE.Vector2(-0.1, -0.08),
  new THREE.Vector2(0.085, -0.08), new THREE.Vector2(0.115, -0.052),
  new THREE.Vector2(0.115, 0.052), new THREE.Vector2(0.085, 0.08),
  new THREE.Vector2(-0.1, 0.08), new THREE.Vector2(-0.115, 0.06),
]);
chassis.closePath();

function robot(body: RigidBody, selected: boolean, palette: SceneTheme, view: Props["view"]) {
  const group = new THREE.Group();
  group.position.set(body.x, body.y, body.z);
  group.rotation.z = body.yaw;
  const spatial = view === "3d";
  if (spatial) group.scale.setScalar(0.72);
  const hull = new THREE.Mesh(
    spatial
      ? new THREE.ExtrudeGeometry(chassis, { depth: 0.038, bevelEnabled: false })
      : new THREE.BoxGeometry(0.23, 0.16, 0.075),
    new THREE.MeshStandardMaterial({
      color: body.color,
      roughness: 0.6,
      metalness: 0.25,
    }),
  );
  hull.position.z = spatial ? 0.026 : 0.035;
  hull.userData.vehicleId = body.id;
  group.add(hull);
  for (const x of [-0.073, 0.073])
    for (const y of [-0.092, 0.092]) {
      const wheel = new THREE.Mesh(
        spatial ? new THREE.CylinderGeometry(0.035, 0.035, 0.032, 12)
          : new THREE.BoxGeometry(0.055, 0.035, 0.06),
        new THREE.MeshStandardMaterial({
          color: palette.wheel,
          roughness: 0.9,
        }),
      );
      wheel.position.set(x, y, spatial ? 0.035 : 0.02);
      wheel.userData.vehicleId = body.id;
      group.add(wheel);
    }
  const sensor = new THREE.Mesh(
    new THREE.BoxGeometry(0.075, 0.07, spatial ? 0.022 : 0.04),
    new THREE.MeshStandardMaterial({ color: palette.sensor, roughness: 0.45 }),
  );
  sensor.position.set(-0.02, 0, spatial ? 0.075 : 0.09);
  sensor.userData.vehicleId = body.id;
  group.add(sensor);
  const arrowShape = new THREE.Shape();
  arrowShape.moveTo(0.2, 0);
  arrowShape.lineTo(0.145, 0.035);
  arrowShape.lineTo(0.145, -0.035);
  arrowShape.closePath();
  const arrow = new THREE.Mesh(
    new THREE.ShapeGeometry(arrowShape),
    new THREE.MeshBasicMaterial({ color: body.color, side: THREE.DoubleSide }),
  );
  arrow.position.z = 0.035;
  group.add(arrow);
  if (selected) group.add(ring(0, 0, 0.22, body.color));
  return group;
}

function positionLabels(props: Props, labels: Map<string, HTMLButtonElement>,
  camera: THREE.Camera, element: HTMLElement) {
  if (!labels.size) return;
  const { clientWidth: width, clientHeight: height } = element;
  const point = new THREE.Vector3();
  const screenUp = new THREE.Vector3().setFromMatrixColumn(camera.matrixWorld, 1);
  const occupied: { left: number; right: number; top: number; bottom: number }[] = [];
  const positions = props.bodies.flatMap((body) => {
    const label = labels.get(body.id);
    if (!label) return [];
    const spatial = props.view === "3d";
    const offset = props.pointMasses ? (spatial ? pointRadius : 0.04) : (spatial ? 0.09 : 0.16);
    point.set(body.x, body.y, body.z + offset).project(camera);
    // Project the marker radius to keep labels clear at any zoom level.
    let clearance = 0;
    if (props.pointMasses) {
      const radius = body.id === props.selectedId ? selectionRadius : pointRadius;
      const edge = new THREE.Vector3(body.x, body.y, body.z + offset)
        .addScaledVector(screenUp, radius).project(camera);
      clearance = Math.abs(edge.y - point.y) * height / 2;
    }
    return [{
      label, clearance, width: label.offsetWidth, height: label.offsetHeight,
      x: ((point.x + 1) * width) / 2, y: ((1 - point.y) * height) / 2,
      visible: Math.abs(point.x) <= 1 && Math.abs(point.y) <= 1 && Math.abs(point.z) <= 1,
      priority: body.id === props.selectedId ? 2 : Number(label === document.activeElement),
    }];
  }).sort((a, b) => b.priority - a.priority);

  // Stagger nearby labels and reserve space for the selected and focused labels first.
  for (const position of positions) {
    const { label, x, y, width: labelWidth, height: labelHeight } = position;
    const center = Math.max(labelWidth / 2, Math.min(width - labelWidth / 2, x));
    const left = center - labelWidth / 2;
    const right = center + labelWidth / 2;
    const step = labelHeight + 3;
    const anchor = y - 5 - position.clearance;
    const below = y + position.clearance;
    const bottom = position.visible ? [anchor, anchor - step, anchor - 2 * step, below + step, below + 2 * step]
      .find((candidate) => candidate <= height && candidate >= labelHeight && occupied.every((rect) =>
        right + 2 <= rect.left || left >= rect.right + 2
        || candidate + 2 <= rect.top || candidate - labelHeight >= rect.bottom + 2,
      )) : undefined;
    label.style.visibility = bottom === undefined ? "hidden" : "visible";
    if (bottom === undefined) continue;
    occupied.push({ left, right, top: bottom - labelHeight, bottom });
    label.style.left = `${center}px`;
    label.style.top = `${bottom}px`;
  }
}

const coordinateAxes = [
  { name: "X", direction: new THREE.Vector3(1, 0, 0), colour: "axisX", length: 1.05 },
  { name: "Y", direction: new THREE.Vector3(0, 1, 0), colour: "axisY", length: 1.05 },
  { name: "Z", direction: new THREE.Vector3(0, 0, 1), colour: "axisZ", length: 0.85 },
] as const;
const planarAxes = coordinateAxes.slice(0, 2);

const MapView = forwardRef<MapHandle, Props>(function MapView(props, ref) {
  const palette = useMemo(readSceneTheme, []);
  const { x: xLimit, y: yLimit } = props.arenaLimits ?? DEFAULT_ARENA_LIMITS;
  const fitX = Math.max(xLimit, props.fitLimits?.x ?? xLimit);
  const fitY = Math.max(yLimit, props.fitLimits?.y ?? yLimit);
  const mount = useRef<HTMLDivElement>(null);
  const labels = useRef(new Map<string, HTMLButtonElement>());
  const axisLabels = useRef(new Map<string, HTMLSpanElement>());
  const mapAxes = props.view === "3d" ? coordinateAxes : planarAxes;
  const current = useRef(props);
  current.current = props;
  const drag = useRef<{
    element: Element; id: string; pointer: number; startX: number; startY: number; offset: Point; moved: boolean;
    send: NonNullable<Props["onDragBody"]>;
  } | null>(null);
  const pendingDrag = useRef<{ gesture: NonNullable<typeof drag.current>; point: Point } | null>(null);
  const sendingDrag = useRef(false);

  const releaseDrag = () => {
    const active = drag.current;
    drag.current = null;
    if (active?.element.hasPointerCapture(active.pointer)) {
      active.element.releasePointerCapture(active.pointer);
    }
  };

  const cancelDrag = () => {
    pendingDrag.current = null;
    releaseDrag();
  };

  // Cancel the current gesture independently of the persistent leader-following setting.
  const dragEnabled = Boolean(props.onDragBody);
  useLayoutEffect(() => {
    if (!dragEnabled) return;
    const onVisibility = () => {
      if (document.hidden) cancelDrag();
    };
    const onKey = (event: KeyboardEvent) => {
      if (event.key === "Escape") cancelDrag();
    };
    window.addEventListener("blur", cancelDrag);
    window.addEventListener("pagehide", cancelDrag);
    window.addEventListener("keydown", onKey);
    document.addEventListener("visibilitychange", onVisibility);
    return () => {
      window.removeEventListener("blur", cancelDrag);
      window.removeEventListener("pagehide", cancelDrag);
      window.removeEventListener("keydown", onKey);
      document.removeEventListener("visibilitychange", onVisibility);
      cancelDrag();
    };
  }, [dragEnabled, props.dragContext, props.view]);

  const cancelPointer = (event: PointerEvent) => {
    if (drag.current?.pointer === event.pointerId) cancelDrag();
  };

  const discardFailedDrag = (gesture: NonNullable<typeof drag.current>) => {
    // A late failure must not release a newer gesture.
    if (drag.current === gesture) cancelDrag();
    else if (pendingDrag.current?.gesture === gesture) pendingDrag.current = null;
  };

  const beginDrag = (event: PointerEvent, id: string, point: Point, element: Element) => {
    const p = current.current;
    const body = p.bodies.find((item) => item.id === id);
    if (!p.onDragBody || p.pickMode || !body || drag.current || event.button !== 0
        || event.shiftKey || event.ctrlKey || event.metaKey || event.altKey) return false;
    drag.current = {
      element, id, pointer: event.pointerId, startX: event.clientX, startY: event.clientY, moved: false,
      offset: { x: body.x - point.x, y: body.y - point.y }, send: p.onDragBody,
    };
    p.onSelect(id);
    element.setPointerCapture(event.pointerId);
    return true;
  };

  const moveDrag = async (event: PointerEvent, point: Point) => {
    const active = drag.current;
    if (!active || active.pointer !== event.pointerId || !current.current.onDragBody) return;
    if (!active.moved && Math.hypot(event.clientX - active.startX, event.clientY - active.startY) < 3) return;
    active.moved = true;
    pendingDrag.current = { gesture: active, point: {
      x: point.x + active.offset.x,
      y: point.y + active.offset.y,
    } };
    if (sendingDrag.current) return;
    sendingDrag.current = true;
    try {
      // Send the latest pointer sample after each response to avoid queuing old positions.
      while (pendingDrag.current) {
        const next = pendingDrag.current;
        pendingDrag.current = null;
        const { gesture, point } = next;
        if (!await gesture.send(gesture.id, point)) discardFailedDrag(gesture);
      }
    } finally {
      sendingDrag.current = false;
    }
  };

  const endDrag = (event: PointerEvent) => {
    if (drag.current?.pointer !== event.pointerId) return false;
    releaseDrag();
    return true;
  };
  const controlsApi = useRef<MapHandle>({ fit: () => {}, zoom: () => {} });
  const [fallback, setFallback] = useState(false);
  useImperativeHandle(
    ref,
    () => ({
      fit: () => controlsApi.current.fit(),
      zoom: (factor) => controlsApi.current.zoom(factor),
    }),
    [],
  );

  useEffect(() => {
    const element = mount.current;
    if (!element) return;
    let renderer: THREE.WebGLRenderer;
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
    } catch {
      setFallback(true);
      return;
    }
    setFallback(false);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setClearColor(palette.background);
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.domElement.setAttribute("role", "img");
    renderer.domElement.setAttribute(
      "aria-label",
      "场地地图，支持选择刚体和地面目标",
    );
    element.appendChild(renderer.domElement);
    const scene = new THREE.Scene();
    const camera =
      props.view === "2d"
        ? new THREE.OrthographicCamera(-3, 3, 2.5, -2.5, 0.01, 100)
        : new THREE.PerspectiveCamera(43, 1, 0.01, 100);
    camera.up.set(0, props.view === "2d" ? 1 : 0, props.view === "2d" ? 0 : 1);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableRotate = props.view === "3d";
    controls.enableDamping = true;
    controls.dampingFactor = 0.12;
    const cameraScale = Math.max(fitX, fitY);
    const arenaScale = Math.max(xLimit, yLimit);
    controls.minDistance = 1.1 * cameraScale;
    controls.maxDistance = 6.5 * cameraScale;
    controls.minZoom = 0.6;
    controls.maxZoom = 5;
    controls.screenSpacePanning = props.view === "2d";
    // Left clicks remain available for ground picking; middle drag always pans.
    controls.mouseButtons.LEFT = props.pickMode
      ? undefined
      : props.view === "2d"
        ? THREE.MOUSE.PAN
        : THREE.MOUSE.ROTATE;
    controls.mouseButtons.MIDDLE = THREE.MOUSE.PAN;
    const fit = () => {
      controls.target.set(0, 0, 0);
      if (props.view === "2d") {
        camera.position.set(0, 0, 4 * cameraScale);
        (camera as THREE.OrthographicCamera).zoom = 1;
      } else
        camera.position.set(
          2.25 * cameraScale,
          -2.7 * cameraScale,
          2.6 * cameraScale,
        );
      camera.lookAt(0, 0, 0);
      camera.updateProjectionMatrix();
      controls.update();
    };
    controlsApi.current = {
      fit,
      zoom: (factor) => {
        if (camera instanceof THREE.OrthographicCamera)
          camera.zoom = THREE.MathUtils.clamp(camera.zoom * factor, 0.6, 5);
        else {
          const offset = camera.position
            .clone()
            .sub(controls.target)
            .multiplyScalar(1 / factor)
            .clampLength(1.1 * cameraScale, 6.5 * cameraScale);
          camera.position.copy(controls.target).add(offset);
        }
        camera.updateProjectionMatrix();
        controls.update();
      },
    };
    fit();
    scene.add(new THREE.HemisphereLight(palette.sky, palette.groundLight, 2.8));
    const light = new THREE.DirectionalLight(palette.sky, 2.2);
    light.position.set(-3, -2, 6);
    scene.add(light);
    if (props.showArena) {
      const floor = new THREE.Mesh(
        new THREE.PlaneGeometry(xLimit * 2, yLimit * 2),
        new THREE.MeshBasicMaterial({
          color: palette.floor,
          side: THREE.DoubleSide,
        }),
      );
      floor.position.z = -0.015;
      scene.add(floor);
      scene.add(
        line(
          [
            new THREE.Vector3(-xLimit, -yLimit, 0),
            new THREE.Vector3(xLimit, -yLimit, 0),
            new THREE.Vector3(xLimit, yLimit, 0),
            new THREE.Vector3(-xLimit, yLimit, 0),
            new THREE.Vector3(-xLimit, -yLimit, 0),
          ],
          palette.boundary,
          true,
        ),
      );
    }
    const grid = new THREE.GridHelper(
      arenaScale * 6,
      48,
      palette.gridMajor,
      palette.grid,
    );
    for (const material of Array.isArray(grid.material)
      ? grid.material
      : [grid.material]) {
      material.transparent = true;
      material.opacity = 0.32;
    }
    grid.rotation.x = Math.PI / 2;
    grid.position.z = -0.005;
    scene.add(grid);
    const axes = new THREE.Group();
    const axisTips = mapAxes.map(({ name, direction, colour, length }) => {
      const origin = new THREE.Vector3(0, 0, 0.008);
      const axisLimit = name === "X" ? xLimit : name === "Y" ? yLimit : arenaScale;
      const tip = origin.clone().addScaledVector(direction, axisLimit * length);
      const shaftStart = name === "Z" ? origin : origin.clone().addScaledVector(direction, -axisLimit * length);
      const headLength = arenaScale * 0.07;
      axes.add(line([shaftStart, tip.clone().addScaledVector(direction, -headLength / 2)], palette[colour]));
      const head = new THREE.Mesh(
        new THREE.ConeGeometry(arenaScale * 0.022, headLength, 10),
        new THREE.MeshBasicMaterial({ color: palette[colour] }),
      );
      head.position.copy(tip).addScaledVector(direction, -headLength / 2);
      head.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction);
      axes.add(head);
      return { name, tip };
    });
    scene.add(axes);
    const dynamic = new THREE.Group();
    scene.add(dynamic);
    const resize = () => {
      const width = element.clientWidth,
        height = element.clientHeight;
      if (!width || !height) return;
      renderer.setSize(width, height);
      const aspect = width / height;
      if (camera instanceof THREE.OrthographicCamera) {
        const half = Math.max(fitY, fitX / aspect) * ARENA_VIEW_MARGIN;
        camera.left = -half * aspect;
        camera.right = half * aspect;
        camera.top = half;
        camera.bottom = -half;
      } else camera.aspect = aspect;
      camera.updateProjectionMatrix();
    };
    const observer = new ResizeObserver(resize);
    observer.observe(element);
    resize();
    const ray = new THREE.Raycaster();
    const floorPlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
    const canvas = renderer.domElement;
    const setPointerRay = (event: PointerEvent) => {
      const ndc = screenToNdc(event.clientX, event.clientY, canvas.getBoundingClientRect());
      ray.setFromCamera(new THREE.Vector2(ndc.x, ndc.y), camera);
    };
    const pickBody = () => ray.intersectObjects(dynamic.children, true)
      .find((hit) => hit.object.userData.vehicleId)?.object.userData.vehicleId;
    let down = { x: 0, y: 0 };
    const onDown = (event: PointerEvent) => {
      down = { x: event.clientX, y: event.clientY };
      if (!current.current.onDragBody || current.current.pickMode) return;
      setPointerRay(event);
      const id = pickBody();
      const point = ray.ray.intersectPlane(floorPlane, new THREE.Vector3());
      if (id && point && beginDrag(event, id, point, canvas)) event.stopImmediatePropagation();
    };
    const onMove = (event: PointerEvent) => {
      if (drag.current?.pointer !== event.pointerId) return;
      setPointerRay(event);
      const point = ray.ray.intersectPlane(floorPlane, new THREE.Vector3());
      if (point) void moveDrag(event, point);
    };
    const onUp = (event: PointerEvent) => {
      onMove(event);
      if (endDrag(event)) return;
      if (
        event.button !== 0 ||
        event.shiftKey ||
        event.ctrlKey ||
        event.metaKey ||
        Math.hypot(event.clientX - down.x, event.clientY - down.y) > 5
      )
        return;
      setPointerRay(event);
      const picked = pickBody();
      if (picked) {
        current.current.onSelect(picked);
        return;
      }
      if (!current.current.pickMode) return;
      const hit = ray.ray.intersectPlane(
        floorPlane,
        new THREE.Vector3(),
      );
      if (hit && inArena(hit, current.current.positionLimits ?? { x: xLimit, y: yLimit }))
        current.current.onTarget(
          Number(hit.x.toFixed(2)),
          Number(hit.y.toFixed(2)),
        );
    };
    canvas.addEventListener("pointerdown", onDown, true);
    canvas.addEventListener("pointermove", onMove);
    canvas.addEventListener("pointerup", onUp);
    canvas.addEventListener("pointercancel", cancelPointer);
    canvas.addEventListener("lostpointercapture", cancelPointer);
    let last: Props | null = null;
    let frame = 0;
    const draw = () => {
      const p = current.current;
      if (last !== p) {
        axes.visible = p.layers.axes;
        disposeGroup(dynamic);
        if (p.layers.topology)
          for (const [a, b] of p.edges) {
            const first = p.bodies.find((body) => body.id === a)!;
            const second = p.bodies.find((body) => body.id === b)!;
            if (!first || !second) continue;
            dynamic.add(
              line(
                [
                  new THREE.Vector3(first.x, first.y, 0.035),
                  new THREE.Vector3(second.x, second.y, 0.035),
                ],
                palette.topology,
                true,
                0.65,
              ),
            );
          }
        if (p.layers.obstacles && p.staticObstacles === undefined)
          for (const [x, y, sx, sy] of [
            [-1.27, 1.25, 0.36, 0.3],
            [1.2, 1.12, 0.4, 0.32],
          ]) {
            const box = new THREE.Mesh(
              new THREE.BoxGeometry(sx, sy, 0.18),
              new THREE.MeshStandardMaterial({
                color: palette.obstacle,
                transparent: true,
                opacity: 0.38,
              }),
            );
            box.position.set(x, y, 0.09);
            dynamic.add(box);
            const outline = new THREE.LineSegments(
              new THREE.EdgesGeometry(box.geometry),
              new THREE.LineBasicMaterial({
                color: palette.obstacleEdge,
                transparent: true,
                opacity: 0.55,
              }),
            );
            outline.position.copy(box.position);
            dynamic.add(outline);
          }
        if (p.layers.obstacles && p.staticObstacles)
          for (const obstacle of p.staticObstacles) {
            const cylinder = new THREE.Mesh(
              new THREE.CylinderGeometry(
                obstacle.radius_m,
                obstacle.radius_m,
                0.12,
                32,
              ),
              new THREE.MeshStandardMaterial({
                color: palette.obstacle,
                transparent: true,
                opacity: 0.6,
              }),
            );
            cylinder.rotation.x = Math.PI / 2;
            cylinder.position.set(obstacle.x, obstacle.y, 0.06);
            dynamic.add(cylinder);
          }
        for (const body of p.bodies) {
          if (p.layers.trails && body.trail.length > 1)
            dynamic.add(
              line(
                body.trail.map(
                  (point) => new THREE.Vector3(point.x, point.y, 0.018),
                ),
                body.color,
                false,
                0.55,
              ),
            );
          const selected = body.id === p.selectedId;
          dynamic.add(p.pointMasses ? pointMass(body, selected, p.view) : robot(body, selected, palette, p.view));
        }
        if (p.preset)
          for (const position of p.preset.positions)
            dynamic.add(
              ring(position.x, position.y, 0.15, palette.preset, true),
            );
        if (p.target) {
          dynamic.add(ring(p.target.x, p.target.y, 0.12, palette.target));
          dynamic.add(
            line(
              [
                new THREE.Vector3(p.target.x - 0.17, p.target.y, 0.03),
                new THREE.Vector3(p.target.x + 0.17, p.target.y, 0.03),
              ],
              palette.target,
            ),
          );
          dynamic.add(
            line(
              [
                new THREE.Vector3(p.target.x, p.target.y - 0.17, 0.03),
                new THREE.Vector3(p.target.x, p.target.y + 0.17, 0.03),
              ],
              palette.target,
            ),
          );
          const from = p.bodies.find((body) => body.id === p.target!.vehicleId);
          if (from)
            dynamic.add(
              line(
                [
                  new THREE.Vector3(from.x, from.y, 0.03),
                  new THREE.Vector3(p.target.x, p.target.y, 0.03),
                ],
                palette.target,
                true,
                0.8,
              ),
            );
        }
        controls.mouseButtons.LEFT = p.pickMode
          ? undefined
          : p.view === "2d"
            ? THREE.MOUSE.PAN
            : THREE.MOUSE.ROTATE;
        last = p;
      }
      controls.update();
      renderer.render(scene, camera);
      positionLabels(p, labels.current, camera, element);
      if (p.layers.axes) {
        const width = element.clientWidth;
        const height = element.clientHeight;
        for (const { name, tip } of axisTips) {
          const label = axisLabels.current.get(name);
          if (!label) continue;
          const point = tip.clone().project(camera);
          label.style.visibility = [point.x, point.y, point.z].every((value) => Math.abs(value) <= 1)
            ? "visible" : "hidden";
          label.style.left = `${(point.x + 1) * width / 2}px`;
          label.style.top = `${(1 - point.y) * height / 2}px`;
        }
      }
      frame = requestAnimationFrame(draw);
    };
    frame = requestAnimationFrame(draw);
    return () => {
      cancelAnimationFrame(frame);
      observer.disconnect();
      controls.dispose();
      canvas.removeEventListener("pointerdown", onDown, true);
      canvas.removeEventListener("pointermove", onMove);
      canvas.removeEventListener("pointerup", onUp);
      canvas.removeEventListener("pointercancel", cancelPointer);
      canvas.removeEventListener("lostpointercapture", cancelPointer);
      cancelDrag();
      disposeGroup(scene);
      renderer.dispose();
      renderer.forceContextLoss();
      renderer.domElement.remove();
    };
  }, [props.view, props.showArena, palette, xLimit, yLimit, fitX, fitY, mapAxes]);

  const viewX = fitX * ARENA_VIEW_MARGIN;
  const viewY = fitY * ARENA_VIEW_MARGIN;
  const axisScale = Math.max(xLimit, yLimit);
  const fallbackPoint = (event: PointerEvent, map: SVGSVGElement) => toFallbackWorld(
    event.clientX, event.clientY, map.getBoundingClientRect(), { x: fitX, y: fitY },
  );

  return (
    <div
      className={`map-canvas ${props.pickMode ? "picking" : ""}`}
      data-testid="map-canvas"
    >
      <div ref={mount} className="three-mount" />
      {!fallback && props.layers.axes && (
        <div className="map-axis-labels" role="group" aria-label="地图坐标轴">
          {mapAxes.map(({ name }) => (
            <span key={name} className={`map-axis-label map-axis-label-${name.toLowerCase()}`}
              ref={(node) => {
                if (node) axisLabels.current.set(name, node);
                else axisLabels.current.delete(name);
              }}>{name}</span>
          ))}
        </div>
      )}
      {fallback ? (
        <>
          <span className="webgl-note">WebGL 不可用 · 二维兼容视图</span>
          <svg
            className="fallback-map"
            aria-label="场地二维兼容地图"
            viewBox={`${-viewX} ${-viewY} ${viewX * 2} ${viewY * 2}`}
            onPointerMove={(event) => {
              if (drag.current) void moveDrag(event.nativeEvent, fallbackPoint(event.nativeEvent, event.currentTarget));
            }}
            onPointerUp={(event) => {
              if (drag.current) void moveDrag(event.nativeEvent, fallbackPoint(event.nativeEvent, event.currentTarget));
              endDrag(event.nativeEvent);
            }}
            onPointerCancel={(event) => cancelPointer(event.nativeEvent)}
            onLostPointerCapture={(event) => cancelPointer(event.nativeEvent)}
            onClick={(event) => {
              if (!props.pickMode) return;
              const point = toFallbackWorld(
                event.clientX,
                event.clientY,
                event.currentTarget.getBoundingClientRect(),
                { x: fitX, y: fitY },
              );
              if (inArena(point, props.positionLimits ?? { x: xLimit, y: yLimit }))
                props.onTarget(
                  Number(point.x.toFixed(2)),
                  Number(point.y.toFixed(2)),
                );
            }}
          >
            <defs>
              <pattern
                id="grid"
                width="0.25"
                height="0.25"
                patternUnits="userSpaceOnUse"
              >
                <path
                  d="M .25 0 H0 V.25"
                  fill="none"
                  stroke="var(--color-map-grid)"
                  strokeWidth=".008"
                />
              </pattern>
            </defs>
            <rect
              x={-viewX}
              y={-viewY}
              width={viewX * 2}
              height={viewY * 2}
              fill="url(#grid)"
            />
            {props.showArena && (
              <rect
                x={-xLimit}
                y={-yLimit}
                width={xLimit * 2}
                height={yLimit * 2}
                fill="none"
                stroke="var(--color-map-boundary)"
                strokeWidth=".012"
                strokeDasharray=".04 .04"
              />
            )}
            {props.layers.axes && (
              <g role="group" aria-label="地图坐标轴" fontSize={axisScale * 0.055} strokeWidth=".018">
                <g stroke="var(--color-map-axis-x)" fill="var(--color-map-axis-x)">
                  <line x1={-xLimit * 1.05} x2={xLimit * 1.05} />
                  <path d={`M ${xLimit} ${-xLimit * 0.025} L ${xLimit * 1.05} 0 L ${xLimit} ${xLimit * 0.025}`} fill="none" />
                  <text x={xLimit * 1.08} y={-xLimit * 0.02} stroke="none">X</text>
                </g>
                <g stroke="var(--color-map-axis-y)" fill="var(--color-map-axis-y)">
                  <line y1={yLimit * 1.05} y2={-yLimit * 1.05} />
                  <path d={`M ${-yLimit * 0.025} ${-yLimit} L 0 ${-yLimit * 1.05} L ${yLimit * 0.025} ${-yLimit}`} fill="none" />
                  <text x={yLimit * 0.025} y={-yLimit * 1.08} stroke="none">Y</text>
                </g>
              </g>
            )}
            {props.layers.topology &&
              props.edges.map(([a, b]) => {
                const first = props.bodies.find((v) => v.id === a)!,
                  second = props.bodies.find((v) => v.id === b)!;
                if (!first || !second) return null;
                return (
                  <line
                    key={a + b}
                    x1={first.x}
                    y1={-first.y}
                    x2={second.x}
                    y2={-second.y}
                    stroke="var(--color-map-topology)"
                    strokeWidth=".015"
                    strokeDasharray=".05 .05"
                  />
                );
              })}
            {props.layers.obstacles &&
              props.staticObstacles === undefined &&
              [
                [-1.45, -1.4],
                [1, -1.3],
              ].map(([x, y]) => (
                <rect
                  key={x}
                  x={x}
                  y={y}
                  width=".4"
                  height=".3"
                  fill="var(--color-map-obstacle)"
                  opacity=".5"
                />
              ))}
            {props.layers.obstacles &&
              props.staticObstacles?.map((obstacle, i) => (
                <circle
                  key={i}
                  cx={obstacle.x}
                  cy={-obstacle.y}
                  r={obstacle.radius_m}
                  fill="var(--color-map-obstacle)"
                  opacity=".6"
                />
              ))}
            {props.preset?.positions.map((p) => (
              <circle
                key={p.vehicleId}
                cx={p.x}
                cy={-p.y}
                r=".15"
                fill="none"
                stroke="var(--color-map-preset)"
                strokeWidth=".012"
                strokeDasharray=".035 .035"
              />
            ))}
            {props.target &&
              props.bodies.some(
                (body) => body.id === props.target?.vehicleId,
              ) && (
                <g stroke="var(--color-warning)" strokeWidth=".014">
                  <circle
                    cx={props.target.x}
                    cy={-props.target.y}
                    r=".12"
                    fill="none"
                  />
                  <path
                    d={`M${props.target.x - 0.18} ${-props.target.y}h.36M${props.target.x} ${-props.target.y - 0.18}v.36`}
                  />
                  <line
                    x1={
                      props.bodies.find(
                        (b) => b.id === props.target!.vehicleId,
                      )!.x
                    }
                    y1={
                      -props.bodies.find(
                        (b) => b.id === props.target!.vehicleId,
                      )!.y
                    }
                    x2={props.target.x}
                    y2={-props.target.y}
                    strokeDasharray=".04 .04"
                  />
                </g>
              )}
            {props.bodies.map((body) => (
              <g
                key={body.id}
                role="button"
                aria-label={`地图选择 ${body.id}`}
                tabIndex={0}
                onPointerDown={(event) => {
                  const map = event.currentTarget.ownerSVGElement!;
                  if (beginDrag(event.nativeEvent, body.id, fallbackPoint(event.nativeEvent, map), event.currentTarget))
                    event.stopPropagation();
                }}
                onKeyDown={(e) => {
                  if (e.key === "Enter") props.onSelect(body.id);
                }}
                onClick={(e) => {
                  e.stopPropagation();
                  props.onSelect(body.id);
                }}
              >
                {props.layers.trails && (
                  <polyline
                    points={body.trail.map((p) => `${p.x},${-p.y}`).join(" ")}
                    stroke={body.color}
                    strokeWidth=".012"
                    opacity=".6"
                    fill="none"
                  />
                )}
                {props.pointMasses ? (
                  <>
                    {body.id === props.selectedId && (
                      <circle cx={body.x} cy={-body.y} r={selectionRadius}
                        fill="none" stroke={body.color} strokeWidth=".012" />
                    )}
                    <circle cx={body.x} cy={-body.y} r={pointRadius} fill={body.color} />
                  </>
                ) : (
                  <>
                    <circle
                      cx={body.x}
                      cy={-body.y}
                      r={body.id === props.selectedId ? ".19" : ".15"}
                      fill={body.color}
                      opacity=".16"
                      stroke={body.color}
                      strokeWidth=".015"
                    />
                    <rect
                      x={body.x - 0.1}
                      y={-body.y - 0.07}
                      width=".2"
                      height=".14"
                      rx=".025"
                      fill={body.color}
                      transform={`rotate(${(-body.yaw * 180) / Math.PI} ${body.x} ${-body.y})`}
                    />
                  </>
                )}
                {props.layers.labels && (
                  <text
                    x={body.x}
                    y={-body.y - 0.26}
                    fill={body.color}
                    textAnchor="middle"
                    fontSize=".08"
                    opacity={body.id === props.selectedId ? ".95" : ".72"}
                  >
                    {body.id}
                  </text>
                )}
              </g>
            ))}
          </svg>
        </>
      ) : (
        props.layers.labels &&
        props.bodies.map((body) => (
          <button
            key={body.id}
            ref={(node) => {
              if (node) labels.current.set(body.id, node);
              else labels.current.delete(body.id);
            }}
            className={`body-map-label ${body.id === props.selectedId ? "selected" : ""}`}
            style={{ "--body-color": body.color } as React.CSSProperties}
            onClick={() => props.onSelect(body.id)}
            aria-label={`地图选择 ${body.id}`}
            title={body.id}
          >
            <i />
            <span className="body-map-label-name">{body.id}</span>
            <span className="body-map-label-role">
              {body.role === "leader" ? "L" : body.role === "peer" ? "P" : "F"}
            </span>
          </button>
        ))
      )}
    </div>
  );
});
export default MapView;
