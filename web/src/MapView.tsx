import {
  forwardRef,
  useEffect,
  useImperativeHandle,
  useMemo,
  useRef,
  useState,
} from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { inArena, screenToNdc, toFallbackWorld } from "./coordinates";
import { readSceneTheme, type SceneTheme } from "./sceneTheme";
import type {
  InitialPosePreset,
  Layers,
  MotionTarget,
  RigidBody,
} from "./types";

interface Props {
  bodies: RigidBody[];
  selectedId: string;
  view: "2d" | "3d";
  layers: Layers;
  edges: [string, string][];
  target: MotionTarget | null;
  preset?: InitialPosePreset;
  pickMode: boolean;
  arenaLimit?: number;
  staticObstacles?: { x: number; y: number; radius_m: number }[];
  onSelect: (id: string) => void;
  onTarget: (x: number, y: number) => void;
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
function robot(body: RigidBody, selected: boolean, palette: SceneTheme) {
  const group = new THREE.Group();
  group.position.set(body.x, body.y, body.z);
  group.rotation.z = body.yaw;
  const hull = new THREE.Mesh(
    new THREE.BoxGeometry(0.23, 0.16, 0.075),
    new THREE.MeshStandardMaterial({
      color: body.color,
      roughness: 0.6,
      metalness: 0.25,
    }),
  );
  hull.position.z = 0.035;
  hull.userData.vehicleId = body.id;
  group.add(hull);
  for (const x of [-0.073, 0.073])
    for (const y of [-0.092, 0.092]) {
      const wheel = new THREE.Mesh(
        new THREE.BoxGeometry(0.055, 0.035, 0.06),
        new THREE.MeshStandardMaterial({
          color: palette.wheel,
          roughness: 0.9,
        }),
      );
      wheel.position.set(x, y, 0.02);
      wheel.userData.vehicleId = body.id;
      group.add(wheel);
    }
  const sensor = new THREE.Mesh(
    new THREE.BoxGeometry(0.075, 0.07, 0.04),
    new THREE.MeshStandardMaterial({ color: palette.sensor, roughness: 0.45 }),
  );
  sensor.position.set(-0.02, 0, 0.09);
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

const MapView = forwardRef<MapHandle, Props>(function MapView(props, ref) {
  const palette = useMemo(readSceneTheme, []);
  const arenaLimit = props.arenaLimit ?? 2;
  const mount = useRef<HTMLDivElement>(null);
  const labels = useRef(new Map<string, HTMLButtonElement>());
  const current = useRef(props);
  current.current = props;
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
    controls.minDistance = 1.1 * arenaLimit;
    controls.maxDistance = 6.5 * arenaLimit;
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
        camera.position.set(0, 0, 4 * arenaLimit);
        (camera as THREE.OrthographicCamera).zoom = 1;
      } else
        camera.position.set(
          2.25 * arenaLimit,
          -2.7 * arenaLimit,
          2.6 * arenaLimit,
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
            .clampLength(1.1 * arenaLimit, 6.5 * arenaLimit);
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
    const floor = new THREE.Mesh(
      new THREE.PlaneGeometry(arenaLimit * 2, arenaLimit * 2),
      new THREE.MeshBasicMaterial({
        color: palette.floor,
        side: THREE.DoubleSide,
      }),
    );
    floor.position.z = -0.015;
    scene.add(floor);
    const grid = new THREE.GridHelper(
      arenaLimit * 6,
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
    scene.add(
      line(
        [
          new THREE.Vector3(-arenaLimit, -arenaLimit, 0),
          new THREE.Vector3(arenaLimit, -arenaLimit, 0),
          new THREE.Vector3(arenaLimit, arenaLimit, 0),
          new THREE.Vector3(-arenaLimit, arenaLimit, 0),
          new THREE.Vector3(-arenaLimit, -arenaLimit, 0),
        ],
        palette.boundary,
        true,
      ),
    );
    scene.add(
      line(
        [
          new THREE.Vector3(-arenaLimit * 1.175, 0, 0.005),
          new THREE.Vector3(arenaLimit * 1.175, 0, 0.005),
        ],
        palette.axisX,
        false,
        0.5,
      ),
    );
    scene.add(
      line(
        [
          new THREE.Vector3(0, -arenaLimit * 1.175, 0.005),
          new THREE.Vector3(0, arenaLimit * 1.175, 0.005),
        ],
        palette.axisY,
        false,
        0.5,
      ),
    );
    const dynamic = new THREE.Group();
    scene.add(dynamic);
    const resize = () => {
      const width = element.clientWidth,
        height = element.clientHeight;
      if (!width || !height) return;
      renderer.setSize(width, height);
      const aspect = width / height;
      if (camera instanceof THREE.OrthographicCamera) {
        const half = (arenaLimit * 1.25) / Math.min(aspect, 1);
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
    let down = { x: 0, y: 0 };
    const onDown = (event: PointerEvent) => {
      down = { x: event.clientX, y: event.clientY };
    };
    const onUp = (event: PointerEvent) => {
      if (
        event.button !== 0 ||
        event.shiftKey ||
        event.ctrlKey ||
        event.metaKey ||
        Math.hypot(event.clientX - down.x, event.clientY - down.y) > 5
      )
        return;
      const ndc = screenToNdc(
        event.clientX,
        event.clientY,
        renderer.domElement.getBoundingClientRect(),
      );
      ray.setFromCamera(new THREE.Vector2(ndc.x, ndc.y), camera);
      const picked = ray
        .intersectObjects(dynamic.children, true)
        .find((hit) => hit.object.userData.vehicleId);
      if (picked) {
        current.current.onSelect(picked.object.userData.vehicleId);
        return;
      }
      if (!current.current.pickMode) return;
      const hit = ray.ray.intersectPlane(
        new THREE.Plane(new THREE.Vector3(0, 0, 1), 0),
        new THREE.Vector3(),
      );
      if (hit && inArena(hit, arenaLimit))
        current.current.onTarget(
          Number(hit.x.toFixed(2)),
          Number(hit.y.toFixed(2)),
        );
    };
    renderer.domElement.addEventListener("pointerdown", onDown);
    renderer.domElement.addEventListener("pointerup", onUp);
    let last: Props | null = null;
    let frame = 0;
    const draw = () => {
      const p = current.current;
      if (last !== p) {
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
          dynamic.add(robot(body, body.id === p.selectedId, palette));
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
      for (const body of p.bodies) {
        const label = labels.current.get(body.id);
        if (!label) continue;
        const point = new THREE.Vector3(body.x, body.y, 0.22).project(camera);
        label.style.left = `${((point.x + 1) * element.clientWidth) / 2}px`;
        label.style.top = `${((-point.y + 1) * element.clientHeight) / 2}px`;
        label.style.visibility =
          Math.abs(point.x) > 1 || Math.abs(point.y) > 1 ? "hidden" : "visible";
      }
      frame = requestAnimationFrame(draw);
    };
    frame = requestAnimationFrame(draw);
    return () => {
      cancelAnimationFrame(frame);
      observer.disconnect();
      controls.dispose();
      renderer.domElement.removeEventListener("pointerdown", onDown);
      renderer.domElement.removeEventListener("pointerup", onUp);
      disposeGroup(scene);
      renderer.dispose();
      renderer.forceContextLoss();
      renderer.domElement.remove();
    };
  }, [props.view, palette, arenaLimit]);

  return (
    <div
      className={`map-canvas ${props.pickMode ? "picking" : ""}`}
      data-testid="map-canvas"
    >
      <div ref={mount} className="three-mount" />
      {fallback ? (
        <>
          <span className="webgl-note">WebGL 不可用 · 二维兼容视图</span>
          <svg
            className="fallback-map"
            aria-label="场地二维兼容地图"
            viewBox={`${-arenaLimit * 1.25} ${-arenaLimit * 1.25} ${arenaLimit * 2.5} ${arenaLimit * 2.5}`}
            preserveAspectRatio="none"
            onClick={(event) => {
              if (!props.pickMode) return;
              const point = toFallbackWorld(
                event.clientX,
                event.clientY,
                event.currentTarget.getBoundingClientRect(),
                arenaLimit,
              );
              if (inArena(point, arenaLimit))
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
              x={-arenaLimit * 1.25}
              y={-arenaLimit * 1.25}
              width={arenaLimit * 2.5}
              height={arenaLimit * 2.5}
              fill="url(#grid)"
            />
            <rect
              x={-arenaLimit}
              y={-arenaLimit}
              width={arenaLimit * 2}
              height={arenaLimit * 2}
              fill="none"
              stroke="var(--color-map-boundary)"
              strokeWidth=".012"
              strokeDasharray=".04 .04"
            />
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
                {props.layers.labels && (
                  <text
                    x={body.x}
                    y={-body.y - 0.26}
                    fill={body.color}
                    textAnchor="middle"
                    fontSize=".11"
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
          >
            <i />
            {body.id}
            <span>
              {body.role === "leader" ? "L" : body.role === "peer" ? "P" : "F"}
            </span>
          </button>
        ))
      )}
    </div>
  );
});
export default MapView;
