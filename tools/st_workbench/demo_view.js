const INK = {
  grid: "#222f45", axis: "#94aac5",
  x: "#f28d86", y: "#80d6b5", z: "#98a6ff",
  trace: "#54e6fa", future: "#50798e", cursor: "#ffc780",
};

const DEFAULT_YAW = 0.62;
const DEFAULT_PITCH = 0.58;
const MAX_POINTS = 1500;
const DEFAULT_GEOMETRY = { x: 114, y: 78, z: 18, width: 82, depth: 54, left: 9, right: 105, fixtureY: 37 };
const PART_X = 57, PART_Y = 37;
const JAW_TRAVEL = 7, JAW_HALF_DEPTH = 6;
const TABLE = ["#1b2940", "#253752", "#21314a", "#1a2940", "#314562"];
const STEEL = ["#304564", "#425a7a", "#374c6c", "#2e4160", "#536e8d"];
const BEAM = ["#486184", "#597499", "#4b6589", "#3c5376", "#7089ad"];
const TOOL = ["#844a2e", "#7b543d", "#a26d44", "#855932", "#d8995e"];
const WORKPIECE = ["#45616d", "#35535f", "#3e5f6c", "#284b58", "#62818d"];
const CLAMP = ["#926447", "#784f38", "#87563c", "#65442f", "#c69362"];
const CLAMP_CLOSED = ["#a87547", "#8a5e3a", "#9a683d", "#734c30", "#e1b275"];

function defaultModel({ left, right, fixtureY }) {
  return {
    partX: PART_X, partY: PART_Y,
    partSensorX: PART_X, partSensorY: PART_Y,
    closedSensorX: Math.max(0, left - 3), closedSensorY: fixtureY,
    openSensorX: Math.min(300, right + 3), openSensorY: fixtureY,
  };
}

function fitProjection(points, width, height, uv, zoom) {
  const mapped = points.map(uv);
  const minU = Math.min(...mapped.map(point => point[0]));
  const maxU = Math.max(...mapped.map(point => point[0]));
  const minV = Math.min(...mapped.map(point => point[1]));
  const maxV = Math.max(...mapped.map(point => point[1]));
  const scale = zoom * Math.min(Math.max(1, width - 84) / Math.max(1, maxU - minU),
                                Math.max(1, height - 84) / Math.max(1, maxV - minV));
  return point => {
    const [u, v, depth] = uv(point);
    return [width / 2 + (u - (minU + maxU) / 2) * scale,
            height / 2 - (v - (minV + maxV) / 2) * scale, depth];
  };
}

function path(context, points, closed = false) {
  if (!points.length) return;
  context.beginPath();
  context.moveTo(points[0][0], points[0][1]);
  for (const point of points.slice(1)) context.lineTo(point[0], point[1]);
  if (closed) context.closePath();
}

function steppedTicks(low, high) {
  const ideal = (high - low) / 9;
  const base = 10 ** Math.floor(Math.log10(ideal));
  const step = [base, 2 * base, 5 * base, 10 * base].find(value => value >= ideal);
  const ticks = [];
  for (let i = Math.ceil(low / step); i <= Math.floor(high / step); i++) ticks.push(i * step);
  return ticks;
}

function box(faces, project, [x, y, z], [w, d, h], palette, nearX, nearY) {
  const top = z + h;
  const left = [[x, y, z], [x, y + d, z], [x, y + d, top], [x, y, top]];
  const right = left.map(([a, b, c]) => [a + w, b, c]);
  const front = [[x, y, z], [x + w, y, z], [x + w, y, top], [x, y, top]];
  const back = front.map(([a, b, c]) => [a, b + d, c]);
  const cap = [[x, y, top], [x + w, y, top], [x + w, y + d, top], [x, y + d, top]];
  for (const [vertices, color] of [[nearX ? left : right, palette[nearX ? 0 : 1]],
                                    [nearY ? front : back, palette[nearY ? 2 : 3]],
                                    [cap, palette[4]]]) {
    const points = vertices.map(project);
    const depth = points.reduce((sum, point) => sum + point[2], 0) / 4;
    faces.push({points, color, depth});
  }
}

export class GantryView {
  constructor(canvas) {
    this.canvas = canvas;
    this.context = canvas.getContext("2d");
    this.rows = [];
    this.index = 0;
    this.cell = null;
    this.geometry = null;
    this.model = defaultModel(DEFAULT_GEOMETRY);
    this.planTransform = null;
    this.mode = "xyz";
    this.yaw = DEFAULT_YAW;
    this.pitch = DEFAULT_PITCH;
    this.zoom = 1;
    this.frame = 0;
    this.drag = null;
    new ResizeObserver(() => this.schedule()).observe(canvas);
    canvas.addEventListener("pointerdown", event => {
      if (this.mode !== "xyz" || event.button !== 0) return;
      canvas.setPointerCapture(event.pointerId);
      this.drag = [event.clientX, event.clientY, this.yaw, this.pitch];
    });
    canvas.addEventListener("pointermove", event => {
      if (!this.drag) return;
      const [x, y, yaw, pitch] = this.drag;
      this.yaw = yaw + (event.clientX - x) * .009;
      this.pitch = Math.max(.2, Math.min(1.25, pitch + (event.clientY - y) * .009));
      this.schedule();
    });
    for (const name of ["pointerup", "pointercancel", "lostpointercapture"]) {
      canvas.addEventListener(name, () => { this.drag = null; });
    }
    canvas.addEventListener("wheel", event => {
      event.preventDefault();
      this.zoom = Math.max(.75, Math.min(2.75, this.zoom * Math.exp(-event.deltaY * .0015)));
      this.schedule();
    }, {passive: false});
  }

  setView(mode) {
    this.mode = mode;
    this.drag = null;
    this.planTransform = null;
    this.canvas.style.cursor = mode === "xyz" ? "grab" : "";
    this.schedule();
  }

  resetCamera() {
    this.yaw = DEFAULT_YAW;
    this.pitch = DEFAULT_PITCH;
    this.zoom = 1;
    this.schedule();
  }

  render(rows, index, cell = null, configuration = null, model = null) {
    this.rows = rows;
    this.index = Math.max(0, Math.min(rows.length - 1, index));
    this.cell = cell;
    this.geometry = configuration;
    this.model = model ?? defaultModel(configuration ?? DEFAULT_GEOMETRY);
    this.schedule();
  }

  planPoint(clientX, clientY) {
    if (this.mode !== "xy" || !this.planTransform) return null;
    const rect = this.canvas.getBoundingClientRect();
    if (!rect.width || !rect.height) return null;
    const {width, height, originX, originY, unitsPerPixel} = this.planTransform;
    const px = (clientX - rect.left) * width / rect.width;
    const py = (clientY - rect.top) * height / rect.height;
    return [(px - originX) * unitsPerPixel, (originY - py) * unitsPerPixel];
  }

  schedule() {
    if (this.frame) return;
    this.frame = requestAnimationFrame(() => {
      this.frame = 0;
      this.draw();
    });
  }

  draw() {
    const {canvas, context: ctx, rows, index} = this;
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    this.planTransform = null;
    if (width < 16 || height < 16) return;
    const ratio = Math.min(2, window.devicePixelRatio || 1);
    const pixelWidth = Math.round(width * ratio);
    const pixelHeight = Math.round(height * ratio);
    if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
      canvas.width = pixelWidth;
      canvas.height = pixelHeight;
    }
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    const background = ctx.createLinearGradient(0, 0, 0, height);
    background.addColorStop(0, "#111d31");
    background.addColorStop(1, "#0b1322");
    ctx.fillStyle = background;
    ctx.fillRect(0, 0, width, height);
    ctx.font = "11px 'IBM Plex Mono', Consolas, monospace";
    ctx.lineJoin = "round";

    // Fit all the data and fixture geometry without growing configured machine travel.
    const spatial = this.mode === "xyz";
    const {x, y, z, width: stockWidth, depth: stockDepth, left, right, fixtureY} =
      this.geometry ?? DEFAULT_GEOMETRY;
    const {partX, partY, partSensorX, partSensorY, closedSensorX, closedSensorY, openSensorX, openSensorY} =
      this.model;
    const lo = [0, 0, 0];
    const hi = [x, y, z];
    let normalization = 1;
    for (const row of rows) {
      for (let axis = 0; axis < 3; ++axis) {
        const value = row[axis + 1];
        if (!Number.isFinite(value)) continue;
        lo[axis] = Math.min(lo[axis], value);
        hi[axis] = Math.max(hi[axis], value);
        if (axis < 2 || spatial) normalization = Math.max(normalization, Math.abs(value) / 1000000);
      }
    }
    const normalize = coordinates => coordinates.map(value => value / normalization);
    const machineLo = this.geometry ? [0, 0, 0] : normalize(lo);
    const machineHi = normalize(this.geometry ? [x, y, z] : hi);
    if (this.cell) {
      lo[0] = Math.min(lo[0], partX - stockWidth / 2, left - 8, partSensorX, closedSensorX, openSensorX);
      lo[1] = Math.min(lo[1], partY - stockDepth / 2, fixtureY - 8, partSensorY, closedSensorY, openSensorY);
      hi[0] = Math.max(hi[0], partX + stockWidth / 2, right + 8, partSensorX, closedSensorX, openSensorX);
      hi[1] = Math.max(hi[1], partY + stockDepth / 2, fixtureY + 8, partSensorY, closedSensorY, openSensorY);
    }
    const xyz = ([, x, y, z]) => [x, y, z].map(value => Number.isFinite(value) ? value / normalization : 0);
    const current = rows.length ? xyz(rows[index]) : [0, 0, 0];
    const [minX, minY, minZ] = normalize(lo);
    const [maxX, maxY, maxZ] = normalize(hi);
    const span = Math.max(1, machineHi[0] - machineLo[0], machineHi[1] - machineLo[1],
                          spatial ? machineHi[2] - machineLo[2] : 0);
    const part = this.geometry ? 1 / normalization : span / 114;
    const tableZ = machineLo[2] - 3 * part;
    const floorZ = tableZ - 9 * part;
    const bridgeZ = machineHi[2] + 16 * part;
    const pad = 17 * Math.max(part, (maxX - minX) / 300, (maxY - minY) / 300);
    const edges = [[minX - pad, maxX + pad], [minY - pad, maxY + pad]];
    const ground = spatial ? floorZ : 0;
    const sin = Math.sin(this.yaw), cos = Math.cos(this.yaw);
    const sp = Math.sin(this.pitch), cp = Math.cos(this.pitch);
    const uv = spatial ? ([x, y, z]) => {
      const forward = x * sin + y * cos;
      return [cos * x - sin * y, z * cp + forward * sp, forward * cp - z * sp];
    } : ([x, y]) => [x, y, 0];
    const corners = edges[0].flatMap(x => edges[1].map(y => [x, y, ground]));
    if (spatial) {
      for (const x of [machineLo[0] - 8 * part, machineHi[0] + 8 * part]) {
        for (const y of [machineLo[1], machineHi[1]]) corners.push([x, y, bridgeZ + 10 * part]);
      }
      if (maxZ > bridgeZ || minZ < ground) {
        for (const x of [minX, maxX]) {
          for (const y of [minY, maxY]) corners.push([x, y, minZ], [x, y, maxZ]);
        }
      }
    }
    const project = fitProjection(corners, width, height, uv, this.zoom);
    const line = (a, b, color) => {
      ctx.strokeStyle = color;
      path(ctx, [project(a), project(b)]);
      ctx.stroke();
    };
    for (const x of steppedTicks(...edges[0])) {
      line([x, edges[1][0], ground], [x, edges[1][1], ground], x ? INK.grid : INK.axis);
      if (!spatial) this.axisLabel(project([x, edges[1][0], ground]), (x * normalization).toPrecision(3) * 1, 0, 17);
    }
    for (const y of steppedTicks(...edges[1])) {
      line([edges[0][0], y, ground], [edges[0][1], y, ground], y ? INK.grid : INK.axis);
      if (!spatial) this.axisLabel(project([edges[0][0], y, ground]), (y * normalization).toPrecision(3) * 1, -19, 3);
    }

    if (spatial) {
      const machinePosition = current.map((value, axis) => Math.min(machineHi[axis], Math.max(machineLo[axis], value)));
      this.drawMachine(project, machineLo, machineHi, machinePosition,
                       part, tableZ, floorZ, bridgeZ, sin, cos, normalization);
    } else {
      const [frontX, frontY] = machineLo, [endX, endY] = machineHi;
      const work = [[frontX, frontY, 0], [endX, frontY, 0], [endX, endY, 0], [frontX, endY, 0]];
      path(ctx, work.map(project), true);
      ctx.fillStyle = "#2d486e42";
      ctx.fill();
      ctx.strokeStyle = "#4e6486";
      ctx.stroke();
      this.drawFixture((position, size, palette) => {
        const [x, y] = position, [w, d] = size;
        path(ctx, [[x, y, 0], [x + w, y, 0], [x + w, y + d, 0], [x, y + d, 0]].map(project), true);
        ctx.fillStyle = palette[4];
        ctx.fill();
        ctx.strokeStyle = "#152435";
        ctx.stroke();
      }, normalization);
    }
    this.drawAxes(project, [minX - 10 * part, minY - 10 * part, ground], 18 * part, spatial);
    const [originX, originY] = project([0, 0, 0]);
    if (!spatial) {
      const normalizedPixels = project([1, 0, 0])[0] - originX;
      this.planTransform = {width, height, originX, originY, unitsPerPixel: normalization / normalizedPixels};
    }
    ctx.strokeStyle = "#a1b6d1";
    ctx.strokeRect(originX - 2.5, originY - 2.5, 5, 5);
    this.axisLabel([originX, originY], "0", -10, -4);
    if (rows.length) this.drawTrajectory(project, xyz, current);
    if (this.cell) this.drawSensors(project, normalization);
  }

  axisLabel([x, y], label, dx, dy, color = INK.axis) {
    const ctx = this.context;
    ctx.fillStyle = color;
    ctx.textAlign = "center";
    ctx.fillText(label, x + dx, y + dy);
  }

  drawAxes(project, origin, length, spatial) {
    const ctx = this.context;
    const dimensions = spatial ? 3 : 2;
    ctx.lineWidth = 1.6;
    for (let n = 0; n < dimensions; n++) {
      const end = [...origin];
      end[n] += length;
      const color = INK["xyz"[n]];
      const [x0, y0] = project(origin), [x, y] = project(end);
      path(ctx, [[x0, y0], [x, y]]);
      ctx.strokeStyle = color;
      ctx.stroke();
      const angle = Math.atan2(y - y0, x - x0);
      const side = theta => [x - 6 * Math.cos(theta), y - 6 * Math.sin(theta)];
      path(ctx, [side(angle - .45), [x, y], side(angle + .45)]);
      ctx.stroke();
      this.axisLabel([x, y], "XYZ"[n], 10 * Math.cos(angle), 10 * Math.sin(angle) + 4, color);
    }
    ctx.lineWidth = 1;
  }

  drawFixture(add, normalization) {
    if (!this.cell) return;
    const {partPresent, clamp} = this.cell;
    const {width, depth, left, right, fixtureY} = this.geometry ?? DEFAULT_GEOMETRY;
    const reach = Number.isFinite(clamp) ? JAW_TRAVEL * Math.max(0, Math.min(1, clamp)) : 0;
    const {partX, partY} = this.model;
    const stockLeft = partX - width / 2, stockRight = partX + width / 2;
    const stockFront = partY - depth / 2, stockBack = partY + depth / 2;
    const overlapsStock = partPresent && fixtureY + JAW_HALF_DEPTH > stockFront &&
                          fixtureY - JAW_HALF_DEPTH < stockBack;
    const fixed = (position, size, palette) => add(position.map(n => n / normalization),
                                                   size.map(n => n / normalization), palette);
    if (partPresent) fixed([stockLeft, stockFront, -2.3], [width, depth, 2.3], WORKPIECE);
    fixed([left - 8, fixtureY - 8, -2.35], [10, 16, 2], STEEL);
    fixed([right - 2, fixtureY - 8, -2.35], [10, 16, 2], STEEL);
    for (const [origin, gap, direction] of [[left - 4, stockLeft - left, 1], [right, right - stockRight, -1]]) {
      const contact = overlapsStock && gap >= 0 && gap <= reach;
      const position = origin + direction * (contact ? gap : reach);
      fixed([position, fixtureY - JAW_HALF_DEPTH, -.35], [4, 2 * JAW_HALF_DEPTH, 6],
            reach > 0 && contact ? CLAMP_CLOSED : CLAMP);
    }
  }

  drawSensors(project, normalization) {
    const ctx = this.context;
    const {partSensorX, partSensorY, closedSensorX, closedSensorY, openSensorX, openSensorY} = this.model;
    const sensors = [
      [partSensorX, partSensorY, this.cell.partDetected, "S1"],
      [closedSensorX, closedSensorY, this.cell.closedDetected, "S2"],
      [openSensorX, openSensorY, this.cell.openDetected, "S3"],
    ];
    ctx.save();
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.font = "bold 10px 'IBM Plex Mono', Consolas, monospace";
    for (const [x, y, active, label] of sensors) {
      const [px, py] = project([x / normalization, y / normalization, 0]);
      ctx.fillStyle = active ? "#1c4c3d" : "#162739";
      ctx.strokeStyle = active ? "#7ff6bd" : "#7daccd";
      ctx.fillRect(px - 10, py - 8, 20, 16);
      ctx.strokeRect(px - 10, py - 8, 20, 16);
      ctx.fillStyle = active ? "#a8ffd4" : "#cce8fa";
      ctx.fillText(label, px, py);
    }
    ctx.restore();
  }

  drawMachine(project, lo, hi, current, u, tableZ, floorZ, bridgeZ, sin, cos, normalization) {
    const {context: ctx} = this;
    const [x, y, z] = current;
    const [left, front] = lo;
    const [right, back] = hi;
    const tableW = right - left + 10 * u;
    const tableD = back - front + 10 * u;
    const faces = [];
    const add = (location, dimensions, palette) => {
      box(faces, project, location, dimensions, palette, sin >= 0, cos >= 0);
    };
    for (const px of [left - 4 * u, right - 5 * u]) {
      for (const py of [front - 4 * u, back - 5 * u]) {
        add([px, py, floorZ], [9 * u, 9 * u, 5 * u], TABLE);
      }
    }
    add([left - 5 * u, front - 5 * u, tableZ - 6 * u], [tableW, tableD, 6 * u], TABLE);
    add([left, front, tableZ], [right - left, back - front, .6 * u], TABLE);
    this.drawFixture(add, normalization);
    for (const rail of [left - 6 * u, right + 3 * u]) {
      add([rail, front - 4 * u, tableZ], [3 * u, tableD - 2 * u, 2 * u], BEAM);
      add([rail - u, y - 6 * u, tableZ + 2 * u], [5 * u, 12 * u, 3 * u], STEEL);
      add([rail - u, y - 4 * u, tableZ + 5 * u], [5 * u, 8 * u, bridgeZ - tableZ - 5 * u], STEEL);
    }
    add([left - 7 * u, y - 4 * u, bridgeZ], [tableW + 4 * u, 8 * u, 6 * u], BEAM);
    add([x - 4 * u, y - 5 * u, bridgeZ - 3 * u], [8 * u, 10 * u, 9 * u], STEEL);
    add([x - 2 * u, y - 2 * u, z + 2 * u], [4 * u, 4 * u, bridgeZ - z - 2 * u], BEAM);
    add([x - 1.6 * u, y - 1.6 * u, z], [3.2 * u, 3.2 * u, 2 * u], TOOL);
    faces.sort((a, b) => b.depth - a.depth);
    for (const {points, color} of faces) {
      path(ctx, points, true);
      ctx.fillStyle = color;
      ctx.fill();
      ctx.strokeStyle = "#192438";
      ctx.stroke();
    }
  }

  drawTrajectory(project, xyz, current) {
    const {context: ctx, rows, index} = this;
    const stride = Math.max(1, Math.ceil(rows.length / MAX_POINTS));
    const draw = (first, last, color, width) => {
      if (first >= last) return;
      const points = [];
      for (let i = first; i < last; i += stride) points.push(project(xyz(rows[i])));
      points.push(project(xyz(rows[last])));
      path(ctx, points);
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      ctx.stroke();
    };
    ctx.setLineDash([3, 5]);
    draw(index, rows.length - 1, INK.future, 1.65);
    ctx.setLineDash([]);
    draw(0, index, "#0a213a", 5);
    draw(0, index, INK.trace, 2.15);
    ctx.lineWidth = 1;
    const [x, y] = project(current);
    const active = this.cell?.contourActive;
    ctx.beginPath();
    ctx.arc(x, y, active ? 13 : 11, 0, 2 * Math.PI);
    ctx.fillStyle = active ? "#ffa75a52" : "#ffc78024";
    ctx.fill();
    ctx.beginPath();
    ctx.arc(x, y, 4.5, 0, 2 * Math.PI);
    ctx.fillStyle = active ? "#ffac59" : INK.cursor;
    ctx.fill();
    ctx.strokeStyle = "#2e241a";
    ctx.stroke();
  }
}
