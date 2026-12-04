const offsets = {head: 0, left: -.53, right: .53};
const defaultWidth = {head: .58, left: .36, right: .36};
const add = (a, b) => a.map((value, index) => value + b[index]);
const mul = (a, scalar) => a.map(value => value * scalar);
const axis = (matrix, offset) => Array.from(matrix.slice(offset, offset + 3));
// 24-unit line icons. The short label stays visible; focus reveals the full action.
const actionIcons = {
  "双臂回零": ["回零", "M3 11l9-8 9 8M6 10v11h12V10M10 21v-6h4v6"],
  "前往等待位": ["待位", "M12 19V5m-5 5 5-5 5 5M4 20h16"],
  "停止回位": ["停止", "M5 5h14v14H5z"],
  "开始录制": ["录制", "M20 12a8 8 0 1 0-16 0 8 8 0 1 0 16 0z", true],
  "结束录制": ["结束", "M5 5h14v14H5z", true],
  "保存成功": ["成功", "M4 12l5 5L20 6"],
  "保存失败": ["失败", "M12 3 2 20h20zM12 9v5m0 3h.01"],
  "弃用": ["弃用", "M4 6h16M9 6V3h6v3M6 6l1 15h10l1-15M10 10v7m4-7v7"],
  "显示相机": ["相机", "M3 6h12v12H3zM15 10l6-4v12l-6-4"],
  "隐藏相机": ["相机", "M3 6h12v12H3zM15 10l6-4v12l-6-4M2 22 22 2"],
  "标定方向": ["方向", "M12 2v4m0 12v4M2 12h4m12 0h4M18 12a6 6 0 1 0-12 0 6 6 0 1 0 12 0z"],
  "退出遥操": ["退出", "M11 4H4v16h7M9 12h12m-4-4 4 4-4 4"],
};

export function createCameraWindows(session, streams, initialScale) {
  const gl = document.createElement("canvas").getContext("webgl", {xrCompatible: true, alpha: true});
  if (!gl) throw new Error("无法初始化 WebGL");

  function shader(type, source) {
    const result = gl.createShader(type);
    gl.shaderSource(result, source);
    gl.compileShader(result);
    if (!gl.getShaderParameter(result, gl.COMPILE_STATUS)) throw new Error("无法初始化相机着色器");
    return result;
  }

  const program = gl.createProgram();
  const vertex = shader(gl.VERTEX_SHADER, `
    attribute vec2 corner;
    uniform mat4 projection, view;
    uniform vec3 center, right, up;
    varying vec2 uv;
    void main() {
      uv = vec2(corner.x + .5, .5 - corner.y);
      gl_Position = projection * view * vec4(center + corner.x * right + corner.y * up, 1.);
    }`);
  const fragment = shader(gl.FRAGMENT_SHADER, `
    precision mediump float;
    uniform sampler2D feed;
    uniform bool selected;
    varying vec2 uv;
    void main() {
      if (selected && (uv.x < .012 || uv.x > .988 || uv.y < .018 || uv.y > .982))
        gl_FragColor = vec4(.31, .93, .77, 1.);
      else gl_FragColor = texture2D(feed, uv);
    }`);
  gl.attachShader(program, vertex);
  gl.attachShader(program, fragment);
  gl.linkProgram(program);
  gl.deleteShader(vertex);
  gl.deleteShader(fragment);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error("无法初始化相机画面");
  gl.useProgram(program);
  const buffer = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([-.5,-.5, .5,-.5, -.5,.5, .5,.5]), gl.STATIC_DRAW);
  const corner = gl.getAttribLocation(program, "corner");
  gl.enableVertexAttribArray(corner);
  gl.vertexAttribPointer(corner, 2, gl.FLOAT, false, 0, 0);
  const uniforms = Object.fromEntries(["projection", "view", "center", "right", "up", "selected"]
    .map(name => [name, gl.getUniformLocation(program, name)]));
  const layer = new XRWebGLLayer(session, gl);
  session.updateRenderState({baseLayer: layer});

  const panels = [...streams.entries()].map(([name, image]) => {
    const texture = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, texture);
    for (const [parameter, value] of [
      [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE],
      [gl.TEXTURE_MIN_FILTER, gl.LINEAR], [gl.TEXTURE_MAG_FILTER, gl.LINEAR],
    ]) gl.texParameteri(gl.TEXTURE_2D, parameter, value);
    return {name, image, texture, width: defaultWidth[name] * initialScale, aspect: 16 / 9,
      nextUpload: 0, hasFrame: false};
  });
  let badge;
  let focusedAction = 0;
  let menuKey = "";
  let stickArmed = false;
  let clickArmed = false;
  const iconPaths = new Map();

  function badgePose(viewer) {
    const matrix = viewer.transform.matrix;
    const up = axis(matrix, 4);
    const normal = axis(matrix, 8);
    return {right: axis(matrix, 0), up, normal,
            center: add(add(axis(matrix, 12), mul(normal, -1.2)), mul(up, .32))};
  }

  function selectAction(viewer, hands, actions, neutral) {
    const key = JSON.stringify(actions.map(([label]) => label));
    if (key !== menuKey) {
      menuKey = key;
      focusedAction = 0;
      stickArmed = clickArmed = false;
    }
    if (!viewer || !neutral || !hands.length || !actions.length) {
      stickArmed = clickArmed = false;
      return false;
    }
    const axes = hands.flatMap(({gamepad}) => [gamepad.axes[2] || 0, gamepad.axes[3] || 0]);
    const strongest = axes.reduce((index, axis, i) => Math.abs(axis) > Math.abs(axes[index]) ? i : index, 0);
    const direction = axes[strongest];
    if (Math.abs(direction) < .25) stickArmed = true;
    if (stickArmed && Math.abs(direction) > .65) {
      const columns = Math.min(3, actions.length);
      if (strongest % 2 && actions.length > columns) {
        const otherRow = focusedAction < columns ? focusedAction + columns : focusedAction - columns;
        focusedAction = Math.min(otherRow, actions.length - 1);
      } else {
        focusedAction = (focusedAction + Math.sign(direction) + actions.length) % actions.length;
      }
      stickArmed = false;
    }
    const pressed = hands.some(({gamepad}) => gamepad.buttons[0]?.pressed);
    if (!pressed) {
      clickArmed = true;
      return false;
    }
    if (!clickArmed) return false;
    clickArmed = false;
    actions[focusedAction][1]();
    return true;
  }

  function updateBadge(text, recording, keys, actions) {
    const actionKey = JSON.stringify(actions.map(([label]) => label));
    if (!text || (badge?.text === text && badge.recording === recording && badge.keys === keys
        && badge.actionKey === actionKey && badge.focused === focusedAction)) return;
    if (!badge) {
      const canvas = document.createElement("canvas");
      canvas.width = 768;
      canvas.height = 96;
      const context = canvas.getContext("2d");
      if (!context) return;
      const texture = gl.createTexture();
      gl.bindTexture(gl.TEXTURE_2D, texture);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
      badge = {canvas, context, texture};
    }
    const {canvas, context, texture} = badge;
    const columns = Math.min(3, actions.length);
    canvas.height = 96 + (columns ? Math.ceil(actions.length / columns) * 96 + 44 : 0);
    context.clearRect(0, 0, canvas.width, canvas.height);
    context.fillStyle = recording ? "#4a272d" : "#15252b";
    context.beginPath();
    context.roundRect(0, 0, canvas.width, canvas.height, 20);
    context.fill();
    context.fillStyle = recording ? "#ffd1cc" : "#dcfff6";
    context.font = "37px sans-serif";
    context.textAlign = "center";
    context.textBaseline = "middle";
    if (keys) {
      context.strokeStyle = context.fillStyle;
      context.lineWidth = 3.5;
      for (const [index, key] of [...keys].entries()) {
        const x = 34 + index * 52;
        context.beginPath();
        context.arc(x, 48, 20, 0, 2 * Math.PI);
        context.stroke();
        context.font = "25px sans-serif";
        context.fillText(key, x, 48);
      }
    }
    context.font = "37px sans-serif";
    context.fillText(text, canvas.width / 2 + (keys ? 53 : 0), 48,
                     canvas.width - (keys ? 135 : 30));
    actions.forEach(([label], index) => {
      const width = (canvas.width - 24) / columns;
      const x = 12 + (index % columns) * width;
      const y = 100 + Math.floor(index / columns) * 96;
      context.fillStyle = index === focusedAction ? "#8be2d2" : "#30474d";
      context.beginPath();
      context.roundRect(x + 4, y, width - 8, 76, 12);
      context.fill();
      const ink = index === focusedAction ? "#102b24" : "#dcfff6";
      context.fillStyle = ink;
      const [short, path, solid] = actionIcons[label] || [label];
      const center = x + width / 2;
      if (path) {
        if (!iconPaths.has(path)) iconPaths.set(path, new Path2D(path));
        context.save();
        context.translate(center - 63, y + 22);
        context.scale(1.3, 1.3);
        context.strokeStyle = ink;
        context.lineWidth = 1.8;
        context.lineCap = "round";
        context.lineJoin = "round";
        if (solid) context.fill(iconPaths.get(path));
        else context.stroke(iconPaths.get(path));
        context.restore();
      }
      context.font = "30px sans-serif";
      context.fillText(short, center + (path ? 15 : 0), y + 38, path ? width - 78 : width - 20);
    });
    if (actions.length) {
      context.fillStyle = "#bfdbd8";
      context.font = "26px sans-serif";
      const label = actions[focusedAction]?.[0] ?? actions[0][0];
      context.fillText(`${label} · 扳机确认`, canvas.width / 2, canvas.height - 27, canvas.width - 32);
    }
    gl.bindTexture(gl.TEXTURE_2D, texture);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, canvas);
    badge.text = text;
    badge.recording = recording;
    badge.keys = keys;
    badge.actionKey = actionKey;
    badge.focused = focusedAction;
  }

  function render(viewer, now, badgeText = "", recording = false, keys = "", actions = [], visible = true) {
    gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT);
    if (!viewer) return;
    for (const item of panels) if (!item.image.hasAttribute("src")) item.hasFrame = false;
    const panel = visible && panels.find(item => item.image.naturalWidth && now >= item.nextUpload);
    if (panel) {
      panel.nextUpload = now + 120;
      gl.bindTexture(gl.TEXTURE_2D, panel.texture);
      try {
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, panel.image);
        panel.aspect = panel.image.naturalWidth / panel.image.naturalHeight;
        panel.hasFrame = true;
      } catch (error) {
        if (error.name !== "InvalidStateError") throw error;
      }
    }
    updateBadge(badgeText, recording, keys, actions);
    const badgeView = badgePose(viewer);
    const matrix = viewer.transform.matrix;
    const cameraCenter = add(add(axis(matrix, 12), mul(badgeView.normal, -1.38)), mul(badgeView.up, -.34));
    for (const view of viewer.views) {
      const viewport = layer.getViewport(view);
      gl.viewport(viewport.x, viewport.y, viewport.width, viewport.height);
      gl.uniformMatrix4fv(uniforms.projection, false, view.projectionMatrix);
      gl.uniformMatrix4fv(uniforms.view, false, view.transform.inverse.matrix);
      for (const item of visible ? panels : []) {
        if (!item.hasFrame) continue;
        gl.bindTexture(gl.TEXTURE_2D, item.texture);
        gl.uniform3fv(uniforms.center, add(cameraCenter, mul(badgeView.right, offsets[item.name] * initialScale)));
        gl.uniform3fv(uniforms.right, mul(badgeView.right, item.width));
        gl.uniform3fv(uniforms.up, mul(badgeView.up, item.width / item.aspect));
        gl.uniform1i(uniforms.selected, 0);
        gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      }
      if (badgeText && badge) {
        gl.bindTexture(gl.TEXTURE_2D, badge.texture);
        gl.uniform3fv(uniforms.center, badgeView.center);
        gl.uniform3fv(uniforms.right, mul(badgeView.right, .58));
        gl.uniform3fv(uniforms.up, mul(badgeView.up, .58 * badge.canvas.height / badge.canvas.width));
        gl.uniform1i(uniforms.selected, 0);
        gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      }
    }
  }

  return {render, selectAction};
}
