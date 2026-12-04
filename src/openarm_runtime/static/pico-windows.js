const offsets = {head: 0, left: -.53, right: .53};
const defaultWidth = {head: .58, left: .36, right: .36};
const add = (a, b) => a.map((value, index) => value + b[index]);
const mul = (a, scalar) => a.map(value => value * scalar);
const axis = (matrix, offset) => Array.from(matrix.slice(offset, offset + 3));
// 24-unit line icons. The shared focus caption supplies the action label.
const actionIcons = {
  "双臂回零": ["M3 11l9-8 9 8M6 10v10h12V10M10 20v-6h4v6"],
  "前往等待位": ["M12 17V4m-5 5 5-5 5 5M5 20h14"],
  "停止回位": ["M7 4h10a3 3 0 0 1 3 3v10a3 3 0 0 1-3 3H7a3 3 0 0 1-3-3V7a3 3 0 0 1 3-3z"],
  "开始录制": ["M20 12a8 8 0 1 0-16 0 8 8 0 1 0 16 0z", true],
  "结束录制": ["M7 5h10a2 2 0 0 1 2 2v10a2 2 0 0 1-2 2H7a2 2 0 0 1-2-2V7a2 2 0 0 1 2-2z", true],
  "保存成功": ["M4 12l5 5L20 6"],
  "保存失败": ["M12 3 2 20h20zM12 9v5m0 3h.01"],
  "弃用": ["M4 6h16M9 6V3h6v3M6 6l1 15h10l1-15M10 10v7m4-7v7"],
  "显示相机": ["M5 6h8a2 2 0 0 1 2 2v8a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2V8a2 2 0 0 1 2-2zM15 10l6-4v12l-6-4"],
  "隐藏相机": ["M5 6h8a2 2 0 0 1 2 2v8a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2V8a2 2 0 0 1 2-2zM15 10l6-4v12l-6-4M2 22 22 2"],
  "标定方向": ["M12 2v4m0 12v4M2 12h4m12 0h4M18 12a6 6 0 1 0-12 0 6 6 0 1 0 12 0z"],
  "退出遥操": ["M11 4H4v16h7M9 12h12m-4-4 4 4-4 4"],
  "隐藏预览": ["M2 12c2.5-4.5 6-7 10-7s7.5 2.5 10 7c-2.5 4.5-6 7-10 7s-7.5-2.5-10-7zM15 12a3 3 0 1 1-6 0 3 3 0 1 1 6 0z"],
  "显示预览": ["M3 3l18 18M10.6 10.6a2 2 0 0 0 2.8 2.8M8 5.7A10 10 0 0 1 12 5c4 0 7.5 2.5 10 7a19 19 0 0 1-3 3.8M6 7.2A19 19 0 0 0 2 12c2.5 4.5 6 7 10 7 1.5 0 3-.4 4.3-1.1"],
};

function pill(context, x, y, width, height, fill, stroke) {
  context.beginPath();
  context.roundRect(x, y, width, height, height / 2);
  context.fillStyle = fill;
  context.fill();
  if (stroke) {
    context.strokeStyle = stroke;
    context.lineWidth = 1.5;
    context.stroke();
  }
}

export function createCameraWindows(session, streams, initialScale, layout) {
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
  // Keep rounded canvas edges premultiplied during texture filtering and XR composition.
  gl.pixelStorei(gl.UNPACK_PREMULTIPLY_ALPHA_WEBGL, true);
  gl.enable(gl.BLEND);
  gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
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
  const sensorPanel = layout && document.createElement("canvas");
  const sensorTexture = sensorPanel && gl.createTexture();
  let nextSensorUpload = 0;
  if (sensorPanel) {
    sensorPanel.width = 1200;
    sensorPanel.height = 300;
    gl.bindTexture(gl.TEXTURE_2D, sensorTexture);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
  }

  function drawSensorPanel(tactile) {
    const ctx = sensorPanel.getContext("2d");
    const {width, height} = sensorPanel;
    ctx.clearRect(0, 0, width, height);
    ctx.fillStyle = "#292725eb";
    ctx.beginPath();
    ctx.roundRect(0, 0, width, height, 22);
    ctx.fill();
    const groups = ["left", "center", "right"].map(position => layout[position]).filter(Boolean);
    const weights = groups.map(group => (group.camera ? 2 : 0) + (group.tactile?.length ? 1 : 0));
    const unit = (width - 24) / weights.reduce((total, weight) => total + weight, 0);
    let x = 12;
    for (const [index, group] of groups.entries()) {
      const span = weights[index] * unit;
      if (group.camera) {
        const name = group.camera.split("/")[1].replace(/_wrist$/, "");
        const image = streams.get(name);
        if (image?.naturalWidth) {
          const scale = Math.min((2 * unit - 12) / image.naturalWidth, (height - 24) / image.naturalHeight);
          const w = image.naturalWidth * scale, h = image.naturalHeight * scale;
          const dx = x + (2 * unit - w) / 2, dy = (height - h) / 2;
          ctx.save();
          ctx.beginPath();
          ctx.roundRect(dx, dy, w, h, 12);
          ctx.clip();
          try {
            ctx.drawImage(image, dx, dy, w, h);
          } catch (error) {
            if (error.name !== "InvalidStateError") throw error;
          } finally {
            ctx.restore();
          }
        }
      }
      const pads = group.tactile ?? [];
      for (const [i, name] of pads.entries()) {
        const padWidth = unit / pads.length;
        const left = x + (group.camera ? 2 * unit : 0) + i * padWidth;
        const w = padWidth - 8;
        ctx.fillStyle = "#252833";
        ctx.beginPath();
        ctx.roundRect(left, 24, w, height - 48, 10);
        ctx.fill();
        const points = tactile?.points ?? [];
        if (!points.length) continue;
        const xs = points.map(point => point[0]), ys = points.map(point => point[1]);
        const minX = Math.min(...xs), minY = Math.min(...ys);
        const dx = Math.max(...xs) - minX, dy = Math.max(...ys) - minY;
        const scale = Math.min((w - 14) / (dx || 1), (height - 76) / (dy || 1));
        const forces = tactile.values?.[name];
        for (const [j, [px, py]] of points.entries()) {
          const level = forces?.[j]?.[2] / 255 || 0;
          ctx.fillStyle = forces ? `hsl(${215 - 195 * level} 85% ${24 + 55 * Math.sqrt(level)}%)` : "#545965";
          ctx.beginPath();
          ctx.arc(left + w / 2 + (px - minX - dx / 2) * scale,
                  height / 2 - (py - minY - dy / 2) * scale, Math.min(5, w / 18), 0, 2 * Math.PI);
          ctx.fill();
        }
      }
      x += span;
    }
    gl.bindTexture(gl.TEXTURE_2D, sensorTexture);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, sensorPanel);
  }

  function badgePose(viewer) {
    const matrix = viewer.transform.matrix;
    const up = axis(matrix, 4);
    const normal = axis(matrix, 8);
    return {right: axis(matrix, 0), up, normal,
            center: add(add(axis(matrix, 12), mul(normal, -1.2)), mul(up, -.29))};
  }

  function selectAction(viewer, hands, actions, neutral) {
    const key = JSON.stringify(actions.map(([label, , , id]) => id ?? label));
    if (key !== menuKey) {
      menuKey = key;
      stickArmed = clickArmed = false;
    }
    if (!actions[focusedAction] || actions[focusedAction][2]) {
      focusedAction = actions.findIndex(action => !action[2]);
      clickArmed = false;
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
      for (let step = 1; step <= actions.length; step++) {
        const next = (focusedAction + step * Math.sign(direction) + actions.length) % actions.length;
        if (!actions[next][2]) {
          focusedAction = next;
          break;
        }
      }
      stickArmed = false;
    }
    const pressed = hands.some(({gamepad}) => gamepad.buttons[0]?.pressed);
    if (!pressed) {
      clickArmed = true;
      return false;
    }
    if (!clickArmed || !actions[focusedAction] || actions[focusedAction][2]) return false;
    clickArmed = false;
    actions[focusedAction][1]();
    return true;
  }

  function updateBadge(text, recording, keys, actions) {
    const actionKey = JSON.stringify(actions.map(([label, , disabled]) => [label, disabled]));
    if (!text || (badge?.text === text && badge.recording === recording && badge.keys === keys
        && badge.actionKey === actionKey && badge.focused === focusedAction)) return;
    if (!badge) {
      const canvas = document.createElement("canvas");
      canvas.width = 1536;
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
    canvas.height = 348;
    context.setTransform(2, 0, 0, 2, 0, 0);
    const center = 384;
    context.font = "32px sans-serif";
    context.textAlign = "center";
    context.textBaseline = "middle";
    const caption = text || actions[focusedAction]?.[0] || "";
    const captionWidth = Math.min(744, context.measureText(caption).width + 52);
    pill(context, center - captionWidth / 2, 14, captionWidth, 54,
         recording ? "#55392f" : "#201f1e", "#ffffff29");
    context.fillStyle = "#f4eee6";
    context.fillText(caption, center, 41, captionWidth - 20);
    const spacing = Math.min(92, 736 / Math.max(1, actions.length));
    const size = Math.min(68, spacing - 10);
    const width = (actions.length - 1) * spacing + size + 16;
    const glass = context.createLinearGradient(0, 82, 0, 166);
    glass.addColorStop(0, "#363432");
    glass.addColorStop(1, "#201f1e");
    if (actions.length) pill(context, center - width / 2, 82, width, size + 16, glass);
    actions.forEach(([label, , disabled, id], index) => {
      const focused = index === focusedAction;
      const x = center + (index - (actions.length - 1) / 2) * spacing;
      const y = 90;
      if (index && (id === "record" || id === "preview")) {
        context.fillStyle = "#ffffff39";
        context.fillRect(x - spacing / 2, y + size / 2 - 19, 1.5, 38);
      }
      if (focused) pill(context, x - size / 2, y, size, size, "#625b53", "#a49a8c");
      const [path, solid] = actionIcons[label] || [];
      if (path) {
        if (!iconPaths.has(path)) iconPaths.set(path, new Path2D(path));
        const glyph = Math.min(48, size - 12);
        context.save();
        context.globalAlpha = disabled ? .43 : 1;
        context.fillStyle = context.strokeStyle = label === "开始录制" && !disabled ? "#ff6976" : "#f4eee6";
        context.translate(x - glyph / 2, y + (size - glyph) / 2);
        context.scale(glyph / 24, glyph / 24);
        context.lineWidth = 1.8;
        context.lineCap = "round";
        context.lineJoin = "round";
        if (solid) context.fill(iconPaths.get(path));
        else context.stroke(iconPaths.get(path));
        context.restore();
      }
    });
    gl.bindTexture(gl.TEXTURE_2D, texture);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, canvas);
    badge.text = text;
    badge.recording = recording;
    badge.keys = keys;
    badge.actionKey = actionKey;
    badge.focused = focusedAction;
  }

  function render(viewer, now, badgeText = "", recording = false, keys = "", actions = [], visible = true, tactile) {
    gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT);
    if (!viewer) return;
    for (const item of panels) if (!item.image.hasAttribute("src")) item.hasFrame = false;
    if (sensorPanel && visible && now >= nextSensorUpload) {
      drawSensorPanel(tactile);
      nextSensorUpload = now + 125;
    }
    const panel = !sensorPanel && visible && panels.find(item => item.image.naturalWidth && now >= item.nextUpload);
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
    updateBadge(badgeText || actions[focusedAction]?.[0], recording, keys, actions);
    const badgeView = badgePose(viewer);
    const matrix = viewer.transform.matrix;
    const cameraCenter = add(add(axis(matrix, 12), mul(badgeView.normal, -1.38)), mul(badgeView.up, .32));
    for (const view of viewer.views) {
      const viewport = layer.getViewport(view);
      gl.viewport(viewport.x, viewport.y, viewport.width, viewport.height);
      gl.uniformMatrix4fv(uniforms.projection, false, view.projectionMatrix);
      gl.uniformMatrix4fv(uniforms.view, false, view.transform.inverse.matrix);
      if (sensorPanel && visible) {
        gl.bindTexture(gl.TEXTURE_2D, sensorTexture);
        gl.uniform3fv(uniforms.center, cameraCenter);
        gl.uniform3fv(uniforms.right, mul(badgeView.right, 1.02));
        gl.uniform3fv(uniforms.up, mul(badgeView.up, .255));
        gl.uniform1i(uniforms.selected, 0);
        gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      }
      for (const item of visible && !sensorPanel ? panels : []) {
        if (!item.hasFrame) continue;
        gl.bindTexture(gl.TEXTURE_2D, item.texture);
        gl.uniform3fv(uniforms.center, add(cameraCenter, mul(badgeView.right, offsets[item.name] * initialScale)));
        gl.uniform3fv(uniforms.right, mul(badgeView.right, item.width));
        gl.uniform3fv(uniforms.up, mul(badgeView.up, item.width / item.aspect));
        gl.uniform1i(uniforms.selected, 0);
        gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      }
      if ((badgeText || actions.length) && badge) {
        gl.bindTexture(gl.TEXTURE_2D, badge.texture);
        gl.uniform3fv(uniforms.center, badgeView.center);
        gl.uniform3fv(uniforms.right, mul(badgeView.right, .76));
        gl.uniform3fv(uniforms.up, mul(badgeView.up, .76 * badge.canvas.height / badge.canvas.width));
        gl.uniform1i(uniforms.selected, 0);
        gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      }
    }
  }

  return {render, selectAction, focus(actions, id) {
    const index = actions.findIndex(action => action[3] === id && !action[2]);
    if (index !== -1) {
      focusedAction = index;
      clickArmed = false;
    }
  }};
}
