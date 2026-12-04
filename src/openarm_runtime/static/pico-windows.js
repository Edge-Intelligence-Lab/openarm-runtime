const offsets = {head: 0, left: -.53, right: .53};
const defaultWidth = {head: .58, left: .36, right: .36};
const add = (a, b) => a.map((value, index) => value + b[index]);
const sub = (a, b) => a.map((value, index) => value - b[index]);
const mul = (a, scalar) => a.map(value => value * scalar);
const dot = (a, b) => a.reduce((sum, value, index) => sum + value * b[index], 0);
const axis = (matrix, offset) => Array.from(matrix.slice(offset, offset + 3));

export function pickWindow(panels, ray, right, up, normal) {
  let nearest = null;
  for (const panel of panels) {
    const denominator = dot(ray.direction, normal);
    if (Math.abs(denominator) < 1e-5) continue;
    const distance = dot(sub(panel.center, ray.origin), normal) / denominator;
    if (distance < .12 || (nearest && distance >= nearest.distance)) continue;
    const point = add(ray.origin, mul(ray.direction, distance));
    const local = sub(point, panel.center);
    if (Math.abs(dot(local, right)) <= panel.width / 2
        && Math.abs(dot(local, up)) <= panel.width / (2 * panel.aspect)) {
      nearest = {panel, point, distance};
    }
  }
  return nearest;
}

export function createCameraWindows(session, streams, initialScale, initiallyVisible, visibilityChanged) {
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
      center: null, nextUpload: 0, hasFrame: false};
  });
  let badge;
  let focusedAction = 0;
  let menuKey = "";
  let stickArmed = false;
  let clickArmed = false;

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
    const direction = axes.reduce((largest, axis) => Math.abs(axis) > Math.abs(largest) ? axis : largest, 0);
    if (Math.abs(direction) < .25) stickArmed = true;
    if (stickArmed && Math.abs(direction) > .65) {
      focusedAction = (focusedAction + Math.sign(direction) + actions.length) % actions.length;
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

  let right, up, normal;
  let visible = initiallyVisible;
  let editing = false;
  let layoutHand;
  let triggerWasDown = true;
  let selected = null;
  let drag = null;
  let lastFrame;

  function placePanels(viewer, now) {
    const matrix = viewer.transform.matrix;
    right = axis(matrix, 0);
    up = axis(matrix, 4);
    normal = axis(matrix, 8);
    const position = axis(matrix, 12);
    const center = add(add(add(position, mul(normal, -1.38)), mul(up, -.32)), mul(right, .20));
    for (const [index, panel] of panels.entries()) {
      panel.center = add(center, mul(right, offsets[panel.name] * initialScale));
      panel.nextUpload = now + index * 28;
    }
  }

  function update(viewer, frame, space, controllers, now, layoutPressed) {
    if (!viewer) return editing;
    if (layoutPressed) {
      editing = !editing;
      drag = selected = null;
      triggerWasDown = true;
      if (editing) {
        layoutHand = layoutPressed;
        placePanels(viewer, now);
        if (!visible) {
          visible = true;
          visibilityChanged(true);
        }
      }
    }
    if (!right) placePanels(viewer, now);
    const elapsed = Math.min(.05, (now - (lastFrame ?? now)) / 1000);
    lastFrame = now;

    const controller = controllers.get(layoutHand);
    const pad = controller?.gamepad;
    const trigger = Boolean(pad?.buttons[0]?.pressed);
    if (visible && editing && controller) {
      const pose = frame.getPose(controller.targetRaySpace, space);
      if (pose && !pose.emulatedPosition) {
        const matrix = pose.transform.matrix;
        const ray = {origin: axis(matrix, 12), direction: mul(axis(matrix, 8), -1)};
        const hit = pickWindow(panels, ray, right, up, normal);
        if (!trigger) selected = hit?.panel ?? null;
        if (trigger && !triggerWasDown) {
          const distance = hit?.distance ?? 1.2;
          const point = add(ray.origin, mul(ray.direction, distance));
          const items = hit ? [hit.panel] : panels;
          drag = {distance, items: items.map(panel => ({panel, offset: sub(panel.center, point)}))};
        }
        const stick = pad.axes[3] || 0;
        if (drag && trigger) {
          const point = add(ray.origin, mul(ray.direction, drag.distance));
          for (const item of drag.items) item.panel.center = add(point, item.offset);
        }
        if (selected && Math.abs(stick) > .18) {
          selected.width = Math.min(1.5, Math.max(.14, selected.width * Math.exp(-stick * elapsed * 1.5)));
        }
      } else drag = null;
    }
    if (!trigger) drag = null;
    triggerWasDown = !controller || trigger;
    return editing;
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
    canvas.height = actions.length ? 192 : 96;
    context.fillStyle = recording ? "#572729" : "#192127";
    context.fillRect(0, 0, canvas.width, canvas.height);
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
      const width = canvas.width / actions.length;
      context.fillStyle = index === focusedAction ? "#8be2d2" : "#30474d";
      context.fillRect(index * width + 4, 102, width - 8, 82);
      context.fillStyle = index === focusedAction ? "#102b24" : "#dcfff6";
      context.fillText(label, (index + .5) * width, 143, width - 20);
    });
    gl.bindTexture(gl.TEXTURE_2D, texture);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, canvas);
    badge.text = text;
    badge.recording = recording;
    badge.keys = keys;
    badge.actionKey = actionKey;
    badge.focused = focusedAction;
  }

  function render(viewer, now, badgeText = "", recording = false, keys = "", actions = []) {
    gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT);
    if (!viewer || !right) return;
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
    for (const view of viewer.views) {
      const viewport = layer.getViewport(view);
      gl.viewport(viewport.x, viewport.y, viewport.width, viewport.height);
      gl.uniformMatrix4fv(uniforms.projection, false, view.projectionMatrix);
      gl.uniformMatrix4fv(uniforms.view, false, view.transform.inverse.matrix);
      for (const item of visible ? panels : []) {
        if (!item.hasFrame) continue;
        gl.bindTexture(gl.TEXTURE_2D, item.texture);
        gl.uniform3fv(uniforms.center, item.center);
        gl.uniform3fv(uniforms.right, mul(right, item.width));
        gl.uniform3fv(uniforms.up, mul(up, item.width / item.aspect));
        gl.uniform1i(uniforms.selected, Number(editing && item === selected));
        gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      }
      if (badgeText && badge) {
        gl.bindTexture(gl.TEXTURE_2D, badge.texture);
        gl.uniform3fv(uniforms.center, badgeView.center);
        gl.uniform3fv(uniforms.right, mul(badgeView.right, .58));
        gl.uniform3fv(uniforms.up, mul(badgeView.up, actions.length ? .145 : .0725));
        gl.uniform1i(uniforms.selected, 0);
        gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      }
    }
  }

  function reset() {
    right = null;
    selected = drag = null;
  }
  return {update, render, reset, selectAction};
}
