// SPDX-License-Identifier: GPL-3.0-or-later
// Interactive 60 fps Kodo Obsidian i-ELOOP X-Ray Energy Loop canvas preview.
// Runs only while visible in the viewport (IntersectionObserver) and honors
// prefers-reduced-motion by drawing a single static peak-regen frame.
(function () {
  'use strict';

  var canvas = document.getElementById('eloop-canvas');
  if (!canvas || !canvas.getContext) {
    return;
  }
  var ctx = canvas.getContext('2d');
  if (!ctx) {
    return;
  }

  var W = 800;
  var H = 480;
  var DPR = 2;
  var FONT = '"Inter", -apple-system, BlinkMacSystemFont, "SF Pro Display", "Segoe UI", sans-serif';

  // Exact 3rd-Gen (2014-2016 BM) Mazda3 5-Door Hatchback CAD profile
  var SPEC = { fx: -175.1, rx: 191.5, rTire: 43.63, rRim: 33.26, rArch: 50.10 };

  function Spring(v, k, d) {
    this.v = v;
    this.t = v;
    this.vel = 0;
    this.k = k || 120;
    this.d = d || 20;
  }
  Spring.prototype.step = function (dt) {
    var a = (this.t - this.v) * this.k - this.vel * this.d;
    this.vel += a * dt;
    this.v += this.vel * dt;
  };

  var reducedMotion =
    window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches;

  var state = {
    holdRegen: false,
    speedMph: 44,
    capCharge: 0.72,
    regenKw: 2.1,
    cabinLoadW: 370,
    tripHarvestWh: 48.0,
    tripSavedMi: 1.9,
    capS: new Spring(0.72, 90, 18),
    regenGlowS: new Spring(reducedMotion ? 0.92 : 0.75, 120, 20),
    supplyGlowS: new Spring(0.92, 120, 20),
    assistGlowS: new Spring(0, 120, 20),
    time: 4.8,
    wheelAngle: 0,
    roadScroll: 0,
    regenFlowPx: 22,
    supplyFlowPx: 14
  };

  function measureTabularWidth(str) {
    var digitW = ctx.measureText('0').width;
    var total = 0;
    for (var i = 0; i < str.length; i++) {
      var ch = str[i];
      total += ch >= '0' && ch <= '9' ? digitW : ctx.measureText(ch).width;
    }
    return total;
  }

  function fillTabularText(str, x, y, align) {
    var digitW = ctx.measureText('0').width;
    var totalW = measureTabularWidth(str);
    var curX = align === 'center' ? x - totalW * 0.5 : align === 'right' ? x - totalW : x;
    var prevAlign = ctx.textAlign;
    ctx.textAlign = 'left';
    for (var i = 0; i < str.length; i++) {
      var ch = str[i];
      if (ch >= '0' && ch <= '9') {
        var cw = ctx.measureText(ch).width;
        ctx.fillText(ch, curX + (digitW - cw) * 0.5, y);
        curX += digitW;
      } else {
        ctx.fillText(ch, curX, y);
        curX += ctx.measureText(ch).width;
      }
    }
    ctx.textAlign = prevAlign;
  }

  function drawRoundedRect(x, y, w, h, r) {
    if (typeof ctx.roundRect === 'function') {
      ctx.beginPath();
      ctx.roundRect(x, y, w, h, r);
      return;
    }
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.lineTo(x + w - r, y);
    ctx.quadraticCurveTo(x + w, y, x + w, y + r);
    ctx.lineTo(x + w, y + h - r);
    ctx.quadraticCurveTo(x + w, y + h, x + w - r, y + h);
    ctx.lineTo(x + r, y + h);
    ctx.quadraticCurveTo(x, y + h, x, y + h - r);
    ctx.lineTo(x, y + r);
    ctx.quadraticCurveTo(x, y, x + r, y);
    ctx.closePath();
  }

  function drawTaperedBeam(cx, y, halfW, rgb, alpha, thickness) {
    if (alpha <= 0.01) return;
    var g = ctx.createLinearGradient(cx - halfW, y, cx + halfW, y);
    g.addColorStop(0, 'rgba(' + rgb + ',0)');
    g.addColorStop(0.5, 'rgba(' + rgb + ',' + alpha + ')');
    g.addColorStop(1, 'rgba(' + rgb + ',0)');
    ctx.save();
    ctx.strokeStyle = g;
    ctx.lineWidth = thickness;
    ctx.beginPath();
    ctx.moveTo(cx - halfW, y);
    ctx.lineTo(cx + halfW, y);
    ctx.stroke();
    ctx.lineWidth = thickness * 3.5;
    ctx.globalAlpha = 0.25;
    ctx.stroke();
    ctx.restore();
  }

  function drawTopChrome() {
    ctx.save();
    ctx.strokeStyle = 'rgba(255,255,255,0.92)';
    ctx.lineWidth = 2.4;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.beginPath();
    ctx.moveTo(41, 24);
    ctx.lineTo(31, 34);
    ctx.lineTo(41, 44);
    ctx.stroke();

    ctx.fillStyle = '#22C55E';
    ctx.beginPath();
    ctx.arc(656, 34, 3.8, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = 'rgba(226,232,240,0.85)';
    ctx.lineWidth = 1.6;
    [5, 8.5].forEach(function (r) {
      ctx.beginPath();
      ctx.arc(678, 38, r, -Math.PI * 0.78, -Math.PI * 0.22);
      ctx.stroke();
    });
    ctx.fillStyle = 'rgba(226,232,240,0.9)';
    ctx.beginPath();
    ctx.arc(678, 39, 1.5, 0, Math.PI * 2);
    ctx.fill();

    ctx.font = '500 22px ' + FONT;
    ctx.fillStyle = '#FFFFFF';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    ctx.fillText('10:14', 764, 34);

    var tabs = ['i-ELOOP', 'Economy', 'Maintenance'];
    var xs = [208, 400, 592];
    for (var i = 0; i < tabs.length; i++) {
      var foc = i === 0;
      ctx.font = (foc ? '500 22px ' : '400 19px ') + FONT;
      ctx.fillStyle = foc ? '#FFFFFF' : 'rgba(203,213,225,0.62)';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(tabs[i], xs[i], 78);
      if (foc) {
        drawTaperedBeam(xs[i], 98, 58, '56,189,248', 0.92, 1.8);
      }
    }
    ctx.restore();
  }

  function drawEnergyStream(x0, y0, x1, y1, rgb, intensity, flowPx) {
    ctx.save();
    ctx.strokeStyle = 'rgba(148,163,184,0.18)';
    ctx.lineWidth = 2.0;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(x0, y0);
    ctx.lineTo(x1, y1);
    ctx.stroke();

    if (intensity > 0.04) {
      var dx = x1 - x0;
      var dy = y1 - y0;
      var len = Math.max(1, Math.sqrt(dx * dx + dy * dy));
      var ux = dx / len;
      var uy = dy / len;

      ctx.strokeStyle = 'rgba(' + rgb + ',' + 0.22 * intensity + ')';
      ctx.lineWidth = 10.0;
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      ctx.lineTo(x1, y1);
      ctx.stroke();

      ctx.strokeStyle = 'rgba(' + rgb + ',' + 0.88 * intensity + ')';
      ctx.lineWidth = 2.6;
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      ctx.lineTo(x1, y1);
      ctx.stroke();

      var spacing = 30;
      var off = ((flowPx % spacing) + spacing) % spacing;
      for (var d = off; d < len; d += spacing) {
        var raw = d / len;
        var px = x0 + dx * raw;
        var py = y0 + dy * raw;
        var edgeFade = Math.sin(raw * Math.PI);
        var tailLen = Math.min(d, 15);
        if (tailLen > 2) {
          var tx = px - ux * tailLen;
          var ty = py - uy * tailLen;
          var tg = ctx.createLinearGradient(tx, ty, px, py);
          tg.addColorStop(0, 'rgba(' + rgb + ',0)');
          tg.addColorStop(1, 'rgba(255,255,255,' + 0.72 * intensity * edgeFade + ')');
          ctx.strokeStyle = tg;
          ctx.lineWidth = 3.2;
          ctx.beginPath();
          ctx.moveTo(tx, ty);
          ctx.lineTo(px, py);
          ctx.stroke();
        }
        var pg = ctx.createRadialGradient(px, py, 0, px, py, 12);
        pg.addColorStop(0, 'rgba(255,255,255,' + 0.95 * intensity * edgeFade + ')');
        pg.addColorStop(0.35, 'rgba(' + rgb + ',' + 0.75 * intensity * edgeFade + ')');
        pg.addColorStop(1, 'rgba(' + rgb + ',0)');
        ctx.fillStyle = pg;
        ctx.beginPath();
        ctx.arc(px, py, 12, 0, Math.PI * 2);
        ctx.fill();
      }
    }
    ctx.restore();
  }

  function drawMazdaWireframe(cx, cy, scale, strokeColor, alpha) {
    ctx.save();
    ctx.translate(cx, cy);
    ctx.scale(scale, scale);
    ctx.globalAlpha = alpha;
    ctx.strokeStyle = strokeColor;
    ctx.lineWidth = 1.65 / scale;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';

    var fx = SPEC.fx;
    var rx = SPEC.rx;
    var rArch = SPEC.rArch;
    var fA0 = Math.atan2(17.9, -221.8 - fx);
    var fA1 = Math.atan2(18.0, -128.3 - fx);
    var rA0 = Math.atan2(17.6, 144.6 - rx);
    var rA1 = Math.atan2(12.9, 239.9 - rx);

    ctx.beginPath();
    ctx.moveTo(-221.8, 17.9);
    ctx.bezierCurveTo(-247.4, 19.2, -274.1, 19.2, -288.5, 17.6);
    ctx.bezierCurveTo(-297.1, 14.9, -297.9, 2.6, -298.4, -10.8);
    ctx.bezierCurveTo(-299.2, -19.0, -300.0, -26.2, -299.8, -32.3);
    ctx.bezierCurveTo(-300.4, -38.5, -300.0, -45.7, -296.3, -48.8);
    ctx.bezierCurveTo(-281.3, -60.1, -256.7, -68.7, -229.0, -74.0);
    ctx.bezierCurveTo(-193.0, -81.0, -154.0, -86.8, -117.0, -90.5);
    ctx.bezierCurveTo(-80.1, -110.4, -39.0, -131.5, -1.0, -141.8);
    ctx.bezierCurveTo(22.6, -147.9, 47.2, -149.4, 70.8, -149.2);
    ctx.bezierCurveTo(116.0, -148.8, 165.3, -144.7, 201.2, -137.7);
    ctx.lineTo(236.8, -138.9);
    ctx.lineTo(230.0, -130.9);
    ctx.bezierCurveTo(246.4, -120.6, 263.9, -109.8, 277.2, -100.7);
    ctx.bezierCurveTo(288.5, -96.0, 295.7, -89.2, 295.7, -80.6);
    ctx.bezierCurveTo(295.5, -73.4, 293.0, -67.9, 290.6, -63.1);
    ctx.bezierCurveTo(297.5, -51.8, 300.8, -38.5, 300.0, -25.2);
    ctx.bezierCurveTo(299.8, -13.9, 298.8, -4.2, 295.7, 1.5);
    ctx.bezierCurveTo(283.4, 9.3, 261.8, 12.2, 239.9, 12.9);
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(-128.3, 18.0);
    ctx.lineTo(144.6, 17.6);
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(fx, 0, rArch, fA0, fA1 + Math.PI * 2, false);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(rx, 0, rArch, rA0, rA1 + Math.PI * 2, false);
    ctx.stroke();

    ctx.lineWidth = 1.25 / scale;
    ctx.globalAlpha = alpha * 0.78;
    ctx.beginPath();
    ctx.moveTo(-95.5, -84.3);
    ctx.bezierCurveTo(-55.4, -112.4, -6.2, -136.0, 48.3, -138.5);
    ctx.bezierCurveTo(107.8, -140.6, 159.1, -130.3, 183.8, -115.9);
    ctx.bezierCurveTo(178.6, -108.3, 167.4, -101.5, 152.0, -98.0);
    ctx.bezierCurveTo(87.3, -90.5, -19.5, -85.7, -95.5, -84.3);
    ctx.closePath();
    ctx.stroke();

    ctx.globalAlpha = alpha * 0.36;
    ctx.beginPath();
    ctx.moveTo(56.5, -138.5);
    ctx.lineTo(45.2, -89.2);
    ctx.stroke();

    ctx.globalAlpha = alpha * 0.76;
    ctx.lineWidth = 1.35 / scale;
    ctx.beginPath();
    ctx.moveTo(-288.5, -41.6);
    ctx.quadraticCurveTo(-252.6, -60.1, -212.5, -63.1);
    ctx.quadraticCurveTo(-241.3, -46.1, -273.1, -38.5);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(235.1, -89.2);
    ctx.quadraticCurveTo(265.9, -91.9, 293.0, -87.2);
    ctx.quadraticCurveTo(295.7, -78.1, 290.6, -69.3);
    ctx.quadraticCurveTo(261.8, -74.0, 235.1, -89.2);
    ctx.stroke();
    ctx.restore();
  }

  function drawFrame() {
    ctx.save();
    ctx.scale(DPR, DPR);
    ctx.fillStyle = '#000000';
    ctx.fillRect(0, 0, W, H);

    drawTopChrome();

    var regenI = state.regenGlowS.v;
    var supplyI = state.supplyGlowS.v;
    var assistI = state.assistGlowS.v;
    var capFrac = Math.max(0, state.capS.v);
    var capV = 12.0 + capFrac * 13.0;

    var yApex = 344;
    var bow = 14;
    function arcY(x) {
      var u = (x - 400) / 372;
      return yApex + bow * u * u;
    }

    var carCx = 400;
    var carScale = 0.98;
    var frontX = carCx + SPEC.fx * carScale;
    var rearX = carCx + SPEC.rx * carScale;
    var tireR = SPEC.rTire * carScale;
    var rimR = SPEC.rRim * carScale;
    var wheelYFront = arcY(frontX) - tireR;
    var wheelYRear = arcY(rearX) - tireR;
    var wheelYMid = (wheelYFront + wheelYRear) * 0.5;

    var moodRgb =
      regenI > 0.25 ? '56,189,248' : supplyI > 0.25 ? '52,211,153' : '148,163,184';

    // Sky glow above curved Kodo horizon
    ctx.save();
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(W, 0);
    ctx.lineTo(W, arcY(W));
    ctx.lineTo(772, yApex + bow);
    ctx.quadraticCurveTo(400, yApex - bow, 28, yApex + bow);
    ctx.lineTo(0, arcY(0));
    ctx.closePath();
    ctx.clip();
    var ag = ctx.createRadialGradient(406, yApex - 36, 18, 406, yApex - 36, 430);
    ag.addColorStop(0, 'rgba(' + moodRgb + ',' + (0.2 + regenI * 0.14) + ')');
    ag.addColorStop(0.55, 'rgba(' + moodRgb + ',' + (0.065 + regenI * 0.045) + ')');
    ag.addColorStop(1, 'rgba(' + moodRgb + ',0)');
    ctx.fillStyle = ag;
    ctx.fillRect(0, 0, W, H);

    var skyGrad = ctx.createLinearGradient(0, yApex - 140, 0, yApex + bow);
    skyGrad.addColorStop(0, 'rgba(' + moodRgb + ',0)');
    skyGrad.addColorStop(1, 'rgba(' + moodRgb + ',' + (0.09 + regenI * 0.06) + ')');
    ctx.fillStyle = skyGrad;
    ctx.fillRect(0, yApex - 140, W, 180);
    ctx.restore();

    // Soft under-horizon reflection
    ctx.save();
    ctx.beginPath();
    ctx.moveTo(0, arcY(0));
    ctx.lineTo(28, yApex + bow);
    ctx.quadraticCurveTo(400, yApex - bow, 772, yApex + bow);
    ctx.lineTo(W, arcY(W));
    ctx.lineTo(W, H);
    ctx.lineTo(0, H);
    ctx.closePath();
    ctx.clip();
    var underG = ctx.createRadialGradient(400, yApex + 4, 10, 400, yApex + 4, 340);
    underG.addColorStop(0, 'rgba(' + moodRgb + ',' + (0.11 + regenI * 0.07) + ')');
    underG.addColorStop(0.32, 'rgba(' + moodRgb + ',' + (0.03 + regenI * 0.02) + ')');
    underG.addColorStop(1, 'rgba(' + moodRgb + ',0)');
    ctx.fillStyle = underG;
    ctx.fillRect(0, yApex - 20, W, 160);
    ctx.restore();

    drawMazdaWireframe(carCx, wheelYMid, carScale, 'rgba(192,216,242,0.42)', 1.0);

    // Curved Kodo horizon road line
    ctx.save();
    var hg = ctx.createLinearGradient(28, yApex, 772, yApex);
    hg.addColorStop(0, 'rgba(' + moodRgb + ',0)');
    hg.addColorStop(0.22, 'rgba(' + moodRgb + ',0.50)');
    hg.addColorStop(0.5, 'rgba(' + moodRgb + ',0.86)');
    hg.addColorStop(0.78, 'rgba(' + moodRgb + ',0.50)');
    hg.addColorStop(1, 'rgba(' + moodRgb + ',0)');
    ctx.strokeStyle = hg;
    ctx.lineWidth = 1.57;
    ctx.beginPath();
    ctx.moveTo(28, yApex + bow);
    ctx.quadraticCurveTo(400, yApex - bow, 772, yApex + bow);
    ctx.stroke();
    ctx.lineWidth = 5.4;
    ctx.globalAlpha = 0.22;
    ctx.stroke();
    ctx.restore();

    // Moving road velocity ticks + tire contact arcs
    ctx.save();
    var tickSpacing = 42;
    var roadOff = ((state.roadScroll % tickSpacing) + tickSpacing) % tickSpacing;
    for (var rx = 38 + roadOff; rx <= 762; rx += tickSpacing) {
      var edgeFade = Math.sin(((rx - 38) / (762 - 38)) * Math.PI);
      ctx.strokeStyle = 'rgba(226,240,255,' + 0.44 * edgeFade + ')';
      ctx.lineWidth = 2.0;
      ctx.lineCap = 'round';
      ctx.beginPath();
      ctx.moveTo(rx, arcY(rx));
      ctx.lineTo(rx + 10, arcY(rx + 10));
      ctx.stroke();
    }
    [
      [frontX, true],
      [rearX, false]
    ].forEach(function (pair) {
      var wx = pair[0];
      var isFront = pair[1];
      var isRegenContact = isFront && regenI > 0.2 && state.speedMph > 1.5;
      var cRgb = isRegenContact ? '56,189,248' : '226,240,255';
      var cA = isRegenContact ? 0.9 * regenI : 0.48;
      var g = ctx.createLinearGradient(wx - 28, arcY(wx - 28), wx + 28, arcY(wx + 28));
      g.addColorStop(0, 'rgba(' + cRgb + ',0)');
      g.addColorStop(0.5, 'rgba(' + cRgb + ',' + cA + ')');
      g.addColorStop(1, 'rgba(' + cRgb + ',0)');
      ctx.strokeStyle = g;
      ctx.lineWidth = 2.6;
      ctx.beginPath();
      ctx.moveTo(wx - 28, arcY(wx - 28));
      ctx.quadraticCurveTo(wx, arcY(wx) - 1, wx + 28, arcY(wx + 28));
      ctx.stroke();
      ctx.lineWidth = 8.0;
      ctx.globalAlpha = 0.24;
      ctx.stroke();
      ctx.globalAlpha = 1;
    });
    ctx.restore();

    // Transparent line-art 18" 10-spoke wheels
    var motionBlur = Math.max(0, Math.min(1, (state.speedMph - 24) / 38));
    [
      [frontX, wheelYFront, true],
      [rearX, wheelYRear, false]
    ].forEach(function (wSpec) {
      var wx = wSpec[0];
      var wy = wSpec[1];
      var isFront = wSpec[2];
      var wheelGlow = isFront ? regenI * Math.min(1, state.speedMph / 6) : 0;
      ctx.save();
      if (wheelGlow > 0.05) {
        var wg = ctx.createRadialGradient(wx, wy, 6, wx, wy, tireR + 22);
        wg.addColorStop(0, 'rgba(56,189,248,' + 0.42 * wheelGlow + ')');
        wg.addColorStop(1, 'rgba(56,189,248,0)');
        ctx.fillStyle = wg;
        ctx.beginPath();
        ctx.arc(wx, wy, tireR + 22, 0, Math.PI * 2);
        ctx.fill();
      }

      ctx.strokeStyle = wheelGlow > 0.15 ? 'rgba(125,211,252,0.88)' : 'rgba(186,208,232,0.42)';
      ctx.lineWidth = 1.7;
      ctx.beginPath();
      ctx.arc(wx, wy, tireR, 0, Math.PI * 2);
      ctx.stroke();

      for (var m = 0; m < 4; m++) {
        var ma = -state.wheelAngle + m * (Math.PI * 0.5);
        ctx.strokeStyle =
          wheelGlow > 0.15
            ? 'rgba(125,211,252,' + 0.32 * wheelGlow * (1 - 0.5 * motionBlur) + ')'
            : 'rgba(186,208,232,' + 0.16 * (1 - 0.5 * motionBlur) + ')';
        ctx.lineWidth = 1.2;
        ctx.lineCap = 'round';
        ctx.beginPath();
        ctx.arc(wx, wy, (tireR + rimR) * 0.5, ma, ma + 0.26);
        ctx.stroke();
      }

      if (motionBlur > 0.05) {
        ctx.strokeStyle =
          wheelGlow > 0.15
            ? 'rgba(125,211,252,' + 0.22 * motionBlur + ')'
            : 'rgba(216,230,246,' + 0.15 * motionBlur + ')';
        ctx.lineWidth = 7.5;
        ctx.beginPath();
        ctx.arc(wx, wy, rimR * 0.72, 0, Math.PI * 2);
        ctx.stroke();
      }

      ctx.strokeStyle = wheelGlow > 0.15 ? '#BAE6FD' : 'rgba(224,236,248,0.68)';
      ctx.lineWidth = 1.85;
      ctx.beginPath();
      ctx.arc(wx, wy, rimR, 0, Math.PI * 2);
      ctx.stroke();

      ctx.strokeStyle = wheelGlow > 0.15 ? 'rgba(125,211,252,0.55)' : 'rgba(148,163,184,0.24)';
      ctx.lineWidth = 1.1;
      ctx.beginPath();
      ctx.arc(wx, wy, rimR * 0.56, 0, Math.PI * 2);
      ctx.stroke();

      ctx.lineWidth = 1.45;
      ctx.strokeStyle =
        wheelGlow > 0.15
          ? '#E0F2FE'
          : 'rgba(226,238,250,' + 0.64 * (1 - 0.35 * motionBlur) + ')';
      for (var k = 0; k < 10; k++) {
        var a = -state.wheelAngle + (k * Math.PI * 2) / 10;
        ctx.beginPath();
        ctx.moveTo(wx + Math.cos(a) * 6.5, wy + Math.sin(a) * 6.5);
        ctx.lineTo(wx + Math.cos(a) * (rimR - 1.0), wy + Math.sin(a) * (rimR - 1.0));
        ctx.stroke();
      }

      ctx.strokeStyle = wheelGlow > 0.15 ? '#BAE6FD' : 'rgba(226,238,250,0.72)';
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.arc(wx, wy, 6.2, 0, Math.PI * 2);
      ctx.stroke();
      ctx.fillStyle = wheelGlow > 0.15 ? '#FFFFFF' : 'rgba(226,238,250,0.82)';
      ctx.beginPath();
      ctx.arc(wx, wy, 1.9, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
    });

    // Live road speed readout
    ctx.save();
    ctx.font = '500 18px ' + FONT;
    ctx.fillStyle = 'rgba(203,213,225,0.74)';
    ctx.textBaseline = 'middle';
    fillTabularText(Math.round(state.speedMph) + ' mph', 44, arcY(74) - 18, 'left');
    ctx.restore();

    // i-ELOOP power topology: Wheel -> ALT -> EDLC Capacitor -> DC-DC -> Cabin 12V
    var ny = 242;
    var altX = 286;
    var capX = 408;
    var dcX = 516;
    var cabX = 610;
    var cabY = 233;

    drawEnergyStream(frontX + 6, wheelYFront - 6, altX - 15, ny + 15, '56,189,248', regenI, state.regenFlowPx);
    drawEnergyStream(altX + 22, ny, capX - 48, ny, '56,189,248', regenI, state.regenFlowPx);
    drawEnergyStream(capX + 48, ny, dcX - 23, ny, '52,211,153', supplyI, state.supplyFlowPx);
    drawEnergyStream(dcX + 23, ny - 3, cabX - 22, cabY + 4, '52,211,153', supplyI, state.supplyFlowPx);

    // Variable Alternator node
    ctx.save();
    var altRegen = regenI > 0.2;
    ctx.fillStyle = altRegen ? 'rgba(14,42,68,0.92)' : 'rgba(12,18,28,0.88)';
    ctx.strokeStyle = altRegen ? '#7DD3FC' : 'rgba(186,206,230,0.48)';
    ctx.lineWidth = altRegen ? 2.2 : 1.5;
    ctx.beginPath();
    ctx.arc(altX, ny, 21, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    ctx.font = '600 18px ' + FONT;
    ctx.fillStyle = altRegen ? '#E0F2FE' : 'rgba(203,213,225,0.78)';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('ALT', altX, ny);
    ctx.font = '400 18px ' + FONT;
    ctx.fillStyle = 'rgba(203,213,225,0.72)';
    ctx.fillText(altRegen ? '25V' : 'Free', altX, ny + 35);
    ctx.restore();

    // EDLC Supercapacitor core
    ctx.save();
    var R = 46;
    var startA = -Math.PI * 0.5;
    var capRgb = regenI > 0.25 ? '56,189,248' : '52,211,153';
    var capCol = regenI > 0.25 ? '#7DD3FC' : '#6EE7B7';

    ctx.fillStyle = 'rgba(5,9,15,0.92)';
    ctx.beginPath();
    ctx.arc(capX, ny, R, 0, Math.PI * 2);
    ctx.fill();

    var innerG = ctx.createRadialGradient(capX, ny, 4, capX, ny, R);
    innerG.addColorStop(0, 'rgba(' + capRgb + ',' + (0.1 + 0.14 * capFrac) * (1 + 0.45 * regenI) + ')');
    innerG.addColorStop(0.75, 'rgba(' + capRgb + ',' + (0.03 + 0.05 * capFrac) + ')');
    innerG.addColorStop(1, 'rgba(' + capRgb + ',0)');
    ctx.fillStyle = innerG;
    ctx.beginPath();
    ctx.arc(capX, ny, R, 0, Math.PI * 2);
    ctx.fill();

    ctx.strokeStyle = 'rgba(255,255,255,0.12)';
    ctx.lineWidth = 3.0;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.arc(capX, ny, R - 4, 0, Math.PI * 2);
    ctx.stroke();

    if (capFrac > 0.015) {
      var endA = startA + Math.min(0.998, capFrac) * Math.PI * 2;
      ctx.strokeStyle = 'rgba(' + capRgb + ',' + (0.22 + 0.14 * regenI) + ')';
      ctx.lineWidth = 11;
      ctx.beginPath();
      ctx.arc(capX, ny, R - 4, startA, endA);
      ctx.stroke();
      ctx.strokeStyle = 'rgba(' + capRgb + ',0.72)';
      ctx.lineWidth = 5.0;
      ctx.beginPath();
      ctx.arc(capX, ny, R - 4, startA, endA);
      ctx.stroke();
      ctx.strokeStyle = capCol;
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.arc(capX, ny, R - 4, startA, endA);
      ctx.stroke();

      var tx = capX + Math.cos(endA) * (R - 4);
      var ty = ny + Math.sin(endA) * (R - 4);
      var orbG = ctx.createRadialGradient(tx, ty, 0, tx, ty, 13 + regenI * 5);
      orbG.addColorStop(0, 'rgba(255,255,255,0.98)');
      orbG.addColorStop(0.35, 'rgba(' + capRgb + ',0.75)');
      orbG.addColorStop(1, 'rgba(' + capRgb + ',0)');
      ctx.fillStyle = orbG;
      ctx.beginPath();
      ctx.arc(tx, ty, 13 + regenI * 5, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = '#FFFFFF';
      ctx.beginPath();
      ctx.arc(tx, ty, 3.4, 0, Math.PI * 2);
      ctx.fill();
    }

    ctx.textBaseline = 'middle';
    ctx.font = '600 26px ' + FONT;
    ctx.fillStyle = '#FFFFFF';
    fillTabularText(Math.round(capFrac * 100) + '%', capX, ny - 8, 'center');
    ctx.font = '500 18px ' + FONT;
    ctx.fillStyle = regenI > 0.25 ? '#BAE6FD' : '#A7F3D0';
    fillTabularText(capV.toFixed(1) + ' V', capX, ny + 16, 'center');
    ctx.font = '400 18px ' + FONT;
    ctx.fillStyle = 'rgba(203,213,225,0.76)';
    ctx.textAlign = 'center';
    ctx.fillText('EDLC Capacitor', capX, ny + R + 15);
    ctx.restore();

    // DC-DC node
    ctx.save();
    ctx.fillStyle = 'rgba(10,44,36,0.92)';
    ctx.strokeStyle = '#6EE7B7';
    ctx.lineWidth = 2.0;
    drawRoundedRect(dcX - 22, ny - 20, 44, 40, 10);
    ctx.fill();
    ctx.stroke();
    ctx.font = '600 18px ' + FONT;
    ctx.fillStyle = '#D1FAE5';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('DC', dcX, ny);
    ctx.font = '400 18px ' + FONT;
    ctx.fillStyle = 'rgba(203,213,225,0.72)';
    ctx.fillText('12V', dcX, ny + 35);
    ctx.restore();

    // Cabin 12V node
    ctx.save();
    ctx.fillStyle = 'rgba(10,44,36,0.92)';
    ctx.strokeStyle = '#6EE7B7';
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    ctx.arc(cabX, cabY, 20, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = '#A7F3D0';
    ctx.beginPath();
    ctx.moveTo(cabX + 3, cabY - 10);
    ctx.lineTo(cabX - 6, cabY + 1);
    ctx.lineTo(cabX, cabY + 1);
    ctx.lineTo(cabX - 3, cabY + 10);
    ctx.lineTo(cabX + 6, cabY - 1);
    ctx.lineTo(cabX, cabY - 1);
    ctx.closePath();
    ctx.fill();
    ctx.font = '400 18px ' + FONT;
    ctx.fillStyle = 'rgba(203,213,225,0.72)';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('Cabin', cabX, cabY - 32);
    ctx.restore();

    // Bottom 4 live telemetry readouts
    var loadW10 = Math.round(state.cabinLoadW / 10) * 10;
    var stats = [
      {
        x: 118,
        val: regenI > 0.25 ? '+' + state.regenKw.toFixed(1) + ' kW' : '-' + loadW10 + ' W',
        lbl: regenI > 0.25 ? 'Regen Power' : 'From Capacitor',
        col: regenI > 0.25 ? '#7DD3FC' : '#A7F3D0'
      },
      { x: 306, val: capV.toFixed(1) + ' V', lbl: 'Capacitor', col: '#FFFFFF' },
      { x: 494, val: loadW10 + ' W', lbl: '12V Load', col: '#FFFFFF' },
      {
        x: 682,
        val: '+' + state.tripSavedMi.toFixed(1) + ' mi',
        lbl: Math.round(state.tripHarvestWh) + ' Wh Saved',
        col: '#BAE6FD'
      }
    ];
    for (var s = 0; s < stats.length; s++) {
      var st = stats[s];
      ctx.save();
      ctx.textBaseline = 'middle';
      ctx.font = '600 25px ' + FONT;
      ctx.fillStyle = st.col;
      fillTabularText(st.val, st.x, 396, 'center');
      ctx.font = '400 18px ' + FONT;
      ctx.fillStyle = 'rgba(203,213,225,0.74)';
      fillTabularText(st.lbl, st.x, 428, 'center');
      ctx.restore();
    }

    ctx.restore();
  }

  function stepPhysics(dt) {
    var mode;
    if (state.holdRegen) {
      mode = 'regen';
    } else {
      var cyc = state.time % 14.0;
      if (cyc < 4.5) mode = 'cruise';
      else if (cyc < 9.0) mode = 'regen';
      else if (cyc < 10.5) mode = 'idle';
      else mode = 'accel';
    }

    state.cabinLoadW = 365 + Math.sin(state.time * 0.7) * 28;
    if (mode === 'regen') {
      state.speedMph = Math.max(8, state.speedMph - 11.5 * dt);
      var movingFactor = Math.min(1.0, state.speedMph / 10.0);
      var headroom = Math.max(0.14, 1.0 - state.capCharge * 0.72);
      state.regenKw = state.capCharge < 0.99 ? 2.55 * headroom * movingFactor : 0.0;
      state.capCharge = Math.min(0.98, state.capCharge + 0.13 * movingFactor * dt);
      state.tripHarvestWh += (state.regenKw * 1000 * dt) / 3600 * 6;
      state.tripSavedMi = 1.8 + (state.tripHarvestWh - 46.2) * 0.04;
      state.regenGlowS.t = state.capCharge < 0.99 ? 0.4 + 0.6 * movingFactor : 0.0;
      state.supplyGlowS.t = 0.92;
    } else if (mode === 'accel') {
      state.speedMph = Math.min(62, state.speedMph + 12.0 * dt);
      state.regenKw = 0.0;
      state.capCharge = Math.max(0.32, state.capCharge - 0.04 * dt);
      state.regenGlowS.t = 0.0;
      state.supplyGlowS.t = 1.0;
    } else if (mode === 'idle') {
      state.speedMph = Math.max(0, state.speedMph - 16 * dt);
      state.regenKw = 0.0;
      state.capCharge = Math.max(0.32, state.capCharge - 0.025 * dt);
      state.regenGlowS.t = 0.0;
      state.supplyGlowS.t = 1.0;
    } else {
      state.speedMph += (46 - state.speedMph) * dt * 1.4;
      state.regenKw = 0.0;
      state.capCharge = Math.max(0.35, state.capCharge - 0.03 * dt);
      state.regenGlowS.t = 0.0;
      state.supplyGlowS.t = 1.0;
    }

    var wheelRadPerSec =
      state.speedMph <= 0.15 ? 0 : (state.speedMph * 0.42) / (1 + state.speedMph * 0.022);
    state.wheelAngle += dt * wheelRadPerSec;
    state.roadScroll += dt * (wheelRadPerSec * SPEC.rTire * 0.98);
    state.regenFlowPx += dt * (56 + state.regenKw * 42);
    state.supplyFlowPx += dt * 56;

    state.capS.t = state.capCharge;
    state.capS.step(dt);
    state.regenGlowS.step(dt);
    state.supplyGlowS.step(dt);
    state.assistGlowS.step(dt);
  }

  // Interactive press-and-hold on the display for instant braking regen
  canvas.addEventListener('pointerdown', function () {
    state.holdRegen = true;
    if (state.speedMph < 22) state.speedMph = 48;
    if (state.capCharge > 0.92) state.capCharge = 0.62;
  });
  window.addEventListener('pointerup', function () {
    state.holdRegen = false;
  });
  window.addEventListener('pointercancel', function () {
    state.holdRegen = false;
  });

  drawFrame();
  if (reducedMotion) {
    return;
  }

  var running = false;
  var rafId = 0;
  var lastTs = 0;

  function tick(ts) {
    if (!running) return;
    if (!lastTs) lastTs = ts;
    var dt = Math.min(0.035, (ts - lastTs) / 1000);
    lastTs = ts;
    state.time += dt;
    stepPhysics(dt);
    drawFrame();
    rafId = window.requestAnimationFrame(tick);
  }

  function start() {
    if (running) return;
    running = true;
    lastTs = 0;
    rafId = window.requestAnimationFrame(tick);
  }

  function stop() {
    running = false;
    if (rafId) {
      window.cancelAnimationFrame(rafId);
      rafId = 0;
    }
  }

  if ('IntersectionObserver' in window) {
    var io = new IntersectionObserver(
      function (entries) {
        if (entries[0] && entries[0].isIntersecting) start();
        else stop();
      },
      { threshold: 0.05 }
    );
    io.observe(canvas);
  } else {
    start();
  }
})();
