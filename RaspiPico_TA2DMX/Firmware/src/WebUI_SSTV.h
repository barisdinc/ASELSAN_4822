#ifndef WEBUI_SSTV_H
#define WEBUI_SSTV_H

#include <Arduino.h>
#include <WebServer.h>
#include "main.h"

// ============================================================================
// SSTV BACKEND ENDPOINT'LERI (/sstv.js ve /api/sstv_tx)
// 8000 Hz 8-Bit PCM Base64 Akisi -> 16 KB Donanimsal Ring Buffer (2.05 sn)
// ============================================================================

static int8_t sstvB64Val(char c) {
    if (c >= 'A' && c <= 'Z') return (int8_t)(c - 'A');
    if (c >= 'a' && c <= 'z') return (int8_t)(c - 'a' + 26);
    if (c >= '0' && c <= '9') return (int8_t)(c - '0' + 52);
    if (c == '+' || c == '-') return 62;
    if (c == '/' || c == '_') return 63;
    return -1;
}

static uint16_t sstvTxQueuedBytes() {
    uint16_t head = audioTxHead;
    uint16_t tail = audioTxTail;
    return (uint16_t)((head - tail) & (AUDIO_TX_RING_SIZE - 1));
}

static uint16_t sstvTxFreeBytes() {
    uint16_t q = sstvTxQueuedBytes();
    return (uint16_t)((AUDIO_TX_RING_SIZE - 1) - q);
}

// ============================================================================
// ROBOT36-STIL SSTV DECODER + ENCODER JAVASCRIPT MOTORU (/sstv.js)
// Desteklenen 15 Mod: Robot 36/72, Martin 1/2, Scottie 1/2/DX,
//                     PD 50/90/120/160/180/240/290, Wraase SC2-180
// ============================================================================
const char* sstvJsScript = R"sstvjs(
(function() {
'use strict';

const FS = 8000;

// Dayton Paper / xdsopl Robot36 tam zamanlama ve VIS tablosu
const SSTV_MODES = {
    R36:     { key:'R36',     name:'Robot 36',       vis:8,  w:320, h:240, type:'robot36', syncMs:9.0,    porchMs:3.0,  sepMs:4.5,  sepPorchMs:1.5, yMs:88.0,    cMs:44.0,   approxSec:36  },
    R72:     { key:'R72',     name:'Robot 72',       vis:12, w:320, h:240, type:'robot72', syncMs:9.0,    porchMs:3.0,  sepMs:4.5,  sepPorchMs:1.5, yMs:138.0,   cMs:69.0,   approxSec:72  },
    M1:      { key:'M1',      name:'Martin 1',       vis:44, w:320, h:256, type:'martin',  syncMs:4.862,  porchMs:0.572,sepMs:0.572,colMs:146.432, approxSec:114 },
    M2:      { key:'M2',      name:'Martin 2',       vis:40, w:320, h:256, type:'martin',  syncMs:4.862,  porchMs:0.572,sepMs:0.572,colMs:73.216,  approxSec:58  },
    S1:      { key:'S1',      name:'Scottie 1',      vis:60, w:320, h:256, type:'scottie', syncMs:9.0,    porchMs:1.5,  sepMs:1.5,  colMs:138.240, approxSec:110 },
    S2:      { key:'S2',      name:'Scottie 2',      vis:56, w:320, h:256, type:'scottie', syncMs:9.0,    porchMs:1.5,  sepMs:1.5,  colMs:88.064,  approxSec:71  },
    SDX:     { key:'SDX',     name:'Scottie DX',     vis:76, w:320, h:256, type:'scottie', syncMs:9.0,    porchMs:1.5,  sepMs:1.5,  colMs:345.600, approxSec:269 },
    PD50:    { key:'PD50',    name:'PD 50',          vis:99, w:320, h:240, type:'pd',      syncMs:20.0,   porchMs:2.08, colMs:91.520,  approxSec:47  },
    PD90:    { key:'PD90',    name:'PD 90',          vis:92, w:320, h:240, type:'pd',      syncMs:20.0,   porchMs:2.08, colMs:170.240, approxSec:85  },
    PD120:   { key:'PD120',   name:'PD 120 (ISS)',   vis:95, w:640, h:496, type:'pd',      syncMs:20.0,   porchMs:2.08, colMs:121.600, approxSec:126 },
    PD160:   { key:'PD160',   name:'PD 160',         vis:98, w:512, h:400, type:'pd',      syncMs:20.0,   porchMs:2.08, colMs:195.584, approxSec:161 },
    PD180:   { key:'PD180',   name:'PD 180',         vis:96, w:640, h:496, type:'pd',      syncMs:20.0,   porchMs:2.08, colMs:183.040, approxSec:187 },
    PD240:   { key:'PD240',   name:'PD 240',         vis:97, w:640, h:496, type:'pd',      syncMs:20.0,   porchMs:2.08, colMs:244.480, approxSec:248 },
    PD290:   { key:'PD290',   name:'PD 290',         vis:94, w:800, h:616, type:'pd',      syncMs:20.0,   porchMs:2.08, colMs:228.800, approxSec:289 },
    SC2_180: { key:'SC2_180', name:'Wraase SC2-180', vis:55, w:320, h:256, type:'sc2',     syncMs:5.5225, porchMs:0.5,  colMs:235.0,   approxSec:182 }
};

const MODES_BY_VIS = {};
Object.keys(SSTV_MODES).forEach(k => { MODES_BY_VIS[SSTV_MODES[k].vis] = SSTV_MODES[k]; });

function getLinePeriodMs(m) {
    if (m.type === 'robot36') return m.syncMs + m.porchMs + m.yMs + m.sepMs + m.sepPorchMs + m.cMs;
    if (m.type === 'robot72') return m.syncMs + m.porchMs + m.yMs + 2 * (m.sepMs + m.sepPorchMs + m.cMs);
    if (m.type === 'martin')  return m.syncMs + m.porchMs + 3 * (m.colMs + m.sepMs);
    if (m.type === 'scottie') return m.syncMs + m.porchMs + 2 * m.sepMs + 3 * m.colMs;
    if (m.type === 'pd')      return m.syncMs + m.porchMs + 4 * m.colMs;
    if (m.type === 'sc2')     return m.syncMs + m.porchMs + 3 * m.colMs;
    return 150.0;
}

function clamp255(v) {
    return v < 0 ? 0 : (v > 255 ? 255 : (v + 0.5) | 0);
}

function freqToByte(f) {
    let v = (f - 1500.0) * (255.0 / 800.0);
    return clamp255(v);
}

function byteToFreq(b) {
    return 1500.0 + (b * (800.0 / 255.0));
}

function yuvToRgb(y, cr, cb, out, idx) {
    const dCr = cr - 128.0;
    const dCb = cb - 128.0;
    out[idx]     = clamp255(y + 1.402 * dCr);
    out[idx + 1] = clamp255(y - 0.344136 * dCb - 0.714136 * dCr);
    out[idx + 2] = clamp255(y + 1.772 * dCb);
    out[idx + 3] = 255;
}

function rgbToYuv(r, g, b) {
    const y  = 0.299 * r + 0.587 * g + 0.114 * b;
    const cr = 128.0 + 0.5 * r - 0.418688 * g - 0.081312 * b;
    const cb = 128.0 - 0.168736 * r - 0.331264 * g + 0.5 * b;
    return [clamp255(y), clamp255(cr), clamp255(cb)];
}

// ============================================================================
// 1. KOMPLEKS ANALITIK QUADRATURE FM DEMODULATOR (41-Tap Blackman-Harris FIR)
//    + Koherent 1200 Hz Sync Rezonatoru (FM esik gurultusunun altinda bile kilit!)
// ============================================================================
function buildLowpassFir(taps, cutoffHz, fs) {
    const h = new Float32Array(taps);
    const mid = (taps - 1) / 2;
    const fc = cutoffHz / fs;
    let sum = 0;
    for (let i = 0; i < taps; i++) {
        const n = i - mid;
        const sinc = (n === 0) ? (2 * fc) : (Math.sin(2 * Math.PI * fc * n) / (Math.PI * n));
        const a = (2 * Math.PI * i) / (taps - 1);
        // 4-terimli Blackman-Harris penceresi (>78 dB bant disi gurultu bastirma)
        const win = 0.35875 - 0.48829 * Math.cos(a) + 0.14128 * Math.cos(2 * a) - 0.01168 * Math.cos(3 * a);
        h[i] = sinc * win;
        sum += h[i];
    }
    for (let i = 0; i < taps; i++) h[i] /= sum;
    return h;
}

class FmDemodulator {
    constructor(fs) {
        this.fs = fs || FS;
        this.fc = 1900.0;
        this.taps = 41;
        this.fir = buildLowpassFir(this.taps, 860.0, this.fs);
        this.iBuf = new Float32Array(this.taps);
        this.qBuf = new Float32Array(this.taps);
        this.pos = 0;
        this.loPhase = 0;
        this.loStep = (2 * Math.PI * this.fc) / this.fs;
        this.prevI = 1.0;
        this.prevQ = 0.0;
        this.hpX = 0;
        this.hpY = 0;
        this.fSmooth = 1900.0;
        this.env = 0.0;

        // 1200 Hz (-700 Hz baseband) koherent sync rezonatoru
        this.syncPhase = 0;
        this.syncStep = (2 * Math.PI * 700.0) / this.fs;
        this.syncI = 0;
        this.syncQ = 0;
        this.syncCoh = 0;
    }

    reset() {
        this.iBuf.fill(0);
        this.qBuf.fill(0);
        this.pos = 0;
        this.loPhase = 0;
        this.prevI = 1.0;
        this.prevQ = 0.0;
        this.hpX = 0;
        this.hpY = 0;
        this.fSmooth = 1900.0;
        this.env = 0.0;
        this.syncPhase = 0;
        this.syncI = 0;
        this.syncQ = 0;
        this.syncCoh = 0;
    }

    process(sample) {
        // DC blocker
        const y = sample - this.hpX + 0.995 * this.hpY;
        this.hpX = sample;
        this.hpY = y;

        // Complex baseband shift (1900 Hz -> DC)
        const c = Math.cos(this.loPhase);
        const s = Math.sin(this.loPhase);
        this.loPhase += this.loStep;
        if (this.loPhase > 2 * Math.PI) this.loPhase -= 2 * Math.PI;

        this.iBuf[this.pos] = y * c;
        this.qBuf[this.pos] = -y * s;

        let accI = 0, accQ = 0;
        let idx = this.pos;
        const fir = this.fir;
        const iBuf = this.iBuf;
        const qBuf = this.qBuf;
        const T = this.taps;
        for (let k = 0; k < T; k++) {
            accI += iBuf[idx] * fir[k];
            accQ += qBuf[idx] * fir[k];
            idx--;
            if (idx < 0) idx = T - 1;
        }
        this.pos++;
        if (this.pos >= T) this.pos = 0;

        const re = accI * this.prevI + accQ * this.prevQ;
        const im = accQ * this.prevI - accI * this.prevQ;
        this.prevI = accI;
        this.prevQ = accQ;

        const mag = Math.sqrt(accI * accI + accQ * accQ);
        this.env = this.env * 0.94 + mag * 0.06;

        // Baseband'deki -700 Hz (1200 Hz sync) tonunu DC'ye karistir -> koherent enerji orani
        const sc = Math.cos(this.syncPhase);
        const ss = Math.sin(this.syncPhase);
        this.syncPhase += this.syncStep;
        if (this.syncPhase > 2 * Math.PI) this.syncPhase -= 2 * Math.PI;
        const rotI = accI * sc - accQ * ss;
        const rotQ = accI * ss + accQ * sc;
        this.syncI = this.syncI * 0.88 + rotI * 0.12;
        this.syncQ = this.syncQ * 0.88 + rotQ * 0.12;
        const syncMag = Math.sqrt(this.syncI * this.syncI + this.syncQ * this.syncQ);
        this.syncCoh = Math.min(1.0, syncMag / (this.env + 1e-6));

        let freq = this.fc;
        if (re * re + im * im > 1e-14) {
            const dTheta = Math.atan2(im, re);
            freq = this.fc + dTheta * (this.fs / (2 * Math.PI));
        }
        if (freq < 800) freq = 800;
        else if (freq > 2800) freq = 2800;

        this.fSmooth = this.fSmooth * 0.78 + freq * 0.22;
        return freq;
    }
}

function median3(a, b, c) {
    if (a > b) { const t = a; a = b; b = t; }
    if (b > c) { b = c; if (a > b) b = a; }
    return b;
}

function median5(a, b, c, d, e) {
    const arr = [a, b, c, d, e];
    arr.sort((x, y) => x - y);
    return arr[2];
}

// ============================================================================
// 2. ROBOT36-STIL SSTV DECODER
//    (VIS + SYNC AUTO-MOD + KOHERENT SYNC + MEDIAN + RANSAC SLANT + CANLI RE-DECODE)
// ============================================================================
const MODE_PERIOD_TABLE = Object.keys(SSTV_MODES).map(k => ({
    mode: SSTV_MODES[k],
    periodMs: getLinePeriodMs(SSTV_MODES[k])
}));

class SstvDecoder {
    constructor(callbacks) {
        this.cb = callbacks || {};
        this.demod = new FmDemodulator(FS);
        this.forceModeKey = 'AUTO';
        this.autoSync = true;
        this.waterfallRoll = true;
        this.denoiseMode = 1;     // 0=kapali, 1=3-tap median, 2=5-tap median + chroma yumusatma
        this.freqOffsetHz = 0.0;  // -150 .. +150 Hz parlaklik/ton ofseti
        this.manualSlantPct = 0.0;
        this.manualPhasePct = 0.0;

        // Global demodulated frequency + coherent 1200 Hz sync ring buffer (4 sn)
        this.histMask = 32767;
        this.histF = new Float32Array(32768);
        this.histSync = new Float32Array(32768);
        this.sampleIdx = 0;

        // Kayipsiz ham kare kaydi (canli sonradan egim/faz/mod/filtre yeniden cozme icin!)
        this.capF = new Int16Array(0);    // 0.1 Hz birimi (1500.0 Hz = 15000)
        this.capSync = new Uint8Array(0); // 0..255 koherent 1200 Hz skoru
        this.capLen = 0;
        this.capMax = 305 * FS;           // Maks 305 sn (PD290 dahil)
        this.capStartGlobalIdx = 0;

        this.resetAll();
    }

    resetAll() {
        this.demod.reset();
        this.histF.fill(1500);
        this.histSync.fill(0);
        this.sampleIdx = 0;

        // Glitch-dayanikli VIS durum makinesi
        this.visState = 0;
        this.visCount = 0;
        this.visMiss = 0;
        this.visDropCnt = 0;
        this.visStartIdx = 0;
        this.lastVisCode = -1;

        // VIS kactiysa 1200 Hz sync periyodundan otomatik mod algilama
        this.syncInPulse = false;
        this.syncPulseLen = 0;
        this.syncPulseMiss = 0;
        this.syncTimes = [];
        this.visLocked = false;
        this.signalLocked = false;
        this.missedSyncCount = 0;
        this.forceWideSyncNext = false;

        // Decode state
        this.decoding = false;
        this.rollingMode = false;
        this.mode = null;
        this.lineIdx = 0;
        this.nextLineStart = 0;
        this.linePeriodSamples = 1200;
        this.nominalLineSamples = 1200;
        this.slantPpm = 0;
        this.syncLocks = 0;
        this.frameSavedOnce = false;

        // Kayit tamponunu temizle
        this.capLen = 0;
        this.capStartGlobalIdx = 0;

        // Image buffers
        this.imgW = 320;
        this.imgH = 240;
        this.rgba = new Uint8ClampedArray(320 * 240 * 4);
        this.prevCr = new Float32Array(320);
        this.prevCb = new Float32Array(320);
        this.prevCr.fill(128);
        this.prevCb.fill(128);
        this.lastRobotRowY = null;

        this.manualSyncArmed = false;
        this.manualSyncCnt = 0;
    }

    resetCaptureBuffer(startGlobalIdx) {
        const initCap = Math.min(this.capMax, 60 * FS);
        if (this.capF.length < initCap) {
            this.capF = new Int16Array(initCap);
            this.capSync = new Uint8Array(initCap);
        }
        this.capLen = 0;
        this.capStartGlobalIdx = Math.max(0, Math.floor(startGlobalIdx));
        // Eger startGlobalIdx mevcut sampleIdx'ten onceyse (VIS/Sync gerisi), gecmisten kopyala
        const availBack = this.sampleIdx - this.capStartGlobalIdx;
        if (availBack > 0 && availBack < 30000) {
            this.ensureCaptureCap(availBack + 8000);
            for (let k = 0; k < availBack; k++) {
                const gIdx = this.capStartGlobalIdx + k;
                this.capF[this.capLen] = Math.round(this.histF[gIdx & this.histMask] * 10.0);
                this.capSync[this.capLen] = Math.min(255, Math.round(this.histSync[gIdx & this.histMask] * 255.0));
                this.capLen++;
            }
        }
    }

    ensureCaptureCap(needed) {
        if (needed <= this.capF.length) return;
        const newSize = Math.min(this.capMax, Math.max(needed + 32000, this.capF.length * 2));
        if (newSize <= this.capF.length) return;
        const nf = new Int16Array(newSize);
        const ns = new Uint8Array(newSize);
        nf.set(this.capF.subarray(0, this.capLen));
        ns.set(this.capSync.subarray(0, this.capLen));
        this.capF = nf;
        this.capSync = ns;
    }

    setModeSelection(modeKey) {
        this.forceModeKey = modeKey || 'AUTO';
        this.visLocked = false;
        this.syncTimes = [];
        if (this.forceModeKey !== 'AUTO' && SSTV_MODES[this.forceModeKey]) {
            const m = SSTV_MODES[this.forceModeKey];
            if (this.waterfallRoll) {
                this.prepareMode(m, true, this.sampleIdx);
                this.emitStatus('🌊 Canlı Akış (' + m.name + ') — Koherent Sync aktif...');
            } else {
                this.prepareMode(m, false, this.sampleIdx);
                this.manualSyncArmed = true;
                this.manualSyncCnt = 0;
                this.emitStatus('Manuel Mod (' + m.name + ') — Sync bekleniyor...');
            }
        } else {
            if (this.waterfallRoll) {
                this.prepareMode(SSTV_MODES.R36, true, this.sampleIdx);
                this.emitStatus('🌊 Canlı Waterfall Aktif (16-Bit ADC + Otomatik VIS & Sync)');
            } else {
                this.decoding = false;
                this.manualSyncArmed = false;
                this.emitStatus('Otomatik (VIS) — Sinyal bekleniyor...');
            }
        }
    }

    prepareMode(mode, startNow, startSamplePos) {
        this.mode = mode;
        this.imgW = mode.w;
        this.imgH = mode.h;
        this.rgba = new Uint8ClampedArray(this.imgW * this.imgH * 4);
        for (let i = 3; i < this.rgba.length; i += 4) this.rgba[i] = 255;

        this.prevCr = new Float32Array(this.imgW);
        this.prevCb = new Float32Array(this.imgW);
        this.prevCr.fill(128);
        this.prevCb.fill(128);
        this.lastRobotRowY = null;

        this.nominalLineSamples = (getLinePeriodMs(mode) * FS) / 1000.0;
        this.linePeriodSamples = this.nominalLineSamples * (1.0 + this.manualSlantPct / 100.0);
        this.slantPpm = this.manualSlantPct * 10000.0;
        this.syncLocks = 0;
        this.lineIdx = 0;
        this.rollingMode = false;
        this.frameSavedOnce = false;
        this.autoHealedAtLine = 0;
        this.postVisAlignLeft = 3; // Ilk 3 satirda genis sync aramasi (VIS sonrasi bosluk telafisi!)

        if (startNow) {
            this.decoding = true;
            const extraInit = (this.visLocked && mode.type === 'scottie') ? (mode.syncMs * FS / 1000.0) : 0;
            this.nextLineStart = (startSamplePos !== undefined ? startSamplePos : this.sampleIdx) + extraInit;
            this.resetCaptureBuffer(this.nextLineStart);
        }
        if (this.cb.onModeInit) this.cb.onModeInit(mode, this.rgba);
    }

    emitStatus(msg) {
        if (this.cb.onStatus) this.cb.onStatus(msg, this.mode, this.lineIdx, this.lastVisCode, this.slantPpm);
    }

    getHist(idx) {
        return this.histF[idx & this.histMask];
    }

    getHistFiltered(idx) {
        const dm = this.denoiseMode;
        let f;
        if (dm === 1) {
            f = median3(this.getHist(idx - 1), this.getHist(idx), this.getHist(idx + 1));
        } else if (dm >= 2) {
            f = median5(
                this.getHist(idx - 2), this.getHist(idx - 1), this.getHist(idx),
                this.getHist(idx + 1), this.getHist(idx + 2)
            );
        } else {
            f = this.getHist(idx);
        }
        return f + this.freqOffsetHz;
    }

    getCapF(idx) {
        const c = idx < 0 ? 0 : (idx >= this.capLen ? this.capLen - 1 : idx);
        return this.capF[c] * 0.1;
    }

    getCapFiltered(idx) {
        const dm = this.denoiseMode;
        let f;
        if (dm === 1) {
            f = median3(this.getCapF(idx - 1), this.getCapF(idx), this.getCapF(idx + 1));
        } else if (dm >= 2) {
            f = median5(
                this.getCapF(idx - 2), this.getCapF(idx - 1), this.getCapF(idx),
                this.getCapF(idx + 1), this.getCapF(idx + 2)
            );
        } else {
            f = this.getCapF(idx);
        }
        return f + this.freqOffsetHz;
    }

    // Pixel araligindaki frekanslarin ortalamasini alir (canli veya kayitli tampondan)
    sampleSegmentFrom(getter, startF, durMs, width, outArr, scale, smoothChroma) {
        const totalSamp = (durMs * FS) / 1000.0 * scale;
        const pxSamp = totalSamp / width;
        const phaseShift = (this.manualPhasePct / 100.0) * totalSamp;
        for (let x = 0; x < width; x++) {
            const s0 = startF + phaseShift + x * pxSamp;
            const s1 = s0 + pxSamp;
            const i0 = Math.floor(s0);
            const i1 = Math.floor(s1);
            let sum = 0, wsum = 0;
            if (i0 === i1) {
                const frac = s0 - i0;
                const v0 = getter(i0);
                const v1 = getter(i0 + 1);
                sum = v0 + (v1 - v0) * frac;
                wsum = 1.0;
            } else {
                const wFirst = (i0 + 1) - s0;
                sum += getter(i0) * wFirst;
                wsum += wFirst;
                for (let k = i0 + 1; k < i1; k++) {
                    sum += getter(k);
                    wsum += 1.0;
                }
                const wLast = s1 - i1;
                if (wLast > 0.001) {
                    sum += getter(i1) * wLast;
                    wsum += wLast;
                }
            }
            outArr[x] = freqToByte(sum / wsum);
        }
        // Guclu parazit modunda renk (Cr/Cb) kanalina 3-piksel yumusatma uygula (luminance keskin kalir!)
        if (smoothChroma && this.denoiseMode >= 2 && width > 4) {
            let prev = outArr[0];
            for (let x = 1; x < width - 1; x++) {
                const cur = outArr[x];
                outArr[x] = (prev + cur * 2 + outArr[x + 1] + 2) >> 2;
                prev = cur;
            }
        }
    }

    sampleSegment(startF, durMs, width, outArr, isChroma) {
        const scale = this.linePeriodSamples / this.nominalLineSamples;
        this.sampleSegmentFrom((i) => this.getHistFiltered(i), startF, durMs, width, outArr, scale, !!isChroma);
    }

    avgFreqRange(startF, durMs) {
        const n = Math.max(1, Math.round((durMs * FS) / 1000.0));
        const i0 = Math.round(startF);
        let sum = 0;
        for (let k = 0; k < n; k++) sum += this.getHist(i0 + k);
        return sum / n;
    }

    // 1200 Hz Koherent + FM Hibrit Sync Darbesi Korelatoru (zayif sinyalde 8 dB ekstra hassasiyet!)
    findSyncEndGeneric(getF, getCoh, expectedEndF, syncMs, searchWinMs) {
        const syncLen = Math.max(16, Math.round((syncMs * FS) / 1000.0));
        const winSamp = Math.round((searchWinMs * FS) / 1000.0);
        const startEnd = Math.round(expectedEndF) - winSamp;
        const stopEnd  = Math.round(expectedEndF) + winSamp;

        let bestScore = -1;
        let bestSumIdx = 0;
        let bestCnt = 0;

        for (let endIdx = startEnd; endIdx <= stopEnd; endIdx++) {
            let scF = 0, scC = 0;
            for (let k = 0; k < syncLen; k++) {
                const idx = endIdx - k;
                const d = Math.abs(getF(idx) - 1200.0);
                if (d < 140.0) scF += (1.0 - d / 140.0);
                scC += getCoh(idx);
            }
            const norm = 0.55 * (scF / syncLen) + 0.45 * (scC / syncLen);
            const afterF = getF(endIdx + 4);
            const edgeBonus = (afterF > 1350.0) ? 0.12 : 0.0;
            const total = norm + edgeBonus;
            if (total > bestScore + 0.005) {
                bestScore = total;
                bestSumIdx = endIdx;
                bestCnt = 1;
            } else if (Math.abs(total - bestScore) <= 0.005) {
                bestSumIdx += endIdx;
                bestCnt++;
            }
        }
        return { endIdx: bestSumIdx / Math.max(1, bestCnt), score: bestScore };
    }

    findSyncEnd(expectedEndF, syncMs, searchWinMs) {
        return this.findSyncEndGeneric(
            (i) => this.getHist(i),
            (i) => this.histSync[i & this.histMask],
            expectedEndF, syncMs, searchWinMs
        );
    }

    updateVisDetector(fSmooth) {
        const is1900 = (fSmooth >= 1775 && fSmooth <= 2025);
        const is1200 = (fSmooth >= 1050 && fSmooth <= 1350);

        if (this.visState === 0) {
            if (is1900) {
                this.visCount++;
                this.visMiss = 0;
                if (this.visCount >= 800) { // >= 100 ms leader 1
                    this.visState = 1;
                    this.visDropCnt = 0;
                }
            } else {
                this.visMiss++;
                if (this.visMiss > 48) { this.visCount = 0; this.visMiss = 0; }
            }
        } else if (this.visState === 1) {
            if (is1900) {
                this.visCount++;
                this.visMiss = 0;
                this.visDropCnt = 0;
            } else if (is1200) {
                this.visDropCnt++;
                if (this.visDropCnt >= 16) { // >= 2 ms 1200 Hz break basladi
                    this.visState = 2;
                    this.visCount = this.visDropCnt;
                    this.visMiss = 0;
                }
            } else {
                this.visMiss++;
                if (this.visMiss > 64) { this.visState = 0; this.visCount = 0; this.visMiss = 0; }
            }
        } else if (this.visState === 2) {
            // 10 ms break at 1200 Hz
            if (is1200) {
                this.visCount++;
                this.visMiss = 0;
                if (this.visCount > 260) { // >32ms, break degil
                    this.visState = 0; this.visCount = 0;
                }
            } else if (is1900) {
                if (this.visCount >= 24 && this.visCount <= 250) {
                    this.visState = 3;
                    this.visCount = 1;
                    this.visMiss = 0;
                    this.visDropCnt = 0;
                } else {
                    // Kisa parazit -> Leader 1'de kal!
                    this.visState = 1;
                    this.visDropCnt = 0;
                }
            } else {
                this.visMiss++;
                if (this.visMiss > 40) { this.visState = 0; this.visCount = 0; }
            }
        } else if (this.visState === 3) {
            // Leader 2 (300 ms @ 1900 Hz)
            if (is1900) {
                this.visCount++;
                this.visMiss = 0;
                this.visDropCnt = 0;
            } else if (is1200 && this.visCount >= 800) {
                this.visDropCnt++;
                if (this.visDropCnt >= 24) { // 3 ms dogrulama -> Start bit basladi!
                    this.visState = 4;
                    this.visStartIdx = this.sampleIdx - 24;
                    this.visDropCnt = 0;
                }
            } else {
                this.visMiss++;
                if (this.visMiss > 64) { this.visState = 0; this.visCount = 0; }
            }
        } else if (this.visState === 4) {
            // 1 start + 8 data/parity + 1 stop = 300 ms = 2400 sample @ 8kHz
            if (this.sampleIdx - this.visStartIdx >= 2420) {
                this.decodeVisBits();
                this.visState = 0;
                this.visCount = 0;
                this.visMiss = 0;
            }
        }
    }

    // VIS kactiysa 1200 Hz koherent + FM sync darbe araliklarindan (3 ardisik sync) modu otomatik bul!
    updateSyncAutoDetect(fSmooth, coh) {
        if (this.visLocked) return;
        const is1200 = ((fSmooth >= 1050 && fSmooth <= 1350) || coh >= 0.56);
        if (is1200) {
            this.syncInPulse = true;
            this.syncPulseLen++;
            this.syncPulseMiss = 0;
        } else if (this.syncInPulse) {
            this.syncPulseMiss++;
            if (this.syncPulseMiss >= 5) {
                const lenMs = (this.syncPulseLen * 1000.0) / FS;
                const endIdx = this.sampleIdx - this.syncPulseMiss;
                this.syncInPulse = false;
                this.syncPulseLen = 0;
                this.syncPulseMiss = 0;

                if (lenMs >= 3.0 && lenMs <= 28.0) {
                    this.syncTimes.push({ t: endIdx, lenMs: lenMs });
                    if (this.syncTimes.length > 6) this.syncTimes.shift();
                    if (this.syncTimes.length >= 3) {
                        const n = this.syncTimes.length;
                        const d1 = ((this.syncTimes[n - 1].t - this.syncTimes[n - 2].t) * 1000.0) / FS;
                        const d2 = ((this.syncTimes[n - 2].t - this.syncTimes[n - 3].t) * 1000.0) / FS;
                        if (Math.abs(d1 - d2) < 7.0 && d1 >= 120.0 && d1 <= 1100.0) {
                            const avgP = (d1 + d2) * 0.5;
                            let best = null, bestErr = 7.0;
                            if (this.forceModeKey !== 'AUTO' && SSTV_MODES[this.forceModeKey]) {
                                const fm = SSTV_MODES[this.forceModeKey];
                                if (Math.abs(avgP - getLinePeriodMs(fm)) < 8.0) best = fm;
                            } else {
                                for (let i = 0; i < MODE_PERIOD_TABLE.length; i++) {
                                    const e = Math.abs(avgP - MODE_PERIOD_TABLE[i].periodMs);
                                    if (e < bestErr) {
                                        const m = MODE_PERIOD_TABLE[i].mode;
                                        const avgLen = (this.syncTimes[n - 1].lenMs + this.syncTimes[n - 2].lenMs) * 0.5;
                                        if (Math.abs(avgLen - m.syncMs) < Math.max(5.5, m.syncMs * 0.65)) {
                                            bestErr = e;
                                            best = m;
                                        }
                                    }
                                }
                            }
                            // Kilitli degilsek VEYA farkli bir moda geciliyorsa hemen temiz kilitle ve hizala!
                            if (best && (!this.signalLocked || !this.mode || this.mode.key !== best.key || !this.decoding)) {
                                const syncOff = (best.type === 'scottie')
                                    ? ((2 * best.sepMs + 2 * best.colMs + best.syncMs) * FS / 1000.0)
                                    : (best.syncMs * FS / 1000.0);
                                this.signalLocked = true;
                                this.missedSyncCount = 0;
                                this.prepareMode(best, true, endIdx - syncOff);
                                this.syncLocks = 3;
                                if (this.cb.onLockChange) this.cb.onLockChange('sync', best);
                                this.emitStatus('🔒 VIS\'siz Sync Kilitlendi: ' + best.name + ' (' + avgP.toFixed(1) + ' ms)');
                            }
                        }
                    }
                }
            }
        }
    }

    decodeVisBits() {
        const bitLen = 240; // 30 ms @ 8 kHz
        // Start bit ortalama kontrolu
        let startSum = 0;
        for (let k = 48; k < 192; k++) startSum += this.getHist(this.visStartIdx + k);
        const startF = startSum / 144.0;
        if (startF < 1020 || startF > 1380) return;

        // 8 bit (7 data LSB-first + 1 even parity)
        let bits = 0;
        let ones = 0;
        for (let b = 0; b < 8; b++) {
            const bStart = this.visStartIdx + (b + 1) * bitLen;
            let s = 0;
            for (let k = 48; k < 192; k++) s += this.getHist(bStart + k);
            const avg = s / 144.0;
            const val = (avg < 1200.0) ? 1 : 0; // 1100 Hz = 1, 1300 Hz = 0
            if (b < 7) {
                if (val) { bits |= (1 << b); ones++; }
            } else {
                if (val) ones++;
            }
        }

        // Stop bit kontrolu
        let stopSum = 0;
        const stopStart = this.visStartIdx + 9 * bitLen;
        for (let k = 48; k < 192; k++) stopSum += this.getHist(stopStart + k);
        const stopF = stopSum / 144.0;
        if (stopF < 1020 || stopF > 1380) return;

        // Cift parite dogrulamasi (even parity)
        if ((ones & 1) !== 0) return;

        const detected = MODES_BY_VIS[bits];
        this.lastVisCode = bits;
        if (detected) {
            const activeMode = (this.forceModeKey !== 'AUTO' && SSTV_MODES[this.forceModeKey])
                ? SSTV_MODES[this.forceModeKey] : detected;
            this.manualSyncArmed = false;
            this.visLocked = true;
            this.signalLocked = true;
            this.missedSyncCount = 0;
            this.syncTimes = [];
            this.prepareMode(activeMode, true, this.visStartIdx + 10 * bitLen);
            if (this.cb.onLockChange) this.cb.onLockChange('vis', activeMode);
            this.emitStatus('✅ VIS ' + bits + ' Algılandı: ' + activeMode.name + ' canlı çözülüyor...');
        } else {
            this.emitStatus('Bilinmeyen VIS Kodu: ' + bits);
        }
    }

    decodeOneLine() {
        const m = this.mode;
        const scale = this.linePeriodSamples / this.nominalLineSamples;
        const msToS = (ms) => (ms * FS / 1000.0) * scale;

        // Iki asamali yatay sync hizalama:
        // - Kilitsiz / kayip durumdayken TUM SATIRDA genis arama (%50 satir) + aninda faz kilitleme!
        // - Kilitliyken dar arama (+-12 ms) + yumusak egim (slant) takibi!
        if (this.autoSync) {
            let expectedSyncEnd;
            if (m.type === 'scottie') {
                expectedSyncEnd = this.nextLineStart + msToS(2 * m.sepMs + 2 * m.colMs + m.syncMs);
            } else {
                expectedSyncEnd = this.nextLineStart + msToS(m.syncMs);
            }
            const wideSearch = this.forceWideSyncNext || (this.postVisAlignLeft > 0) || !this.signalLocked || this.missedSyncCount >= 3;
            const winMs = wideSearch ? (getLinePeriodMs(m) * 0.48) : 14.0;
            const res = this.findSyncEnd(expectedSyncEnd, m.syncMs, winMs);
            const minScore = wideSearch ? 0.52 : 0.46;

            if (res.score >= minScore) {
                const err = res.endIdx - expectedSyncEnd;
                this.missedSyncCount = 0;
                this.forceWideSyncNext = false;
                if (this.postVisAlignLeft > 0) this.postVisAlignLeft--;
                if (wideSearch) {
                    // Genis aramada sync bulundu -> aninda tam faza hizala!
                    this.nextLineStart += err;
                    this.signalLocked = true;
                    this.syncLocks = Math.max(this.syncLocks, 1);
                    if (this.cb.onLockChange) this.cb.onLockChange(this.visLocked ? 'vis' : 'sync', m);
                } else if (Math.abs(err) < msToS(13.0)) {
                    // Dar takip: yumusak kilitlenme + hizli egim (slant) ogrenme
                    this.nextLineStart += err * 0.72;
                    this.syncLocks++;
                    if (this.syncLocks > 3) {
                        const rateAdj = err * 0.035;
                        this.linePeriodSamples += rateAdj;
                        const maxDev = this.nominalLineSamples * 0.03;
                        if (this.linePeriodSamples > this.nominalLineSamples + maxDev) this.linePeriodSamples = this.nominalLineSamples + maxDev;
                        if (this.linePeriodSamples < this.nominalLineSamples - maxDev) this.linePeriodSamples = this.nominalLineSamples - maxDev;
                        this.slantPpm = ((this.linePeriodSamples - this.nominalLineSamples) / this.nominalLineSamples) * 1e6;
                    }
                }
            } else {
                this.missedSyncCount++;
                if (this.missedSyncCount >= 10 && this.signalLocked) {
                    this.signalLocked = false;
                    this.visLocked = false;
                    this.syncLocks = 0;
                    if (this.cb.onLockChange) this.cb.onLockChange('search', m);
                }
            }
        }

        const L0 = this.nextLineStart;
        const W = m.w;
        const rgba = this.rgba;
        const rowsWritten = (m.type === 'pd') ? 2 : 1;

        // Akan waterfall modunda alt sinira ulasildiysa goruntuyu yukari kaydir (roll!)
        let targetRow = this.lineIdx;
        if (this.rollingMode && targetRow + rowsWritten > m.h) {
            const shiftBytes = rowsWritten * W * 4;
            rgba.copyWithin(0, shiftBytes);
            targetRow = m.h - rowsWritten;
        }

        if (m.type === 'martin') {
            const gBuf = new Uint8Array(W), bBuf = new Uint8Array(W), rBuf = new Uint8Array(W);
            let t = L0 + msToS(m.syncMs + m.porchMs);
            this.sampleSegment(t, m.colMs, W, gBuf); t += msToS(m.colMs + m.sepMs);
            this.sampleSegment(t, m.colMs, W, bBuf); t += msToS(m.colMs + m.sepMs);
            this.sampleSegment(t, m.colMs, W, rBuf);
            const rowOff = targetRow * W * 4;
            for (let x = 0; x < W; x++) {
                const p = rowOff + x * 4;
                rgba[p] = rBuf[x]; rgba[p+1] = gBuf[x]; rgba[p+2] = bBuf[x]; rgba[p+3] = 255;
            }
        } else if (m.type === 'scottie') {
            const gBuf = new Uint8Array(W), bBuf = new Uint8Array(W), rBuf = new Uint8Array(W);
            let t = L0 + msToS(m.sepMs);
            this.sampleSegment(t, m.colMs, W, gBuf); t += msToS(m.colMs + m.sepMs);
            this.sampleSegment(t, m.colMs, W, bBuf); t += msToS(m.colMs + m.syncMs + m.porchMs);
            this.sampleSegment(t, m.colMs, W, rBuf);
            const rowOff = targetRow * W * 4;
            for (let x = 0; x < W; x++) {
                const p = rowOff + x * 4;
                rgba[p] = rBuf[x]; rgba[p+1] = gBuf[x]; rgba[p+2] = bBuf[x]; rgba[p+3] = 255;
            }
        } else if (m.type === 'sc2') {
            const rBuf = new Uint8Array(W), gBuf = new Uint8Array(W), bBuf = new Uint8Array(W);
            let t = L0 + msToS(m.syncMs + m.porchMs);
            this.sampleSegment(t, m.colMs, W, rBuf); t += msToS(m.colMs);
            this.sampleSegment(t, m.colMs, W, gBuf); t += msToS(m.colMs);
            this.sampleSegment(t, m.colMs, W, bBuf);
            const rowOff = targetRow * W * 4;
            for (let x = 0; x < W; x++) {
                const p = rowOff + x * 4;
                rgba[p] = rBuf[x]; rgba[p+1] = gBuf[x]; rgba[p+2] = bBuf[x]; rgba[p+3] = 255;
            }
        } else if (m.type === 'robot36') {
            const yBuf = new Uint8Array(W), cBuf = new Uint8Array(W);
            let t = L0 + msToS(m.syncMs + m.porchMs);
            this.sampleSegment(t, m.yMs, W, yBuf);
            t += msToS(m.yMs);
            const sepF = this.avgFreqRange(t + msToS(0.8), 2.9);
            const isEvenCr = (sepF < 1900.0); // 1500 Hz = Even (R-Y / Cr), 2300 Hz = Odd (B-Y / Cb)
            t += msToS(m.sepMs + m.sepPorchMs);
            this.sampleSegment(t, m.cMs, W, cBuf, true);

            if (isEvenCr) {
                for (let x = 0; x < W; x++) this.prevCr[x] = cBuf[x];
            } else {
                for (let x = 0; x < W; x++) this.prevCb[x] = cBuf[x];
                if (this.lastRobotRowY && targetRow > 0) {
                    const prevOff = (targetRow - 1) * W * 4;
                    for (let x = 0; x < W; x++) {
                        yuvToRgb(this.lastRobotRowY[x], this.prevCr[x], this.prevCb[x], rgba, prevOff + x * 4);
                    }
                }
            }
            const rowOff = targetRow * W * 4;
            for (let x = 0; x < W; x++) {
                yuvToRgb(yBuf[x], this.prevCr[x], this.prevCb[x], rgba, rowOff + x * 4);
            }
            this.lastRobotRowY = yBuf;
        } else if (m.type === 'robot72') {
            const yBuf = new Uint8Array(W), crBuf = new Uint8Array(W), cbBuf = new Uint8Array(W);
            let t = L0 + msToS(m.syncMs + m.porchMs);
            this.sampleSegment(t, m.yMs, W, yBuf, false); t += msToS(m.yMs + m.sepMs + m.sepPorchMs);
            this.sampleSegment(t, m.cMs, W, crBuf, true); t += msToS(m.cMs + m.sepMs + m.sepPorchMs);
            this.sampleSegment(t, m.cMs, W, cbBuf, true);
            const rowOff = targetRow * W * 4;
            for (let x = 0; x < W; x++) {
                yuvToRgb(yBuf[x], crBuf[x], cbBuf[x], rgba, rowOff + x * 4);
            }
        } else if (m.type === 'pd') {
            const y0 = new Uint8Array(W), cr = new Uint8Array(W), cb = new Uint8Array(W), y1 = new Uint8Array(W);
            let t = L0 + msToS(m.syncMs + m.porchMs);
            this.sampleSegment(t, m.colMs, W, y0, false); t += msToS(m.colMs);
            this.sampleSegment(t, m.colMs, W, cr, true); t += msToS(m.colMs);
            this.sampleSegment(t, m.colMs, W, cb, true); t += msToS(m.colMs);
            this.sampleSegment(t, m.colMs, W, y1, false);
            const off0 = targetRow * W * 4;
            for (let x = 0; x < W; x++) yuvToRgb(y0[x], cr[x], cb[x], rgba, off0 + x * 4);
            if (targetRow + 1 < m.h) {
                const off1 = (targetRow + 1) * W * 4;
                for (let x = 0; x < W; x++) yuvToRgb(y1[x], cr[x], cb[x], rgba, off1 + x * 4);
            }
        }

        const drawnFrom = Math.max(0, targetRow - (m.type === 'robot36' ? 1 : 0));
        this.lineIdx = Math.min(m.h, targetRow + rowsWritten);
        this.nextLineStart += this.linePeriodSamples;

        // KENDINI IYILESTIRME (Robot36 Stili):
        // Bastan egik/kayik basladiysa bile her 36 satirda bir ve kare sonunda RANSAC ile
        // TUM goruntuyu (0..lineIdx) canli olarak otomatik duzelt ve ortala!
        const hitEnd = (this.lineIdx >= m.h);
        if (this.autoSync && !this.rollingMode && this.signalLocked && this.capLen >= FS * 3) {
            if ((hitEnd && !this.frameSavedOnce) || (this.lineIdx >= 28 && (this.lineIdx - this.autoHealedAtLine) >= 36)) {
                this.autoHealedAtLine = this.lineIdx;
                this.tryLiveAutoHeal();
            }
        }

        if (this.cb.onLine) this.cb.onLine(drawnFrom, this.lineIdx, m, this.rgba, this.rollingMode);

        if (hitEnd) {
            if (!this.frameSavedOnce) {
                this.frameSavedOnce = true;
                if (this.cb.onFrameComplete) this.cb.onFrameComplete(m, this.rgba);
            }
            if (this.waterfallRoll) {
                // Durma! Akan waterfall gibi yeni satirlari alttan akmaya devam et
                this.rollingMode = true;
                this.visLocked = false;
                this.emitStatus('🌊 Tamamlandı & Akan Waterfall Devam Ediyor (' + m.name + ')');
            } else {
                this.decoding = false;
                this.visLocked = false;
                this.manualSyncArmed = (this.forceModeKey !== 'AUTO');
                this.emitStatus('✅ Tamamlandı: ' + m.name + ' (' + m.w + '×' + m.h + ') — Yeni sinyal bekleniyor');
            }
        }
    }

    tryLiveAutoHeal() {
        const m = this.mode;
        if (!m || this.capLen < FS * 2.5) return false;
        const est = this.estimateSlantTheilSen(m);
        if (!est || est.inliers < 10) return false;
        const clampedPct = Math.max(-3.0, Math.min(3.0, est.slantPct));
        const curPct = ((this.linePeriodSamples - this.nominalLineSamples) / this.nominalLineSamples) * 100.0;
        const scale = 1.0 + clampedPct / 100.0;
        const syncOff = (m.type === 'scottie')
            ? ((2 * m.sepMs + 2 * m.colMs + m.syncMs) * FS / 1000.0) * scale
            : (m.syncMs * FS / 1000.0) * scale;
        const initPhaseErr = Math.abs(est.firstSyncEnd - syncOff);
        // Sadece anlamli egim (>0.015%) veya faz kaymasi (>1.5 ms) varsa geriye donuk duzelt
        if (Math.abs(clampedPct - curPct) < 0.015 && initPhaseErr < 12.0) return false;

        this.linePeriodSamples = est.period;
        this.slantPpm = clampedPct * 10000.0;
        const savedManual = this.manualSlantPct;
        this.manualSlantPct = clampedPct;
        this.redecodeFromCapture(m.key, true, est.firstSyncEnd);
        this.manualSlantPct = savedManual;

        // Canli akisin bir sonraki satir konumunu RANSAC cizgisine kusursuz oturt
        const cyclesDone = (m.type === 'pd') ? Math.floor(this.lineIdx / 2) : this.lineIdx;
        this.nextLineStart = this.capStartGlobalIdx + (est.firstSyncEnd - syncOff) + cyclesDone * est.period;
        return true;
    }

    // ========================================================================
    // KAYITLI HAM FREKANS TAMPONUNDAN SIFIR-KAYIPLI YENIDEN COZME + RANSAC EGIM
    // ========================================================================
    estimateSlantTheilSen(modeOverride, initialSyncEnd) {
        const m = modeOverride || this.mode;
        if (!m || this.capLen < FS * 2) return null;
        const nomP = (getLinePeriodMs(m) * FS) / 1000.0;
        const syncOffNom = (m.type === 'scottie')
            ? ((2 * m.sepMs + 2 * m.colMs + m.syncMs) * FS / 1000.0)
            : (m.syncMs * FS / 1000.0);
        const maxCycles = Math.min((m.type === 'pd') ? (m.h / 2) : m.h, Math.floor((this.capLen - 160) / nomP));
        if (maxCycles < 8) return null;

        const getF = (i) => (i < 0 || i >= this.capLen) ? 1900.0 : (this.capF[i] * 0.1);
        const getC = (i) => (i < 0 || i >= this.capLen) ? 0.0 : (this.capSync[i] / 255.0);

        const pts = [];
        let curPeriod = nomP * (1.0 + this.manualSlantPct / 100.0);
        let curLineStart = 0;
        if (initialSyncEnd !== undefined && initialSyncEnd !== null) {
            curLineStart = initialSyncEnd - syncOffNom;
            if (curLineStart < -nomP * 0.5) curLineStart += nomP;
        } else {
            // Rastgele fazdan yakalanmis kayitta once 1 tam satirlik genis aramayla ilk sync'i bul
            const wide0 = this.findSyncEndGeneric(getF, getC, nomP * 0.5, m.syncMs, getLinePeriodMs(m) * 0.49);
            if (wide0.score >= 0.45) {
                curLineStart = wide0.endIdx - syncOffNom;
            }
        }

        // Ilk gecerli sync'i bul
        for (let k = 0; k < maxCycles; k++) {
            const expEnd = curLineStart + syncOffNom * (curPeriod / nomP);
            if (expEnd + 160 >= this.capLen) break;
            const winMs = (pts.length < 3) ? 22.0 : 12.0;
            const res = this.findSyncEndGeneric(getF, getC, expEnd, m.syncMs, winMs);
            if (res.score >= 0.45) {
                pts.push({ k: k, x: res.endIdx });
                curLineStart += (res.endIdx - expEnd) * 0.5;
            }
            curLineStart += curPeriod;
        }
        if (pts.length < 6) return null;

        // Theil-Sen dayanikli medyan egim tahmini (aykiri/bozuk satirlara %40'a kadar dayanikli!)
        const slopes = [];
        const step = Math.max(1, Math.floor(pts.length / 45));
        for (let i = 0; i < pts.length; i += step) {
            for (let j = i + 1; j < pts.length; j += step) {
                const dk = pts[j].k - pts[i].k;
                if (dk >= 6) {
                    const sl = (pts[j].x - pts[i].x) / dk;
                    if (Math.abs(sl - nomP) < nomP * 0.035) slopes.push(sl);
                }
            }
        }
        if (slopes.length === 0) return null;
        slopes.sort((a, b) => a - b);
        const medPeriod = slopes[slopes.length >> 1];

        // Inlier'lar uzerinden hassas en-kucuk-kareler (LS) iyilestirme
        const intercepts = pts.map(p => p.x - medPeriod * p.k).sort((a, b) => a - b);
        const medB = intercepts[intercepts.length >> 1];
        let sumK = 0, sumX = 0, sumKK = 0, sumKX = 0, cnt = 0;
        for (let i = 0; i < pts.length; i++) {
            const resid = Math.abs(pts[i].x - (medPeriod * pts[i].k + medB));
            if (resid < 28.0) { // 3.5 ms inlier esigi
                sumK += pts[i].k; sumX += pts[i].x;
                sumKK += pts[i].k * pts[i].k; sumKX += pts[i].k * pts[i].x;
                cnt++;
            }
        }
        let bestPeriod = medPeriod;
        let bestB = medB;
        if (cnt >= 5) {
            const denom = cnt * sumKK - sumK * sumK;
            if (Math.abs(denom) > 1e-6) {
                bestPeriod = (cnt * sumKX - sumK * sumX) / denom;
                bestB = (sumX - bestPeriod * sumK) / cnt;
            }
        }
        const slantPct = ((bestPeriod - nomP) / nomP) * 100.0;
        return { period: bestPeriod, slantPct: slantPct, firstSyncEnd: bestB, inliers: cnt };
    }

    // ========================================================================
    // TARAK FILTRESI (COMB-FILTER) ILE 15 MOD ARASINDAN VIS'SIZ MOD + FAZ BULMA
    // ========================================================================
    detectBestModeFromCapture() {
        if (this.capLen < FS * 2) return null;
        // 4x downsampling -> 2000 Hz (0.5 ms/bin), 15 modu < 5 ms'de tarar!
        const dsN = this.capLen >> 2;
        const S = new Float32Array(dsN);
        for (let k = 0; k < dsN; k++) {
            const idx = k << 2;
            const c = this.capSync[idx] / 255.0;
            const d = Math.abs(this.capF[idx] * 0.1 - 1200.0);
            const fSc = (d < 140.0) ? (1.0 - d / 140.0) : 0.0;
            S[k] = 0.55 * fSc + 0.45 * c;
        }

        let bestResult = null;
        let bestScore = 0.08;

        for (let mi = 0; mi < MODE_PERIOD_TABLE.length; mi++) {
            const m = MODE_PERIOD_TABLE[mi].mode;
            const pBinsF = MODE_PERIOD_TABLE[mi].periodMs * 2.0; // 0.5 ms birimi
            const pInt = Math.round(pBinsF);
            const nPeriods = Math.floor(dsN / pBinsF);
            if (nPeriods < 3) continue;

            // Sinyali mod periyoduna gore katla (tum sync darbeleri ust uste biner -> +20 dB kazanc!)
            const prof = new Float32Array(pInt);
            const cnts = new Uint16Array(pInt);
            for (let k = 0; k < dsN; k++) {
                const ph = Math.floor(k % pBinsF);
                if (ph >= 0 && ph < pInt) {
                    prof[ph] += S[k];
                    cnts[ph]++;
                }
            }
            let bgSum = 0;
            for (let i = 0; i < pInt; i++) {
                prof[i] = cnts[i] ? (prof[i] / cnts[i]) : 0;
                bgSum += prof[i];
            }
            const bgMean = bgSum / pInt;

            // Sync genisligi kadar kutu (matched) filtre uygula -> trailing edge zirvesini bul
            const wBins = Math.max(4, Math.round(m.syncMs * 2.0));
            const matched = new Float32Array(pInt);
            let runSum = 0;
            for (let i = 0; i < wBins; i++) runSum += prof[(pInt - wBins + i) % pInt];
            let peakVal = -1, peakIdx = 0;
            for (let i = 0; i < pInt; i++) {
                runSum += prof[i] - prof[(i - wBins + pInt) % pInt];
                const v = runSum / wBins;
                matched[i] = v;
                if (v > peakVal) { peakVal = v; peakIdx = i; }
            }

            // Yari-periyot harmonik kontrolu (Robot 36'nin Robot 72 ile, Martin 2'nin Martin 1 ile karismasini onler!)
            const halfIdx = (peakIdx + (pInt >> 1)) % pInt;
            let halfPeak = 0;
            for (let d = -3; d <= 3; d++) {
                const v = matched[(halfIdx + d + pInt) % pInt];
                if (v > halfPeak) halfPeak = v;
            }
            const harmonicPenalty = Math.max(0, halfPeak - bgMean) * 0.65;
            const score = (peakVal - bgMean) - harmonicPenalty;

            if (score > bestScore) {
                bestScore = score;
                bestResult = {
                    mode: m,
                    score: score,
                    confidence: Math.min(99, Math.round(score * 145)),
                    firstSyncEnd: peakIdx * 4
                };
            }
        }
        return bestResult;
    }

    redecodeFromCapture(modeKeyOverride, alignFirstSync, firstSyncEndOverride) {
        if (this.capLen < FS) return false;
        const m = (modeKeyOverride && SSTV_MODES[modeKeyOverride]) ? SSTV_MODES[modeKeyOverride] : this.mode;
        if (!m) return false;

        this.mode = m;
        this.imgW = m.w;
        this.imgH = m.h;
        this.rgba = new Uint8ClampedArray(m.w * m.h * 4);
        for (let i = 3; i < this.rgba.length; i += 4) this.rgba[i] = 255;

        const W = m.w;
        const nomP = (getLinePeriodMs(m) * FS) / 1000.0;
        const scale = 1.0 + this.manualSlantPct / 100.0;
        const lineP = nomP * scale;
        const msToS = (ms) => (ms * FS / 1000.0) * scale;
        const getter = (i) => this.getCapFiltered(i);
        const getF = (i) => (i < 0 || i >= this.capLen) ? 1900.0 : (this.capF[i] * 0.1);
        const getC = (i) => (i < 0 || i >= this.capLen) ? 0.0 : (this.capSync[i] / 255.0);

        const syncOff = (m.type === 'scottie')
            ? msToS(2 * m.sepMs + 2 * m.colMs + m.syncMs)
            : msToS(m.syncMs);

        let lineStart = 0;
        if (firstSyncEndOverride !== undefined && firstSyncEndOverride !== null) {
            lineStart = firstSyncEndOverride - syncOff;
        } else if (alignFirstSync) {
            const res0 = this.findSyncEndGeneric(getF, getC, syncOff, m.syncMs, Math.min(80.0, getLinePeriodMs(m) * 0.45));
            if (res0.score >= 0.45) {
                lineStart = res0.endIdx - syncOff;
            }
        }

        const prevCr = new Float32Array(W); prevCr.fill(128);
        const prevCb = new Float32Array(W); prevCb.fill(128);
        let lastRowY = null;
        let row = 0;
        const cycles = (m.type === 'pd') ? (m.h / 2) : m.h;

        for (let c = 0; c < cycles; c++) {
            if (lineStart + lineP > this.capLen) break;
            if (this.autoSync) {
                const expEnd = (m.type === 'scottie')
                    ? (lineStart + msToS(2 * m.sepMs + 2 * m.colMs + m.syncMs))
                    : (lineStart + msToS(m.syncMs));
                if (expEnd > 80 && expEnd + 100 < this.capLen) {
                    const rSync = this.findSyncEndGeneric(getF, getC, expEnd, m.syncMs, 9.0);
                    if (rSync.score >= 0.50) {
                        const err = rSync.endIdx - expEnd;
                        if (Math.abs(err) < msToS(8.5)) lineStart += err * 0.55;
                    }
                }
            }
            const L0 = lineStart;
            const rgba = this.rgba;
            if (m.type === 'martin') {
                const gB = new Uint8Array(W), bB = new Uint8Array(W), rB = new Uint8Array(W);
                let t = L0 + msToS(m.syncMs + m.porchMs);
                this.sampleSegmentFrom(getter, t, m.colMs, W, gB, scale, false); t += msToS(m.colMs + m.sepMs);
                this.sampleSegmentFrom(getter, t, m.colMs, W, bB, scale, false); t += msToS(m.colMs + m.sepMs);
                this.sampleSegmentFrom(getter, t, m.colMs, W, rB, scale, false);
                const off = row * W * 4;
                for (let x = 0; x < W; x++) { const p = off + x * 4; rgba[p]=rB[x]; rgba[p+1]=gB[x]; rgba[p+2]=bB[x]; rgba[p+3]=255; }
                row++;
            } else if (m.type === 'scottie') {
                const gB = new Uint8Array(W), bB = new Uint8Array(W), rB = new Uint8Array(W);
                let t = L0 + msToS(m.sepMs);
                this.sampleSegmentFrom(getter, t, m.colMs, W, gB, scale, false); t += msToS(m.colMs + m.sepMs);
                this.sampleSegmentFrom(getter, t, m.colMs, W, bB, scale, false); t += msToS(m.colMs + m.syncMs + m.porchMs);
                this.sampleSegmentFrom(getter, t, m.colMs, W, rB, scale, false);
                const off = row * W * 4;
                for (let x = 0; x < W; x++) { const p = off + x * 4; rgba[p]=rB[x]; rgba[p+1]=gB[x]; rgba[p+2]=bB[x]; rgba[p+3]=255; }
                row++;
            } else if (m.type === 'sc2') {
                const rB = new Uint8Array(W), gB = new Uint8Array(W), bB = new Uint8Array(W);
                let t = L0 + msToS(m.syncMs + m.porchMs);
                this.sampleSegmentFrom(getter, t, m.colMs, W, rB, scale, false); t += msToS(m.colMs);
                this.sampleSegmentFrom(getter, t, m.colMs, W, gB, scale, false); t += msToS(m.colMs);
                this.sampleSegmentFrom(getter, t, m.colMs, W, bB, scale, false);
                const off = row * W * 4;
                for (let x = 0; x < W; x++) { const p = off + x * 4; rgba[p]=rB[x]; rgba[p+1]=gB[x]; rgba[p+2]=bB[x]; rgba[p+3]=255; }
                row++;
            } else if (m.type === 'robot36') {
                const yB = new Uint8Array(W), cB = new Uint8Array(W);
                let t = L0 + msToS(m.syncMs + m.porchMs);
                this.sampleSegmentFrom(getter, t, m.yMs, W, yB, scale, false);
                t += msToS(m.yMs);
                let sSum = 0; const s0 = Math.round(t + msToS(0.8)); const sN = Math.max(1, Math.round(2.9 * FS / 1000));
                for (let k = 0; k < sN; k++) sSum += getF(s0 + k);
                const isEvenCr = (sSum / sN < 1900.0);
                t += msToS(m.sepMs + m.sepPorchMs);
                this.sampleSegmentFrom(getter, t, m.cMs, W, cB, scale, true);
                if (isEvenCr) { for (let x = 0; x < W; x++) prevCr[x] = cB[x]; }
                else {
                    for (let x = 0; x < W; x++) prevCb[x] = cB[x];
                    if (lastRowY && row > 0) {
                        const po = (row - 1) * W * 4;
                        for (let x = 0; x < W; x++) yuvToRgb(lastRowY[x], prevCr[x], prevCb[x], rgba, po + x * 4);
                    }
                }
                const off = row * W * 4;
                for (let x = 0; x < W; x++) yuvToRgb(yB[x], prevCr[x], prevCb[x], rgba, off + x * 4);
                lastRowY = yB;
                row++;
            } else if (m.type === 'robot72') {
                const yB = new Uint8Array(W), crB = new Uint8Array(W), cbB = new Uint8Array(W);
                let t = L0 + msToS(m.syncMs + m.porchMs);
                this.sampleSegmentFrom(getter, t, m.yMs, W, yB, scale, false); t += msToS(m.yMs + m.sepMs + m.sepPorchMs);
                this.sampleSegmentFrom(getter, t, m.cMs, W, crB, scale, true); t += msToS(m.cMs + m.sepMs + m.sepPorchMs);
                this.sampleSegmentFrom(getter, t, m.cMs, W, cbB, scale, true);
                const off = row * W * 4;
                for (let x = 0; x < W; x++) yuvToRgb(yB[x], crB[x], cbB[x], rgba, off + x * 4);
                row++;
            } else if (m.type === 'pd') {
                const y0 = new Uint8Array(W), cr = new Uint8Array(W), cb = new Uint8Array(W), y1 = new Uint8Array(W);
                let t = L0 + msToS(m.syncMs + m.porchMs);
                this.sampleSegmentFrom(getter, t, m.colMs, W, y0, scale, false); t += msToS(m.colMs);
                this.sampleSegmentFrom(getter, t, m.colMs, W, cr, scale, true); t += msToS(m.colMs);
                this.sampleSegmentFrom(getter, t, m.colMs, W, cb, scale, true); t += msToS(m.colMs);
                this.sampleSegmentFrom(getter, t, m.colMs, W, y1, scale, false);
                const off0 = row * W * 4;
                for (let x = 0; x < W; x++) yuvToRgb(y0[x], cr[x], cb[x], rgba, off0 + x * 4);
                if (row + 1 < m.h) {
                    const off1 = (row + 1) * W * 4;
                    for (let x = 0; x < W; x++) yuvToRgb(y1[x], cr[x], cb[x], rgba, off1 + x * 4);
                }
                row += 2;
            }
            lineStart += lineP;
        }
        this.slantPpm = this.manualSlantPct * 10000.0;
        if (this.cb.onModeInit) this.cb.onModeInit(m, this.rgba);
        if (this.cb.onLine) this.cb.onLine(0, row, m, this.rgba, false);
        return true;
    }

    // Uzun satirlarda (Martin/PD/Scottie) satir bitmeden canli ilerleme imleci bildirir
    emitLiveCursor() {
        if (!this.decoding || !this.mode || !this.cb.onLiveCursor) return;
        const frac = (this.sampleIdx - this.nextLineStart) / Math.max(1, this.linePeriodSamples);
        if (frac >= 0 && frac <= 1.05) {
            const curRow = this.rollingMode ? (this.mode.h - 1) : Math.min(this.mode.h - 1, this.lineIdx);
            this.cb.onLiveCursor(curRow, Math.min(1.0, frac), this.mode);
        }
    }

    feedSamples(floatArr) {
        const len = floatArr.length;
        const margin = 120; // 15 ms sync arama payi
        let lastF = 1500;
        let peak = 0;
        for (let i = 0; i < len; i++) {
            const sVal = floatArr[i];
            const av = sVal < 0 ? -sVal : sVal;
            if (av > peak) peak = av;

            const f = this.demod.process(sVal);
            const coh = this.demod.syncCoh;
            lastF = f;
            const slot = this.sampleIdx & this.histMask;
            this.histF[slot] = f;
            this.histSync[slot] = coh;

            // Canli kare kayit tamponuna yaz (yeniden cozme ve RANSAC egim icin!)
            if (this.decoding && this.capLen < this.capMax) {
                if (this.capLen >= this.capF.length) this.ensureCaptureCap(this.capLen + 16000);
                if (this.capLen < this.capF.length) {
                    this.capF[this.capLen] = Math.round(f * 10.0);
                    this.capSync[this.capLen] = Math.min(255, Math.round(coh * 255.0));
                    this.capLen++;
                }
            }
            this.sampleIdx++;

            // VIS algilayici ve Sync periyodu otomatik mod bulucu her zaman calisir!
            this.updateVisDetector(this.demod.fSmooth);
            this.updateSyncAutoDetect(this.demod.fSmooth, coh);

            // Manuel mod (waterfall kapaliysa) ilk 1200 Hz sync darbesinde kilitle
            if (!this.decoding && this.manualSyncArmed && this.mode) {
                const fs = this.demod.fSmooth;
                if ((fs >= 1060 && fs <= 1340) || coh > 0.62) {
                    this.manualSyncCnt++;
                } else {
                    const minSync = Math.max(24, Math.round(this.mode.syncMs * FS / 1000.0 * 0.65));
                    if (this.manualSyncCnt >= minSync) {
                        this.manualSyncArmed = false;
                        const syncOff = (this.mode.type === 'scottie')
                            ? ((2 * this.mode.sepMs + 2 * this.mode.colMs + this.mode.syncMs) * FS / 1000.0)
                            : (this.mode.syncMs * FS / 1000.0);
                        this.prepareMode(this.mode, true, this.sampleIdx - syncOff);
                        if (this.mode.type === 'scottie') {
                            this.nextLineStart = this.sampleIdx - syncOff;
                        }
                        this.emitStatus('Manuel Sync Kilitlendi: ' + this.mode.name);
                    }
                    this.manualSyncCnt = 0;
                }
            }

            if (this.decoding && this.mode) {
                const neededEnd = this.nextLineStart + this.linePeriodSamples + margin;
                if (this.sampleIdx >= neededEnd) {
                    this.decodeOneLine();
                }
            }
        }
        this.emitLiveCursor();
        if (this.cb.onScope) this.cb.onScope(lastF, this.demod.fSmooth, peak, floatArr);
    }
}

// ============================================================================
// 3. FAZ-SUREKLI SSTV ENCODER (8000 Hz PCM SENTEZLEYICI - 15 MOD)
// ============================================================================
class SstvEncoder {
    constructor(fs) {
        this.fs = fs || FS;
    }

    encode(imageData, modeKey, gainPct) {
        const m = SSTV_MODES[modeKey] || SSTV_MODES.R36;
        const W = m.w, H = m.h;
        const data = imageData.data;
        const fs = this.fs;
        const amp = Math.max(0.15, Math.min(1.0, (gainPct || 75) / 100.0));

        // Toplam ornek sayisini onceden hesapla
        const visMs = 300 + 10 + 300 + 30 * 10; // 910 ms
        const leadInMs = 150;  // PTT oturma boslugu
        const leadOutMs = 120; // Son satir koruma boslugu
        const lineCycles = (m.type === 'pd') ? (H / 2) : H;
        const extraInitMs = (m.type === 'scottie') ? m.syncMs : 0;
        const totalMs = leadInMs + visMs + extraInitMs + lineCycles * getLinePeriodMs(m) + leadOutMs;
        const maxSamp = Math.ceil((totalMs * fs) / 1000.0) + 256;
        const out = new Uint8Array(maxSamp);

        let pos = 0;
        let phase = 0.0;
        let timeMs = 0.0;
        const twoPiOverFs = (2.0 * Math.PI) / fs;

        const emitTone = (freqHz, durMs, levelScale) => {
            const targetTimeMs = timeMs + durMs;
            const targetPos = Math.round((targetTimeMs * fs) / 1000.0);
            const lv = (levelScale === undefined ? 1.0 : levelScale) * amp;
            while (pos < targetPos && pos < out.length) {
                const s = Math.sin(phase) * lv;
                phase += freqHz * twoPiOverFs;
                if (phase >= 2.0 * Math.PI) phase -= 2.0 * Math.PI;
                let u = Math.round(128.0 + s * 118.0);
                if (u < 0) u = 0; else if (u > 255) u = 255;
                out[pos++] = u;
            }
            timeMs = targetTimeMs;
        };

        const emitScan = (vals, durMs) => {
            const startMs = timeMs;
            const targetTimeMs = startMs + durMs;
            const targetPos = Math.round((targetTimeMs * fs) / 1000.0);
            const nPx = vals.length;
            while (pos < targetPos && pos < out.length) {
                const curMs = (pos * 1000.0) / fs - startMs;
                let px = Math.floor((curMs / durMs) * nPx);
                if (px < 0) px = 0; else if (px >= nPx) px = nPx - 1;
                const f = byteToFreq(vals[px]);
                const s = Math.sin(phase) * amp;
                phase += f * twoPiOverFs;
                if (phase >= 2.0 * Math.PI) phase -= 2.0 * Math.PI;
                let u = Math.round(128.0 + s * 118.0);
                if (u < 0) u = 0; else if (u > 255) u = 255;
                out[pos++] = u;
            }
            timeMs = targetTimeMs;
        };

        // 1) PTT yerlesme sessizligi
        emitTone(1500, leadInMs, 0.0);

        // 2) VIS Kalibrasyon Basligi (Dayton Paper)
        emitTone(1900, 300);
        emitTone(1200, 10);
        emitTone(1900, 300);
        emitTone(1200, 30); // Start bit
        let ones = 0;
        for (let b = 0; b < 7; b++) {
            const bit = (m.vis >> b) & 1;
            if (bit) ones++;
            emitTone(bit ? 1100 : 1300, 30);
        }
        const parity = ones & 1; // Even parity
        emitTone(parity ? 1100 : 1300, 30);
        emitTone(1200, 30); // Stop bit

        // 3) Goruntu Satirlari
        const rowR = new Uint8Array(W);
        const rowG = new Uint8Array(W);
        const rowB = new Uint8Array(W);
        const rowY0 = new Uint8Array(W);
        const rowY1 = new Uint8Array(W);
        const rowCr = new Uint8Array(W);
        const rowCb = new Uint8Array(W);

        if (m.type === 'scottie') {
            emitTone(1200, m.syncMs); // Ilk satir oncesi baslangic sync darbesi
        }

        if (m.type === 'pd') {
            for (let y = 0; y < H; y += 2) {
                const base0 = y * W * 4;
                const base1 = Math.min(H - 1, y + 1) * W * 4;
                for (let x = 0; x < W; x++) {
                    const p0 = base0 + x * 4, p1 = base1 + x * 4;
                    const yuv0 = rgbToYuv(data[p0], data[p0+1], data[p0+2]);
                    const yuv1 = rgbToYuv(data[p1], data[p1+1], data[p1+2]);
                    rowY0[x] = yuv0[0];
                    rowY1[x] = yuv1[0];
                    rowCr[x] = (yuv0[1] + yuv1[1]) >> 1;
                    rowCb[x] = (yuv0[2] + yuv1[2]) >> 1;
                }
                emitTone(1200, m.syncMs);
                emitTone(1500, m.porchMs);
                emitScan(rowY0, m.colMs);
                emitScan(rowCr, m.colMs);
                emitScan(rowCb, m.colMs);
                emitScan(rowY1, m.colMs);
            }
        } else {
            for (let y = 0; y < H; y++) {
                const base = y * W * 4;
                if (m.type === 'robot36' || m.type === 'robot72') {
                    for (let x = 0; x < W; x++) {
                        const p = base + x * 4;
                        const yuv = rgbToYuv(data[p], data[p+1], data[p+2]);
                        rowY0[x] = yuv[0];
                        rowCr[x] = yuv[1];
                        rowCb[x] = yuv[2];
                    }
                    if (m.type === 'robot36') {
                        const isEven = (y % 2 === 0);
                        // 2 satirlik renk ortalamasi (Robot36 standardi)
                        if (isEven && y + 1 < H) {
                            const baseNext = (y + 1) * W * 4;
                            for (let x = 0; x < W; x++) {
                                const pn = baseNext + x * 4;
                                const yuvN = rgbToYuv(data[pn], data[pn+1], data[pn+2]);
                                rowCr[x] = (rowCr[x] + yuvN[1]) >> 1;
                            }
                        } else if (!isEven && y > 0) {
                            const basePrev = (y - 1) * W * 4;
                            for (let x = 0; x < W; x++) {
                                const pp = basePrev + x * 4;
                                const yuvP = rgbToYuv(data[pp], data[pp+1], data[pp+2]);
                                rowCb[x] = (rowCb[x] + yuvP[2]) >> 1;
                            }
                        }
                        emitTone(1200, m.syncMs);
                        emitTone(1500, m.porchMs);
                        emitScan(rowY0, m.yMs);
                        emitTone(isEven ? 1500 : 2300, m.sepMs);
                        emitTone(1900, m.sepPorchMs);
                        emitScan(isEven ? rowCr : rowCb, m.cMs);
                    } else {
                        emitTone(1200, m.syncMs);
                        emitTone(1500, m.porchMs);
                        emitScan(rowY0, m.yMs);
                        emitTone(1500, m.sepMs);
                        emitTone(1900, m.sepPorchMs);
                        emitScan(rowCr, m.cMs);
                        emitTone(2300, m.sepMs);
                        emitTone(1900, m.sepPorchMs);
                        emitScan(rowCb, m.cMs);
                    }
                } else {
                    for (let x = 0; x < W; x++) {
                        const p = base + x * 4;
                        rowR[x] = data[p]; rowG[x] = data[p+1]; rowB[x] = data[p+2];
                    }
                    if (m.type === 'martin') {
                        emitTone(1200, m.syncMs);
                        emitTone(1500, m.porchMs);
                        emitScan(rowG, m.colMs);
                        emitTone(1500, m.sepMs);
                        emitScan(rowB, m.colMs);
                        emitTone(1500, m.sepMs);
                        emitScan(rowR, m.colMs);
                        emitTone(1500, m.sepMs);
                    } else if (m.type === 'scottie') {
                        emitTone(1500, m.sepMs);
                        emitScan(rowG, m.colMs);
                        emitTone(1500, m.sepMs);
                        emitScan(rowB, m.colMs);
                        emitTone(1200, m.syncMs);
                        emitTone(1500, m.porchMs);
                        emitScan(rowR, m.colMs);
                    } else if (m.type === 'sc2') {
                        emitTone(1200, m.syncMs);
                        emitTone(1500, m.porchMs);
                        emitScan(rowR, m.colMs);
                        emitScan(rowG, m.colMs);
                        emitScan(rowB, m.colMs);
                    }
                }
            }
        }

        emitTone(1500, leadOutMs, 0.0);
        return out.subarray(0, pos);
    }
}

// Node.js testleri icin disari aktarim
if (typeof module !== 'undefined' && module.exports) {
    module.exports = { SSTV_MODES, MODES_BY_VIS, SstvDecoder, SstvEncoder, getLinePeriodMs };
    return;
}

// ============================================================================
// 4. TARAYICI ARAYUZ KONTROLCUSU (DECODER + ENCODER + GALERI + TELSIZ TX/RX)
// ============================================================================
let rxRunning = false;
let rxPollTimer = null;
let rxPollBusy = false;
let rxSource = 'local'; // local | peer | mic
let rxMicStream = null, rxMicNode = null, rxMicProc = null, rxMicGain = null;
let rxCanvas = null, rxCtx = null, rxImgData = null;
let scopeCanvas = null, scopeCtx = null;
let txCanvas = null, txCtx = null;
let txLoadedImg = null;
let txAbort = false;
let txActive = false;
let txPreviewAudioSrc = null;
let galleryItems = [];

const encoder = new SstvEncoder(FS);
const decoder = new SstvDecoder({
    onModeInit: function(mode, rgba) {
        if (!rxCanvas) return;
        rxCanvas.width = mode.w;
        rxCanvas.height = mode.h;
        rxImgData = rxCtx.createImageData(mode.w, mode.h);
        rxImgData.data.set(rgba);
        rxCtx.putImageData(rxImgData, 0, 0);
        setText('sstvRxModeBadge', mode.name + ' (' + mode.w + '×' + mode.h + ')');
    },
    onLine: function(fromRow, toRow, mode, rgba, isRolling) {
        if (!rxCtx || !rxImgData) return;
        if (rxImgData.width !== mode.w || rxImgData.height !== mode.h) {
            rxCanvas.width = mode.w;
            rxCanvas.height = mode.h;
            rxImgData = rxCtx.createImageData(mode.w, mode.h);
        }
        rxImgData.data.set(rgba);
        rxCtx.putImageData(rxImgData, 0, 0);
        const pct = Math.min(100, Math.round((toRow / mode.h) * 100));
        setText('sstvRxLineBadge', isRolling ? ('🌊 Akan: ' + mode.h + ' satır') : ('Satır: ' + toRow + ' / ' + mode.h + ' (%' + pct + ')'));
        const pBar = document.getElementById('sstvRxProgBar');
        if (pBar) pBar.style.width = pct + '%';
        setText('sstvRxSlantBadge', 'Eğim: ' + (decoder.slantPpm >= 0 ? '+' : '') + (decoder.slantPpm / 10000).toFixed(3) + '%');
    },
    onLiveCursor: function(curRow, frac, mode) {
        if (!rxCtx || !rxImgData || !rxCanvas) return;
        rxCtx.putImageData(rxImgData, 0, 0);
        // Aktif tarama satirinin altina parlak canli tarama cizgisi ciz
        const y = Math.min(mode.h - 1, curRow);
        const xEnd = Math.max(4, Math.round(frac * mode.w));
        rxCtx.fillStyle = 'rgba(34, 211, 238, 0.85)';
        rxCtx.fillRect(0, y, xEnd, Math.max(1, Math.round(mode.h / 180)));
    },
    onFrameComplete: function(mode, rgba) {
        if (rxCanvas && rxCtx && rxImgData) {
            rxImgData.data.set(rgba);
            rxCtx.putImageData(rxImgData, 0, 0);
            addToGallery(rxCanvas.toDataURL('image/png'), mode.name, mode.w + '×' + mode.h);
        }
    },
    onStatus: function(msg, mode, line, vis) {
        setText('sstvRxStatus', msg);
        if (vis >= 0) setText('sstvRxVisBadge', 'VIS: ' + vis);
    },
    onLockChange: function(state, mode) {
        const el = document.getElementById('sstvRxLockBadge');
        if (!el) return;
        if (state === 'vis') {
            el.style.background = '#dbeafe'; el.style.color = '#1e40af';
            el.innerText = '🔵 VIS + SYNC KİLİTLİ';
        } else if (state === 'sync') {
            el.style.background = '#dcfce7'; el.style.color = '#166534';
            el.innerText = '🟢 SYNC KİLİTLİ (' + (mode ? mode.key : '') + ')';
        } else {
            el.style.background = '#fef3c7'; el.style.color = '#92400e';
            el.innerText = '🟡 Sync Aranıyor...';
        }
    },
    onScope: function(instF, smoothF, peak, floatArr) {
        pushWaterfallAudio(floatArr, smoothF, peak);
    }
});

function setText(id, txt) {
    const el = document.getElementById(id);
    if (el) el.innerText = txt;
}

// ============================================================================
// GERCEK 256-NOKTALI RADIX-2 FFT CANLI SPEKTRUM WATERFALL (900 - 2600 Hz)
// ============================================================================
const WF_FFT_N = 256;
const wfHann = new Float32Array(WF_FFT_N);
for (let i = 0; i < WF_FFT_N; i++) wfHann[i] = 0.5 * (1.0 - Math.cos((2 * Math.PI * i) / (WF_FFT_N - 1)));
const wfBuf = new Float32Array(WF_FFT_N);
let wfBufFill = 0;
const wfRe = new Float32Array(WF_FFT_N);
const wfIm = new Float32Array(WF_FFT_N);

function fft256(re, im) {
    const N = WF_FFT_N;
    let j = 0;
    for (let i = 0; i < N; i++) {
        if (i < j) {
            let t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
        let m = N >> 1;
        while (m >= 1 && j >= m) { j -= m; m >>= 1; }
        j += m;
    }
    for (let size = 2; size <= N; size <<= 1) {
        const half = size >> 1;
        const ang = -2.0 * Math.PI / size;
        const wStepRe = Math.cos(ang);
        const wStepIm = Math.sin(ang);
        for (let start = 0; start < N; start += size) {
            let wRe = 1.0, wIm = 0.0;
            for (let k = 0; k < half; k++) {
                const u = start + k;
                const v = u + half;
                const tRe = re[v] * wRe - im[v] * wIm;
                const tIm = re[v] * wIm + im[v] * wRe;
                re[v] = re[u] - tRe;
                im[v] = im[u] - tIm;
                re[u] += tRe;
                im[u] += tIm;
                const nextRe = wRe * wStepRe - wIm * wStepIm;
                wIm = wRe * wStepIm + wIm * wStepRe;
                wRe = nextRe;
            }
        }
    }
}

function wfColor(norm, out, off) {
    const v = norm < 0 ? 0 : (norm > 1 ? 1 : norm);
    let r = 0, g = 0, b = 0;
    if (v < 0.25) {
        const t = v / 0.25;
        r = 6; g = 13 + t * 50; b = 31 + t * 140;
    } else if (v < 0.52) {
        const t = (v - 0.25) / 0.27;
        r = 6 + t * 20; g = 63 + t * 160; b = 171 + t * 65;
    } else if (v < 0.78) {
        const t = (v - 0.52) / 0.26;
        r = 26 + t * 224; g = 223 + t * 20; b = 236 - t * 210;
    } else {
        const t = (v - 0.78) / 0.22;
        r = 250; g = 243 - t * 185; b = 26 + t * 30;
    }
    out[off] = r | 0; out[off + 1] = g | 0; out[off + 2] = b | 0; out[off + 3] = 255;
}

function pushWaterfallAudio(floatArr, smoothF, peak) {
    setText('sstvFreqReadout', Math.round(smoothF) + ' Hz');
    setText('sstvRxLevelReadout', 'GİRİŞ: %' + Math.min(100, Math.round(peak * 140)));
    if (!scopeCtx || !scopeCanvas || !floatArr || floatArr.length === 0) return;

    const W = scopeCanvas.width, H = scopeCanvas.height;
    const rowImg = scopeCtx.createImageData(W, 1);
    const rd = rowImg.data;
    const fMin = 900.0, fMax = 2600.0;
    const binHz = FS / WF_FFT_N; // 31.25 Hz

    // Her 256 ornekte bir waterfall satiri ciz (100 ms blokta ~3 akici satir)
    let drew = 0;
    for (let i = 0; i < floatArr.length; i++) {
        wfBuf[wfBufFill++] = floatArr[i];
        if (wfBufFill >= WF_FFT_N) {
            for (let k = 0; k < WF_FFT_N; k++) {
                wfRe[k] = wfBuf[k] * wfHann[k];
                wfIm[k] = 0.0;
            }
            fft256(wfRe, wfIm);

            // Asagi kaydir (en yeni spektrum en ustte!)
            scopeCtx.drawImage(scopeCanvas, 0, 0, W, H - 1, 0, 1, W, H - 1);
            for (let x = 0; x < W; x++) {
                const freq = fMin + (x / (W - 1)) * (fMax - fMin);
                const bf = freq / binHz;
                const b0 = Math.floor(bf);
                const frac = bf - b0;
                const m0 = Math.sqrt(wfRe[b0] * wfRe[b0] + wfIm[b0] * wfIm[b0]) / (WF_FFT_N * 0.25);
                const m1 = Math.sqrt(wfRe[b0 + 1] * wfRe[b0 + 1] + wfIm[b0 + 1] * wfIm[b0 + 1]) / (WF_FFT_N * 0.25);
                const mag = m0 + (m1 - m0) * frac;
                const db = 20.0 * Math.log10(mag + 1e-4);
                const norm = (db + 52.0) / 48.0; // -52 dB .. -4 dB
                wfColor(norm, rd, x * 4);
            }
            // Dikey referans isaretleri (1200, 1500, 1900, 2300 Hz)
            const markX = (f) => Math.round(((f - fMin) / (fMax - fMin)) * (W - 1));
            const m12 = markX(1200) * 4; rd[m12] = Math.min(255, rd[m12] + 70);
            const m15 = markX(1500) * 4; rd[m15 + 2] = Math.min(255, rd[m15 + 2] + 45);
            const m19 = markX(1900) * 4; rd[m19 + 1] = Math.min(255, rd[m19 + 1] + 55);
            const m23 = markX(2300) * 4; rd[m23] = Math.min(255, rd[m23] + 55); rd[m23 + 1] = Math.min(255, rd[m23 + 1] + 55);

            scopeCtx.putImageData(rowImg, 0, 0);
            // %50 bindirme (128 sample kaydir)
            wfBuf.copyWithin(0, 128);
            wfBufFill = 128;
            drew++;
            if (drew >= 8) { wfBufFill = 0; break; }
        }
    }
}

function initScopeBg() {
    wfBufFill = 0;
    if (!scopeCtx || !scopeCanvas) return;
    scopeCtx.fillStyle = '#060d1f';
    scopeCtx.fillRect(0, 0, scopeCanvas.width, scopeCanvas.height);
}

function addToGallery(dataUrl, modeName, resTxt) {
    const now = new Date();
    const ts = String(now.getHours()).padStart(2, '0') + ':' + String(now.getMinutes()).padStart(2, '0') + ':' + String(now.getSeconds()).padStart(2, '0');
    galleryItems.unshift({ url: dataUrl, mode: modeName, res: resTxt, ts: ts });
    if (galleryItems.length > 6) galleryItems.pop();
    renderGallery();
}

function renderGallery() {
    const wrap = document.getElementById('sstvGallery');
    if (!wrap) return;
    if (galleryItems.length === 0) {
        wrap.innerHTML = '<div style="font-size:12px; color:#64748b; padding:6px;">Henüz çözülen veya kaydedilen SSTV görüntüsü yok.</div>';
        return;
    }
    let html = '';
    galleryItems.forEach((item, idx) => {
        html += `<div class="sstv-gal-card">
            <img src="${item.url}" alt="SSTV ${idx}">
            <div class="sstv-gal-meta"><b>${item.mode}</b> &bull; ${item.ts}</div>
            <button type="button" class="btn-primary" style="padding:4px 6px; font-size:11px; margin-top:4px;" onclick="sstvDownloadGallery(${idx})">💾 İndir</button>
        </div>`;
    });
    wrap.innerHTML = html;
}

window.sstvDownloadGallery = function(idx) {
    const item = galleryItems[idx];
    if (!item) return;
    const a = document.createElement('a');
    a.href = item.url;
    a.download = 'SSTV_' + item.mode.replace(/\s+/g, '_') + '_' + item.ts.replace(/:/g, '') + '.png';
    a.click();
};

function feedPcmU8ToDecoder(u8) {
    if (!u8 || u8.length === 0) return;
    const fl = new Float32Array(u8.length);
    for (let i = 0; i < u8.length; i++) fl[i] = (u8[i] - 128.0) / 128.0;
    decoder.feedSamples(fl);
}

// Tab 1'deki Web Ses Dinleme motoruyla tek /api/audio_rx akisini paylas!
window.sstvOnRadioPcm = function(u8, isPeer) {
    if (!rxRunning) return;
    if ((rxSource === 'local' && !isPeer) || (rxSource === 'peer' && isPeer)) {
        feedPcmU8ToDecoder(u8);
    }
};

window.sstvSyncRadioState = function(d) {
    if (!d) return;
    const fMhz = (Number(d.freq) / 1000.0).toFixed(3);
    const modeTxt = (Number(d.trx_mode) === 1) ? 'TX' : 'RX';
    const sqlTxt = (Number(d.sql_mode) === 0) ? 'SQL: AÇIK (MON)' : ('SQL: ' + d.sql_mode);
    setText('sstvRadioBanner', fMhz + ' MHz • ' + modeTxt + ' • ' + sqlTxt);
    const csInput = document.getElementById('sstvOverlayTop');
    if (csInput && !csInput.dataset.touched && d.callsign) {
        csInput.value = d.callsign.trim().toUpperCase();
        renderTxPreview();
    }
};

function stopRxInternal() {
    rxRunning = false;
    if (rxPollTimer) { clearInterval(rxPollTimer); rxPollTimer = null; }
    rxPollBusy = false;
    if (rxMicProc) { try { rxMicProc.disconnect(); } catch(e){} rxMicProc = null; }
    if (rxMicNode) { try { rxMicNode.disconnect(); } catch(e){} rxMicNode = null; }
    if (rxMicGain) { try { rxMicGain.disconnect(); } catch(e){} rxMicGain = null; }
    if (rxMicStream) {
        try { rxMicStream.getTracks().forEach(t => t.stop()); } catch(e){}
        rxMicStream = null;
    }
    const btn = document.getElementById('btnSstvRxToggle');
    if (btn) {
        btn.classList.remove('btn-danger');
        btn.classList.add('btn-success');
        btn.innerText = '▶ SSTV Dinlemeyi Başlat';
    }
}

window.sstvToggleRx = async function() {
    if (rxRunning) {
        stopRxInternal();
        setText('sstvRxStatus', 'Durduruldu.');
        return;
    }
    rxSource = document.getElementById('sstvRxSource').value;
    const modeKey = document.getElementById('sstvRxMode').value;
    decoder.waterfallRoll = !!document.getElementById('sstvWaterfallRoll')?.checked;
    decoder.autoSync = !!document.getElementById('sstvAutoSync')?.checked;
    decoder.denoiseMode = Number(document.getElementById('sstvDenoiseMode')?.value ?? 1);
    decoder.freqOffsetHz = parseFloat(document.getElementById('sstvFreqOffSlider')?.value) || 0;
    decoder.manualSlantPct = parseFloat(document.getElementById('sstvSlantSlider')?.value) || 0;
    decoder.manualPhasePct = parseFloat(document.getElementById('sstvPhaseSlider')?.value) || 0;
    decoder.resetAll();
    decoder.setModeSelection(modeKey);
    initScopeBg();

    if (rxSource === 'mic') {
        const getUM = (navigator.mediaDevices && navigator.mediaDevices.getUserMedia)
            ? (c) => navigator.mediaDevices.getUserMedia(c) : null;
        if (!getUM) {
            setText('sstvRxStatus', '⚠️ HTTP bağlantıda tarayıcı mikrofonu kapalı. Telsiz Canlı RX kaynağını kullanın!');
            return;
        }
        try {
            if (typeof ensureAudioCtx === 'function') ensureAudioCtx();
            const AC = window.AudioContext || window.webkitAudioContext;
            const ctx = (typeof audioCtx !== 'undefined' && audioCtx) ? audioCtx : new AC();
            rxMicStream = await getUM({ audio: { echoCancellation:false, noiseSuppression:false, autoGainControl:false } });
            rxMicNode = ctx.createMediaStreamSource(rxMicStream);
            rxMicProc = ctx.createScriptProcessor(2048, 1, 1);
            rxMicGain = ctx.createGain();
            rxMicGain.gain.value = 0;
            const ratio = ctx.sampleRate / FS;
            rxMicProc.onaudioprocess = function(e) {
                if (!rxRunning) return;
                const inp = e.inputBuffer.getChannelData(0);
                const outLen = Math.floor(inp.length / ratio);
                const resamp = new Float32Array(outLen);
                for (let i = 0; i < outLen; i++) {
                    const idx = i * ratio;
                    const i0 = Math.floor(idx);
                    const i1 = Math.min(inp.length - 1, i0 + 1);
                    const f = idx - i0;
                    resamp[i] = inp[i0] + (inp[i1] - inp[i0]) * f;
                }
                decoder.feedSamples(resamp);
            };
            rxMicNode.connect(rxMicProc);
            rxMicProc.connect(rxMicGain);
            rxMicGain.connect(ctx.destination);
        } catch (err) {
            setText('sstvRxStatus', '⚠️ Mikrofon açılamadı: ' + (err && err.message ? err.message : err));
            return;
        }
    } else {
        // Telsiz Canli RX (Local veya Peer)
        const isPeer = (rxSource === 'peer');
        if (isPeer && (typeof getPeerBaseUrl !== 'function' || !getPeerBaseUrl())) {
            setText('sstvRxStatus', '⚠️ Eş telsiz bağlı değil! Önce 1. sekmeden eş telsizi bağlayın veya Bu Telsiz seçin.');
            return;
        }
        if (document.getElementById('sstvRxMonitorAudio')?.checked && typeof ensureAudioCtx === 'function') {
            ensureAudioCtx();
        }
        // Eger Tab 1'deki Web Ses Dinleme zaten aciksa ikinci poller acma (sstvOnRadioPcm kancasi besler)
        rxPollTimer = setInterval(() => {
            if (!rxRunning || txActive || rxPollBusy) return;
            const tab1Listening = isPeer
                ? (typeof peerRxTimer !== 'undefined' && peerRxTimer !== null)
                : (typeof localRxTimer !== 'undefined' && localRxTimer !== null);
            if (tab1Listening) return; // Tab 1 zaten cekiyor ve sstvOnRadioPcm'e iletiyor!

            const base = isPeer ? getPeerBaseUrl() : '';
            rxPollBusy = true;
            const ctrl = new AbortController();
            const tid = setTimeout(() => ctrl.abort(), 900);
            fetch(base + '/api/audio_rx?fmt=16', { signal: ctrl.signal })
                .then(r => r.arrayBuffer())
                .then(ab => {
                    if (ab.byteLength >= 2 && rxRunning) {
                        const i16 = new Int16Array(ab, 0, ab.byteLength >> 1);
                        const fl = new Float32Array(i16.length);
                        for (let i = 0; i < i16.length; i++) fl[i] = i16[i] / 32768.0;
                        decoder.feedSamples(fl);
                        if (document.getElementById('sstvRxMonitorAudio')?.checked && typeof playPcmChunk === 'function') {
                            ensureAudioCtx();
                            const u8 = new Uint8Array(i16.length);
                            for (let i = 0; i < i16.length; i++) {
                                let v = (i16[i] >> 7) + 128;
                                u8[i] = v < 0 ? 0 : (v > 255 ? 255 : v);
                            }
                            playPcmChunk(u8, isPeer, true);
                        }
                    }
                })
                .catch(() => {})
                .finally(() => { clearTimeout(tid); rxPollBusy = false; });
        }, 105);
    }

    rxRunning = true;
    const btn = document.getElementById('btnSstvRxToggle');
    if (btn) {
        btn.classList.remove('btn-success');
        btn.classList.add('btn-danger');
        btn.innerText = '⏹ Dinlemeyi Durdur';
    }
    if (decoder.waterfallRoll) {
        setText('sstvRxStatus', '🌊 Canlı Waterfall Aktif (16-Bit 4×ADC + Koherent Sync + VIS)');
    } else {
        setText('sstvRxStatus', (modeKey === 'AUTO') ? 'Dinleniyor — VIS başlığı bekleniyor...' : ('Dinleniyor — ' + SSTV_MODES[modeKey].name + ' sync bekleniyor...'));
    }
};

window.sstvResetRx = function() {
    const modeKey = document.getElementById('sstvRxMode').value;
    decoder.resetAll();
    decoder.setModeSelection(modeKey);
    initScopeBg();
    if (rxCtx && rxCanvas) {
        rxCtx.fillStyle = '#0f172a';
        rxCtx.fillRect(0, 0, rxCanvas.width, rxCanvas.height);
    }
    const pBar = document.getElementById('sstvRxProgBar');
    if (pBar) pBar.style.width = '0%';
    setText('sstvRxLineBadge', 'Satır: 0 / 0');
    setText('sstvRxVisBadge', 'VIS: -');
};

window.sstvOnRxModeChange = function() {
    const modeKey = document.getElementById('sstvRxMode').value;
    decoder.setModeSelection(modeKey);
};

window.sstvOnTuningChange = function() {
    decoder.autoSync = document.getElementById('sstvAutoSync').checked;
    decoder.waterfallRoll = !!document.getElementById('sstvWaterfallRoll')?.checked;
};

window.sstvOnPostCorrectionChange = function() {
    decoder.denoiseMode = Number(document.getElementById('sstvDenoiseMode')?.value ?? 1);
    decoder.freqOffsetHz = parseFloat(document.getElementById('sstvFreqOffSlider')?.value) || 0;
    decoder.manualSlantPct = parseFloat(document.getElementById('sstvSlantSlider')?.value) || 0;
    decoder.manualPhasePct = parseFloat(document.getElementById('sstvPhaseSlider')?.value) || 0;

    setText('sstvFreqOffVal', (decoder.freqOffsetHz >= 0 ? '+' : '') + decoder.freqOffsetHz.toFixed(0) + ' Hz');
    setText('sstvSlantVal', (decoder.manualSlantPct >= 0 ? '+' : '') + decoder.manualSlantPct.toFixed(2) + '%');
    setText('sstvPhaseVal', (decoder.manualPhasePct >= 0 ? '+' : '') + decoder.manualPhasePct.toFixed(1) + '%');

    if (decoder.mode) {
        decoder.linePeriodSamples = decoder.nominalLineSamples * (1.0 + decoder.manualSlantPct / 100.0);
        // Alinmis ham frekans kaydi varsa goruntuyu ANINDA kayipsiz yeniden ciz!
        if (decoder.capLen >= FS) {
            decoder.redecodeFromCapture(null, false);
        }
    }
};

window.sstvAutoDetectAndFix = function() {
    if (decoder.capLen < FS * 2) {
        setText('sstvRxStatus', '⚠️ Mod tespiti için en az 2 saniyelik SSTV sinyali alınmış olmalı.');
        return;
    }
    const det = decoder.detectBestModeFromCapture();
    if (!det) {
        setText('sstvRxStatus', '⚠️ Kayıtta belirgin periyodik 1200 Hz sync bulunamadı (sinyal çok zayıf veya SSTV yok).');
        return;
    }
    const m = det.mode;
    const modeSel = document.getElementById('sstvRxMode');
    if (modeSel) modeSel.value = m.key;

    // Bulunan mod uzerinde Theil-Sen RANSAC egim + tam sync hizalama calistir!
    const est = decoder.estimateSlantTheilSen(m, det.firstSyncEnd);
    let slantPct = 0.0;
    let firstSync = det.firstSyncEnd;
    if (est) {
        slantPct = Math.max(-3.0, Math.min(3.0, est.slantPct));
        firstSync = est.firstSyncEnd;
    }
    decoder.manualSlantPct = slantPct;
    const slEl = document.getElementById('sstvSlantSlider');
    if (slEl) slEl.value = slantPct.toFixed(2);
    setText('sstvSlantVal', (slantPct >= 0 ? '+' : '') + slantPct.toFixed(2) + '%');
    decoder.redecodeFromCapture(m.key, true, firstSync);
    setText('sstvRxStatus', '🔍 VIS\'siz Mod Bulundu: ' + m.name + ' (Güven %' + det.confidence + ', Eğim ' + (slantPct >= 0 ? '+' : '') + slantPct.toFixed(3) + '%)');
};

window.sstvForceResyncNow = function() {
    decoder.forceWideSyncNext = true;
    decoder.signalLocked = false;
    decoder.missedSyncCount = 5;
    setText('sstvRxStatus', '🎯 Geniş sync araması tetiklendi — sonraki 1200 Hz sync darbesine anında hizalanacak!');
};

window.sstvAutoSlantCorrect = function() {
    if (decoder.capLen < FS * 2 || !decoder.mode) {
        setText('sstvRxStatus', '⚠️ Otomatik eğim analizi için en az 2 saniyelik SSTV sinyali alınmış olmalı.');
        return;
    }
    const est = decoder.estimateSlantTheilSen(decoder.mode);
    if (!est) {
        setText('sstvRxStatus', '⚠️ Yeterli 1200 Hz sync darbesi bulunamadı (manuel eğim sürgüsünü kullanabilirsiniz).');
        return;
    }
    const clamped = Math.max(-3.0, Math.min(3.0, est.slantPct));
    decoder.manualSlantPct = clamped;
    const slEl = document.getElementById('sstvSlantSlider');
    if (slEl) slEl.value = clamped.toFixed(2);
    setText('sstvSlantVal', (clamped >= 0 ? '+' : '') + clamped.toFixed(2) + '%');
    decoder.redecodeFromCapture(decoder.mode.key, true, est.firstSyncEnd);
    setText('sstvRxStatus', '📐 RANSAC Eğim Düzeltildi: ' + (clamped >= 0 ? '+' : '') + clamped.toFixed(3) + '% (' + est.inliers + ' geçerli sync satırı)');
};

window.sstvRedecodeCaptured = function() {
    if (decoder.capLen < FS) {
        setText('sstvRxStatus', '⚠️ Henüz yeniden çözülecek ham sinyal kaydı yok.');
        return;
    }
    const sel = document.getElementById('sstvRxMode').value;
    const targetKey = (sel && sel !== 'AUTO') ? sel : (decoder.mode ? decoder.mode.key : 'R36');
    const ok = decoder.redecodeFromCapture(targetKey, true);
    if (ok) {
        setText('sstvRxStatus', '🔄 Ham sinyalden yeniden çözüldü: ' + SSTV_MODES[targetKey].name);
    }
};

window.sstvResetCorrections = function() {
    const fEl = document.getElementById('sstvFreqOffSlider'); if (fEl) fEl.value = '0';
    const sEl = document.getElementById('sstvSlantSlider');   if (sEl) sEl.value = '0';
    const pEl = document.getElementById('sstvPhaseSlider');   if (pEl) pEl.value = '0';
    const dEl = document.getElementById('sstvDenoiseMode');   if (dEl) dEl.value = '1';
    window.sstvOnPostCorrectionChange();
    setText('sstvRxStatus', 'Hata düzeltme ayarları sıfırlandı.');
};

window.sstvSaveRxPng = function() {
    if (!rxCanvas) return;
    const modeName = decoder.mode ? decoder.mode.name : 'SSTV';
    const url = rxCanvas.toDataURL('image/png');
    addToGallery(url, modeName, rxCanvas.width + '×' + rxCanvas.height);
    const a = document.createElement('a');
    a.href = url;
    a.download = 'ASELSAN_SSTV_' + modeName.replace(/\s+/g, '_') + '.png';
    a.click();
};

// WAV / Ses Dosyasindan SSTV Cozme
window.sstvDecodeAudioFile = async function(ev) {
    const file = ev.target.files[0];
    if (!file) return;
    ev.target.value = '';
    setText('sstvRxStatus', '📂 Ses dosyası çözümleniyor: ' + file.name + '...');
    try {
        const AC = window.AudioContext || window.webkitAudioContext;
        const ctx = new AC();
        const ab = await file.arrayBuffer();
        const audioBuf = await ctx.decodeAudioData(ab);
        const ch0 = audioBuf.getChannelData(0);
        const ratio = audioBuf.sampleRate / FS;
        const outLen = Math.floor(ch0.length / ratio);
        const resamp = new Float32Array(outLen);
        for (let i = 0; i < outLen; i++) {
            const idx = i * ratio;
            const i0 = Math.floor(idx);
            const i1 = Math.min(ch0.length - 1, i0 + 1);
            const f = idx - i0;
            resamp[i] = ch0[i0] + (ch0[i1] - ch0[i0]) * f;
        }
        ctx.close();

        const modeKey = document.getElementById('sstvRxMode').value;
        decoder.resetAll();
        decoder.setModeSelection(modeKey);
        initScopeBg();

        // Arayuzu dondurmadan blok blok coz
        const block = 4000; // 0.5 sn blok
        let off = 0;
        function step() {
            const end = Math.min(outLen, off + block);
            decoder.feedSamples(resamp.subarray(off, end));
            off = end;
            if (off < outLen) {
                setTimeout(step, 4);
            } else {
                if (!decoder.mode) {
                    setText('sstvRxStatus', '⚠️ Dosyada geçerli VIS başlığı bulunamadı. Manuel mod seçip tekrar deneyin.');
                }
            }
        }
        step();
    } catch (e) {
        setText('sstvRxStatus', '⚠️ Ses dosyası okunamadı: ' + e.message);
    }
};

// Hizli Frekans & Squelch Yardimcilari
window.sstvQuickTune = function(freqKhz) {
    if (typeof pushLiveParam === 'function') {
        pushLiveParam('vfo_freq', String(freqKhz));
        setText('sstvRxStatus', '📡 Frekans ' + (freqKhz / 1000).toFixed(3) + ' MHz olarak ayarlandı.');
    }
};

window.sstvOpenMonitorSql = function() {
    if (typeof pushLiveParam === 'function') {
        pushLiveParam('sql_mode', '0');
        setText('sstvRxStatus', '🔊 Squelch Açık (Monitör) moduna alındı — zayıf SSTV sinyalleri artık kesilmez.');
    }
};

// ============================================================================
// 5. SSTV VERICI (ENCODER) ONIZLEME, TEST KARTI, LOOPBACK, WAV VE CANLI TX
// ============================================================================
function renderTxPreview() {
    if (!txCanvas || !txCtx) return;
    const modeKey = document.getElementById('sstvTxMode').value;
    const m = SSTV_MODES[modeKey] || SSTV_MODES.R36;
    txCanvas.width = m.w;
    txCanvas.height = m.h;
    setText('sstvTxInfoBadge', m.name + ' • ' + m.w + '×' + m.h + ' • ~' + m.approxSec + ' sn • VIS ' + m.vis);

    if (txLoadedImg) {
        // En-boy oranini koruyarak tam sigdir (cover)
        txCtx.fillStyle = '#000';
        txCtx.fillRect(0, 0, m.w, m.h);
        const sRatio = txLoadedImg.width / txLoadedImg.height;
        const dRatio = m.w / m.h;
        let dw = m.w, dh = m.h, dx = 0, dy = 0;
        if (sRatio > dRatio) {
            dw = m.h * sRatio;
            dx = (m.w - dw) / 2;
        } else {
            dh = m.w / sRatio;
            dy = (m.h - dh) / 2;
        }
        txCtx.drawImage(txLoadedImg, dx, dy, dw, dh);
    } else {
        drawTestCard(txCtx, m.w, m.h);
    }

    // Cagri isareti ve alt yazi bindirme
    if (document.getElementById('sstvOverlayEn')?.checked) {
        const topTxt = (document.getElementById('sstvOverlayTop')?.value || '').trim();
        const botTxt = (document.getElementById('sstvOverlayBot')?.value || '').trim();
        const fontSizeTop = Math.max(18, Math.round(m.h * 0.105));
        const fontSizeBot = Math.max(13, Math.round(m.h * 0.068));

        if (topTxt) {
            txCtx.fillStyle = 'rgba(0, 0, 0, 0.58)';
            txCtx.fillRect(0, 0, m.w, Math.round(fontSizeTop * 1.45));
            txCtx.font = 'bold ' + fontSizeTop + 'px monospace';
            txCtx.textAlign = 'center';
            txCtx.textBaseline = 'middle';
            txCtx.lineWidth = Math.max(2, Math.round(fontSizeTop / 10));
            txCtx.strokeStyle = '#000';
            txCtx.strokeText(topTxt, m.w / 2, Math.round(fontSizeTop * 0.76));
            txCtx.fillStyle = '#fde047';
            txCtx.fillText(topTxt, m.w / 2, Math.round(fontSizeTop * 0.76));
        }
        if (botTxt) {
            const barH = Math.round(fontSizeBot * 1.55);
            txCtx.fillStyle = 'rgba(0, 0, 0, 0.58)';
            txCtx.fillRect(0, m.h - barH, m.w, barH);
            txCtx.font = 'bold ' + fontSizeBot + 'px sans-serif';
            txCtx.textAlign = 'center';
            txCtx.textBaseline = 'middle';
            txCtx.fillStyle = '#f8fafc';
            txCtx.fillText(botTxt, m.w / 2, m.h - Math.round(barH / 2));
        }
    }
}

function drawTestCard(ctx, w, h) {
    const bars = ['#e5e5e5','#eab308','#06b6d4','#22c55e','#d946ef','#ef4444','#2563eb'];
    const bw = w / bars.length;
    const hTop = Math.round(h * 0.68);
    for (let i = 0; i < bars.length; i++) {
        ctx.fillStyle = bars[i];
        ctx.fillRect(Math.floor(i * bw), 0, Math.ceil(bw) + 1, hTop);
    }
    // Orta gri tonlama seridi
    const hMid = Math.round(h * 0.14);
    for (let i = 0; i < 8; i++) {
        const g = Math.round((i * 255) / 7);
        ctx.fillStyle = `rgb(${g},${g},${g})`;
        ctx.fillRect(Math.floor((i * w) / 8), hTop, Math.ceil(w / 8) + 1, hMid);
    }
    // Alt koyu alan
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(0, hTop + hMid, w, h - hTop - hMid);
    // Merkez nisan halkasi
    ctx.strokeStyle = 'rgba(255,255,255,0.85)';
    ctx.lineWidth = Math.max(2, Math.round(w / 160));
    ctx.beginPath();
    ctx.arc(w / 2, h / 2, Math.round(h * 0.20), 0, Math.PI * 2);
    ctx.stroke();
}

window.sstvOnTxImagePick = function(ev) {
    const file = ev.target.files[0];
    if (!file) return;
    const reader = new FileReader();
    reader.onload = function(e) {
        const img = new Image();
        img.onload = function() {
            txLoadedImg = img;
            renderTxPreview();
            setText('sstvTxStatus', '🖼️ Görsel yüklendi: ' + file.name);
        };
        img.src = e.target.result;
    };
    reader.readAsDataURL(file);
};

window.sstvUseTestCard = function() {
    txLoadedImg = null;
    renderTxPreview();
    setText('sstvTxStatus', '🎨 Standart SMPTE renkli test kartı oluşturuldu.');
};

window.sstvRefreshTxPreview = function() {
    renderTxPreview();
};

function encodeCurrentTxPcm() {
    renderTxPreview();
    const modeKey = document.getElementById('sstvTxMode').value;
    const gain = Number(document.getElementById('sstvTxGain')?.value || 75);
    const imgData = txCtx.getImageData(0, 0, txCanvas.width, txCanvas.height);
    return { pcm: encoder.encode(imgData, modeKey, gain), mode: SSTV_MODES[modeKey] };
}

function uint8ToBase64(u8) {
    let bin = '';
    for (let i = 0; i < u8.length; i++) bin += String.fromCharCode(u8[i]);
    return btoa(bin);
}

// Tarayicida sesi onizle
window.sstvPreviewAudio = function() {
    if (txPreviewAudioSrc) {
        try { txPreviewAudioSrc.stop(); } catch(e){}
        txPreviewAudioSrc = null;
        setText('sstvTxStatus', 'Önizleme durduruldu.');
        return;
    }
    setText('sstvTxStatus', '⚙️ SSTV sesi sentezleniyor...');
    setTimeout(() => {
        const res = encodeCurrentTxPcm();
        if (typeof ensureAudioCtx === 'function') ensureAudioCtx();
        const AC = window.AudioContext || window.webkitAudioContext;
        const ctx = (typeof audioCtx !== 'undefined' && audioCtx) ? audioCtx : new AC();
        const buf = ctx.createBuffer(1, res.pcm.length, FS);
        const ch = buf.getChannelData(0);
        for (let i = 0; i < res.pcm.length; i++) ch[i] = (res.pcm[i] - 128.0) / 128.0;
        const src = ctx.createBufferSource();
        src.buffer = buf;
        src.connect(ctx.destination);
        src.onended = () => { txPreviewAudioSrc = null; setText('sstvTxStatus', '🔊 Ses önizlemesi bitti.'); };
        txPreviewAudioSrc = src;
        src.start();
        setText('sstvTxStatus', '🔊 Tarayıcıda çalınıyor (' + res.mode.name + ', ' + (res.pcm.length / FS).toFixed(1) + ' sn) — Durdurmak için tekrar basın.');
    }, 20);
};

// Dahili Loopback Test (Encoder -> Decoder dogrudan tarayicida!)
window.sstvLoopbackTest = function() {
    setText('sstvTxStatus', '🔁 Dahili loopback testi hazırlanıyor...');
    setTimeout(() => {
        const res = encodeCurrentTxPcm();
        const prevForce = document.getElementById('sstvRxMode').value;
        document.getElementById('sstvRxMode').value = 'AUTO';
        decoder.resetAll();
        decoder.setModeSelection('AUTO');
        initScopeBg();

        const fl = new Float32Array(res.pcm.length);
        for (let i = 0; i < res.pcm.length; i++) fl[i] = (res.pcm[i] - 128.0) / 128.0;

        let off = 0;
        const chunk = 4000;
        setText('sstvTxStatus', '🔁 ' + res.mode.name + ' kendi alıcısına çözülüyor (VIS otomatik algılanıyor)...');
        function feedStep() {
            const end = Math.min(fl.length, off + chunk);
            decoder.feedSamples(fl.subarray(off, end));
            off = end;
            if (off < fl.length) {
                setTimeout(feedStep, 5);
            } else {
                setText('sstvTxStatus', '✅ Dahili loopback testi tamamlandı! Alıcı ekranını kontrol edin.');
                document.getElementById('sstvRxMode').value = prevForce;
            }
        }
        feedStep();
    }, 20);
};

// WAV Dosyasi Indirme
window.sstvDownloadWav = function() {
    const res = encodeCurrentTxPcm();
    const n = res.pcm.length;
    const buf = new ArrayBuffer(44 + n * 2);
    const dv = new DataView(buf);
    const wrStr = (off, s) => { for (let i = 0; i < s.length; i++) dv.setUint8(off + i, s.charCodeAt(i)); };
    wrStr(0, 'RIFF'); dv.setUint32(4, 36 + n * 2, true); wrStr(8, 'WAVE');
    wrStr(12, 'fmt '); dv.setUint32(16, 16, true); dv.setUint16(20, 1, true); dv.setUint16(22, 1, true);
    dv.setUint32(24, FS, true); dv.setUint32(28, FS * 2, true); dv.setUint16(32, 2, true); dv.setUint16(34, 16, true);
    wrStr(36, 'data'); dv.setUint32(40, n * 2, true);
    for (let i = 0; i < n; i++) {
        const s16 = Math.max(-32768, Math.min(32767, (res.pcm[i] - 128) * 256));
        dv.setInt16(44 + i * 2, s16, true);
    }
    const blob = new Blob([buf], { type: 'audio/wav' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = 'ASELSAN_SSTV_' + res.mode.key + '.wav';
    a.click();
};

// ============================================================================
// CANLI TELSIZDEN SSTV GONDERIMI (POST /api/sstv_tx - Base64 + 16KB Ring Buffer)
// ============================================================================
window.sstvStartRadioTx = async function() {
    if (txActive) return;
    txActive = true;
    txAbort = false;

    const btnStart = document.getElementById('btnSstvTxStart');
    const btnStop  = document.getElementById('btnSstvTxStop');
    const progWrap = document.getElementById('sstvTxProgWrap');
    const progBar  = document.getElementById('sstvTxProgBar');
    if (btnStart) btnStart.disabled = true;
    if (btnStop)  btnStop.style.display = 'inline-block';
    if (progWrap) progWrap.style.display = 'block';
    if (progBar)  { progBar.style.width = '0%'; progBar.innerText = 'Sentezleniyor...'; }

    const targetPeer = (document.getElementById('sstvTxTarget')?.value === 'peer');
    const base = (targetPeer && typeof getPeerBaseUrl === 'function') ? getPeerBaseUrl() : '';
    if (targetPeer && !base) {
        setText('sstvTxStatus', '⚠️ Eş telsiz bağlı değil!');
        cleanupTxUi();
        return;
    }

    setText('sstvTxStatus', '⚙️ SSTV dalga formu sentezleniyor (8 kHz)...');
    await new Promise(r => setTimeout(r, 30));
    const res = encodeCurrentTxPcm();
    const pcm = res.pcm;
    const totalLen = pcm.length;
    const totalSec = totalLen / FS;

    try {
        const startResp = await fetch(base + '/api/sstv_tx?action=start', { method: 'POST' });
        if (!startResp.ok) throw new Error('Telsiz TX başlatılamadı');

        let offset = 0;
        const CHUNK_BYTES = 2400; // 300 ms ses / paket
        setText('sstvTxStatus', '🔴 TX AKTİF — ' + res.mode.name + ' gönderiliyor (' + totalSec.toFixed(1) + ' sn)...');

        while (offset < totalLen && !txAbort) {
            const end = Math.min(totalLen, offset + CHUNK_BYTES);
            const slice = pcm.subarray(offset, end);
            const b64 = uint8ToBase64(slice);

            const r = await fetch(base + '/api/sstv_tx?action=data', {
                method: 'POST',
                headers: { 'Content-Type': 'text/plain' },
                body: b64
            });
            if (!r.ok) throw new Error('Veri gönderim hatası');
            const st = await r.json();
            offset += (st.written !== undefined) ? st.written : slice.length;

            const played = Math.max(0, offset - (st.queued || 0));
            const pct = Math.min(100, Math.round((played / totalLen) * 100));
            const remSec = Math.max(0, (totalLen - played) / FS);
            if (progBar) {
                progBar.style.width = pct + '%';
                progBar.innerText = '%' + pct + ' (' + remSec.toFixed(1) + ' sn kaldı)';
            }

            // 16 KB halka tamponunda 6 KB'dan az bosluk varsa telsizin calmasi icin kisa bekle
            if ((st.free || 0) < 4096 && offset < totalLen && !txAbort) {
                await new Promise(rr => setTimeout(rr, 220));
            } else if ((st.queued || 0) > 10000 && offset < totalLen && !txAbort) {
                await new Promise(rr => setTimeout(rr, 180));
            } else {
                await new Promise(rr => setTimeout(rr, 35));
            }
        }

        // Kalan tamponun tamamen calinmasini bekle (son satirlar kesilmesin!)
        while (!txAbort) {
            const r = await fetch(base + '/api/sstv_tx?action=status', { method: 'GET' });
            if (!r.ok) break;
            const st = await r.json();
            const q = st.queued || 0;
            const played = Math.max(0, totalLen - q);
            const pct = Math.min(100, Math.round((played / totalLen) * 100));
            if (progBar) {
                progBar.style.width = pct + '%';
                progBar.innerText = (q > 0) ? ('%' + pct + ' (tamamlanıyor...)') : '%100';
            }
            if (q < 64) break;
            await new Promise(rr => setTimeout(rr, 180));
        }

        await fetch(base + '/api/sstv_tx?action=stop', { method: 'POST' }).catch(() => {});
        if (txAbort) {
            setText('sstvTxStatus', '🛑 SSTV gönderimi kullanıcı tarafından durduruldu (PTT bırakıldı).');
        } else {
            setText('sstvTxStatus', '✅ SSTV gönderimi başarıyla tamamlandı (' + res.mode.name + ')!');
        }
    } catch (err) {
        fetch(base + '/api/sstv_tx?action=stop', { method: 'POST' }).catch(() => {});
        setText('sstvTxStatus', '❌ TX Hatası: ' + (err && err.message ? err.message : err));
    } finally {
        cleanupTxUi();
    }
};

window.sstvStopRadioTx = function() {
    txAbort = true;
    const targetPeer = (document.getElementById('sstvTxTarget')?.value === 'peer');
    const base = (targetPeer && typeof getPeerBaseUrl === 'function') ? getPeerBaseUrl() : '';
    fetch(base + '/api/sstv_tx?action=stop', { method: 'POST' }).catch(() => {});
};

function cleanupTxUi() {
    txActive = false;
    const btnStart = document.getElementById('btnSstvTxStart');
    const btnStop  = document.getElementById('btnSstvTxStop');
    if (btnStart) btnStart.disabled = false;
    if (btnStop)  btnStop.style.display = 'none';
}

window.sstvOnTabOpen = function() {
    rxCanvas = document.getElementById('sstvRxCanvas');
    rxCtx = rxCanvas ? rxCanvas.getContext('2d') : null;
    scopeCanvas = document.getElementById('sstvScopeCanvas');
    scopeCtx = scopeCanvas ? scopeCanvas.getContext('2d') : null;
    txCanvas = document.getElementById('sstvTxCanvas');
    txCtx = txCanvas ? txCanvas.getContext('2d') : null;

    if (!window._sstvInitialized) {
        window._sstvInitialized = true;
        initScopeBg();
        if (rxCtx && rxCanvas) {
            rxCtx.fillStyle = '#0f172a';
            rxCtx.fillRect(0, 0, rxCanvas.width, rxCanvas.height);
            rxCtx.fillStyle = '#64748b';
            rxCtx.font = 'bold 14px sans-serif';
            rxCtx.textAlign = 'center';
            rxCtx.fillText('SSTV Sinyali Bekleniyor (Robot36 DSP)', rxCanvas.width / 2, rxCanvas.height / 2);
        }
        const csEl = document.getElementById('sstvOverlayTop');
        const navCs = document.getElementById('navCallsign')?.innerText?.trim();
        if (csEl && !csEl.value && navCs) csEl.value = navCs;
        renderTxPreview();
        renderGallery();
    }
};

document.addEventListener('DOMContentLoaded', function() {
    const csEl = document.getElementById('sstvOverlayTop');
    if (csEl) csEl.addEventListener('input', () => { csEl.dataset.touched = '1'; renderTxPreview(); });
    const botEl = document.getElementById('sstvOverlayBot');
    if (botEl) botEl.addEventListener('input', renderTxPreview);
});

})();
)sstvjs";

static void registerSstvEndpoints(WebServer &srv) {
    // 1) SSTV JavaScript DSP motorunu Flash'tan 4KB parcalar halinde sun (sifir RAM tuketimi)
    srv.on("/sstv.js", HTTP_GET, [&srv]() {
        srv.sendHeader("Access-Control-Allow-Origin", "*");
        srv.sendHeader("Cache-Control", "no-cache, must-revalidate");
        srv.sendHeader("Connection", "close");
        size_t totalLen = strlen(sstvJsScript);
        srv.setContentLength(totalLen);
        srv.send(200, "application/javascript; charset=utf-8", "");
        size_t offset = 0;
        while (offset < totalLen) {
            size_t chunk = totalLen - offset;
            if (chunk > 4096) chunk = 4096;
            srv.sendContent(sstvJsScript + offset, chunk);
            offset += chunk;
        }
    });

    // 2) SSTV TX Akis Endpoint'i (Base64 -> 16 KB Ring Buffer, 8000 Hz Donanim Zamanlamali)
    srv.on("/api/sstv_tx", HTTP_ANY, [&srv]() {
        srv.sendHeader("Access-Control-Allow-Origin", "*");
        srv.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
        srv.sendHeader("Access-Control-Allow-Headers", "Content-Type");
        srv.sendHeader("Cache-Control", "no-store, no-cache");
        srv.sendHeader("Connection", "close");

        if (srv.method() == HTTP_OPTIONS) {
            srv.send(204, "text/plain", "");
            return;
        }

        String act = srv.hasArg("action") ? srv.arg("action") : "";
        if (act == "start") {
            audioTxTail = audioTxHead;
            sstvTxActive = true;
            setWebPttState(true);
            String resp = "{\"ok\":1,\"queued\":" + String(sstvTxQueuedBytes()) +
                          ",\"free\":" + String(sstvTxFreeBytes()) + ",\"tx\":" + String(TRX_MODE) + "}";
            srv.send(200, "application/json", resp);
            return;
        }

        if (act == "stop") {
            sstvTxActive = false;
            setWebPttState(false);
            srv.send(200, "application/json", "{\"ok\":1,\"queued\":0,\"tx\":0}");
            return;
        }

        if (act == "status") {
            if (sstvTxActive) {
                lastWebPttMs = millis();
            }
            String resp = "{\"ok\":1,\"queued\":" + String(sstvTxQueuedBytes()) +
                          ",\"free\":" + String(sstvTxFreeBytes()) + ",\"tx\":" + String(TRX_MODE) + "}";
            srv.send(200, "application/json", resp);
            return;
        }

        if (act == "data") {
            sstvTxActive = true;
            setWebPttState(true);
            const String &b64 = srv.arg("plain");
            const char *p = b64.c_str();
            size_t len = b64.length();

            uint16_t head = audioTxHead;
            uint16_t tail = audioTxTail;
            uint16_t written = 0;

            uint32_t acc = 0;
            int bits = 0;
            for (size_t i = 0; i < len; i++) {
                char c = p[i];
                if (c == '=') break;
                int8_t v = sstvB64Val(c);
                if (v < 0) continue;
                acc = (acc << 6) | (uint32_t)v;
                bits += 6;
                if (bits >= 8) {
                    bits -= 8;
                    uint8_t sample = (uint8_t)((acc >> bits) & 0xFFU);
                    uint16_t nextHead = (uint16_t)((head + 1U) & (AUDIO_TX_RING_SIZE - 1U));
                    if (nextHead == tail) {
                        // Tampon doluysa kalan baytlari bir sonraki pakete birak
                        break;
                    }
                    audioTxRing[head] = sample;
                    head = nextHead;
                    written++;
                }
            }
            audioTxHead = head;
            lastWebPttMs = millis();

            String resp = "{\"ok\":1,\"written\":" + String(written) +
                          ",\"queued\":" + String(sstvTxQueuedBytes()) +
                          ",\"free\":" + String(sstvTxFreeBytes()) +
                          ",\"tx\":" + String(TRX_MODE) + "}";
            srv.send(200, "application/json", resp);
            return;
        }

        srv.send(400, "application/json", "{\"ok\":0,\"err\":\"bad_action\"}");
    });
}

#endif
