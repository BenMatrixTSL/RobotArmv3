'use strict';
/**
 * servo-tuner.js — Automated PID tuner for ST3215 servo joints.
 *
 * Sweeps P and D gain values for each joint, measures position tracking error
 * on step-response moves, and writes the best combination directly to each
 * servo's own EEPROM — it's persistent there, so no separate config file is
 * needed to reapply it later (EEPROM values are managed manually; see the
 * Calibration/Commissioning pages in the Electron app).
 *
 * BEFORE RUNNING:
 *   sudo systemctl stop st3215-server.service
 *   node servo-tuner.js
 *   sudo systemctl start st3215-server.service
 *
 * The arm must be in a safe resting position (near home / all joints ~0°).
 * Only one joint moves at a time; all others stay at whatever angle they're at.
 *
 * Joint 2's second motor (ID 7, mirrored - see servoWorker.js JOINT_FOLLOWERS
 * and the same ROBOT_ARM_J2_FOLLOWER_* variables) is driven as a pair with
 * ID 2: every move, speed and PID write goes to both, so the gains found are
 * for the two motors sharing the load. If ID 7 answers but is not in line
 * with ID 2, joint 2 is skipped entirely (not even homed) rather than let the
 * two fight. While it runs, the tuner sends the same torque keep-alive as the
 * server, since the servos drop their torque ~1 s after the last write.
 */

const { ServoController } = require('./robotArmST3215');
const { SerialPort }       = require('serialport');

const SERIAL_PORT  = process.env.SERIAL_PORT  || '/dev/serial0';
const BAUD_RATE    = 1_000_000;

// ── EEPROM register addresses ──────────────────────────────────────────────
const REG_EEPROM_LOCK    = 0x37;  // 0 = unlocked
const REG_MAX_TORQUE_L   = 0x10;  // 2-byte word, 0–1000
const REG_UNLOADING_COND = 0x13;  // overload-protection flags
const REG_P_COEF         = 0x15;  // position P gain  (byte, default 32)
const REG_D_COEF         = 0x16;  // position D gain  (byte, default 32)
const REG_I_COEF         = 0x17;  // position I gain  (byte, default  0)
const REG_MIN_STARTUP    = 0x18;  // min startup force(byte, default 16)
// NOTE: 0x21 is the servo's operating-mode register (0=position/1=velocity/2=PWM/3=step),
// not protection torque — an earlier version of this script read the wrong address here.
const REG_PROT_TORQUE    = 0x22;  // torque% applied after an overload trip (byte, default 20)
const REG_PROT_TIME      = 0x23;  // ms overload must persist before tripping (byte, default 200)
const REG_OVERLOAD_TORQUE = 0x24; // load% threshold that counts as a stall/overload (byte, default 80)

// ── Joint 2 second motor (same settings as servoWorker.js) ──────────────────
function intEnv(name, fallback) {
    const v = parseInt(process.env[name], 10);
    return Number.isFinite(v) ? v : fallback;
}
const FOLLOWER_JOINT     = 2;
const FOLLOWER_ID        = intEnv('ROBOT_ARM_J2_FOLLOWER_ID', 7);
const FOLLOWER_DIRECTION = intEnv('ROBOT_ARM_J2_FOLLOWER_DIRECTION', -1) < 0 ? -1 : 1;
// Starts from the configured offset; adjusted at start-up so ID 7 reads what
// ID 2 reads (the two are bolted to one shaft, so a difference is an offset),
// as the server does.
let followerOffset = intEnv('ROBOT_ARM_J2_FOLLOWER_OFFSET_STEPS', 0);
const FOLLOWER_AUTO_SYNC_MAX_STEPS = 114; // ~10°, as the server
const FOLLOWER_MAX_MISMATCH_STEPS = 34;   // ~3°, as the server's running limit

/** ID 7's raw goal for ID 2's raw goal: mirrored round the centre, plus the offset. */
function followerStepsFor(leaderSteps) {
    const s = FOLLOWER_DIRECTION < 0 ? 4096 + followerOffset - leaderSteps : leaderSteps + followerOffset;
    return Math.max(0, Math.min(4095, Math.round(s)));
}
/** Distance between two raw positions the short way round the 0/4095 wrap. */
function wrappedStepDiff(a, b) {
    return ((((a - b) % 4096) + 6144) % 4096) - 2048;
}

// ── Tuning parameters ──────────────────────────────────────────────────────
const P_CANDIDATES  = [24, 32, 40, 48, 64, 80];
const D_CANDIDATES  = [16, 24, 32, 48, 64];
const I_CANDIDATES  = [0, 1, 2, 4, 8];
const TEST_SPEED    = 500;   // steps/s (~44 °/s) — moderate speed for testing
const SETTLE_POLL_MS   = 60;   // ms between position samples during stability check
const SETTLE_THRESHOLD = 2;    // steps — position must change less than this to be "settled"
const SETTLE_STABLE_NEEDED = 12; // consecutive stable readings required (~720ms of true stillness)
const SETTLE_TIMEOUT_MS = 8000; // max wait before giving up
// Extra pause AFTER waitSettle() reports stable, before the next bus command.
// waitSettle() only confirms the *position sensor* has stopped changing —
// the arm can still be mechanically vibrating/oscillating for a bit after
// that, and issuing the next command into that residual motion was causing
// write timeouts. Give it real time to fully come to rest.
const POST_SETTLE_DWELL_MS = 1200;

// Per-joint test: move this many degrees from current position, then back.
// Signs are chosen to be safe from ~0° home for each joint's limits.
const JOINT_CONFIG = {
    1: { label: 'J1 base yaw',       testOffsetDeg:  15 },
    2: { label: 'J2 shoulder pitch', testOffsetDeg: -15 },
    3: { label: 'J3 elbow pitch',    testOffsetDeg:  15 },
    4: { label: 'J4 wrist roll 1',   testOffsetDeg:  15 },
    5: { label: 'J5 wrist pitch',    testOffsetDeg:  15 },
    6: { label: 'J6 wrist roll 2',   testOffsetDeg:  15 },
};

// ── Helpers ────────────────────────────────────────────────────────────────
// Angle conversion uses each controller's own stepsToAngle()/angleToSteps()
// (per-instance, center-aware — see robotArmST3215.js) rather than a
// standalone helper, so a recentered joint's console output reads correctly
// relative to its actual saved 0°, not always the factory 2048.
const sleep = ms => new Promise(r => setTimeout(r, ms));

// ── Torque keep-alive ──────────────────────────────────────────────────────
// Same broadcast as servoWorker.js's heartbeat: WRITE TORQUE_ENABLE=1 to ID
// 0xFE, no replies. The tuner is one sequential flow, so sending it from the
// waits below (never during a transaction) cannot collide with a reply.
const HEARTBEAT_MS = 600;
let heartbeatPort = null;
let lastHeartbeatAt = 0;
function heartbeat(force = false) {
    if (!heartbeatPort || (!force && Date.now() - lastHeartbeatAt < HEARTBEAT_MS)) return Promise.resolve();
    lastHeartbeatAt = Date.now();
    const buf = Buffer.from([0xFF, 0xFF, 0xFE, 0x04, 0x03, 0x28, 0x01, 0x00]);
    let sum = 0;
    for (let i = 2; i < buf.length - 1; i++) sum += buf[i];
    buf[buf.length - 1] = (~sum) & 0xFF;
    return new Promise(resolve => {
        const timer = setTimeout(resolve, 300);
        heartbeatPort.write(buf, () => { clearTimeout(timer); setTimeout(resolve, 2); });
    });
}
/** A wait that keeps the torque alive. Use it for every pause of ~0.5 s or more. */
async function holdSleep(ms) {
    const until = Date.now() + ms;
    while (Date.now() < until) {
        await heartbeat();
        await sleep(Math.min(100, Math.max(0, until - Date.now())));
    }
}

// servoWorker.js (the production bus owner) never issues a move without first
// clearing any pending bus transaction on that controller and giving the bus
// a brief quiet moment first (BUS_QUIET_BEFORE_MOVE_MS) — this script called
// ctrl.moveToPosition() directly with neither, and that gap is the most
// likely explanation for a servo that's reliable through the live app
// failing bus writes repeatedly here. Route every move through this instead.
const QUIET_BEFORE_MOVE_MS = 12; // matches servoWorker.js's BUS_QUIET_BEFORE_MOVE_MS

// ── Fault tolerance ────────────────────────────────────────────────────────
// A servo can go quiet on the bus for well over a second (joint 2 does this
// even unloaded at home), and the protocol layer's own 4 quick attempts do
// not cover that. Every bus operation the tuner makes therefore goes through
// withRetry(): several attempts with a growing pause and a cleared pending
// transaction between them, so a quiet spell costs time rather than the run.
const RETRY_ATTEMPTS        = 8;
const RETRY_BASE_DELAY_MS   = 400;
const RETRY_MAX_DELAY_MS    = 3000;
async function withRetry(ctrl, label, fn, attempts = RETRY_ATTEMPTS) {
    let lastErr = null;
    for (let attempt = 1; attempt <= attempts; attempt++) {
        try {
            return await fn();
        } catch (e) {
            lastErr = e;
            if (e.pairFault) throw e; // never retry a pair fault
            if (attempt === attempts) break;
            const delay = Math.min(RETRY_MAX_DELAY_MS, RETRY_BASE_DELAY_MS * attempt);
            console.log(`      ↻ ${label}: ${e.message} — retry ${attempt}/${attempts - 1} in ${delay} ms`);
            if (typeof ctrl.clearPendingBusTransaction === 'function') ctrl.clearPendingBusTransaction();
            await holdSleep(delay);
        }
    }
    throw new Error(`${label} failed after ${attempts} attempts: ${lastErr ? lastErr.message : 'unknown'}`);
}

async function moveTo(ctrl, steps) {
    await withRetry(ctrl, 'move', async () => {
        if (typeof ctrl.clearPendingBusTransaction === 'function') ctrl.clearPendingBusTransaction();
        await sleep(QUIET_BEFORE_MOVE_MS);
        await ctrl.moveToPosition(Math.round(steps));
    });
}

async function setSpeedRetry(ctrl, speed) {
    await withRetry(ctrl, 'set speed', async () => {
        if (typeof ctrl.clearPendingBusTransaction === 'function') ctrl.clearPendingBusTransaction();
        await sleep(QUIET_BEFORE_MOVE_MS);
        await ctrl.setSpeed(speed);
    });
}

async function readDataRetry(ctrl, address, length) {
    return withRetry(ctrl, `read 0x${address.toString(16)}`, async () => {
        if (typeof ctrl.clearPendingBusTransaction === 'function') ctrl.clearPendingBusTransaction();
        await sleep(QUIET_BEFORE_MOVE_MS);
        return await ctrl.readData(address, length);
    });
}

async function avgPosition(ctrl, samples = 3) {
    let sum = 0;
    for (let n = 0; n < samples; n++) {
        sum += await withRetry(ctrl, 'read position', () => ctrl.getPosition(), 5);
        if (n < samples - 1) await sleep(15);
    }
    return sum / samples;
}

// Wait until position stops changing for SETTLE_STABLE_NEEDED consecutive reads.
// Much more reliable than isMoving() which clears before mechanical settling.
// Returns { settled, ms }: a gain that never settles (oscillation, hunting)
// must not win just because its last reading happened to be close.
async function waitSettle(ctrl) {
    const start = Date.now();
    let stableCount = 0;
    let lastPos = await ctrl.getPosition().catch(() => -1);
    const deadline = Date.now() + SETTLE_TIMEOUT_MS;
    while (Date.now() < deadline) {
        await heartbeat();
        await sleep(SETTLE_POLL_MS);
        const pos = await ctrl.getPosition().catch(() => lastPos);
        if (Math.abs(pos - lastPos) <= SETTLE_THRESHOLD) {
            stableCount++;
            if (stableCount >= SETTLE_STABLE_NEEDED) {
                if (ctrl.checkPair) await ctrl.checkPair();
                return { settled: true, ms: Date.now() - start - SETTLE_STABLE_NEEDED * SETTLE_POLL_MS };
            }
        } else {
            stableCount = 0;
        }
        lastPos = pos;
    }
    // Timed out — proceed anyway but add a safety pause
    await holdSleep(200);
    if (ctrl.checkPair) await ctrl.checkPair();
    return { settled: false, ms: SETTLE_TIMEOUT_MS };
}

// Penalty (degrees) added to a score when the joint did not settle in time.
const UNSETTLED_PENALTY_DEG = 5;

async function unlockAndWritePID(ctrl, p, d, i, startup) {
    await sleep(200);  // ensure servo is fully settled before touching EEPROM
    // Each attempt: unlock, write the 4 gain bytes, then read them back. A
    // lost ACK does not tell us whether the servo applied the write, so the
    // read-back is what decides success; a mismatch or a timeout retries the
    // whole unlock+write with a growing pause.
    await withRetry(ctrl, `EEPROM write P=${p} D=${d} I=${i}`, async () => {
        if (typeof ctrl.clearPendingBusTransaction === 'function') ctrl.clearPendingBusTransaction();
        await sleep(QUIET_BEFORE_MOVE_MS);
        await ctrl.writeData(REG_EEPROM_LOCK, [0]);
        await sleep(50);
        if (typeof ctrl.clearPendingBusTransaction === 'function') ctrl.clearPendingBusTransaction();
        await ctrl.writeData(REG_P_COEF, [p, d, i, startup]);
        await sleep(100); // give EEPROM write time to complete
        if (typeof ctrl.clearPendingBusTransaction === 'function') ctrl.clearPendingBusTransaction();
        const back = await ctrl.readData(REG_P_COEF, 3);
        if (back[0] !== p || back[1] !== d || back[2] !== i) {
            throw new Error(`read-back P=${back[0]} D=${back[1]} I=${back[2]} does not match`);
        }
        if (ctrl.follower) {
            const fb = await ctrl.follower.readData(REG_P_COEF, 3);
            if (fb[0] !== p || fb[1] !== d || fb[2] !== i) {
                throw new Error(`ID ${ctrl.follower.servoIdNumber} read-back P=${fb[0]} D=${fb[1]} I=${fb[2]} does not match`);
            }
        }
    });
}

/**
 * Move to targetSteps and measure the final steady-state error after a longer dwell.
 * Used for I-sweep: waits for the arm to truly stop (not just the position
 * sensor) so integral has time to drive out residual error.
 * Returns absolute error in degrees at the settled position.
 */
async function settledError(ctrl, homeSteps, targetSteps) {
    await setSpeedRetry(ctrl, TEST_SPEED);
    await moveTo(ctrl, targetSteps);
    const s1 = await waitSettle(ctrl);
    await holdSleep(POST_SETTLE_DWELL_MS);
    const atTarget = await avgPosition(ctrl, 5);
    const fwdErr   = Math.abs(ctrl.stepsToAngle(atTarget) - ctrl.stepsToAngle(targetSteps));

    await setSpeedRetry(ctrl, TEST_SPEED);
    await moveTo(ctrl, homeSteps);
    const s2 = await waitSettle(ctrl);
    await holdSleep(POST_SETTLE_DWELL_MS);
    const atHome   = await avgPosition(ctrl, 5);
    const retErr   = Math.abs(ctrl.stepsToAngle(atHome) - ctrl.stepsToAngle(homeSteps));

    const settled = s1.settled && s2.settled;
    return { fwdErr, retErr, settled, settleMs: Math.max(s1.ms, s2.ms),
             score: fwdErr + retErr * 0.5 + (settled ? 0 : UNSETTLED_PENALTY_DEG) };
}

/**
 * Move to targetSteps, settle, read actual; return to homeSteps, settle, read actual.
 * Returns { forwardErr, returnErr, score } all in degrees.
 */
async function stepResponse(ctrl, homeSteps, targetSteps) {
    await setSpeedRetry(ctrl, TEST_SPEED);
    await moveTo(ctrl, targetSteps);
    const s1 = await waitSettle(ctrl);
    await holdSleep(POST_SETTLE_DWELL_MS);
    const atTarget  = await avgPosition(ctrl);
    const forwardErr = Math.abs(ctrl.stepsToAngle(atTarget) - ctrl.stepsToAngle(targetSteps));

    await setSpeedRetry(ctrl, TEST_SPEED);
    await moveTo(ctrl, homeSteps);
    const s2 = await waitSettle(ctrl);
    await holdSleep(POST_SETTLE_DWELL_MS);
    const atHome   = await avgPosition(ctrl);
    const returnErr = Math.abs(ctrl.stepsToAngle(atHome) - ctrl.stepsToAngle(homeSteps));

    // Score: forward tracking weighted higher than return (gravity affects one
    // direction), plus a penalty if either move never settled.
    const settled = s1.settled && s2.settled;
    return { forwardErr, returnErr, settled, settleMs: Math.max(s1.ms, s2.ms),
             score: forwardErr + returnErr * 0.5 + (settled ? 0 : UNSETTLED_PENALTY_DEG) };
}

/** Text for one measured candidate. */
function describe(r, fwd, ret) {
    return `fwd=${fwd.toFixed(3)}°  ret=${ret.toFixed(3)}°  settle=${r.settled ? (r.settleMs / 1000).toFixed(1) + 's' : 'NO (hunting)'}  score=${r.score.toFixed(3)}`;
}

// ── Per-joint tuning ───────────────────────────────────────────────────────
async function tuneJoint(ctrl, jointId) {
    const cfg = JOINT_CONFIG[jointId];
    console.log(`\n${'─'.repeat(56)}`);
    console.log(`  ${cfg.label}  (servo ID ${jointId}${ctrl.follower ? ` + ID ${ctrl.follower.servoIdNumber} as a pair` : ''})`);
    console.log('─'.repeat(56));

    // ── Read diagnostics ──
    const maxTorqueRaw  = await readDataRetry(ctrl, REG_MAX_TORQUE_L, 2);
    const maxTorque     = maxTorqueRaw[0] | (maxTorqueRaw[1] << 8);
    const unloading     = (await readDataRetry(ctrl, REG_UNLOADING_COND, 1))[0];
    const overloadRegs  = await readDataRetry(ctrl, REG_PROT_TORQUE, 3);
    const [protTorque, protTime, overloadTorque] = overloadRegs;
    console.log(`  Diagnostics: MaxTorque=${maxTorque}/1000  UnloadingCond=0b${unloading.toString(2).padStart(8,'0')}  OverloadTorque=${overloadTorque}%  ProtTorque=${protTorque}%  ProtTime=${protTime}ms`);
    if (unloading & 0x08) console.log('  ⚠  Stall-detection bit set in UnloadingCond — servo may cut torque when stalled');

    // ── Read current PID ──
    const pidData = await readDataRetry(ctrl, REG_P_COEF, 4);
    const [origP, origD, origI, origStartup] = pidData;
    console.log(`  Current PID: P=${origP}  D=${origD}  I=${origI}  MinStartup=${origStartup}`);

    // ── Capture home ──
    const homeSteps  = await avgPosition(ctrl);
    const homeDeg    = ctrl.stepsToAngle(homeSteps);
    const targetDeg  = homeDeg + cfg.testOffsetDeg;
    const targetSteps = ctrl.angleToSteps(targetDeg);
    console.log(`  Home: ${homeDeg.toFixed(2)}°   Target: ${targetDeg.toFixed(2)}°   (offset ${cfg.testOffsetDeg > 0 ? '+' : ''}${cfg.testOffsetDeg}°)`);

    // ── Baseline with current settings ──
    const baseline = await withRetry(ctrl, 'baseline measurement', () => stepResponse(ctrl, homeSteps, targetSteps), 3);
    console.log(`\n  Baseline (P=${origP} D=${origD}): ${describe(baseline, baseline.forwardErr, baseline.returnErr)}`);

    let bestP = origP, bestD = origD, bestScore = baseline.score;

    // ── Sweep P (D held at original) ──
    console.log(`\n  P sweep (D=${origD} fixed):`);
    for (const p of P_CANDIDATES) {
        if (p === origP) {
            console.log(`    P=${p.toString().padStart(2)}: (baseline — already measured)`);
            continue;
        }
        let r;
        try {
            await unlockAndWritePID(ctrl, p, origD, origI, origStartup);
            r = await stepResponse(ctrl, homeSteps, targetSteps);
        } catch (e) {
            if (e.pairFault) throw e;
            console.log(`    P=${p.toString().padStart(2)}: skipped — ${e.message}`);
            continue;
        }
        const flag = r.score < bestScore ? ' ←best' : '';
        console.log(`    P=${p.toString().padStart(2)}: ${describe(r, r.forwardErr, r.returnErr)}${flag}`);
        if (r.score < bestScore) { bestScore = r.score; bestP = p; }
    }

    // ── Sweep D (best P held fixed) ──
    console.log(`\n  D sweep (P=${bestP} fixed):`);
    for (const d of D_CANDIDATES) {
        if (d === origD && bestP === origP) {
            console.log(`    D=${d.toString().padStart(2)}: (baseline — already measured)`);
            continue;
        }
        let r;
        try {
            await unlockAndWritePID(ctrl, bestP, d, origI, origStartup);
            r = await stepResponse(ctrl, homeSteps, targetSteps);
        } catch (e) {
            if (e.pairFault) throw e;
            console.log(`    D=${d.toString().padStart(2)}: skipped — ${e.message}`);
            continue;
        }
        const flag = r.score < bestScore ? ' ←best' : '';
        console.log(`    D=${d.toString().padStart(2)}: ${describe(r, r.forwardErr, r.returnErr)}${flag}`);
        if (r.score < bestScore) { bestScore = r.score; bestD = d; }
    }

    // ── Detect if EEPROM writes had no effect (all scores identical) ──
    const noEffect = Math.abs(bestScore - baseline.score) < 0.05;
    if (noEffect) {
        console.log('\n  ⚠  No score variation detected — EEPROM writes may not take effect immediately.');
        console.log('     Keeping original values. A power-cycle may be needed after writing.');
        await unlockAndWritePID(ctrl, origP, origD, origI, origStartup);
        bestP = origP; bestD = origD;
    }

    // ── Sweep I (best P+D fixed) — measures steady-state settled error ──
    // Baseline for I sweep uses the settled-error metric, not the motion score.
    console.log(`\n  I sweep (P=${bestP} D=${bestD} fixed) — steady-state dwell test:`);
    // Make sure the servo really holds bestP/bestD before the dwell baseline
    // (a skipped candidate may have left a different value in EEPROM).
    await unlockAndWritePID(ctrl, bestP, bestD, 0, origStartup);
    const iBase = await withRetry(ctrl, 'I baseline measurement', () => settledError(ctrl, homeSteps, targetSteps), 3);
    console.log(`    I= 0: ${describe(iBase, iBase.fwdErr, iBase.retErr)}  (baseline)`);
    let bestI = 0, bestIScore = iBase.score;

    for (const iVal of I_CANDIDATES) {
        if (iVal === 0) continue;  // already measured above
        let r;
        try {
            await unlockAndWritePID(ctrl, bestP, bestD, iVal, origStartup);
            r = await settledError(ctrl, homeSteps, targetSteps);
        } catch (e) {
            if (e.pairFault) throw e;
            console.log(`    I= ${iVal}: skipped — ${e.message}`);
            continue;
        }
        const flag = r.score < bestIScore ? ' ←best' : '';
        console.log(`    I= ${iVal}: ${describe(r, r.fwdErr, r.retErr)}${flag}`);
        if (r.score < bestIScore) { bestIScore = r.score; bestI = iVal; }
    }

    const iImprove = iBase.score > 0 ? ((iBase.score - bestIScore) / iBase.score * 100) : 0;
    console.log(`  I result: 0→${bestI}  steady-state score: ${iBase.score.toFixed(3)}→${bestIScore.toFixed(3)}  (${iImprove.toFixed(1)}% improvement)`);
    if (bestI > 0 && iBase.score - bestIScore < 0.05) {
        console.log('  ⚠  I improvement negligible (<0.05°) — keeping I=0 to avoid windup risk');
        bestI = 0;
    }

    // ── Write final best values (retried and verified by read-back) ──
    try {
        await unlockAndWritePID(ctrl, bestP, bestD, bestI, origStartup);
    } catch (e) {
        throw new Error(`final EEPROM write of P=${bestP} D=${bestD} I=${bestI} did not stick (${e.message}) — set it manually from the Commissioning panel`);
    }
    await sleep(50);

    const improvement = baseline.score > 0 ? ((baseline.score - bestScore) / baseline.score * 100) : 0;
    console.log(`\n  Result: P=${origP}→${bestP}  D=${origD}→${bestD}  I=${origI}→${bestI}  score: ${baseline.score.toFixed(3)}→${bestScore.toFixed(3)}  (${improvement.toFixed(1)}% improvement)`);

    return {
        p: bestP, d: bestD, i: bestI, minStartupForce: origStartup,
        diagnostics: { maxTorque, unloadingCond: unloading, protTorquePct: protTorque, protTimeMs: protTime, overloadTorquePct: overloadTorque },
    };
}

// ── Joint 2 as a pair ──────────────────────────────────────────────────────
/**
 * Wraps ID 2's controller so moves, speed, torque and register writes also go
 * to ID 7 (goals mirrored), while reads and positions come from ID 2. After
 * every settle, checkPair() makes sure ID 7 is still with ID 2; if not, it is
 * made limp and the joint's tuning stops.
 */
function pairController(leader, follower) {
    const both = name => async (...args) => {
        const r = await leader[name](...args);
        await follower[name](...args);
        return r;
    };
    const extra = {
        follower,
        moveToPosition: async steps => {
            await leader.moveToPosition(steps);
            await follower.moveToPosition(followerStepsFor(steps));
        },
        setSpeed: both('setSpeed'),
        startServo: both('startServo'),
        writeData: both('writeData'),
        clearPendingBusTransaction: () => {
            if (typeof leader.clearPendingBusTransaction === 'function') leader.clearPendingBusTransaction();
            if (typeof follower.clearPendingBusTransaction === 'function') follower.clearPendingBusTransaction();
        },
        checkPair: async () => {
            const lead = await leader.getPosition().catch(() => -1);
            const fol  = await follower.getPosition().catch(() => -1);
            const gap  = lead >= 0 && fol >= 0 ? wrappedStepDiff(fol, followerStepsFor(lead)) : null;
            if (gap !== null && Math.abs(gap) <= FOLLOWER_MAX_MISMATCH_STEPS) return;
            await follower.setTorqueLimit(0).catch(() => {});
            const err = new Error(`ID ${follower.servoIdNumber} fell out of line with ID ${leader.servoIdNumber}` +
                (gap === null ? '' : ` (${(Math.abs(gap) * 360 / 4096).toFixed(1)}° apart)`) + ' - it has been made limp and joint 2 tuning stopped');
            err.pairFault = true;
            throw err;
        },
    };
    return new Proxy(leader, {
        get(target, prop) {
            if (prop in extra) return extra[prop];
            const v = target[prop];
            return typeof v === 'function' ? v.bind(target) : v;
        },
    });
}

// ── Main ───────────────────────────────────────────────────────────────────
async function main() {
    console.log('═'.repeat(56));
    console.log('  ST3215 Servo PID Tuner');
    console.log('═'.repeat(56));
    console.log(`Port: ${SERIAL_PORT}  Baud: ${BAUD_RATE}`);
    console.log('Ensure st3215-server.service is STOPPED and the arm is in a safe position.\n');

    const port = new SerialPort({
        path: SERIAL_PORT, baudRate: BAUD_RATE,
        dataBits: 8, parity: 'none', stopBits: 1, autoOpen: false,
    });
    await new Promise((res, rej) => port.open(e => e ? rej(e) : res()));
    console.log('Serial port open.\n');

    // Create all controllers
    const controllers = {};
    for (const idStr of Object.keys(JOINT_CONFIG)) {
        const id   = parseInt(idStr);
        const ctrl = new ServoController(id, port, id, BAUD_RATE);
        // Same joint directions as the server (ROBOT_ARM_J<n>_DIRECTION), so
        // each joint's test move goes the same, safe way round.
        ctrl.setDirection(intEnv(`ROBOT_ARM_J${id}_DIRECTION`, 1) < 0 ? -1 : 1);
        await ctrl.open();
        controllers[id] = ctrl;
    }

    // Joint 2's second motor, if configured.
    let follower = null;
    if (FOLLOWER_ID > 0) {
        follower = new ServoController(FOLLOWER_JOINT, port, FOLLOWER_ID, BAUD_RATE);
        await follower.open();
    }

    // Route all bus data to every controller — each filters its own ID
    port.on('data', data => {
        for (const c of Object.values(controllers)) c.handleIncomingData(data);
        if (follower) follower.handleIncomingData(data);
    });
    heartbeatPort = port;

    await sleep(500);

    // ── Joint 2 pair check ─────────────────────────────────────────────────
    // skipJoint2: ID 7 answers but is not in line with ID 2, so joint 2 must
    // not move at all (homing included) - the two would fight.
    let skipJoint2 = false;
    if (follower) {
        const alive = await follower.ping().catch(() => false);
        if (!alive) {
            console.log(`J2: second motor ID ${FOLLOWER_ID} not found - tuning ID 2 on its own.`);
            follower = null;
        } else {
            const lead = await controllers[FOLLOWER_JOINT].getPosition().catch(() => -1);
            const fol  = await follower.getPosition().catch(() => -1);
            const gap  = lead >= 0 && fol >= 0 ? wrappedStepDiff(fol, followerStepsFor(lead)) : null;
            if (gap === null || Math.abs(gap) > FOLLOWER_AUTO_SYNC_MAX_STEPS) {
                console.log(`J2: ⚠ ID ${FOLLOWER_ID} is ${gap === null ? 'unreadable' : (Math.abs(gap) * 360 / 4096).toFixed(1) + '° out of line with ID 2'}` +
                    ` - joint 2 will NOT be moved or tuned. Line them up on the Calibration page first.`);
                // Keep it limp so the keep-alive cannot make it hold against ID 2.
                await follower.setTorqueLimit(0).catch(() => {});
                skipJoint2 = true;
                follower = null;
            } else {
                followerOffset += gap; // ID 7 now reads what ID 2 reads
                console.log(`J2: ID ${FOLLOWER_ID} matched to ID 2 (offset ${followerOffset} steps, was ${(Math.abs(gap) * 360 / 4096).toFixed(1)}° apart) - tuning them as a pair.`);
                // The server may have left it limp (RAM torque limit 0): give
                // it its full strength back, holding where it is.
                await follower.moveToPosition(fol);
                let maxTorquePct = 100;
                try { maxTorquePct = await follower.readMaxTorque(); } catch (_) {}
                await follower.setTorqueLimit(maxTorquePct);
                controllers[FOLLOWER_JOINT] = pairController(controllers[FOLLOWER_JOINT], follower);
            }
        }
    }

    // ── Home all joints to 0° (raw step 2048) before tuning ────────────────
    console.log('Homing all joints to 0° — please stand clear...');
    const HOME_SPEED = 300;   // slow, safe homing speed (~26 °/s)
    for (const idStr of Object.keys(JOINT_CONFIG)) {
        const id   = parseInt(idStr);
        const ctrl = controllers[id];
        if (id === FOLLOWER_JOINT && skipJoint2) { console.log(`  J${id}: left where it is (motors out of line)`); continue; }
        const alive = await ctrl.ping().catch(() => false);
        if (!alive) { console.log(`  J${id}: no response — skipping home`); continue; }
        await ctrl.startServo();
        await setSpeedRetry(ctrl, HOME_SPEED);
        await moveTo(ctrl, 2048);
        console.log(`  J${id}: moving to 0°`);
    }
    // Wait for all joints to fully settle at home
    console.log('Waiting for all joints to reach home...');
    await holdSleep(2000);
    for (const idStr of Object.keys(JOINT_CONFIG)) {
        const ctrl = controllers[parseInt(idStr)];
        if (parseInt(idStr) === FOLLOWER_JOINT && skipJoint2) continue;
        await waitSettle(ctrl).catch(() => {});
        await holdSleep(POST_SETTLE_DWELL_MS);
        console.log(`  J${idStr} settled`);
    }
    console.log('All joints at home. Starting tuning sweep.\n');

    // Optional: node servo-tuner.js --joint 1,3  to tune specific joints only
    const jointArg = process.argv.find(a => a.startsWith('--joint=') || a.startsWith('--joint'));
    const jointFilter = jointArg
        ? (jointArg.includes('=') ? jointArg.split('=')[1] : process.argv[process.argv.indexOf(jointArg) + 1])
              .split(',').map(s => s.trim())
        : null;

    const results = {};

    for (const idStr of Object.keys(JOINT_CONFIG)) {
        const id   = parseInt(idStr);
        const ctrl = controllers[id];

        if (jointFilter && !jointFilter.includes(idStr)) {
            console.log(`J${id}: skipped (not in --joint filter)`);
            continue;
        }
        if (id === FOLLOWER_JOINT && skipJoint2) {
            console.log(`\nJ${id}: skipped - ID ${FOLLOWER_ID} is out of line with ID 2.`);
            continue;
        }

        const alive = await ctrl.ping().catch(() => false);
        if (!alive) {
            console.log(`\nJ${id}: no response to ping — skipping.`);
            continue;
        }

        await ctrl.startServo();
        await sleep(100);
        await heartbeat(true);

        try {
            results[id] = await tuneJoint(ctrl, id);
        } catch (e) {
            console.error(`\nJ${id} error: ${e.message}`);
        }

        // Return tuned joint to 0° before moving to next joint. Wrapped in its
        // own try/catch — this used to be able to throw uncaught (e.g. a
        // write timeout) and crash the whole run, silently discarding every
        // joint's results gathered so far even though they'd already been
        // tuned successfully and just hadn't been written to disk yet.
        try {
            await setSpeedRetry(ctrl, HOME_SPEED);
            await moveTo(ctrl, 2048);
            await waitSettle(ctrl).catch(() => {});
            await holdSleep(POST_SETTLE_DWELL_MS);
        } catch (e) {
            console.error(`\nJ${id}: failed to return to 0° after tuning: ${e.message}`);
        }
    }

    // ── Summary ────────────────────────────────────────────────────────────
    // Every value below is already written to each servo's own EEPROM by the
    // sweep above — this is just a readout, not a pending action.
    console.log('\n\n' + '═'.repeat(56));
    console.log('  SUMMARY — values written to each servo\'s EEPROM');
    console.log('═'.repeat(56));
    for (const [id, r] of Object.entries(results)) {
        const d = r.diagnostics;
        const pairText = Number(id) === FOLLOWER_JOINT && controllers[id].follower ? `   (also written to ID ${FOLLOWER_ID})` : '';
        console.log(`  J${id}: P=${r.p}  D=${r.d}  I=${r.i}${r.i > 0 ? ' ⚡' : ''}  MinStartup=${r.minStartupForce}${pairText}`);
        console.log(`       MaxTorque=${d.maxTorque}  UnloadingCond=0b${d.unloadingCond.toString(2).padStart(8,'0')}  OverloadTorque=${d.overloadTorquePct}%  ProtTorque=${d.protTorquePct}%  ProtTime=${d.protTimeMs}ms`);
    }
    console.log('');

    for (const c of Object.values(controllers)) await c.close().catch(() => {});
    port.close(() => {});
}

main().catch(e => {
    console.error('\nFatal error:', e.message || e);
    process.exit(1);
});
