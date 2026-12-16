'use strict';
/**
 * servoWorker.js — Dedicated child process for ST3215 serial bus communication.
 *
 * Runs as a forked child process (child_process.fork) so native serialport
 * bindings stay in their own process and cannot SIGABRT the WebSocket server.
 * Communicates with server.js via process.send / process.on('message'):
 *
 *   Child → Parent:
 *     { type: 'ready',           jointConfigs: {...} }
 *     { type: 'status',          joints, cacheAgeMs, diagnostics }
 *     { type: 'jointConfigs',    count, total, joints }
 *     { type: 'commandResponse', clientId, requestId, payload }
 *     { type: 'initError',       message }
 *
 *   Parent → Child:
 *     { type: 'busCommand',          clientId, command, requestId, ...data }
 *     { type: 'immediateBusCommand', clientId, command, requestId, ...data }
 *     { type: 'shutdown' }
 */

const fs = require('fs');
const path = require('path');
const { SerialPort } = require('serialport');
const RobotArm = require('./robotArmST3215');

// Catch-all safety net: log the error and exit so the parent can restart us.
// A silent crash (unhandled rejection with no output) is the hardest to debug.
process.on('uncaughtException', (err) => {
    try { process.send({ type: 'workerFault', message: 'uncaughtException: ' + (err.stack || err) }); } catch (_) {}
    console.error('[servoWorker] uncaughtException:', err.stack || err);
    process.exit(1);
});
process.on('unhandledRejection', (reason) => {
    try { process.send({ type: 'workerFault', message: 'unhandledRejection: ' + (reason && reason.stack ? reason.stack : String(reason)) }); } catch (_) {}
    console.error('[servoWorker] unhandledRejection:', reason);
    // Do NOT exit — an unhandled rejection in a poll tick shouldn't kill the worker.
});

// ===== Configuration (mirrors server.js constants) =====
const SERIAL_PORT = process.env.SERIAL_PORT || '/dev/serial0';
const SERIAL_BAUDRATE = 1000000;
const JOINT_COUNT = 6;
const SERVO_IDS = [1, 2, 3, 4, 5, 6];

function intEnv(name, fallback) {
    const v = parseInt(process.env[name], 10);
    return Number.isFinite(v) ? v : fallback;
}

// ----- Second motor on joint 2 ("follower") -----
// Joint 2 can be driven by two ST3215s, one on each side of the joint. The
// second motor (ID 7 by default) is not a joint of its own: every command for
// joint 2 - move, torque, speed, acceleration, trim - goes to ID 2 and is then
// repeated to the follower. It is mounted mirrored, so it turns the opposite
// way for the same joint angle (direction -1).
//
// Two motors on one joint must never fight. If the follower is out of line
// with ID 2 at start-up, stops answering, or drifts away from it, it is
// "parked": its RAM torque limit is set to 0 so it goes limp (switching its
// torque off is not enough - the bus heartbeat turns torque back on for every
// ID). Joint 2 then runs on ID 2 alone, and a rescan tries the follower again.
//
//   ROBOT_ARM_J2_FOLLOWER_ID            servo ID, default 7 (0 = no follower)
//   ROBOT_ARM_J2_FOLLOWER_DIRECTION     -1 mirrored (default) or 1
//   ROBOT_ARM_J2_FOLLOWER_OFFSET_STEPS  steps to add so both motors agree on
//                                       0°, default 0. The start-up check logs
//                                       the value to use if they don't.
// Which way each joint turns relative to its servo: 1 as built, -1 reversed
// (ROBOT_ARM_J<n>_DIRECTION). Joint 2 with its second motor is reversed on the
// re-engineered arm - set in the service's environment, not here. A
// follower's own direction is this times ROBOT_ARM_J2_FOLLOWER_DIRECTION
// (which stays relative: -1 = mirrored to its main servo).
const JOINT_DIRECTIONS = [1, 2, 3, 4, 5, 6].map(n => intEnv(`ROBOT_ARM_J${n}_DIRECTION`, 1) < 0 ? -1 : 1);

const JOINT_FOLLOWERS = {};
(function configureFollowers() {
    const id = intEnv('ROBOT_ARM_J2_FOLLOWER_ID', 7);
    if (id > 0 && id < 253) {
        JOINT_FOLLOWERS[1] = {
            id,
            direction: intEnv('ROBOT_ARM_J2_FOLLOWER_DIRECTION', -1) < 0 ? -1 : 1,
            offsetSteps: intEnv('ROBOT_ARM_J2_FOLLOWER_OFFSET_STEPS', 0)
        };
    }
})();
// How far apart (deg) the two motors may read while still, and for how many
// polls in a row, before the follower is parked.
// ID 2 is the master. The two motors are bolted to one shaft, so any
// difference between their readings is a zero offset (plus a little gearbox
// twist), not a real position difference - and a mismatched offset makes them
// fight (1.9° apart held ID 2 at 24% load and overheated it). So ID 7's
// offset (in software; its EEPROM is untouched) is matched to ID 2:
//  - at start-up / rescan / after calibration, if they read up to
//    FOLLOWER_AUTO_SYNC_MAX_DEG apart. More than that is not an offset - a
//    loose coupling or a wrong direction setting - so ID 7 is kept limp;
//  - while running, whenever both are still and have read more than
//    FOLLOWER_RESYNC_DEG apart for FOLLOWER_MISMATCH_POLLS polls (at most
//    once per FOLLOWER_RESYNC_MIN_INTERVAL_MS). A sudden jump of more than
//    FOLLOWER_MAX_MISMATCH_DEG (a slipped horn, a bad reading) parks it.
const FOLLOWER_AUTO_SYNC_MAX_DEG      = 10;
const FOLLOWER_RESYNC_DEG             = 0.3;
const FOLLOWER_MAX_MISMATCH_DEG       = 3;
const FOLLOWER_MISMATCH_POLLS         = 5;
const FOLLOWER_RESYNC_MIN_INTERVAL_MS = 2000;

// ----- ST3215 gripper end tool -----
// An end tool built on an ST3215 servo instead of the ESP32 board (ID 64).
// Only one of the two is fitted at a time. When the ESP32 does not answer and
// this ID does, the existing tool hobby-servo commands (Gripper Open/Close,
// G-code M10/M11, RAPID GripperOpen/Close, the End Tool slider) drive this
// servo instead, so the app needs no separate gripper commands. Their 0-180°
// angle maps linearly from CLOSED to OPEN steps.
//
//   ROBOT_ARM_ST3215_TOOL_ID           servo ID, default 8 (0 = disabled)
//   ROBOT_ARM_ST3215_TOOL_TYPE         <end_tool id> in kinematics.urdf, default 4
//   ROBOT_ARM_GRIPPER_CLOSED_STEPS     servo position when closed, default 2048
//   ROBOT_ARM_GRIPPER_OPEN_STEPS       servo position when open, default 3072
//   ROBOT_ARM_GRIPPER_TORQUE_PCT       grip force as a torque limit, default 50
//   ROBOT_ARM_GRIPPER_SPEED            steps/s, default 2000
// Unlike the ESP32's hobby servo, which goes slack 2 s after each move, the
// ST3215 keeps gripping for as long as the arm's torque is on.
const ST3215_TOOL_ID         = intEnv('ROBOT_ARM_ST3215_TOOL_ID', 8);
const ST3215_TOOL_TYPE       = intEnv('ROBOT_ARM_ST3215_TOOL_TYPE', 4);
const GRIPPER_CLOSED_STEPS   = intEnv('ROBOT_ARM_GRIPPER_CLOSED_STEPS', 2048);
const GRIPPER_OPEN_STEPS     = intEnv('ROBOT_ARM_GRIPPER_OPEN_STEPS', 3072);
const GRIPPER_TORQUE_PCT     = Math.max(0, Math.min(100, intEnv('ROBOT_ARM_GRIPPER_TORQUE_PCT', 50)));
const GRIPPER_SPEED          = Math.max(1, intEnv('ROBOT_ARM_GRIPPER_SPEED', 2000));
// Tool hobby-servo commands the ST3215 gripper answers in place of the ESP32.
const ST3215_GRIPPER_COMMANDS = {
    toolPing: true, toolSetServoEnabled: true, toolSetServoPosition: true, toolSetServoAngle: true,
    toolSetServoEnabledAndAngle: true, toolGetServoState: true
};
const DEBUG = false;
const PERF_DEBUG = false;
const VERBOSE_LOG = process.env.VERBOSE_LOG === '1';
const BUS_DIAGNOSTICS_LOG_INTERVAL_MS = parseInt(process.env.BUS_DIAGNOSTICS_LOG_INTERVAL_MS || '0', 10);

const STATUS_POLL_INTERVAL_MS = parseInt(process.env.STATUS_POLL_INTERVAL_MS || '20', 10);
const MIN_BUS_TICK_GAP_MS     = parseInt(process.env.MIN_BUS_TICK_GAP_MS     || '4',  10);
const JOINTS_PER_POLL_TICK    = parseInt(process.env.JOINTS_PER_POLL_TICK    || '6',  10);
// Pause between consecutive joint reads within one tick, so the previous servo
// has released the half-duplex line. Dominates the tick time (5 gaps per tick).
const JOINT_POLL_GAP_MS       = parseInt(process.env.JOINT_POLL_GAP_MS       || '4',  10);
const MAX_BUS_WRITE_QUEUE_SIZE  = 100;
const MAX_BUS_WRITES_WHEN_IDLE  = 0;
const MAX_BUS_WRITES_WHEN_BUSY  = 4;
const BUS_QUIET_BEFORE_MOVE_MS  = 12;
const BUS_QUIET_AFTER_MOVE_MS   = 10;
const BUS_QUIET_JOG_MS          = 4;
const RESCAN_MIN_INTERVAL_MS    = 10000;

// EEPROM addresses the Calibration page's raw-write path refuses to touch even
// with the write password — wrong values here can make a servo unreachable on
// the bus (ID, Baud rate) or violate the datasheet's own "do not modify" note
// (Phase), rather than just misconfigure a tuning parameter.
//   5  = ID, 6 = Baud rate, 18 = Phase (special byte)
const EEPROM_WRITE_BLOCKED_ADDRESSES = new Set([5, 6, 18]);

// RAM torque limit (0-1000): 0 makes a servo limp without switching torque off.
const STS_TORQUE_LIMIT_ADDR = 0x30;

// address -> {bytes, min, max} for every other writable EEPROM register, used
// to validate raw writes from the Calibration page. Mirrors the register
// table in electron-app/stsMemoryTable.js — keep the two in sync if either
// changes. Read-only fields (firmware/servo version numbers) are absent, so
// they're rejected as "not writable" the same as the blocked addresses above.
const EEPROM_WRITE_RANGES = {
    7:  { bytes: 1, min: 0,     max: 254 },  // Return delay
    8:  { bytes: 1, min: 0,     max: 1 },    // Response status level
    9:  { bytes: 2, min: 0,     max: 4094 }, // Min angle limit
    11: { bytes: 2, min: 1,     max: 4095 }, // Max angle limit
    13: { bytes: 1, min: 0,     max: 100 },  // Max temperature limit
    14: { bytes: 1, min: 0,     max: 254 },  // Max input voltage
    15: { bytes: 1, min: 0,     max: 254 },  // Min input voltage
    16: { bytes: 2, min: 0,     max: 1000 }, // Max torque
    19: { bytes: 1, min: 0,     max: 254 },  // Unloading condition
    20: { bytes: 1, min: 0,     max: 254 },  // LED alarm condition
    21: { bytes: 1, min: 0,     max: 254 },  // P coefficient
    22: { bytes: 1, min: 0,     max: 254 },  // D coefficient
    23: { bytes: 1, min: 0,     max: 254 },  // I coefficient
    24: { bytes: 2, min: 0,     max: 1000 }, // Min startup force
    26: { bytes: 1, min: 0,     max: 32 },   // CW insensitive area
    27: { bytes: 1, min: 0,     max: 32 },   // CCW insensitive area
    28: { bytes: 2, min: 0,     max: 511 },  // Protection current
    30: { bytes: 1, min: 1,     max: 100 },  // Angular resolution
    31: { bytes: 2, min: 0,     max: 4095 }, // Position correction (raw, sign is bit11)
    33: { bytes: 1, min: 0,     max: 2 },    // Operation mode
    34: { bytes: 1, min: 0,     max: 254 },  // Protective torque
    35: { bytes: 1, min: 0,     max: 254 },  // Protection time
    36: { bytes: 1, min: 0,     max: 254 },  // Overload torque
    37: { bytes: 1, min: 0,     max: 254 },  // Speed closed-loop P coefficient
    38: { bytes: 1, min: 0,     max: 254 },  // Over-current protection time
    39: { bytes: 1, min: 0,     max: 254 },  // Velocity closed-loop I coefficient
    // 42 (Target location / goal position) is SRAM, not EEPROM — a deliberate
    // exception so the Calibration page's Position Correction control can
    // write 2048 (absolute step, same encoding moveToPosition() uses), which
    // commands the servo to the mechanical center so the effect of a Position
    // Correction change is visible immediately. The unconditional EEPROM-
    // unlock write writeServoEepromRaw does before every write is a harmless
    // no-op for this address.
    42: { bytes: 2, min: 0,     max: 4095 }, // Target location (absolute step)
};

// ESP32 end tool (ID 64): the whole 64-byte register array the firmware
// exposes, read in one go for the Calibration page. The firmware answers
// READs of up to 8 bytes per packet (End Tool API ESP32/REGISTER_MAP.md).
const END_TOOL_REGISTER_COUNT = 64;
const END_TOOL_READ_CHUNK_BYTES = 8;

// address -> {bytes, min, max} for every end-tool register the Calibration
// page may write. Mirrors electron-app/endToolMemoryTable.js — keep in sync.
// Tool type ID (3) persists on the tool, and from firmware minor 4 so do the
// servo pulse range (51/53), slew rate (57) and current limit (58); the rest
// is RAM, but writing it is how the tool is driven (PWM outputs, hobby
// servo), so it's allowed behind the same password gate. Read-only telemetry/identity is absent and
// so gets rejected as "not writable".
const END_TOOL_WRITE_RANGES = {
    3:  { bytes: 1, min: 0,   max: 255 },  // Tool type ID (persisted to tool EEPROM)
    4:  { bytes: 1, min: 0,   max: 255 },  // Status flags
    5:  { bytes: 1, min: 0,   max: 255 },  // PWM1 duty
    6:  { bytes: 1, min: 0,   max: 255 },  // PWM2 duty
    7:  { bytes: 1, min: 0,   max: 3 },    // PWM control (bit0/bit1 enables)
    48: { bytes: 1, min: 0,   max: 1 },    // Servo enable
    49: { bytes: 1, min: 0,   max: 255 },  // Servo position 8-bit
    50: { bytes: 1, min: 0,   max: 180 },  // Servo angle (deg)
    51: { bytes: 2, min: 1000, max: 2500 }, // Servo pulse min (us) - output range is 1000-2500 us; saved to tool EEPROM (minor >= 4)
    53: { bytes: 2, min: 1000, max: 2500 }, // Servo pulse max (us) - saved to tool EEPROM (minor >= 4)
    57: { bytes: 1, min: 0,   max: 255 },  // Servo slew rate (steps per ~10 ms tick, 0 = jump) - firmware minor >= 3, saved from minor 4
    58: { bytes: 2, min: 0,   max: 2000 }, // Servo current limit (mA, 0 = none) - stops a slewed move - firmware minor >= 3, saved from minor 4
};

// Angle limits (9, 11) can let a joint travel somewhere mechanically unsafe —
// the UI asks for an extra confirmation before sending those writes, but the
// server doesn't re-check that here since it can't tell a hasty click from a
// deliberate one; it relies on the write password gate in server.js instead.

const SERVO_BACKOFF_FAIL_THRESHOLD   = 3;
const SERVO_BACKOFF_DURATION_MS      = 2000;
const SERVO_THERMAL_BACKOFF_DURATION_MS = 30000; // 30 s cool-down after temperature fault
// Rolling-window failure rate: if a joint fails this many times within the window
// (even non-consecutively), enter the same 2 s backoff.  Catches post-hardware-recovery
// intermittent timeouts that never reach the consecutive threshold.
const SERVO_ROLLING_FAIL_THRESHOLD   = 5;
const SERVO_ROLLING_FAIL_WINDOW_MS   = 10000;

// ST3215 bus watchdog: self-disables torque ~1 s after the last *write* command.
// Status-poll reads do not reset it.  A single broadcast WRITE TORQUE_ENABLE=1
// (ID=0xFE) resets all servos at once with no ack responses, so no bus contention.
// The check runs between each poll joint so that slow/failing reads cannot delay
// the heartbeat past the watchdog threshold.
const TORQUE_WATCHDOG_HEARTBEAT_MS = 700;

const PRIORITY_BUS_COMMANDS = { moveJoint: true, stopJoint: true, stopAll: true, stopAllJoints: true, setTorqueAll: true };

// Safety net for runBusTick(): every bus operation it awaits already has its
// own internal timeout (read/write response timeouts, retries), so the
// slowest legitimate op should finish within a few seconds. If something
// still hangs past this (e.g. a stalled serial driver callback with no
// timeout of its own), this stops the whole tick loop from freezing forever
// — which otherwise stalls the write queue permanently until the service is
// restarted, since diag.busTicks never advances and nothing more gets drained.
const BUS_TICK_OP_TIMEOUT_MS = 8000;

// ===== State =====
let sharedSerialPort     = null;
const servos             = [];
let endTool              = null;
// Joint 2's second motor (see JOINT_FOLLOWERS): controller and state per joint index.
const followerServos     = [];
const followerState      = [];
// ST3215 gripper (see ST3215_TOOL_ID) and which end tool answered last:
// 'esp32', 'st3215' or null.
let st3215Tool           = null;
let st3215ToolReady      = false;
let activeToolKind       = null;
let allServoControllers  = [];
const jointStatusCache   = [];
const jointSettingsCache = [];
let cachedTorqueEnabled  = null;
// Trainee zero trim per joint (raw steps, 0 = none). Reapplied whenever a
// servo is (re)created so a comms dropout doesn't silently drop a trim.
const jointZeroTrimSteps = new Array(JOINT_COUNT).fill(0);
let busTickTimer         = null;
let busTickLoopActive    = false;
let busTickInProgress    = false;
let busWriteQueue        = [];
let statusPollJointIndex = 0;
const pendingImmediateMoves = {};
const LINEAR_BATCH_KEY = 'linearBatch';

// Linear-path speeds worked out from the real distance and cadence, and a
// coordinated finish. See linearPathTiming.js for the background.
const linearTiming = require('./linearPathTiming');
const LINEAR_SPEED_MARGIN = 1.25;
const LINEAR_SETTLE_DEG_PER_SEC = Number(process.env.LINEAR_SETTLE_DEG_PER_SEC) || 60;
const LINEAR_SETTLE_TOLERANCE_DEG = 1.5;
// State for the path being streamed. lastGoal[joint] is the goal most recently
// WRITTEN to that joint: the next speed comes from the distance to it, not from
// the distance to a previous waypoint that the bus may have skipped.
const linearBatch = { lastGoal: [], lastAt: 0, lastSeq: 0, delivered: 0, skipped: 0, failures: 0, sumMs: 0, maxMs: 0 };
let immediateMoveDrainRunning = false;
let workerShuttingDown  = false;
let lastRescanTime      = 0;
let cachedJointConfigs  = null;
let writeQueue          = [];
let isWriting           = false;

const servoConsecFails    = new Array(JOINT_COUNT).fill(0);
const servoBackoffUntilMs = new Array(JOINT_COUNT).fill(0);
const servoRecentFailTimes = Array.from({ length: JOINT_COUNT }, () => []);
let lastTorqueHeartbeatAt = 0;
// Local torque state — set by explicit commands, not by polled status reads.
// Polled reads are unreliable (stale/timed-out) and would cause spurious
// startServo() calls before every move if used for this check.
const servoTorqueEnabled  = new Array(JOINT_COUNT).fill(true);

const diag = {
    startedAt: Date.now(),
    busTickIntervalMs: STATUS_POLL_INTERVAL_MS,
    busTicks: 0, busTicksSkipped: 0, busTickErrors: 0,
    lastBusTickAt: null, lastBusTickDurationMs: 0,
    busWriteQueueLength: 0, busWritesCompleted: 0, busMovesCompleted: 0,
    busWritesFailed: 0, busWritesRejected: 0,
    lastBusWriteAt: null, lastBusWriteDurationMs: 0,
    statusPollsCompleted: 0, statusPollJointIndex: 0,
    lastStatusPollAt: null, lastStatusPollDurationMs: 0,
    cacheAgeMs: null, immediateBusCommands: 0, writeTimeouts: 0, implausibleSamples: 0
};

// ===== Helpers =====
function log(msg, isError) {
    const line = '[' + new Date().toISOString().slice(11, 23) + '] ' + msg;
    if (isError) { console.error(line); } else { console.log(line); }
}
function vlog(msg) { if (VERBOSE_LOG) log(msg); }

function sendResponse(clientId, requestId, payload) {
    if (requestId !== undefined && requestId !== null) {
        payload.requestId = requestId;
    }
    process.send({ type: 'commandResponse', clientId, payload });
}

function formatCommandError(error) {
    if (!error) return 'Unknown error';
    let msg = error.message || String(error);
    if (error.isOverload) msg += ' Reduce speed, check for a mechanical limit, or relieve load on the joint.';
    return msg;
}

// ===== Watchdog Heartbeat =====

/**
 * Send a single broadcast WRITE TORQUE_ENABLE=1 packet (ID=0xFE).
 * Broadcast packets generate no ack responses from any servo, so there is
 * zero bus contention risk.  All servos receive the write and reset their
 * internal bus watchdog timers, preventing self-disable.
 */
// Bounds this write the same way ServoController.sendPacket() bounds its own
// (see SERIAL_WRITE_CALLBACK_TIMEOUT_MS in robotArmST3215.js). This one is
// especially important to bound: it goes through the same shared write queue
// every servo's commands use (sharedSerialPort._writeQueue), and unlike
// sendPacket()'s writeFn, it previously had no internal timeout at all. If
// serialPort.write()'s callback ever failed to fire, processWriteQueue()
// would await it forever — permanently jamming every future write from every
// joint behind it, not just this broadcast. That was the "bus write queue is
// full" total-freeze bug (ticks stop advancing, everything times out) — the
// same failure mode as the sendPacket() one, just a second unprotected raw
// write site the earlier fix didn't cover.
const HEARTBEAT_WRITE_TIMEOUT_MS = 300;

async function sendHeartbeatBroadcast() {
    // STS_TORQUE_ENABLE = 0x28, value = 1, INST_WRITE = 0x03, broadcast ID = 0xFE
    const buf = Buffer.from([0xFF, 0xFF, 0xFE, 0x04, 0x03, 0x28, 0x01, 0x00]);
    let sum = 0;
    for (let i = 2; i < buf.length - 1; i++) sum += buf[i];
    buf[buf.length - 1] = (~sum) & 0xFF;
    await sharedSerialPort._writeQueue(() => new Promise((resolve, reject) => {
        let settled = false;
        const timer = setTimeout(() => {
            if (settled) return;
            settled = true;
            reject(new Error(`Heartbeat write callback did not fire within ${HEARTBEAT_WRITE_TIMEOUT_MS}ms`));
        }, HEARTBEAT_WRITE_TIMEOUT_MS);
        sharedSerialPort.write(buf, err => {
            if (settled) return;
            settled = true;
            clearTimeout(timer);
            err ? reject(err) : resolve();
        });
    }));
}

// ===== Serial Write Queue =====
async function queueWrite(writeFn) {
    return new Promise((resolve, reject) => {
        writeQueue.push({ writeFn, resolve, reject });
        processWriteQueue();
    });
}

async function processWriteQueue() {
    if (isWriting || writeQueue.length === 0) return;
    isWriting = true;
    const { writeFn, resolve, reject } = writeQueue.shift();
    try {
        await writeFn();
        resolve();
    } catch (error) {
        reject(error);
    } finally {
        isWriting = false;
        processWriteQueue();
    }
}

// ===== Serial Data Routing =====
function routeIncomingSerialData(data) {
    for (let i = 0; i < servos.length; i++) {
        if (servos[i] && typeof servos[i].handleIncomingData === 'function') {
            servos[i].handleIncomingData(data);
        }
    }
    if (endTool && typeof endTool.handleIncomingData === 'function') {
        endTool.handleIncomingData(data);
    }
    for (const f of followerServos) {
        if (f) f.handleIncomingData(data);
    }
    if (st3215Tool) st3215Tool.handleIncomingData(data);
}

function refreshDataRoutingControllers() {
    allServoControllers = servos.filter(s => s !== null);
    if (endTool) allServoControllers.push(endTool);
    for (const f of followerServos) if (f) allServoControllers.push(f);
    if (st3215Tool) allServoControllers.push(st3215Tool);
}

// ===== Joint Status Cache =====
function defaultJointStatus(jointNum) {
    return { joint: jointNum, available: false, angleDegrees: 0, position: 2048, isMoving: false, speed: 0, load: 0, voltage: 0, temperature: 0, torqueEnabled: false, readStale: false, lastGoodAt: null };
}

function getJointStatusSnapshot() {
    const snapshot = [];
    for (let i = 0; i < JOINT_COUNT; i++) {
        snapshot.push(jointStatusCache[i] ? { ...jointStatusCache[i] } : defaultJointStatus(i + 1));
        if (JOINT_FOLLOWERS[i]) snapshot[i].follower = followerSnapshot(i);
    }
    return snapshot;
}

function getJointStatusCacheAgeMs() {
    let oldest = null;
    for (let i = 0; i < jointStatusCache.length; i++) {
        const entry = jointStatusCache[i];
        if (entry && entry.lastGoodAt) {
            const age = Date.now() - entry.lastGoodAt;
            if (oldest === null || age > oldest) oldest = age;
        }
    }
    return oldest;
}

// ===== Joint Config Cache =====
function rebuildJointConfigsCache() {
    const discovered = servos.filter(s => s !== null).length;
    const joints = [];
    for (let i = 0; i < servos.length; i++) {
        const zeroTrimDegrees = zeroTrimStepsToDegrees(jointZeroTrimSteps[i]);
        joints.push(servos[i] !== null
            ? { jointNumber: i + 1, servoId: servos[i].servoIdNumber, available: true, zeroTrimDegrees, direction: JOINT_DIRECTIONS[i] }
            : { jointNumber: i + 1, servoId: SERVO_IDS[i], available: false, zeroTrimDegrees, direction: JOINT_DIRECTIONS[i] });
        if (JOINT_FOLLOWERS[i]) {
            const f = followerSnapshot(i);
            joints[i].follower = {
                servoId: f.servoId, present: f.present, parked: f.parked, fault: f.fault,
                direction: JOINT_FOLLOWERS[i].direction, offsetSteps: JOINT_FOLLOWERS[i].offsetSteps
            };
        }
    }
    cachedJointConfigs = { count: discovered, total: JOINT_COUNT, joints };
    process.send({ type: 'jointConfigs', count: discovered, total: JOINT_COUNT, joints });
}

function getJointConfigsSnapshot() {
    if (!cachedJointConfigs) return { count: 0, total: JOINT_COUNT, joints: [] };
    return { count: cachedJointConfigs.count, total: cachedJointConfigs.total, joints: cachedJointConfigs.joints.map(j => ({ ...j })) };
}

// ===== Status Push to Main Thread =====
function postStatusToMain() {
    diag.cacheAgeMs = getJointStatusCacheAgeMs();
    process.send({
        type: 'status',
        joints: getJointStatusSnapshot(),
        cacheAgeMs: diag.cacheAgeMs,
        diagnostics: { ...diag, busWriteQueueLength: busWriteQueue.length }
    });
}

// ===== Implausible-sample filter =====
// A sync-read reply that passes the checksum can still carry a wrong position
// (a corrupted frame whose checksum happens to match, or a late reply landing
// in another joint's slot). One such sample used to go straight into the
// status cache, so the 3D view and XYZ readout jumped wildly for a frame and
// anything seeded from getStatus() at that instant started from nonsense.
// A joint cannot physically move faster than MAX_PLAUSIBLE_DEG_PER_S, so a
// sample further from the last good angle than the elapsed time allows is
// held back and the previous good values are kept. It is accepted only once
// SUSPECT_ACCEPT_AFTER consecutive samples agree with each other, which is
// what a genuine jump looks like (arm pushed by hand with torque off, or the
// first sample after a long poll gap, where the allowance has grown anyway).
const MAX_PLAUSIBLE_DEG_PER_S = 400;
const PLAUSIBLE_MARGIN_DEG    = 3;
const SUSPECT_ACCEPT_AFTER    = 3;
const suspectSamples = new Array(JOINT_COUNT).fill(null); // { angle, count } per joint

// Temperature cannot move fast: a jump bigger than this between samples a few
// seconds apart is a bad reading, not the servo heating up.
const MAX_PLAUSIBLE_TEMP_STEP_C = 10;
const PLAUSIBLE_TEMP_WINDOW_MS  = 5000;

function isPlausibleSample(previous, status, nowMs) {
    if (!(status.position >= 0 && status.position <= 4095)) return false;
    if (!(status.temperature >= 0 && status.temperature <= 120)) return false;
    if (!previous || !previous.lastGoodAt || !previous.available) return true;
    if (nowMs - previous.lastGoodAt < PLAUSIBLE_TEMP_WINDOW_MS && previous.temperature > 0 &&
        Math.abs(status.temperature - previous.temperature) > MAX_PLAUSIBLE_TEMP_STEP_C) {
        return false;
    }
    const dtS = Math.max((nowMs - previous.lastGoodAt) / 1000, 0.02);
    const allowedDeg = MAX_PLAUSIBLE_DEG_PER_S * dtS + PLAUSIBLE_MARGIN_DEG;
    return Math.abs(status.angleDegrees - previous.angleDegrees) <= allowedDeg;
}

// Returns true when the sample should be dropped (held back) this tick.
function holdBackImplausibleSample(jointIndex, jointNum, previous, status, nowMs) {
    if (isPlausibleSample(previous, status, nowMs)) {
        suspectSamples[jointIndex] = null;
        return false;
    }
    const s = suspectSamples[jointIndex];
    if (s && Math.abs(s.angle - status.angleDegrees) <= PLAUSIBLE_MARGIN_DEG) {
        s.count++;
    } else {
        suspectSamples[jointIndex] = { angle: status.angleDegrees, count: 1 };
    }
    const count = suspectSamples[jointIndex].count;
    if (count >= SUSPECT_ACCEPT_AFTER) {
        log(`[BUS] Joint ${jointNum}: accepting ${status.angleDegrees.toFixed(1)}° after ${count} consistent samples (was ${previous.angleDegrees.toFixed(1)}°)`);
        suspectSamples[jointIndex] = null;
        return false;
    }
    diag.implausibleSamples++;
    vlog(`[POLL] joint=${jointNum} implausible sample ${status.angleDegrees.toFixed(1)}° (last good ${previous.angleDegrees.toFixed(1)}°) held back (${count}/${SUSPECT_ACCEPT_AFTER})`);
    return true;
}

// ===== Servo Polling =====

/**
 * Poll all active (non-backed-off) joints in a single SYNC_READ bus transaction.
 * One broadcast request → one response per servo in ID order → all cached at once.
 * Much faster than sequential reads and eliminates inter-read timing jitter.
 */
async function refreshAllJointStatusSyncRead() {
    const now = Date.now();
    const activeControllers = [];
    const activeIndices     = [];

    for (let i = 0; i < servos.length; i++) {
        if (servos[i] !== null && servoBackoffUntilMs[i] <= now) {
            activeControllers.push(servos[i]);
            activeIndices.push(i);
        }
    }
    if (activeControllers.length === 0) return;

    const startAddr = 40;  // STS_TORQUE_ENABLE
    const blockLen  = 27;  // (STS_MOVING - STS_TORQUE_ENABLE) + 1

    let results;
    try {
        results = await RobotArm.syncReadAll(sharedSerialPort, activeControllers, startAddr, blockLen);
    } catch (err) {
        log('[BUS] syncReadAll transport error: ' + err.message, true);
        return;
    }

    activeIndices.forEach((jointIndex, i) => {
        const jointNum = jointIndex + 1;
        const result   = results[i];
        const previous = jointStatusCache[jointIndex] || defaultJointStatus(jointNum);

        if (result.status === 'fulfilled') {
            servoConsecFails[jointIndex] = 0;
            const status = servos[jointIndex].quickStatusFromBuffer(result.value);
            if (holdBackImplausibleSample(jointIndex, jointNum, previous, status, Date.now())) return;
            if (!status.torqueEnabled && servoTorqueEnabled[jointIndex]) {
                log(`[TORQUE] Joint ${jointNum}: servo self-disabled torque (fault/overload) — will re-enable on next move`);
                servoTorqueEnabled[jointIndex] = false;
                // See the matching comment in the moveJoint handler: this
                // changed one joint's torque state outside of setTorqueAll,
                // so the cached "all on/off" state can no longer be trusted.
                cachedTorqueEnabled = null;
            }
            vlog(`[POLL] joint=${jointNum} pos=${status.position} angle=${status.angleDegrees.toFixed(1)} torque=${status.torqueEnabled} moving=${status.isMoving}`);
            jointStatusCache[jointIndex] = {
                joint: jointNum, available: true,
                ...status,
                stepPosition: status.position, readStale: false, lastGoodAt: Date.now()
            };
        } else {
            const errMsg = result.reason && result.reason.message ? result.reason.message : String(result.reason);
            const isThermal = errMsg.toLowerCase().includes('temperature');
            servoConsecFails[jointIndex]++;
            if (isThermal) {
                servoBackoffUntilMs[jointIndex] = Date.now() + SERVO_THERMAL_BACKOFF_DURATION_MS;
                servoConsecFails[jointIndex] = 0;
                log(`[BUS] Joint ${jointNum}: TEMPERATURE FAULT — entering ${SERVO_THERMAL_BACKOFF_DURATION_MS}ms thermal cool-down`, true);
                try { process.send({ type: 'servoThermalFault', joint: jointNum, message: `Joint ${jointNum} temperature fault — cooling down for ${SERVO_THERMAL_BACKOFF_DURATION_MS / 1000}s` }); } catch (_) {}
            } else if (servoConsecFails[jointIndex] >= SERVO_BACKOFF_FAIL_THRESHOLD) {
                servoBackoffUntilMs[jointIndex] = Date.now() + SERVO_BACKOFF_DURATION_MS;
                servoConsecFails[jointIndex] = 0;
                log(`[BUS] Joint ${jointNum}: entering ${SERVO_BACKOFF_DURATION_MS}ms backoff after ${SERVO_BACKOFF_FAIL_THRESHOLD} consecutive failures`);
            }
            if (previous.lastGoodAt) {
                jointStatusCache[jointIndex] = { ...previous, available: true, readStale: true, pollError: errMsg };
            } else {
                jointStatusCache[jointIndex] = { ...defaultJointStatus(jointNum), readStale: true, pollError: errMsg };
            }
            log(`[BUS] Joint ${jointNum}: sync read failed (${errMsg}) consec=${servoConsecFails[jointIndex]}`);
        }
    });
}

async function readServoQuickStatusWithRetry(servo) {
    try {
        return await servo.readQuickStatus();
    } catch (firstError) {
        await new Promise(r => setTimeout(r, 5));
        return await servo.readQuickStatus();
    }
}

async function refreshSingleJointStatusFromBus(jointIndex) {
    const jointNum = jointIndex + 1;
    const servo    = servos[jointIndex];
    const previous = jointStatusCache[jointIndex] || defaultJointStatus(jointNum);

    if (servo === null) {
        jointStatusCache[jointIndex] = defaultJointStatus(jointNum);
        return;
    }

    const nowMs = Date.now();
    if (servoBackoffUntilMs[jointIndex] > nowMs) return;

    const startServo = Date.now();
    try {
        const status = await readServoQuickStatusWithRetry(servo);
        servoConsecFails[jointIndex] = 0;
        if (holdBackImplausibleSample(jointIndex, jointNum, previous, status, Date.now())) return;
        // If the servo has self-disabled torque (overload/fault), sync local tracking
        // so the next moveJoint will re-enable it.
        if (!status.torqueEnabled && servoTorqueEnabled[jointIndex]) {
            log(`[TORQUE] Joint ${jointNum}: servo self-disabled torque — will re-enable on next move. pos=${status.position} angle=${status.angleDegrees.toFixed(1)}`);
            servoTorqueEnabled[jointIndex] = false;
            cachedTorqueEnabled = null; // see matching comment in the moveJoint handler
        }
        vlog(`[POLL] joint=${jointNum} pos=${status.position} angle=${status.angleDegrees.toFixed(1)} torque=${status.torqueEnabled} moving=${status.isMoving}`);
        jointStatusCache[jointIndex] = { joint: jointNum, available: true, ...status, stepPosition: status.position, readStale: false, lastGoodAt: Date.now() };
        if (followerServos[jointIndex]) await pollFollower(jointIndex, status);
    } catch (error) {
        const isThermal = error.message && error.message.toLowerCase().includes('temperature');
        servoConsecFails[jointIndex]++;
        const nowFail = Date.now();
        const recentFails = servoRecentFailTimes[jointIndex];
        recentFails.push(nowFail);
        // Prune entries older than the rolling window
        while (recentFails.length > 0 && nowFail - recentFails[0] > SERVO_ROLLING_FAIL_WINDOW_MS) {
            recentFails.shift();
        }
        if (isThermal) {
            // Temperature protection: apply long cool-down backoff immediately and notify parent.
            servoBackoffUntilMs[jointIndex] = nowFail + SERVO_THERMAL_BACKOFF_DURATION_MS;
            servoConsecFails[jointIndex] = 0;
            recentFails.length = 0;
            log(`[BUS] Joint ${jointNum}: TEMPERATURE FAULT — entering ${SERVO_THERMAL_BACKOFF_DURATION_MS}ms thermal cool-down`, true);
            try { process.send({ type: 'servoThermalFault', joint: jointNum, message: `Joint ${jointNum} temperature fault — cooling down for ${SERVO_THERMAL_BACKOFF_DURATION_MS / 1000}s` }); } catch (_) {}
        } else if (servoConsecFails[jointIndex] >= SERVO_BACKOFF_FAIL_THRESHOLD) {
            servoBackoffUntilMs[jointIndex] = nowFail + SERVO_BACKOFF_DURATION_MS;
            servoConsecFails[jointIndex] = 0;
            recentFails.length = 0;
            log(`[BUS] Joint ${jointNum}: entering ${SERVO_BACKOFF_DURATION_MS}ms backoff after ${SERVO_BACKOFF_FAIL_THRESHOLD} consecutive failures`);
        } else if (recentFails.length >= SERVO_ROLLING_FAIL_THRESHOLD) {
            servoBackoffUntilMs[jointIndex] = nowFail + SERVO_BACKOFF_DURATION_MS;
            servoConsecFails[jointIndex] = 0;
            recentFails.length = 0;
            log(`[BUS] Joint ${jointNum}: entering ${SERVO_BACKOFF_DURATION_MS}ms backoff after ${SERVO_ROLLING_FAIL_THRESHOLD} failures in ${SERVO_ROLLING_FAIL_WINDOW_MS / 1000}s`);
        }
        if (previous.lastGoodAt) {
            jointStatusCache[jointIndex] = { ...previous, available: true, readStale: true, pollError: error.message };
        } else {
            jointStatusCache[jointIndex] = { ...defaultJointStatus(jointNum), readStale: true, pollError: error.message };
        }
        log(`[BUS] Joint ${jointNum}: read failed (${error.message}) consec=${servoConsecFails[jointIndex]}`);
    }

    const dur = Date.now() - startServo;
    if (PERF_DEBUG && dur > 50) log(`PERF: status poll joint ${jointNum} took ${dur} ms`);
}

async function refreshJointStatusCacheFromBus() {
    for (let i = 0; i < servos.length; i++) {
        await refreshSingleJointStatusFromBus(i);
        await new Promise(r => setTimeout(r, 5));
    }
}

// ===== Bus Tick Loop =====
function withTimeout(promise, ms, label) {
    let timer;
    const timeout = new Promise((_, reject) => {
        timer = setTimeout(() => reject(new Error(`${label} timed out after ${ms}ms`)), ms);
    });
    // If the timeout wins the race, `promise` may still settle later in the
    // background — swallow a late rejection so it doesn't surface as an
    // unhandled promise rejection.
    promise.catch(() => {});
    return Promise.race([promise, timeout]).finally(() => clearTimeout(timer));
}

async function runBusTick() {
    if (workerShuttingDown || !busTickLoopActive) return;
    if (busTickInProgress) { diag.busTicksSkipped++; return; }

    busTickInProgress = true;
    const tickStart = Date.now();
    diag.busTicks++;

    try {
        const queueAtStart = busWriteQueue.length;
        const maxWrites = queueAtStart > 0 ? MAX_BUS_WRITES_WHEN_BUSY : MAX_BUS_WRITES_WHEN_IDLE;

        for (let w = 0; w < maxWrites && busWriteQueue.length > 0 && !workerShuttingDown; w++) {
            const { commandFn, resolve, reject, meta } = busWriteQueue.shift();
            diag.busWriteQueueLength = busWriteQueue.length;
            const writeStart = Date.now();
            try {
                await withTimeout(commandFn(), BUS_TICK_OP_TIMEOUT_MS, (meta && meta.command) || 'queued bus write');
                await new Promise(r => setTimeout(r, 15));
                resolve();
                diag.busWritesCompleted++;
                diag.lastBusWriteDurationMs = Date.now() - writeStart;
                diag.lastBusWriteAt = Date.now();
            } catch (error) {
                reject(error);
                diag.busWritesFailed++;
            }
        }

        const pollStart = Date.now();
        const jointsToPoll = Math.min(JOINTS_PER_POLL_TICK, JOINT_COUNT);
        for (let p = 0; p < jointsToPoll; p++) {
            // A move or linear waypoint is waiting: hand the bus over now rather
            // than finish polling all six joints. The round-robin index carries
            // on from here next tick, so every joint still gets polled. Without
            // this a waypoint arriving mid-tick waited for the whole poll, and
            // most of a fast linear path's waypoints never reached the servos.
            if (p > 0 && Object.keys(pendingImmediateMoves).length > 0) break;
            // Check heartbeat before each joint poll so that slow/failing reads
            // cannot delay it past the ~1 s watchdog threshold.
            const nowHb = Date.now();
            if (nowHb - lastTorqueHeartbeatAt >= TORQUE_WATCHDOG_HEARTBEAT_MS) {
                lastTorqueHeartbeatAt = nowHb;
                if (servoTorqueEnabled.some(Boolean)) {
                    try { await withTimeout(sendHeartbeatBroadcast(), BUS_TICK_OP_TIMEOUT_MS, 'heartbeat broadcast'); } catch (_) {}
                }
            }
            await withTimeout(refreshSingleJointStatusFromBus(statusPollJointIndex), BUS_TICK_OP_TIMEOUT_MS, 'joint status poll');
            statusPollJointIndex = (statusPollJointIndex + 1) % JOINT_COUNT;
            if (p < jointsToPoll - 1 && JOINT_POLL_GAP_MS > 0) await new Promise(r => setTimeout(r, JOINT_POLL_GAP_MS));
        }
        diag.statusPollJointIndex = statusPollJointIndex;
        await new Promise(r => setTimeout(r, 1));

        postStatusToMain();
        diag.statusPollsCompleted++;
        diag.lastStatusPollDurationMs = Date.now() - pollStart;
        diag.lastStatusPollAt = Date.now();
    } catch (error) {
        diag.busTickErrors++;
        log('Bus tick error: ' + (error.message || error), true);
    } finally {
        diag.lastBusTickDurationMs = Date.now() - tickStart;
        diag.lastBusTickAt = Date.now();
        diag.busWriteQueueLength = busWriteQueue.length;
        busTickInProgress = false;

        if (busTickLoopActive && !workerShuttingDown) {
            const elapsed = Date.now() - tickStart;
            const delay = Math.max(MIN_BUS_TICK_GAP_MS, STATUS_POLL_INTERVAL_MS - elapsed);
            scheduleNextBusTick(delay);
        }
    }
}

function scheduleNextBusTick(delayMs) {
    if (!busTickLoopActive || workerShuttingDown) return;
    if (busTickTimer) clearTimeout(busTickTimer);
    busTickTimer = setTimeout(() => { busTickTimer = null; runBusTick(); }, delayMs);
}

function startBusTickLoop() {
    if (busTickLoopActive) return;
    busTickLoopActive = true;
    log('Starting bus tick loop (gap ' + MIN_BUS_TICK_GAP_MS + ' ms, target ' + STATUS_POLL_INTERVAL_MS + ' ms)');
    runBusTick();

    if (BUS_DIAGNOSTICS_LOG_INTERVAL_MS > 0) {
        setInterval(() => {
            // TEMPORARY: mem=... breaks down where RSS growth is coming from
            // (heapUsed = plain JS objects, external/arrayBuffers = Buffers,
            // typed arrays, and native addon allocations e.g. serialport) —
            // added to chase a ~15MB/hour leak in this process. Remove once
            // the leak is found and fixed.
            const mem = process.memoryUsage();
            const mb = (n) => (n / 1024 / 1024).toFixed(1);
            log('BUS diag: ticks=' + diag.busTicks + ' skipped=' + diag.busTicksSkipped + ' writeQ=' + busWriteQueue.length + ' cacheAgeMs=' + diag.cacheAgeMs + ' lastTickMs=' + diag.lastBusTickDurationMs + ' implausible=' + diag.implausibleSamples +
                ' mem: rss=' + mb(mem.rss) + 'MB heapUsed=' + mb(mem.heapUsed) + 'MB heapTotal=' + mb(mem.heapTotal) + 'MB external=' + mb(mem.external) + 'MB arrayBuffers=' + mb(mem.arrayBuffers) + 'MB');
        }, BUS_DIAGNOSTICS_LOG_INTERVAL_MS);
    }
}

function stopBusTickLoop() {
    busTickLoopActive = false;
    if (busTickTimer) { clearTimeout(busTickTimer); busTickTimer = null; }
}

// ===== Bus Write Queue =====
function enqueueBusWrite(commandFn, meta) {
    return new Promise((resolve, reject) => {
        if (workerShuttingDown) { reject(new Error('Worker is shutting down')); return; }
        if (busWriteQueue.length >= MAX_BUS_WRITE_QUEUE_SIZE) {
            diag.busWritesRejected++;
            reject(new Error('Bus write queue is full'));
            return;
        }
        if (meta && meta.command === 'moveJoint' && meta.joint !== undefined) {
            for (let i = busWriteQueue.length - 1; i >= 0; i--) {
                const item = busWriteQueue[i];
                if (item.meta && item.meta.command === 'moveJoint' && item.meta.joint === meta.joint) {
                    item.reject(new Error('Superseded by newer move for joint ' + meta.joint));
                    busWriteQueue.splice(i, 1);
                }
            }
        }
        const item = { commandFn, resolve, reject, meta: meta || null, enqueuedAt: Date.now() };
        if (meta && PRIORITY_BUS_COMMANDS[meta.command]) {
            busWriteQueue.unshift(item);
        } else {
            busWriteQueue.push(item);
        }
        diag.busWriteQueueLength = busWriteQueue.length;
        kickBusTickIfIdle();
    });
}

function kickBusTickIfIdle() {
    if (!busTickLoopActive || workerShuttingDown || busTickInProgress) return;
    runBusTick();
}

// ===== Immediate Bus Commands =====
function clearAllServoPendingTransactions() {
    for (const servo of servos) {
        if (servo && typeof servo.clearPendingBusTransaction === 'function') servo.clearPendingBusTransaction();
    }
    if (endTool && typeof endTool.clearPendingBusTransaction === 'function') endTool.clearPendingBusTransaction();
    for (const f of followerServos) if (f) f.clearPendingBusTransaction();
    if (st3215Tool) st3215Tool.clearPendingBusTransaction();
}

function scheduleImmediateCommand(msg) {
    // A stop must win over anything still queued: drop pending moves and
    // linear waypoints first, otherwise one could be sent after the stop
    // and re-enable torque.
    if (msg.command === 'stopAll' || msg.command === 'stopAllJoints') {
        Object.keys(pendingImmediateMoves).forEach(function (k) { delete pendingImmediateMoves[k]; });
    } else if (msg.command === 'stopJoint' && msg.joint !== undefined) {
        delete pendingImmediateMoves[String(msg.joint)];
        delete pendingImmediateMoves[LINEAR_BATCH_KEY];
    }
    // A linear-path waypoint for all joints. Only the newest one matters: if
    // the bus fell behind, an older waypoint is skipped rather than sent late.
    if (msg.command === 'moveJointsBatch') {
        // If the waypoint being replaced was the first of its path and was never
        // written, the new one takes over its "first" flag and start angles, or
        // the path's speeds would be worked out from a stale goal.
        const replaced = pendingImmediateMoves[LINEAR_BATCH_KEY];
        if (replaced && replaced.first && !msg.first) {
            msg.first = true;
            msg.prevAngles = replaced.prevAngles;
        }
        pendingImmediateMoves[LINEAR_BATCH_KEY] = msg;
        drainImmediateMoveQueue();
        return;
    }
    if (msg.command === 'moveJoint' && msg.joint !== undefined) {
        const key = String(msg.joint);
        const prev = pendingImmediateMoves[key];
        if (prev && prev.requestId !== undefined) {
            sendResponse(prev.clientId, prev.requestId, { type: 'error', message: 'Superseded by newer move for joint ' + msg.joint });
        }
        pendingImmediateMoves[key] = msg;
        drainImmediateMoveQueue();
        return;
    }
    runImmediateCommand(msg, false);
}

async function drainImmediateMoveQueue() {
    if (immediateMoveDrainRunning) return;
    immediateMoveDrainRunning = true;
    try {
        while (Object.keys(pendingImmediateMoves).length > 0) {
            const key = Object.keys(pendingImmediateMoves)[0];
            const item = pendingImmediateMoves[key];
            delete pendingImmediateMoves[key];
            // Streamed linear waypoints always use the short jog gap: they
            // arrive every few tens of ms and the normal 12/10 ms quiet time
            // around each one would let the bus fall behind the path.
            const moreAfter = Object.keys(pendingImmediateMoves).length > 0 || key === LINEAR_BATCH_KEY;
            await runImmediateCommand(item, moreAfter);
        }
    } finally {
        immediateMoveDrainRunning = false;
    }
}

async function waitForBusTickToFinish() {
    const waitStart = Date.now();
    // Check often: the tick now yields between joint polls as soon as a move is
    // pending, so waiting in 50 ms slices (as before) wasted most of that time.
    while (busTickInProgress && Date.now() - waitStart < 2000) {
        await new Promise(r => setTimeout(r, 2));
    }
}

/**
 * After the last waypoint of a linear path, read where each joint really is and
 * re-write the final goal with speeds that bring every joint in together.
 * Without this a joint that had fallen behind finished at the speed of the
 * path's last, tiny step (seen on an arm: J5 crawling its last 50 degrees for
 * about 2 s after J2 had arrived).
 * @param {Array<{joint: number, angle: number}>} finalMoves
 */
async function settleLinearPath(finalMoves) {
    try {
        await new Promise(r => setTimeout(r, 120));          // let the last write get the servos going
        const joints = [];
        for (const m of finalMoves) {
            const idx = m.joint - 1;
            const servo = (idx >= 0 && idx < servos.length) ? servos[idx] : null;
            if (!servo) continue;
            const steps = await servo.getPosition();         // -1 on a failed read
            if (!(steps >= 0)) continue;                     // leave that joint to its last write
            const present = servo.stepsToAngle(steps);
            joints.push({ joint: m.joint, servo, goal: m.angle, remaining: Math.abs(m.angle - present) });
        }
        if (joints.length === 0) return;
        const worst = Math.max(...joints.map(j => j.remaining));
        if (worst <= LINEAR_SETTLE_TOLERANCE_DEG) return;    // already there
        const plan = linearTiming.settleSpeeds(joints.map(j => j.remaining), { settleDegPerSec: LINEAR_SETTLE_DEG_PER_SEC });
        for (let i = 0; i < joints.length; i++) {
            if (joints[i].remaining <= 0.5) continue;
            await joints[i].servo.moveToAngle(joints[i].goal, plan.speeds[i]);
        }
        log(`[LINEAR] settle: furthest joint ${worst.toFixed(1)} deg from goal, finishing together in ${plan.seconds.toFixed(2)} s ` +
            `(remaining deg ${joints.map(j => 'J' + j.joint + ':' + j.remaining.toFixed(1)).join(' ')})`);
    } catch (error) {
        log(`[LINEAR] settle failed: ${formatCommandError(error)}`, true);
    }
}

async function runImmediateCommand(msg, moreMovesQueued) {
    await waitForBusTickToFinish();

    if (busTickTimer) { clearTimeout(busTickTimer); busTickTimer = null; }

    // Send a heartbeat broadcast NOW, before pausing the bus tick loop.
    // The ST3215 watchdog self-disables all torques ~1 s after the last write.
    // The bus tick (which normally fires the heartbeat every 700 ms) is stopped
    // for the duration of this command; if the heartbeat was already overdue when
    // the command arrived (e.g. a slow failing joint held up the tick), the
    // watchdog could fire during the command and disable all servo torques.
    // Resetting it here gives a full fresh 1-second window.
    if (servoTorqueEnabled.some(Boolean)) {
        try { await sendHeartbeatBroadcast(); lastTorqueHeartbeatAt = Date.now(); } catch (_) {}
    }

    const isRapidJog = moreMovesQueued === true;
    const quietBefore = isRapidJog ? BUS_QUIET_JOG_MS : BUS_QUIET_BEFORE_MOVE_MS;
    const quietAfter  = isRapidJog ? BUS_QUIET_JOG_MS : BUS_QUIET_AFTER_MOVE_MS;

    const resumeLoop = busTickLoopActive;
    busTickLoopActive = false;
    busTickInProgress = true;
    const cmdStart = Date.now();

    try {
        clearAllServoPendingTransactions();
        await new Promise(r => setTimeout(r, quietBefore));
        // Bounded the same way runBusTick() bounds its queued commands (see
        // BUS_TICK_OP_TIMEOUT_MS). This call previously had no timeout at
        // all — if the bus was still busy (e.g. a slow end-tool operation
        // still in flight), handleBusCommand() could hang indefinitely.
        // Since busTickLoopActive was already set false above, that left
        // the finally block below unreached forever: the tick loop never
        // resumed, and every future command failed with "Bus write queue
        // is full" until the service was restarted. Same class of bug as
        // the heartbeat-write and PID-EEPROM-write freezes fixed earlier —
        // an unprotected await able to jam the shared bus resource, just a
        // third call site those fixes didn't cover.
        await withTimeout(handleBusCommand(msg.clientId, msg), BUS_TICK_OP_TIMEOUT_MS, msg.command || 'immediate bus command');
        diag.immediateBusCommands++;
        await new Promise(r => setTimeout(r, quietAfter));
        if (DEBUG) log('Immediate bus command OK: ' + msg.command + ' (' + (Date.now() - cmdStart) + ' ms)');
    } catch (error) {
        const errMsg = error && error.message ? error.message : String(error);
        if (errMsg.toLowerCase().includes('timeout')) diag.writeTimeouts++;
        log('Immediate bus command failed: ' + msg.command + ' — ' + errMsg, true);
        sendResponse(msg.clientId, msg.requestId, { type: 'error', message: formatCommandError(error) });
    } finally {
        busTickInProgress = false;
        busTickLoopActive = resumeLoop;
        if (resumeLoop && !workerShuttingDown) scheduleNextBusTick(MIN_BUS_TICK_GAP_MS + BUS_QUIET_AFTER_MOVE_MS);
    }
}

// ===== Calibration helpers (Position Correction, centre-here) =====
const word2 = b => (b[0] || 0) | ((b[1] || 0) << 8);
const decodePositionCorrection = raw => (raw & 0x800) ? -(raw & 0x7FF) : (raw & 0x7FF);
const encodePositionCorrection = v => v < 0 ? (0x800 | (-v & 0x7FF)) : (v & 0x7FF);

async function readPositionCorrection(sv) {
    return decodePositionCorrection(word2(await sv.readData(31, 2)));
}
async function writePositionCorrection(sv, steps) {
    const raw = encodePositionCorrection(steps);
    await sv.writeData(0x37, [0]); // unlock EEPROM
    await new Promise(r => setTimeout(r, 25));
    await sv.writeData(31, [raw & 0xFF, (raw >> 8) & 0xFF]);
    await new Promise(r => setTimeout(r, 100));
}
async function writeGoalSteps(sv, steps) {
    const v = Math.max(0, Math.min(4095, Math.round(steps)));
    await sv.writeData(42, [v & 0xFF, (v >> 8) & 0xFF]);
}
async function waitUntilStill(sv, maxMs) {
    const until = Date.now() + maxMs;
    await new Promise(r => setTimeout(r, 150));
    while (Date.now() < until) {
        let moving = true;
        try { moving = (await sv.readQuickStatus()).isMoving; } catch (_) {}
        if (!moving) return;
        await new Promise(r => setTimeout(r, 100));
    }
}

/** A follower's raw goal for its main servo's raw goal (mirrored, plus the offset). */
function followerStepsFor(jointIndex, leaderSteps) {
    const cfg = JOINT_FOLLOWERS[jointIndex];
    const s = cfg.direction < 0 ? 4096 + cfg.offsetSteps - leaderSteps : leaderSteps + cfg.offsetSteps;
    return Math.max(0, Math.min(4095, Math.round(s)));
}

/** Marks the follower parked (no drift checks, no moves) without the warning - on purpose. */
function quietParkFollower(jointIndex, why) {
    const st = followerStateFor(jointIndex);
    st.parked = true;
    st.fault = why;
    st.mismatchCount = 0;
    rebuildJointConfigsCache();
}

/** Gives a parked follower its strength back, holding exactly where it is (so it can't push). */
async function holdFollowerWhereItIs(jointIndex) {
    const f = followerServos[jointIndex];
    const pos = await f.getPosition();
    if (!(pos >= 0)) throw new Error(`could not read ID ${JOINT_FOLLOWERS[jointIndex].id}'s position`);
    await writeGoalSteps(f, pos);
    let maxTorquePct = 100;
    try { maxTorquePct = await f.readMaxTorque(); } catch (_) { /* keep 100 */ }
    await f.setTorqueLimit(maxTorquePct);
    await f.writeData(40, [servoTorqueEnabled[jointIndex] ? 1 : 0]);
}

function followerPairNote(jointIndex) {
    const fs_ = followerSnapshot(jointIndex);
    return fs_.parked
        ? ` The second motor (ID ${fs_.servoId}) is limp: ${fs_.fault || 'not in line yet'}`
        : ` Both motors of joint ${jointIndex + 1} are in line and driving together.`;
}

/**
 * Centre one servo where it is: limp (RAM torque limit 0) for the moment the
 * servo's own 128 calibration takes, then its goal is set to the new reading
 * before its strength comes back, so it doesn't jump. If that fails part way,
 * its strength only comes back once the goal is where it is; otherwise it is
 * left limp (error.leftLimp).
 */
async function centreServoHere(sv, torqueOn) {
    const savedLimit = word2(await sv.readData(STS_TORQUE_LIMIT_ADDR, 2));
    await sv.writeData(STS_TORQUE_LIMIT_ADDR, [0, 0]);
    try {
        const before = await sv.getPosition();
        await sv.writeData(0x37, [0]); // unlock EEPROM
        await new Promise(r => setTimeout(r, 25));
        await sv.writeData(40, [128]);
        await new Promise(r => setTimeout(r, 150));
        const after = await sv.getPosition();
        if (!(after >= 0)) throw new Error('could not read the new position back');
        await writeGoalSteps(sv, after);
        await new Promise(r => setTimeout(r, 20));
        await sv.writeData(40, [torqueOn ? 1 : 0]); // 128 is not a torque state
        await sv.writeData(STS_TORQUE_LIMIT_ADDR, [savedLimit & 0xFF, (savedLimit >> 8) & 0xFF]);
        return { before, after };
    } catch (error) {
        try {
            const pos = await sv.getPosition();
            if (!(pos >= 0)) throw new Error('no position');
            await writeGoalSteps(sv, pos);
            await sv.writeData(40, [torqueOn ? 1 : 0]);
            await sv.writeData(STS_TORQUE_LIMIT_ADDR, [savedLimit & 0xFF, (savedLimit >> 8) & 0xFF]);
        } catch (_) {
            error.leftLimp = true;
            log(`[CALIBRATION] servo ID ${sv.servoIdNumber} centre failed and its torque could not be restored safely - left limp`);
        }
        throw error;
    }
}

// ===== Joint 2 second motor (follower) =====
/**
 * Which servo a Calibration page read/write is for: the joint's main servo,
 * or (data.motor === 2) that joint's second motor. Returns {sv, label} or
 * {error}. The second motor is the raw controller, not the ganged proxy, so
 * a register write never reaches the main servo by accident.
 */
function calibrationServoFor(data) {
    const idx = data.joint - 1;
    if (!Number.isInteger(idx) || idx < 0 || idx >= servos.length) return { error: `Invalid joint number: ${data.joint}` };
    if (data.motor === 2) {
        const cfg = JOINT_FOLLOWERS[idx];
        if (!cfg) return { error: `Joint ${data.joint} has no second motor configured` };
        const f = followerServos[idx];
        if (!f) return { error: `Joint ${data.joint} second motor (ID ${cfg.id}) is not answering` };
        return { sv: f, label: `joint ${data.joint} motor 2 (ID ${cfg.id})`, isFollower: true };
    }
    const sv = servos[idx];
    if (!sv) return { error: `Servo ${data.joint} is not available` };
    return { sv, label: `joint ${data.joint}`, isFollower: false };
}

// Servo positions wrap at 4096 steps, so -180° and +180° are the same
// place. Compare angles the short way round.
function wrappedAngleDiff(a, b) {
    return ((a - b) % 360 + 540) % 360 - 180;
}

function followerStateFor(jointIndex) {
    if (!followerState[jointIndex]) {
        followerState[jointIndex] = { parked: true, fault: null, status: null, mismatchCount: 0 };
    }
    return followerState[jointIndex];
}

function followerSnapshot(jointIndex) {
    const cfg = JOINT_FOLLOWERS[jointIndex];
    const st  = followerStateFor(jointIndex);
    return {
        servoId: cfg.id,
        present: !!followerServos[jointIndex],
        parked: st.parked,
        fault: st.fault,
        ...(st.status || {})
    };
}

/**
 * Wraps a joint's main servo so every write also goes to that joint's
 * follower. Reads (status, position, EEPROM) stay with the main servo, and
 * anything not listed here is passed straight through to it.
 */
function gangServo(jointIndex, leader) {
    const cfg = JOINT_FOLLOWERS[jointIndex];
    if (!cfg || !leader || leader.isGanged) return leader;
    // Main servo first. If its write throws, the follower is left alone, so
    // both keep the same old goal instead of splitting.
    const both = (name, what) => async (...args) => {
        const result = await leader[name](...args);
        await followerWrite(jointIndex, what, f => f[name](...args));
        return result;
    };
    const overrides = {
        isGanged: true,
        moveToAngle: both('moveToAngle', 'move'),
        startServo: both('startServo', 'torque on'),
        stopServo: both('stopServo', 'torque off'),
        setSpeed: both('setSpeed', 'speed'),
        setAcceleration: both('setAcceleration', 'acceleration'),
        // A trainee trim shifts where the whole joint calls 0°. The follower
        // sees that same rotation mirrored, so its trim is the offset minus it.
        setZeroTrimSteps: (trimSteps) => {
            leader.setZeroTrimSteps(trimSteps);
            const f = followerServos[jointIndex];
            if (f) f.setZeroTrimSteps(cfg.offsetSteps - (Math.round(trimSteps) || 0));
        }
    };
    return new Proxy(leader, {
        get(target, prop) {
            if (Object.prototype.hasOwnProperty.call(overrides, prop)) return overrides[prop];
            const value = target[prop];
            return typeof value === 'function' ? value.bind(target) : value;
        }
    });
}

async function followerWrite(jointIndex, what, writeFn) {
    const f  = followerServos[jointIndex];
    const st = followerStateFor(jointIndex);
    if (!f || st.parked) return;
    let ok;
    try {
        ok = await writeFn(f);
    } catch (error) {
        await parkFollower(jointIndex, `${what} failed (${formatCommandError(error)})`);
        return;
    }
    // startServo()/stopServo() report failure by returning false.
    if (ok === false) await parkFollower(jointIndex, `${what} was not acknowledged`);
}

/** Makes the follower limp so it cannot fight the main servo. */
async function parkFollower(jointIndex, reason) {
    const cfg = JOINT_FOLLOWERS[jointIndex];
    const st  = followerStateFor(jointIndex);
    const f   = followerServos[jointIndex];
    const jointNum = jointIndex + 1;
    st.parked = true;
    st.fault  = reason;
    st.mismatchCount = 0;
    log(`[J${jointNum} FOLLOWER] ID ${cfg.id} switched off (torque limit 0): ${reason}`, true);
    if (f) {
        try { await f.setTorqueLimit(0); } catch (e) { log(`[J${jointNum} FOLLOWER] could not set torque limit 0: ${formatCommandError(e)}`, true); }
        try { await f.stopServo(); } catch (_) {}
    }
    rebuildJointConfigsCache();
    try {
        process.send({ type: 'jointFollowerFault', joint: jointNum, servoId: cfg.id,
            message: `Joint ${jointNum} second motor (ID ${cfg.id}) switched off: ${reason}.` +
                (servos[jointIndex] ? ` Joint ${jointNum} is running on ID ${SERVO_IDS[jointIndex]} alone.` : '') });
    } catch (_) {}
}

/** Lines the follower up with the main servo, then gives it its torque back. */
async function unparkFollower(jointIndex) {
    const cfg = JOINT_FOLLOWERS[jointIndex];
    const st  = followerStateFor(jointIndex);
    const f   = followerServos[jointIndex];
    const leader = servos[jointIndex];
    // Goal = where the main servo is now, while still limp, so it cannot jump
    // when its torque limit comes back.
    const leaderSteps = await leader.getPosition();
    if (!(leaderSteps >= 0)) throw new Error('could not read the main servo position');
    await f.moveToAngle(leader.stepsToAngle(leaderSteps), 200);
    let maxTorquePct = 100;
    try { maxTorquePct = await f.readMaxTorque(); } catch (_) { /* keep 100 */ }
    await f.setTorqueLimit(maxTorquePct);
    if (servoTorqueEnabled[jointIndex]) await f.startServo(); else await f.stopServo();
    st.parked = false;
    st.fault  = null;
    st.mismatchCount = 0;
    log(`[J${jointIndex + 1} FOLLOWER] ID ${cfg.id} in line with ID ${SERVO_IDS[jointIndex]} - driving joint ${jointIndex + 1} together (torque limit ${maxTorquePct}%)`);
}

/**
 * Finds each configured follower, checks it is in line with its main servo,
 * and puts it to work, or parks it. Run at start-up and on every rescan.
 */
async function setupFollowers() {
    for (const key of Object.keys(JOINT_FOLLOWERS)) {
        const jointIndex = Number(key);
        const jointNum = jointIndex + 1;
        const cfg = JOINT_FOLLOWERS[jointIndex];
        const st  = followerStateFor(jointIndex);
        try {
            if (!followerServos[jointIndex]) {
                const f = new RobotArm.ServoController(jointNum, sharedSerialPort, cfg.id, SERIAL_BAUDRATE);
                await f.open();
                f.setDirection(JOINT_DIRECTIONS[jointIndex] * cfg.direction);
                followerServos[jointIndex] = f;
                refreshDataRoutingControllers();
            }
            const f = followerServos[jointIndex];
            f.setZeroTrimSteps(cfg.offsetSteps - jointZeroTrimSteps[jointIndex]);

            let alive = false;
            for (let attempt = 1; attempt <= 3 && !alive; attempt++) {
                if (attempt > 1) await new Promise(r => setTimeout(r, 100));
                alive = await f.ping();
            }
            if (!alive) {
                followerServos[jointIndex] = null;
                refreshDataRoutingControllers();
                st.parked = true;
                st.fault = null;
                st.status = null;
                log(`[J${jointNum} FOLLOWER] ID ${cfg.id} not found - joint ${jointNum} runs on ID ${SERVO_IDS[jointIndex]} alone`);
                continue;
            }
            servos[jointIndex] = gangServo(jointIndex, servos[jointIndex]);
            const leader = servos[jointIndex];
            if (!leader) {
                await parkFollower(jointIndex, `the main servo (ID ${SERVO_IDS[jointIndex]}) is missing, so the second motor is kept limp rather than drive the joint on its own`);
                continue;
            }
            const leaderSteps   = await leader.getPosition();
            const followerSteps = await f.getPosition();
            if (!(leaderSteps >= 0) || !(followerSteps >= 0)) {
                await parkFollower(jointIndex, 'could not read both positions to check they are in line');
                continue;
            }
            const leaderAngle   = leader.stepsToAngle(leaderSteps);
            const followerAngle = f.stepsToAngle(followerSteps);
            const diff = wrappedAngleDiff(followerAngle, leaderAngle);
            if (Math.abs(diff) > FOLLOWER_AUTO_SYNC_MAX_DEG) {
                await parkFollower(jointIndex, `it reads ${followerAngle.toFixed(1)}° while ID ${SERVO_IDS[jointIndex]} reads ${leaderAngle.toFixed(1)}° ` +
                    `(${diff.toFixed(1)}° apart) - more than the ${FOLLOWER_AUTO_SYNC_MAX_DEG}° that can be an offset. Check the two are ` +
                    `still coupled and turn opposite ways, then use "Set Current Position as 0°" on joint ${jointIndex + 1}`);
                continue;
            }
            // Master/follower: take on whatever offset makes ID 7 read what ID 2 reads.
            syncFollowerOffset(jointIndex, followerSteps, leaderAngle, 'start-up check');
            await unparkFollower(jointIndex);
        } catch (error) {
            await parkFollower(jointIndex, `set-up failed (${formatCommandError(error)})`);
        }
        rebuildJointConfigsCache();
    }
}

/** Reads the follower after its main servo, and parks it if they drift apart. */
/**
 * Sets the follower's software offset so that, at this pose, it reads the
 * main servo's angle. Returns the change in steps.
 */
function syncFollowerOffset(jointIndex, followerSteps, leaderAngle, why) {
    const cfg = JOINT_FOLLOWERS[jointIndex];
    const f   = followerServos[jointIndex];
    const delta = ((((followerSteps - f.angleToSteps(leaderAngle)) % 4096) + 6144) % 4096) - 2048;
    if (delta !== 0) {
        const old = cfg.offsetSteps;
        cfg.offsetSteps += delta;
        f.setZeroTrimSteps(cfg.offsetSteps - jointZeroTrimSteps[jointIndex]);
        log(`[J${jointIndex + 1} FOLLOWER] ID ${cfg.id} offset ${old} -> ${cfg.offsetSteps} steps to match ID ${SERVO_IDS[jointIndex]} (${why}, ${(delta * 360 / 4096).toFixed(2)}°)`);
    }
    followerStateFor(jointIndex).lastResyncAt = Date.now();
    return delta;
}

/**
 * Running re-sync: match the offset, then give the follower the same goal
 * as the main servo (its goal register, not where it is), so both push
 * equally rather than one carrying the load.
 */
async function resyncFollower(jointIndex, followerSteps, leaderAngle, diffDeg) {
    const f = followerServos[jointIndex];
    const leader = servos[jointIndex];
    if (!f || !leader || !(followerSteps >= 0)) return;
    try {
        const delta = syncFollowerOffset(jointIndex, followerSteps, leaderAngle, `drifted ${diffDeg.toFixed(2)}° while still`);
        if (delta === 0) return;
        const goal = word2(await leader.readData(42, 2));
        await writeGoalSteps(f, f.angleToSteps(leader.stepsToAngle(goal)));
        rebuildJointConfigsCache();
    } catch (error) {
        await parkFollower(jointIndex, `re-sync with ID ${SERVO_IDS[jointIndex]} failed (${formatCommandError(error)})`);
    }
}

async function pollFollower(jointIndex, leaderStatus) {
    const f  = followerServos[jointIndex];
    const st = followerStateFor(jointIndex);
    try {
        const fs_ = await f.readQuickStatus();
        st.status = {
            angleDegrees: fs_.angleDegrees, load: fs_.load, loadSigned: fs_.loadSigned,
            temperature: fs_.temperature, voltage: fs_.voltage, torqueEnabled: fs_.torqueEnabled,
            isMoving: fs_.isMoving, readStale: false, lastGoodAt: Date.now()
        };
        // Only compare while both are still: on the move one can lag a little.
        if (!st.parked && !fs_.isMoving && !leaderStatus.isMoving) {
            const diff = Math.abs(wrappedAngleDiff(fs_.angleDegrees, leaderStatus.angleDegrees));
            st.mismatchCount = diff > FOLLOWER_RESYNC_DEG ? st.mismatchCount + 1 : 0;
            if (st.mismatchCount >= FOLLOWER_MISMATCH_POLLS) {
                st.mismatchCount = 0;
                if (diff > FOLLOWER_MAX_MISMATCH_DEG) {
                    await parkFollower(jointIndex, `it jumped to ${diff.toFixed(1)}° away from ID ${SERVO_IDS[jointIndex]} while both were still ` +
                        `(a slipped coupling or a bad reading?). Press Rescan servos to line it up again`);
                } else if (Date.now() - (st.lastResyncAt || 0) >= FOLLOWER_RESYNC_MIN_INTERVAL_MS) {
                    await resyncFollower(jointIndex, fs_.position, leaderStatus.angleDegrees, diff);
                }
            }
        }
    } catch (error) {
        st.status = { ...(st.status || {}), readStale: true };
    }
}

// ===== ST3215 gripper end tool =====
/** Pings the ST3215 gripper, setting it up the first time it answers. */
async function detectSt3215Tool() {
    if (!(ST3215_TOOL_ID > 0)) return false;
    if (!st3215Tool) {
        const tool = new RobotArm.ServoController('tool', sharedSerialPort, ST3215_TOOL_ID, SERIAL_BAUDRATE);
        await tool.open();
        st3215Tool = tool;
        refreshDataRoutingControllers();
    }
    const alive = await st3215Tool.ping();
    if (!alive) {
        if (st3215ToolReady) log(`[TOOL] ST3215 gripper (ID ${ST3215_TOOL_ID}) stopped answering`);
        st3215ToolReady = false;
        return false;
    }
    if (!st3215ToolReady) {
        await st3215Tool.setTorqueLimit(GRIPPER_TORQUE_PCT);
        await st3215Tool.startServo();
        st3215ToolReady = true;
        log(`[TOOL] ST3215 gripper found at ID ${ST3215_TOOL_ID} (grip torque ${GRIPPER_TORQUE_PCT}%, closed ${GRIPPER_CLOSED_STEPS} / open ${GRIPPER_OPEN_STEPS} steps)`);
    }
    return true;
}

/** Tool hobby-servo angle 0-180 (0 = closed, 180 = open) to servo steps. */
function gripperAngleToSteps(angle) {
    const a = Math.max(0, Math.min(180, Number(angle) || 0));
    return Math.round(GRIPPER_CLOSED_STEPS + (GRIPPER_OPEN_STEPS - GRIPPER_CLOSED_STEPS) * a / 180);
}

function gripperStepsToAngle(steps) {
    const span = GRIPPER_OPEN_STEPS - GRIPPER_CLOSED_STEPS;
    if (span === 0) return 0;
    return Math.max(0, Math.min(180, (steps - GRIPPER_CLOSED_STEPS) * 180 / span));
}

async function moveGripper(angle) {
    const steps = gripperAngleToSteps(angle);
    // moveToAngle() works in degrees from the servo's own centre.
    await st3215Tool.moveToAngle((steps - RobotArm.CENTER_POSITION) / RobotArm.STEPS_PER_DEGREE, GRIPPER_SPEED);
    return steps;
}

/** The tool hobby-servo commands, answered by the ST3215 gripper. */
async function handleSt3215GripperCommand(command, data, reply) {
    try {
        switch (command) {
            case 'toolPing':
                reply({ type: 'toolPing', ok: await st3215Tool.ping() });
                return;
            case 'toolSetServoEnabled':
                if (data.enabled !== false) await st3215Tool.startServo(); else await st3215Tool.stopServo();
                reply({ type: 'success', message: `Gripper torque ${data.enabled !== false ? 'on' : 'off'}` });
                return;
            case 'toolSetServoPosition': {
                const position = Number.isFinite(data.position) ? data.position : 0;
                await st3215Tool.startServo();
                await moveGripper(position * 180 / 255);
                reply({ type: 'success', message: `Gripper set to position ${position}` });
                return;
            }
            case 'toolSetServoAngle':
            case 'toolSetServoEnabledAndAngle': {
                const angle = Number.isFinite(data.angle) ? data.angle : 0;
                await st3215Tool.startServo();
                const steps = await moveGripper(angle);
                reply({ type: 'success', message: `Gripper set to ${angle}° (servo ${steps} steps)` });
                return;
            }
            case 'toolGetServoState': {
                const status = await st3215Tool.readQuickStatus();
                const angle = gripperStepsToAngle(status.position);
                reply({
                    type: 'toolServoState', kind: 'st3215', enabled: status.torqueEnabled,
                    currentAngle: Math.round(angle), currentPosition8bit: Math.round(angle * 255 / 180),
                    load: status.load, temperature: status.temperature, isMoving: status.isMoving
                });
                return;
            }
        }
    } catch (error) {
        reply({ type: 'error', message: `ST3215 gripper (ID ${ST3215_TOOL_ID}): ${formatCommandError(error)}` });
    }
}

// ===== Servo Initialization =====
async function initializeServos() {
    log('Initializing ST3215 servo controllers...');

    log(`Using serial port: ${SERIAL_PORT} @ ${SERIAL_BAUDRATE} baud`);
    sharedSerialPort = new SerialPort({ path: SERIAL_PORT, baudRate: SERIAL_BAUDRATE, dataBits: 8, parity: 'none', stopBits: 1, autoOpen: false });

    await new Promise((resolve, reject) => {
        sharedSerialPort.open((error) => {
            if (error) reject(error); else resolve();
        });
    });
    log('Shared serial port opened');

    // Deliberately NOT sharedSerialPort.on('data', ...) — attaching a 'data'
    // listener puts the underlying stream into "flowing" mode, which is
    // exactly the trigger for a confirmed, still-open upstream memory leak
    // in serialport's native binding (serialport/node-serialport#2838):
    // steady RSS growth with negligible V8 heap growth, matching what we
    // measured here (~15-17MB/hour via a heap snapshot diff, unaffected by
    // a 13.0.0 upgrade). 'readable' + explicit .read() keeps the stream in
    // "paused" mode instead — same data, same routeIncomingSerialData()
    // callback, different pull-vs-push mechanism — which avoids the buggy
    // code path entirely rather than waiting on an upstream fix.
    sharedSerialPort.on('readable', () => {
        let chunk;
        while ((chunk = sharedSerialPort.read()) !== null) {
            routeIncomingSerialData(chunk);
        }
    });
    sharedSerialPort.on('error', (error) => log('Serial port error: ' + error.message, true));
    sharedSerialPort._writeQueue = queueWrite;

    for (let i = 0; i < JOINT_COUNT; i++) {
        servos[i] = null;
        if (i > 0) await new Promise(r => setTimeout(r, 150));
        const servo = new RobotArm.ServoController(i + 1, sharedSerialPort, SERVO_IDS[i], SERIAL_BAUDRATE);
        servo.setDirection(JOINT_DIRECTIONS[i]);
        try {
            await servo.open();
            servos[i] = servo;
            log(`Pinging servo ${i + 1} (ID: ${SERVO_IDS[i]})...`);
            // Retry: a burst of junk on the bus at power-up (e.g. a device
            // booting) can spoil the first ping of an otherwise healthy servo.
            let alive = false;
            for (let attempt = 1; attempt <= 3 && !alive; attempt++) {
                if (attempt > 1) await new Promise(r => setTimeout(r, 100));
                alive = await servo.ping();
            }
            if (!alive) {
                log(`Servo ${i + 1} did not respond to ping — skipping`);
                servos[i] = null;
                continue;
            }
            log(`Servo ${i + 1} (ID: ${SERVO_IDS[i]}) responded to ping`);
            log(`Servo ${i + 1} initialized (ST3215 ID: ${SERVO_IDS[i]})`);
            await new Promise(r => setTimeout(r, 50));
            await servo.startServo();
        } catch (error) {
            log(`Failed to initialize servo ${i + 1}: ${error.message}`, true);
            servos[i] = null;
        }
    }

    log(`Initialized ${servos.filter(s => s !== null).length} of ${JOINT_COUNT} servos`);

    // Second motor on joint 2, if one is fitted (see JOINT_FOLLOWERS)
    await setupFollowers();

    try {
        const tool = new RobotArm.EndToolController(sharedSerialPort, SERIAL_BAUDRATE);
        await tool.open();
        endTool = tool;
        const toolAlive = await endTool.pingTool();
        log(toolAlive ? 'End tool node (ID 64) OK' : 'End tool node did not respond at startup');
        if (toolAlive) activeToolKind = 'esp32';
    } catch (error) {
        log('End tool init failed: ' + error.message, true);
        endTool = null;
    }
    // No ESP32 tool: look for the ST3215 gripper instead (one or the other is fitted)
    if (activeToolKind !== 'esp32') {
        try {
            if (await detectSt3215Tool()) activeToolKind = 'st3215';
        } catch (error) {
            log('ST3215 gripper check failed: ' + formatCommandError(error), true);
        }
    }

    refreshDataRoutingControllers();
    rebuildJointConfigsCache();
    cachedTorqueEnabled = true;
}

async function createAndInitializeServo(jointIndex) {
    const servoId = SERVO_IDS[jointIndex];
    const raw     = new RobotArm.ServoController(jointIndex + 1, sharedSerialPort, servoId, SERIAL_BAUDRATE);
    raw.setDirection(JOINT_DIRECTIONS[jointIndex]);
    await raw.open();
    // Joint 2 with a second motor: the wrapper repeats every write to it.
    const servo = gangServo(jointIndex, raw);
    servos[jointIndex] = servo;
    const alive = await servo.ping();
    if (!alive) {
        servos[jointIndex] = null;
        throw new Error(`Servo ${jointIndex + 1} (ID: ${servoId}) did not respond`);
    }
    servo.setZeroTrimSteps(jointZeroTrimSteps[jointIndex]);

    // Match whatever torque state is currently in effect rather than always
    // forcing it on — a servo that drops out while the user has torque
    // deliberately switched off should come back off, not on.
    const desiredTorque = cachedTorqueEnabled !== false;
    if (desiredTorque) await servo.startServo(); else await servo.stopServo();
    servoTorqueEnabled[jointIndex] = desiredTorque;
    return servo;
}

async function resolveServoForJoint(jointIndex, jointNum) {
    if (servos[jointIndex] !== null && servos[jointIndex] !== undefined) return servos[jointIndex];
    try {
        clearAllServoPendingTransactions();
        await new Promise(r => setTimeout(r, 20));
        const servo = await createAndInitializeServo(jointIndex);
        servoConsecFails[jointIndex] = 0;
        servoBackoffUntilMs[jointIndex] = 0;
        refreshDataRoutingControllers();
        rebuildJointConfigsCache();
        log('Recovered servo for joint ' + jointNum);
        return servo;
    } catch (error) {
        log('Could not recover joint ' + jointNum + ': ' + error.message, true);
        return null;
    }
}

async function rescanServos() {
    const results = [];
    for (let i = 0; i < JOINT_COUNT; i++) {
        const jointNumber = i + 1;
        const servoId     = SERVO_IDS[i];
        const existing    = servos[i] || null;

        if (existing !== null) {
            try {
                const alive = await existing.isResponsive();
                if (alive) {
                    // Match current desired torque state, not force it on —
                    // this servo was never lost, so don't override the user's
                    // choice just because a rescan touched it.
                    const desiredTorque = cachedTorqueEnabled !== false;
                    if (desiredTorque) await existing.startServo(); else await existing.stopServo();
                    servoTorqueEnabled[i] = desiredTorque;
                    results.push({ joint: jointNumber, servoId, available: true, action: 'kept_existing' });
                    continue;
                }
            } catch (e) { /* fall through to replacement */ }
            servos[i] = null;
        }

        try {
            await createAndInitializeServo(i);
            servoConsecFails[i] = 0;
            servoBackoffUntilMs[i] = 0;
            results.push({ joint: jointNumber, servoId, available: true, action: 'rediscovered' });
        } catch (e) {
            servos[i] = null;
            results.push({ joint: jointNumber, servoId, available: false, action: 'not_found', error: e.message });
        }

        if (i < JOINT_COUNT - 1) await new Promise(r => setTimeout(r, 100));
    }
    // Look for joint 2's second motor again: a parked one is re-checked and
    // put back to work if it is now in line with its main servo.
    await setupFollowers();
    for (const key of Object.keys(JOINT_FOLLOWERS)) {
        const f = followerSnapshot(Number(key));
        const r = results.find(x => x.joint === Number(key) + 1);
        if (r) r.follower = { servoId: f.servoId, present: f.present, parked: f.parked, fault: f.fault };
    }
    return results;
}

async function applyJointSpeedIfChanged(servo, jointIndex, speed) {
    if (!jointSettingsCache[jointIndex]) jointSettingsCache[jointIndex] = {};
    if (jointSettingsCache[jointIndex].speed === speed) return false;
    await servo.setSpeed(speed);
    jointSettingsCache[jointIndex].speed = speed;
    return true;
}

async function applyJointAccelerationIfChanged(servo, jointIndex, acc) {
    if (!jointSettingsCache[jointIndex]) jointSettingsCache[jointIndex] = {};
    if (jointSettingsCache[jointIndex].acceleration === acc) return false;
    await servo.setAcceleration(acc);
    jointSettingsCache[jointIndex].acceleration = acc;
    return true;
}

// ===== Bus Command Handler =====
async function handleBusCommand(clientId, data) {
    const command   = data.command;
    const requestId = data.requestId;

    const reply = (payload) => sendResponse(clientId, requestId, payload);

    const requireEndTool = () => {
        if (activeToolKind === 'st3215') {
            throw new Error(`The fitted end tool is the ST3215 gripper (ID ${ST3215_TOOL_ID}); this command is only for the ESP32 end tool`);
        }
        if (!endTool) throw new Error('End tool controller is not initialized');
        return endTool;
    };

    // ST3215 gripper fitted instead of the ESP32: it answers the hobby-servo commands.
    if (activeToolKind === 'st3215' && st3215Tool && ST3215_GRIPPER_COMMANDS[command]) {
        await handleSt3215GripperCommand(command, data, reply);
        return;
    }

    switch (command) {

        case 'rescanServos': {
            const now = Date.now();
            if (now - lastRescanTime < RESCAN_MIN_INTERVAL_MS) {
                reply({ type: 'error', message: 'Rescan rate limited — wait ' + Math.ceil((RESCAN_MIN_INTERVAL_MS - (now - lastRescanTime)) / 1000) + ' s' });
                return;
            }
            lastRescanTime = now;
            log('[SCAN] Rescanning all servos...');
            try {
                const results = await rescanServos();
                refreshDataRoutingControllers();
                rebuildJointConfigsCache();
                const found = results.filter(r => r.available).map(r => r.joint).join(',') || 'none';
                const lost  = results.filter(r => !r.available).map(r => r.joint).join(',') || 'none';
                log(`[SCAN] Rescan complete — available=${found} unavailable=${lost}`);
                reply({ type: 'servoRescan', joints: results });
            } catch (error) {
                log('[SCAN] Rescan failed: ' + error.message, true);
                reply({ type: 'error', message: 'Failed to rescan servos: ' + error.message });
            }
            break;
        }

        case 'moveJointsBatch': {
            // One waypoint of a server-side linear path: every joint's goal
            // written back to back in a single bus slot. Unlike moveJoint this
            // skips the per-joint status read-back and per-joint quiet gaps -
            // the bus tick keeps polling status between waypoints - so all
            // joints get their goals together and the tool tip stays on the
            // planned line instead of joints updating one at a time.
            //
            // Each joint's speed is worked out HERE from the distance to the
            // goal last written to it and the real time since the previous
            // delivery. The bus can skip waypoints (only the newest pending one
            // is kept), and the speed the server attached assumed a one-step
            // move. Batches from servers that do not send `seq` (older builds)
            // fall back to the speed in the message.
            const batchStart = Date.now();
            const moves = Array.isArray(data.moves) ? data.moves : [];
            const paced = typeof data.seq === 'number';
            if (paced && data.first) {
                linearBatch.lastGoal = [];
                (Array.isArray(data.prevAngles) ? data.prevAngles : []).forEach((v, i) => { linearBatch.lastGoal[i + 1] = v; });
                linearBatch.lastAt = batchStart - (data.dtMs || 33);
                linearBatch.lastSeq = 0; linearBatch.delivered = 0; linearBatch.skipped = 0;
                linearBatch.failures = 0; linearBatch.sumMs = 0; linearBatch.maxMs = 0;
            }
            if (paced) {
                if (data.seq > linearBatch.lastSeq + 1) linearBatch.skipped += data.seq - linearBatch.lastSeq - 1;
                linearBatch.lastSeq = data.seq;
            }
            // Time the servos have to reach this goal: the planned step time,
            // or longer if this waypoint was delivered late.
            const dtEff = Math.max(data.dtMs || 33, batchStart - linearBatch.lastAt);
            linearBatch.lastAt = batchStart;
            for (const m of moves) {
                const jointIndex = m.joint - 1;
                if (jointIndex < 0 || jointIndex >= servos.length) continue;
                const servo = await resolveServoForJoint(jointIndex, m.joint);
                if (!servo) continue;
                let moveSpeed;
                if (paced) {
                    const from = (typeof linearBatch.lastGoal[m.joint] === 'number') ? linearBatch.lastGoal[m.joint] : m.angle;
                    moveSpeed = linearTiming.jointSpeedStepsPerSec(m.angle - from, dtEff, LINEAR_SPEED_MARGIN);
                } else {
                    moveSpeed = (typeof m.speed === 'number' && !isNaN(m.speed) && m.speed >= 0) ? m.speed : 1500;
                }
                try {
                    if (!servoTorqueEnabled[jointIndex]) {
                        await servo.startServo();
                        servoTorqueEnabled[jointIndex] = true;
                        cachedTorqueEnabled = null;
                    }
                    await servo.moveToAngle(m.angle, moveSpeed);
                    linearBatch.lastGoal[m.joint] = m.angle;
                    diag.busMovesCompleted++;
                } catch (error) {
                    linearBatch.failures++;
                    log(`[LINEAR] joint=${m.joint} FAILED: ${formatCommandError(error)}`, true);
                    reply({ type: 'error', message: `Failed to move joint ${m.joint}: ${formatCommandError(error)}`, servoFault: !!(error && error.isOverload), joint: m.joint });
                }
            }
            const batchMs = Date.now() - batchStart;
            linearBatch.delivered++; linearBatch.sumMs += batchMs; linearBatch.maxMs = Math.max(linearBatch.maxMs, batchMs);

            if (paced && data.final) {
                await settleLinearPath(moves);
                log(`[LINEAR] path done: ${linearBatch.delivered} of ${data.total || '?'} waypoints delivered, ${linearBatch.skipped} skipped by the bus, ` +
                    `batch avg ${linearBatch.delivered ? Math.round(linearBatch.sumMs / linearBatch.delivered) : 0} ms / max ${linearBatch.maxMs} ms, ${linearBatch.failures} write failures`);
            }
            return;
        }

        case 'moveJoint': {
            const jointIndex = data.joint - 1;
            const angle      = data.angle;
            const moveSpeed  = (typeof data.speed === 'number' && !isNaN(data.speed) && data.speed >= 0) ? data.speed : 1500;

            log(`[MOVE] joint=${data.joint} angle=${angle} speed=${moveSpeed} torqueTracked=${servoTorqueEnabled[jointIndex]} servoSlot=${servos[jointIndex] !== null ? 'present' : 'null'}`);

            if (jointIndex < 0 || jointIndex >= servos.length) {
                log(`[MOVE] joint=${data.joint} REJECTED: invalid joint number`, true);
                reply({ type: 'error', message: `Invalid joint number: ${data.joint}` });
                return;
            }
            const servo = await resolveServoForJoint(jointIndex, data.joint);
            if (!servo) {
                log(`[MOVE] joint=${data.joint} REJECTED: servo not available`, true);
                reply({ type: 'error', message: `Servo ${data.joint} is not available` });
                return;
            }
            const moveStart = Date.now();
            try {
                if (!servoTorqueEnabled[jointIndex]) {
                    log(`[TORQUE] joint=${data.joint}: re-enabling torque before move`);
                    // startServo() catches internally and returns bool — never throws.
                    // Ack loss is treated as "assumed received"; poll will correct if not.
                    const torqueOk = await servo.startServo();
                    log(`[TORQUE] joint=${data.joint}: startServo ${torqueOk ? 'OK' : 'ack lost — assuming received'}`);
                    servoTorqueEnabled[jointIndex] = true;
                    // This just turned ONE joint's torque back on outside of
                    // setTorqueAll, so the "all torque off" cache is now wrong.
                    // Invalidate it (rather than guessing true/false) so the
                    // next setTorqueAll call can't short-circuit as a no-op
                    // and skip actually writing to the servos — that's exactly
                    // what let a torque-off request silently do nothing after
                    // a home/move re-enabled torque on individual joints.
                    cachedTorqueEnabled = null;
                }
                await servo.moveToAngle(angle, moveSpeed);
                diag.busMovesCompleted++;
                await refreshSingleJointStatusFromBus(jointIndex);
                postStatusToMain();
                log(`[MOVE] joint=${data.joint} OK (${Date.now() - moveStart}ms)`);
                reply({ type: 'success', message: `Servo ${data.joint} moving to ${angle}° at ${moveSpeed} step/s` });
            } catch (error) {
                log(`[MOVE] joint=${data.joint} FAILED after ${Date.now() - moveStart}ms: ${formatCommandError(error)}`, true);
                reply({ type: 'error', message: `Failed to move joint ${data.joint}: ${formatCommandError(error)}`, servoFault: !!(error && error.isOverload), joint: data.joint });
            }
            break;
        }

        case 'stopJoint': {
            const idx = data.joint - 1;
            if (idx < 0 || idx >= servos.length) { reply({ type: 'error', message: `Invalid joint number: ${data.joint}` }); return; }
            const sv = servos[idx];
            if (!sv) { reply({ type: 'error', message: `Servo ${data.joint} is not available` }); return; }
            try {
                log(`[TORQUE] joint=${data.joint}: stopJoint — disabling torque`);
                const stopped = await sv.stopServo();
                if (stopped) {
                    servoTorqueEnabled[idx] = false;
                    cachedTorqueEnabled = null; // see matching comment in the moveJoint handler
                    log(`[TORQUE] joint=${data.joint}: torque disabled`);
                    reply({ type: 'success', message: `Servo ${data.joint} stopped` });
                } else {
                    log(`[TORQUE] joint=${data.joint}: stopServo returned false`, true);
                    reply({ type: 'error', message: `Could not disable torque on joint ${data.joint}`, joint: data.joint });
                }
            } catch (error) {
                reply({ type: 'error', message: `Failed to stop joint ${data.joint}: ${formatCommandError(error)}`, joint: data.joint });
            }
            break;
        }

        case 'stopAll':
        case 'stopAllJoints': {
            log(`[TORQUE] ${command}: disabling torque on all joints`);
            try {
                const failed = [];
                for (let i = 0; i < servos.length; i++) {
                    if (servos[i] !== null) {
                        const ok = await servos[i].stopServo();
                        if (ok) { servoTorqueEnabled[i] = false; } else { failed.push(i + 1); }
                    } else {
                        // Disconnected servo isn't holding torque either way —
                        // don't leave a stale `true` here (see setTorqueAll).
                        servoTorqueEnabled[i] = false;
                    }
                }
                // This bypasses setTorqueAll, so its cache can no longer be
                // trusted (see matching comment in the moveJoint handler) —
                // invalidate rather than assume, since some writes may have
                // failed above.
                cachedTorqueEnabled = null;
                if (failed.length === 0) {
                    reply({ type: 'success', message: 'All servos stopped' });
                } else {
                    reply({ type: 'error', message: 'Could not disable torque on joint(s): ' + failed.join(', ') });
                }
            } catch (error) {
                reply({ type: 'error', message: `Failed to stop all servos: ${formatCommandError(error)}` });
            }
            break;
        }

        case 'setServo':
        case 'setServoAngle': {
            const idx = data.joint - 1;
            if (idx < 0 || idx >= servos.length) { reply({ type: 'error', message: `Invalid joint number: ${data.joint}` }); return; }
            const sv = servos[idx];
            if (!sv) { reply({ type: 'error', message: `Servo ${data.joint} is not available` }); return; }
            try {
                await sv.moveToAngle(data.angle);
                reply({ type: 'success', message: `Servo ${data.joint} set to ${data.angle}°` });
            } catch (error) {
                reply({ type: 'error', message: `Failed to set servo angle: ${error.message}` });
            }
            break;
        }

        case 'setSpeed': {
            const idx = data.joint - 1;
            if (idx < 0 || idx >= servos.length) { reply({ type: 'error', message: `Invalid joint number: ${data.joint}` }); return; }
            const sv = servos[idx];
            if (!sv) { reply({ type: 'error', message: `Servo ${data.joint} is not available` }); return; }
            try {
                const changed = await applyJointSpeedIfChanged(sv, idx, data.speed);
                reply({ type: 'success', message: changed ? `Servo ${data.joint} speed set to ${data.speed}` : `Servo ${data.joint} speed already ${data.speed}` });
            } catch (error) {
                reply({ type: 'error', message: `Failed to set speed on joint ${data.joint}: ${formatCommandError(error)}`, servoFault: !!(error && error.isOverload), joint: data.joint });
            }
            break;
        }

        case 'setSpeedAll': {
            try {
                for (let i = 0; i < servos.length; i++) {
                    if (servos[i] !== null) await applyJointSpeedIfChanged(servos[i], i, data.speed);
                }
                reply({ type: 'success', message: `All servos speed set to ${data.speed}` });
            } catch (error) {
                reply({ type: 'error', message: `Failed to set servo speeds: ${error.message}` });
            }
            break;
        }

        case 'setTorqueAll': {
            const torqueEnabled = data.enabled !== false;
            log(`[TORQUE] setTorqueAll enabled=${torqueEnabled}`);
            try {
                if (cachedTorqueEnabled === torqueEnabled) {
                    log(`[TORQUE] setTorqueAll: already ${torqueEnabled ? 'enabled' : 'disabled'}, no-op`);
                    // Still self-heal servoTorqueEnabled[] in case a joint was
                    // momentarily disconnected during a previous call and its
                    // flag never got cleared (see below) — a stale `true` here
                    // keeps the watchdog heartbeat re-enabling torque bus-wide
                    // even though cachedTorqueEnabled correctly says off.
                    for (let i = 0; i < servos.length; i++) servoTorqueEnabled[i] = torqueEnabled;
                    reply({ type: 'success', message: `All servos torque already ${torqueEnabled ? 'enabled' : 'disabled'}` });
                    return;
                }
                for (let i = 0; i < servos.length; i++) {
                    if (servos[i] !== null) {
                        if (torqueEnabled) await servos[i].startServo(); else await servos[i].stopServo();
                    }
                    // Set regardless of connection state: a disconnected servo
                    // isn't holding torque, and leaving a stale `true` here for
                    // a momentarily-null joint would keep servoTorqueEnabled.some(Boolean)
                    // true forever, causing the watchdog heartbeat broadcast to
                    // keep re-enabling torque on every other servo on the bus.
                    servoTorqueEnabled[i] = torqueEnabled;
                }
                cachedTorqueEnabled = torqueEnabled;
                reply({ type: 'success', message: `All servos torque ${torqueEnabled ? 'enabled' : 'disabled'}` });
            } catch (error) {
                reply({ type: 'error', message: `Failed to set torque: ${error.message}` });
            }
            break;
        }

        case 'setAcceleration': {
            const idx = data.joint - 1;
            if (idx < 0 || idx >= servos.length) { reply({ type: 'error', message: `Invalid joint number: ${data.joint}` }); return; }
            const sv = servos[idx];
            if (!sv) { reply({ type: 'error', message: `Servo ${data.joint} is not available` }); return; }
            try {
                const changed = await applyJointAccelerationIfChanged(sv, idx, data.acceleration);
                reply({ type: 'success', message: changed ? `Servo ${data.joint} acceleration set to ${data.acceleration}` : `Servo ${data.joint} acceleration already ${data.acceleration}` });
            } catch (error) {
                reply({ type: 'error', message: `Failed to set acceleration: ${error.message}` });
            }
            break;
        }

        // ===== Trainee zero trims (software only, no password) =====
        case 'setJointZeroTrim': {
            // Makes the joint's CURRENT physical position read as 0° - the
            // student lines the joint up with its alignment mark first. No
            // movement and no servo EEPROM write; undone by resetJointZeroTrim.
            const idx = data.joint - 1;
            if (idx < 0 || idx >= servos.length) { reply({ type: 'error', message: `Invalid joint number: ${data.joint}` }); return; }
            const sv = servos[idx];
            if (!sv) { reply({ type: 'error', message: `Servo ${data.joint} is not available` }); return; }
            try {
                const rawPosition = await sv.getPosition();
                if (rawPosition < 0) { reply({ type: 'error', message: `Failed to read current position for joint ${data.joint}` }); return; }
                const trimSteps = rawPosition - RobotArm.CENTER_POSITION;
                if (Math.abs(trimSteps) > MAX_ZERO_TRIM_STEPS) {
                    reply({ type: 'error', message: `Joint ${data.joint} is ${zeroTrimStepsToDegrees(trimSteps)}° from its factory zero - more than the ${MAX_ZERO_TRIM_DEGREES}° a trainee trim allows. Check the joint is really at its alignment mark; a bigger error needs a teacher to check the servo's assembly.` });
                    return;
                }
                const saved = applyJointZeroTrim(idx, trimSteps);
                log(`[ZERO TRIM] Joint ${data.joint}: trim ${trimSteps} steps (${zeroTrimStepsToDegrees(trimSteps)}°)${saved ? '' : ' - WARNING: not saved to disk'}`);
                reply({
                    type: saved ? 'success' : 'error',
                    message: saved
                        ? `Joint ${data.joint} zero trim set to ${zeroTrimStepsToDegrees(trimSteps)}° - its current position now reads 0°`
                        : `Joint ${data.joint} zero trim set for this session only - it could not be saved and will be lost when the server restarts. Check server logs.`,
                    joint: data.joint,
                    zeroTrimDegrees: zeroTrimStepsToDegrees(trimSteps)
                });
            } catch (error) {
                reply({ type: 'error', message: `Failed to set zero trim: ${error.message}` });
            }
            break;
        }

        case 'resetJointZeroTrim': {
            // data.joint = 1-6, or 'all'. Restores the servo's own calibration.
            const indexes = data.joint === 'all'
                ? jointZeroTrimSteps.map((_, i) => i)
                : [data.joint - 1];
            if (indexes.some(i => !(i >= 0 && i < JOINT_COUNT))) { reply({ type: 'error', message: `Invalid joint number: ${data.joint}` }); return; }
            let saved = true;
            for (const i of indexes) saved = applyJointZeroTrim(i, 0) && saved;
            const which = data.joint === 'all' ? 'All joints' : `Joint ${data.joint}`;
            log(`[ZERO TRIM] ${which}: trim reset to 0${saved ? '' : ' - WARNING: not saved to disk'}`);
            reply({
                type: saved ? 'success' : 'error',
                message: saved
                    ? `${which} zero trim reset - using the servo's own calibration again`
                    : `${which} zero trim reset for this session, but could not be saved - an old trim may return when the server restarts. Check server logs.`
            });
            break;
        }

        // ===== Commissioning (EEPROM) Commands =====
        case 'readServoEeprom': {
            const idx = data.joint - 1;
            if (idx < 0 || idx >= servos.length) { reply({ type: 'error', message: `Invalid joint number: ${data.joint}` }); return; }
            const sv = servos[idx];
            if (!sv) { reply({ type: 'error', message: `Servo ${data.joint} is not available` }); return; }
            try {
                const profile = await sv.readEepromProfile();
                reply({ type: 'servoEeprom', joint: data.joint, profile });
            } catch (error) {
                reply({ type: 'error', message: `Failed to read servo ${data.joint} EEPROM: ${error.message}` });
            }
            break;
        }

        case 'readServoEepromRaw': {
            // Full raw EEPROM + SRAM blocks for the Calibration page — decoded
            // against the STS3215 memory table client-side, not the small
            // known-field subset readServoEeprom() above returns. Two separate
            // reads since the ranges aren't contiguous on the servo's own map.
            const target = calibrationServoFor(data);
            if (target.error) { reply({ type: 'error', message: target.error }); return; }
            const sv = target.sv;
            try {
                const eepromBytes = await sv.readData(0, 40);  // addresses 0x00-0x27
                const sramBytes   = await sv.readData(40, 31); // addresses 0x28-0x45 (live/runtime state)
                reply({ type: 'servoEepromRaw', joint: data.joint, motor: target.isFollower ? 2 : 1, eepromBytes: Array.from(eepromBytes), sramBytes: Array.from(sramBytes) });
            } catch (error) {
                reply({ type: 'error', message: `Failed to read ${target.label} registers: ${error.message}` });
            }
            break;
        }

        case 'writeServoEepromRaw': {
            // Single-register raw write from the Calibration page. The write
            // password itself is checked in server.js before this ever reaches
            // the worker; here we only validate the address/range, since those
            // are hardware-safety concerns rather than an authorization concern.
            const target = calibrationServoFor(data);
            if (target.error) { reply({ type: 'error', message: target.error }); return; }
            const sv = target.sv;

            const address = data.address;
            const range = EEPROM_WRITE_RANGES[address];
            if (EEPROM_WRITE_BLOCKED_ADDRESSES.has(address) || !range) {
                reply({ type: 'error', message: `Address 0x${Number(address || 0).toString(16)} is not writable from the Calibration page` });
                return;
            }
            // Driving the second motor to a goal on its own would make it
            // fight the main servo on the same shaft.
            if (target.isFollower && address === 42) {
                reply({ type: 'error', message: `The second motor can't be sent to a position on its own - it would fight ID ${SERVO_IDS[data.joint - 1]}` });
                return;
            }
            const rawValue = data.rawValue;
            if (typeof rawValue !== 'number' || !Number.isFinite(rawValue) || rawValue < range.min || rawValue > range.max) {
                reply({ type: 'error', message: `Value out of range (${range.min}-${range.max})` });
                return;
            }

            try {
                const bytesToWrite = range.bytes === 2
                    ? [rawValue & 0xFF, (rawValue >> 8) & 0xFF]
                    : [rawValue & 0xFF];
                await sv.writeData(0x37, [0]); // unlock EEPROM
                await new Promise(r => setTimeout(r, 25));
                await sv.writeData(address, bytesToWrite);
                // Longer settle than the 40ms used elsewhere (e.g. writePIDValues) —
                // this page immediately reads the register back to confirm the write
                // took effect, so it needs the EEPROM write to have fully committed
                // first, not just enough time for the next unrelated bus command.
                await new Promise(r => setTimeout(r, 100));
                log(`[CALIBRATION] ${target.label} wrote raw EEPROM address 0x${address.toString(16)} = ${rawValue}`);
                reply({ type: 'success', message: `Wrote ${rawValue} to address 0x${address.toString(16)} on ${target.label}` });
            } catch (error) {
                reply({ type: 'error', message: `Failed to write EEPROM: ${error.message}` });
            }
            break;
        }

        case 'nudgePositionCorrection': {
            // Calibration page zero nudge (EEPROM 0x1F, Position Correction),
            // then the joint goes to its centre (2048) so the new zero shows.
            // Joint 2 with its second motor is always nudged as a pair,
            // whichever motor is selected: both zeros move together (ID 7's
            // mirrored), and both motors drive the move to centre.
            const target = calibrationServoFor(data);
            if (target.error) { reply({ type: 'error', message: target.error }); return; }
            const steps = Math.round(Number(data.steps));
            if (!Number.isFinite(steps) || steps === 0 || Math.abs(steps) > 2047) {
                reply({ type: 'error', message: 'steps must be a whole number from -2047 to 2047, not 0' });
                return;
            }
            const idx = data.joint - 1;
            const cfg = JOINT_FOLLOWERS[idx];
            const f   = cfg ? followerServos[idx] : null;
            const leader = servos[idx];
            const clamp = v => Math.max(-2047, Math.min(2047, v));
            try {
                if (cfg && f && leader) {
                    quietParkFollower(idx, 'being calibrated');
                    await f.setTorqueLimit(0); // limp while the two zeros shift
                    const lBefore = await readPositionCorrection(leader);
                    const lAfter = clamp(lBefore + steps);
                    await writePositionCorrection(leader, lAfter);
                    const fBefore = await readPositionCorrection(f);
                    const fAfter = clamp(fBefore + cfg.direction * (lAfter - lBefore));
                    await writePositionCorrection(f, fAfter);
                    await new Promise(r => setTimeout(r, 200));
                    await holdFollowerWhereItIs(idx);
                    // Both to centre together, so ID 2 never lifts the arm alone.
                    await writeGoalSteps(leader, 2048);
                    await writeGoalSteps(f, followerStepsFor(idx, 2048));
                    await waitUntilStill(leader, 5000);
                    await setupFollowers();
                    log(`[CALIBRATION] joint ${data.joint} pair nudge: ID ${SERVO_IDS[idx]} ${lBefore} -> ${lAfter}, ID ${cfg.id} ${fBefore} -> ${fAfter}`);
                    reply({ type: 'success', positionCorrection: target.isFollower ? fAfter : lAfter,
                        message: `Joint ${data.joint} (both motors): Position Correction ID ${SERVO_IDS[idx]} ${lBefore} -> ${lAfter}, ` +
                            `ID ${cfg.id} ${fBefore} -> ${fAfter}, moved to centre.${followerPairNote(idx)}` });
                    return;
                }

                // A single servo.
                const sv = target.sv;
                const before = await readPositionCorrection(sv);
                const after = clamp(before + steps);
                await writePositionCorrection(sv, after);
                // A second motor whose main servo is missing is left where it is.
                if (!target.isFollower) await writeGoalSteps(sv, 2048);
                log(`[CALIBRATION] ${target.label} Position Correction ${before} -> ${after}`);
                reply({ type: 'success', positionCorrection: after,
                    message: `${target.label}: Position Correction ${before} -> ${after} steps${target.isFollower ? '' : ', moved to centre'}.` });
            } catch (error) {
                if (cfg && f && followerStateFor(idx).parked) {
                    followerStateFor(idx).fault = `calibration nudge failed (${error.message}) - press Rescan servos`;
                    try { await f.setTorqueLimit(0); } catch (_) {}
                    rebuildJointConfigsCache();
                }
                reply({ type: 'error', message: `Failed to nudge ${target.label}: ${error.message}` });
            }
            break;
        }

        case 'setServoCentreHere': {
            // Calibration page "Set current position as 0°": the servo's own
            // centre calibration (128 to the torque switch) makes where it is
            // now read 2048, i.e. 0°. Each servo is limp for the moment that
            // takes, then holds its new reading so it doesn't jump.
            // Joint 2 with its second motor is always done as a pair,
            // whichever motor is selected: ID 2 is centred while ID 7 holds
            // the arm, then ID 7 while ID 2 holds it, so the joint can't drop
            // and the two end up in line by definition.
            const target = calibrationServoFor(data);
            if (target.error) { reply({ type: 'error', message: target.error }); return; }
            const idx = data.joint - 1;
            const cfg = JOINT_FOLLOWERS[idx];
            const f   = cfg ? followerServos[idx] : null;
            const leader = servos[idx];
            const torqueOn = !!servoTorqueEnabled[idx];
            const trimNote = jointZeroTrimSteps[idx]
                ? ` A trainee zero trim is active on joint ${data.joint}, so it will not read exactly 0° until that is reset.` : '';
            try {
                if (cfg && f && leader) {
                    quietParkFollower(idx, 'being calibrated');
                    await holdFollowerWhereItIs(idx);
                    const l  = await centreServoHere(leader, torqueOn);
                    const fr = await centreServoHere(f, torqueOn);
                    await setupFollowers();
                    log(`[CALIBRATION] joint ${data.joint} pair centred here: ID ${SERVO_IDS[idx]} ${l.before} -> ${l.after}, ID ${cfg.id} ${fr.before} -> ${fr.after}`);
                    reply({ type: 'success',
                        message: `Joint ${data.joint} (both motors) now reads 0° here: ID ${SERVO_IDS[idx]} ${l.before} -> ${l.after}, ` +
                            `ID ${cfg.id} ${fr.before} -> ${fr.after} (0° = 2048).${followerPairNote(idx)}${trimNote}` });
                    return;
                }
                const r = await centreServoHere(target.sv, target.isFollower ? false : torqueOn);
                const correction = await readPositionCorrection(target.sv);
                log(`[CALIBRATION] ${target.label} centred here: position ${r.before} -> ${r.after}, Position Correction now ${correction}`);
                reply({ type: 'success', before: r.before, after: r.after, positionCorrection: correction,
                    message: `${target.label} now reads ${r.after} (0° = 2048); Position Correction ${correction}.${trimNote}` });
            } catch (error) {
                if (cfg && f && followerStateFor(idx).parked) {
                    followerStateFor(idx).fault = `set 0° failed (${error.message}) - press Rescan servos`;
                    rebuildJointConfigsCache();
                }
                reply({ type: 'error', message: `Failed to set ${target.label} centre: ${error.message}` +
                    (error.leftLimp ? ' - the motor has been left limp; check its connection, then press Rescan servos' : '') });
            }
            break;
        }

        case 'readEndToolRegisters': {
            // Whole 64-byte register array of the ESP32 end tool (ID 64) for
            // the Calibration page, decoded client-side against
            // endToolMemoryTable.js. The firmware caps a READ at 8 bytes, so
            // it's fetched in chunks; addresses it doesn't implement read 0.
            let tool;
            try { tool = requireEndTool(); }
            catch (e) { reply({ type: 'error', message: e.message }); return; }
            try {
                const bytes = [];
                for (let addr = 0; addr < END_TOOL_REGISTER_COUNT; addr += END_TOOL_READ_CHUNK_BYTES) {
                    const chunk = await tool.readData(addr, END_TOOL_READ_CHUNK_BYTES);
                    for (let i = 0; i < END_TOOL_READ_CHUNK_BYTES; i++) bytes.push(chunk[i] || 0);
                }
                reply({ type: 'endToolRegisters', bytes });
            } catch (error) {
                reply({ type: 'error', message: `Failed to read end tool registers: ${error.message}` });
            }
            break;
        }

        case 'writeEndToolRegister': {
            // Single-register raw write to the end tool from the Calibration
            // page. Password is checked in server.js (EEPROM_WRITE_COMMANDS);
            // here only the address/range is validated.
            let tool;
            try { tool = requireEndTool(); }
            catch (e) { reply({ type: 'error', message: e.message }); return; }

            const address = data.address;
            const range = END_TOOL_WRITE_RANGES[address];
            if (!range) {
                reply({ type: 'error', message: `End tool address ${Number(address || 0)} is not writable from the Calibration page` });
                return;
            }
            const rawValue = data.rawValue;
            if (typeof rawValue !== 'number' || !Number.isFinite(rawValue) || rawValue < range.min || rawValue > range.max) {
                reply({ type: 'error', message: `Value out of range (${range.min}-${range.max})` });
                return;
            }

            try {
                const bytesToWrite = range.bytes === 2
                    ? [rawValue & 0xFF, (rawValue >> 8) & 0xFF]
                    : [rawValue & 0xFF];
                await tool.writeData(address, bytesToWrite);
                // Give the firmware time to apply the write (and, for Tool
                // type ID, commit it to its EEPROM) before the page reads back.
                await new Promise(r => setTimeout(r, 100));
                log(`[CALIBRATION] End tool wrote register ${address} = ${rawValue}`);
                reply({ type: 'success', message: `Wrote ${rawValue} to end tool register ${address}` });
            } catch (error) {
                reply({ type: 'error', message: `Failed to write end tool register: ${error.message}` });
            }
            break;
        }

        case 'writeServoEeprom': {
            // Writes only the fields present in data.values, directly to the
            // servo's own EEPROM — persists there on hardware, no separate
            // config file to keep in sync.
            const idx = data.joint - 1;
            if (idx < 0 || idx >= servos.length) { reply({ type: 'error', message: `Invalid joint number: ${data.joint}` }); return; }
            const sv = servos[idx];
            if (!sv) { reply({ type: 'error', message: `Servo ${data.joint} is not available` }); return; }
            const jointId = String(data.joint);
            const values = data.values || {};
            const applied = [];
            const errors = [];
            try {
                if (values.p !== undefined || values.d !== undefined || values.i !== undefined || values.minStartupForce !== undefined) {
                    const current = await sv.readPIDValues();
                    const p = values.p ?? current.p, d = values.d ?? current.d,
                          i = values.i ?? current.i, minStartupForce = values.minStartupForce ?? current.minStartupForce;
                    await sv.writePIDValues(p, d, i, minStartupForce);
                    applied.push('pid');
                    log(`[COMMISSION] J${jointId} PID written: P=${p} D=${d} I=${i} MinStartup=${minStartupForce}`);
                }
                if (values.overloadTorque !== undefined || values.protTorque !== undefined || values.protTimeMs !== undefined) {
                    const current = await sv.readOverloadProtection();
                    const overloadTorque = values.overloadTorque ?? current.overloadTorque,
                          protTorque     = values.protTorque ?? current.protTorque,
                          protTimeMs     = values.protTimeMs ?? current.protTimeMs;
                    await sv.writeOverloadProtection(overloadTorque, protTorque, protTimeMs);
                    applied.push('overloadProtection');
                    log(`[COMMISSION] J${jointId} overload protection written: OverloadTorque=${overloadTorque}% ProtTorque=${protTorque}% ProtTime=${protTimeMs}ms`);
                }
                if (values.minAngleDeg !== undefined && values.maxAngleDeg !== undefined) {
                    await sv.writeAngleLimits(values.minAngleDeg, values.maxAngleDeg);
                    applied.push('angleLimits');
                    log(`[COMMISSION] J${jointId} angle limits written: ${values.minAngleDeg}° to ${values.maxAngleDeg}°`);
                }
                if (values.maxTorque !== undefined) {
                    await sv.writeMaxTorque(values.maxTorque);
                    applied.push('maxTorque');
                    log(`[COMMISSION] J${jointId} max torque written: ${values.maxTorque}%`);
                }
                if (applied.length === 0) {
                    reply({ type: 'error', message: 'No recognized fields in values' });
                    return;
                }
                reply({ type: 'success', message: `Joint ${data.joint} EEPROM updated (${applied.join(', ')})`, applied });
            } catch (error) {
                reply({ type: 'error', message: `Failed to write servo ${data.joint} EEPROM: ${error.message}`, applied });
            }
            break;
        }

        // ===== End Tool Commands =====
        case 'toolPing': {
            try { reply({ type: 'toolPing', ok: await requireEndTool().pingTool() }); }
            catch (e) { reply({ type: 'error', message: 'Failed to ping tool: ' + e.message }); }
            break;
        }
        case 'toolGetIdentity': {
            // The server probes this every few seconds to learn which tool is
            // fitted. Ask the kind that answered last first, so the usual case
            // costs one quick reply instead of a timeout from the other.
            const tryEsp32 = async () => {
                if (!endTool) return null;
                try {
                    const identity = await endTool.getToolIdentity();
                    return { type: 'toolIdentity', kind: 'esp32', ...identity };
                } catch (e) { return { error: e }; }
            };
            const trySt3215 = async () => {
                try {
                    if (!(await detectSt3215Tool())) return null;
                } catch (e) { return { error: e }; }
                return { type: 'toolIdentity', kind: 'st3215', id: ST3215_TOOL_ID, protocolVersion: null,
                         firmwareMajor: null, firmwareMinor: null, toolTypeId: ST3215_TOOL_TYPE };
            };
            const order = activeToolKind === 'st3215' ? [trySt3215, tryEsp32] : [tryEsp32, trySt3215];
            let firstError = null;
            for (const attempt of order) {
                const result = await attempt();
                if (result && result.type === 'toolIdentity') {
                    activeToolKind = result.kind;
                    reply(result);
                    return;
                }
                if (result && result.error && !firstError) firstError = result.error;
            }
            activeToolKind = null;
            reply({ type: 'error', message: 'Failed to read tool identity: ' + (firstError ? firstError.message : 'no end tool answered') });
            break;
        }
        case 'toolGetStatus': {
            try { reply({ type: 'toolStatus', ...await requireEndTool().getToolStatus() }); }
            catch (e) { reply({ type: 'error', message: 'Failed to read tool status: ' + e.message }); }
            break;
        }
        case 'toolSetPwm': {
            try {
                await requireEndTool().setPwmOutputs(
                    Number.isFinite(data.pwm1Duty) ? data.pwm1Duty : 0,
                    Number.isFinite(data.pwm2Duty) ? data.pwm2Duty : 0,
                    data.enable1 !== false, data.enable2 !== false);
                reply({ type: 'success', message: 'Tool PWM outputs updated' });
            } catch (e) { reply({ type: 'error', message: 'Failed to set tool PWM: ' + e.message }); }
            break;
        }
        case 'toolGetPwmState': {
            try { reply({ type: 'toolPwmState', ...await requireEndTool().getPwmState() }); }
            catch (e) { reply({ type: 'error', message: 'Failed to read tool PWM state: ' + e.message }); }
            break;
        }
        case 'toolReadCurrents': {
            try { reply({ type: 'toolCurrents', ...await requireEndTool().readPwmCurrents() }); }
            catch (e) { reply({ type: 'error', message: 'Failed to read tool currents: ' + e.message }); }
            break;
        }
        case 'toolReadAdc': {
            try { reply({ type: 'toolAdc', ...await requireEndTool().readAdcData() }); }
            catch (e) { reply({ type: 'error', message: 'Failed to read tool ADC data: ' + e.message }); }
            break;
        }
        case 'toolSetServoEnabled': {
            try {
                await requireEndTool().setHobbyServoEnabled(data.enabled !== false);
                reply({ type: 'success', message: `Tool hobby servo ${data.enabled !== false ? 'enabled' : 'disabled'}` });
            } catch (e) { reply({ type: 'error', message: 'Failed to set tool servo enable: ' + e.message }); }
            break;
        }
        case 'toolSetServoPosition': {
            try {
                await requireEndTool().setHobbyServoPosition(Number.isFinite(data.position) ? data.position : 0);
                reply({ type: 'success', message: `Tool hobby servo position set to ${data.position}` });
            } catch (e) { reply({ type: 'error', message: 'Failed to set tool servo position: ' + e.message }); }
            break;
        }
        case 'toolSetServoAngle': {
            try {
                await requireEndTool().setHobbyServoAngle(Number.isFinite(data.angle) ? data.angle : 0);
                reply({ type: 'success', message: `Tool hobby servo angle set to ${data.angle}` });
            } catch (e) { reply({ type: 'error', message: 'Failed to set tool servo angle: ' + e.message }); }
            break;
        }
        case 'toolSetServoEnabledAndAngle': {
            try {
                const angle = Number.isFinite(data.angle) ? data.angle : 0;
                await requireEndTool().setHobbyServoEnabledAndAngle(angle);
                reply({ type: 'success', message: `Tool hobby servo enabled and set to ${angle}°` });
            } catch (e) { reply({ type: 'error', message: 'Failed to set tool servo enabled+angle: ' + e.message }); }
            break;
        }
        case 'toolGetServoState': {
            try { reply({ type: 'toolServoState', ...await requireEndTool().getHobbyServoState() }); }
            catch (e) { reply({ type: 'error', message: 'Failed to read tool servo state: ' + e.message }); }
            break;
        }
        case 'toolSetServoSlewRate': {
            try {
                const rate = Number.isFinite(data.rate) ? data.rate : 0;
                await requireEndTool().setHobbyServoSlewRate(rate);
                reply({ type: 'success', message: `Tool hobby servo slew rate set to ${rate} steps/tick` });
            } catch (e) { reply({ type: 'error', message: 'Failed to set tool servo slew rate: ' + e.message }); }
            break;
        }
        case 'toolSetServoCurrentLimit': {
            try {
                const limitMa = Number.isFinite(data.limitMa) ? data.limitMa : 0;
                await requireEndTool().setHobbyServoCurrentLimit(limitMa);
                reply({ type: 'success', message: `Tool hobby servo current limit set to ${limitMa} mA` });
            } catch (e) { reply({ type: 'error', message: 'Failed to set tool servo current limit: ' + e.message }); }
            break;
        }
        case 'toolGetServoSlewStatus': {
            try { reply({ type: 'toolServoSlewStatus', ...await requireEndTool().getHobbyServoSlewStatus() }); }
            catch (e) { reply({ type: 'error', message: 'Failed to read tool servo slew status: ' + e.message }); }
            break;
        }
        case 'toolSetWatchdog': {
            try {
                await requireEndTool().setWatchdogTimeout(Number.isFinite(data.timeoutMs) ? data.timeoutMs : 0);
                reply({ type: 'success', message: `Tool watchdog set to ${data.timeoutMs} ms` });
            } catch (e) { reply({ type: 'error', message: 'Failed to set tool watchdog: ' + e.message }); }
            break;
        }
        case 'toolClearFaults': {
            try { await requireEndTool().clearToolFaults(); reply({ type: 'success', message: 'Tool faults cleared' }); }
            catch (e) { reply({ type: 'error', message: 'Failed to clear tool faults: ' + e.message }); }
            break;
        }
        case 'toolReset': {
            try { await requireEndTool().resetTool(); reply({ type: 'success', message: 'Tool reset command sent' }); }
            catch (e) { reply({ type: 'error', message: 'Failed to reset tool: ' + e.message }); }
            break;
        }

        default:
            reply({ type: 'error', message: `Unknown bus command: ${command}` });
    }
}

// ===== Shutdown =====
function abortPendingBusWork() {
    workerShuttingDown = true;
    stopBusTickLoop();
    while (busWriteQueue.length > 0) busWriteQueue.shift().reject(new Error('Worker shutting down'));
    while (writeQueue.length > 0) writeQueue.shift().reject(new Error('Worker shutting down'));
    isWriting = false;
    clearAllServoPendingTransactions();
}

async function closeSerialPort() {
    if (!sharedSerialPort || !sharedSerialPort.isOpen) return;
    await Promise.race([
        new Promise(resolve => sharedSerialPort.close(err => { if (err) log('Serial close error: ' + err.message, true); resolve(); })),
        new Promise(resolve => setTimeout(resolve, 2000))
    ]);
}

async function shutdown() {
    log('Servo worker shutting down...');
    abortPendingBusWork();
    await waitForBusTickToFinish();
    await closeSerialPort();
    log('Servo worker shutdown complete');
    process.exit(0);
}

// ===== Message Handler (Main → Worker) =====
process.on('message', (msg) => {
    if (!msg || !msg.type) return;

    if (msg.type !== 'status') {
        vlog(`[CMD] type=${msg.type}${msg.command ? ' cmd=' + msg.command : ''}${msg.joint !== undefined ? ' joint=' + msg.joint : ''}${msg.angle !== undefined ? ' angle=' + msg.angle : ''} client=${msg.clientId || '-'}`);
    }

    if (msg.type === 'shutdown') {
        shutdown();
        return;
    }

    if (msg.type === 'immediateBusCommand') {
        scheduleImmediateCommand(msg);
        return;
    }

    if (msg.type === 'busCommand') {
        enqueueBusWrite(async () => {
            await handleBusCommand(msg.clientId, msg);
        }, { command: msg.command, joint: msg.joint }).catch((error) => {
            const errMsg = error && error.message ? error.message : String(error);
            if (!errMsg.includes('Superseded')) {
                log('[CMD] Bus command failed (' + msg.command + '): ' + errMsg, true);
            }
            sendResponse(msg.clientId, msg.requestId, { type: 'error', message: errMsg });
        });
        return;
    }
});

// ===== Trainee zero trims (persisted across restarts) =====
// A student zero calibration that never touches servo EEPROM: each joint's
// trim shifts its 0° in software (ServoController.setZeroTrimSteps), so
// resetting the trim to 0 always restores the real calibration exactly.
// Capped so a mis-aligned joint can't be "calibrated" a long way off.
//
// Stored outside the git working tree: the service runs as a restricted root
// while the repo is owned by the deploying user, so a service-written file
// inside the repo would fail to save with EACCES.
const MAX_ZERO_TRIM_DEGREES = 10;
const MAX_ZERO_TRIM_STEPS   = Math.round(MAX_ZERO_TRIM_DEGREES * 2048 / 180);
const ZERO_TRIM_CONFIG_DIR  = process.env.ROBOT_ARM_STATE_DIR || '/var/lib/robot-arm-st3215';
const ZERO_TRIM_CONFIG_PATH = path.join(ZERO_TRIM_CONFIG_DIR, 'trainee-zero-trims.json');

function zeroTrimStepsToDegrees(trimSteps) {
    return Math.round((trimSteps * 180 / 2048) * 100) / 100;
}

function loadJointZeroTrims() {
    if (!fs.existsSync(ZERO_TRIM_CONFIG_PATH)) return;
    let cfg;
    try {
        cfg = JSON.parse(fs.readFileSync(ZERO_TRIM_CONFIG_PATH, 'utf8'));
    } catch (e) {
        log('trainee-zero-trims.json parse error, ignoring: ' + e.message, true);
        return;
    }
    const joints = (cfg && cfg.joints) || {};
    for (let i = 0; i < JOINT_COUNT; i++) {
        const trimSteps = joints[String(i + 1)];
        if (!Number.isFinite(trimSteps) || trimSteps === 0) continue;
        if (Math.abs(trimSteps) > MAX_ZERO_TRIM_STEPS) {
            log(`Joint ${i + 1} trainee zero trim ${trimSteps} is outside ±${MAX_ZERO_TRIM_STEPS} steps, ignoring`, true);
            continue;
        }
        jointZeroTrimSteps[i] = trimSteps;
        if (servos[i]) servos[i].setZeroTrimSteps(trimSteps);
        log(`Joint ${i + 1} trainee zero trim loaded: ${trimSteps} steps (${zeroTrimStepsToDegrees(trimSteps)}°)`);
    }
}

// Applies the trim live, tells clients, and saves every joint's trim.
// Returns false if it could not be saved (the trim still applies until restart).
function applyJointZeroTrim(jointIndex, trimSteps) {
    jointZeroTrimSteps[jointIndex] = trimSteps;
    if (servos[jointIndex]) servos[jointIndex].setZeroTrimSteps(trimSteps);
    rebuildJointConfigsCache();

    const joints = {};
    jointZeroTrimSteps.forEach((steps, i) => { if (steps !== 0) joints[String(i + 1)] = steps; });
    try {
        fs.mkdirSync(ZERO_TRIM_CONFIG_DIR, { recursive: true });
        fs.writeFileSync(ZERO_TRIM_CONFIG_PATH, JSON.stringify({ joints }, null, 2));
        return true;
    } catch (e) {
        log('Failed to save trainee-zero-trims.json: ' + e.message, true);
        return false;
    }
}

// ===== Start =====
// EEPROM values (PID, overload protection, angle limits, max torque) are no
// longer auto-applied at startup — they're configured manually via the
// Commissioning panel or Calibration page and persist on the servo's own
// EEPROM, so there's nothing to reapply here.
log(`Servo worker starting (pid=${process.pid} VERBOSE_LOG=${VERBOSE_LOG} STATUS_POLL_MS=${STATUS_POLL_INTERVAL_MS} MIN_GAP_MS=${MIN_BUS_TICK_GAP_MS} JOINT_GAP_MS=${JOINT_POLL_GAP_MS})`);
initializeServos().then(async () => {
    loadJointZeroTrims();
    rebuildJointConfigsCache();
    await refreshJointStatusCacheFromBus();
    startBusTickLoop();
    process.send({ type: 'ready', jointConfigs: getJointConfigsSnapshot() });
    log('Servo worker ready');
}).catch((error) => {
    log('Servo worker init failed: ' + (error.message || error), true);
    process.send({ type: 'initError', message: error.message || String(error) });
    process.exit(1);
});
