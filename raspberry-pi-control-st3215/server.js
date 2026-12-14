'use strict';
/**
 * Robot Arm WebSocket Server (ST3215 Version)
 *
 * Main thread: WebSocket server, control-session management, instant commands, kinematics.
 * Servo bus: delegated entirely to servoWorker.js (child_process.fork).
 *
 * Usage:  node server.js
 * Env:    SERIAL_PORT, STATUS_POLL_INTERVAL_MS, BUS_DIAGNOSTICS_LOG_INTERVAL_MS,
 *         ROBOT_ARM_DEBUG_LOG
 */

const WebSocket   = require('ws');
const os          = require('os');
const fs          = require('fs');
const path        = require('path');
const crypto      = require('crypto');
const { exec, execFile, fork } = require('child_process');
const { promisify } = require('util');
const { robotKinematics } = require('./kinematicsService');
const linearTiming = require('./linearPathTiming');
const ledController = require('./ledController');
const bluetoothManager = require('./bluetoothManager');
const execFileAsync = promisify(execFile);

// ===== Configuration =====
const PORT             = 8080;
const SERVER_BUILD_ID  = '2026-06-05-worker-thread';
const DEBUG_LOG_FILE   = process.env.ROBOT_ARM_DEBUG_LOG || '';
// Fastest any joint may be asked to move during a linear path (deg/s). Waypoints
// that would need more are given more time; the rest keep the requested speed.
// Set very high to switch the stretching off.
const LINEAR_MAX_JOINT_DEG_PER_SEC = Number(process.env.LINEAR_MAX_JOINT_DEG_PER_SEC) || 110;

// Commands that do not touch the servo bus — handled instantly in main thread.
const INSTANT_SERVER_COMMANDS = {
    getStatus: true,
    getJointConfigs: true,
    getServerDiagnostics: true,
    getControlStatus: true,
    takeControl: true,
    releaseControl: true,
    lockControl: true,
    unlockControl: true,
    verifyPassword: true,
    getPiNetworkInfo: true,
    getPiEthernetSettings: true,
    setPiEthernetSettings: true,
    updatePiServerFromGit: true,
    kinematicsLoadURDF: true,
    getEndTool: true, refreshEndTool: true,
    kinematicsForwardKinematics: true,
    kinematicsForwardKinematicsSteps: true,
    kinematicsForwardKinematicsBatch: true,
    kinematicsInverseKinematics: true,
    kinematicsRefineOrientationWithAccuracy: true,
    kinematicsApplyToolSpin: true,
    kinematicsGetInfo: true,
    executeLinearMove: true,
    abortLinearPath: true,
    // Gamepad page: pair a Bluetooth controller with the Pi (local clients only)
    bluetoothScan: true,
    bluetoothPair: true,
    bluetoothRemove: true
};

// Bus commands that require an active control session.
const BUS_WRITE_COMMANDS = {
    moveJoint: true, moveJointsBatch: true, stopJoint: true, stopAll: true, stopAllJoints: true,
    setServo: true, setServoAngle: true, setSpeed: true, setSpeedAll: true,
    setTorqueAll: true, setAcceleration: true, rescanServos: true,
    readServoEeprom: true, readServoEepromRaw: true, writeServoEeprom: true, writeServoEepromRaw: true,
    setServoCentreHere: true, nudgePositionCorrection: true,
    // Calibration page's raw register access to the ESP32 end tool (ID 64)
    readEndToolRegisters: true, writeEndToolRegister: true,
    // Trainee zero trims: control session only, deliberately no password -
    // software-only and always undoable (see servoWorker.js)
    setJointZeroTrim: true, resetJointZeroTrim: true,
    toolPing: true, toolSetPwm: true, toolSetServoEnabled: true,
    toolSetServoPosition: true, toolSetServoAngle: true,
    toolSetServoEnabledAndAngle: true, toolSetServoSlewRate: true, toolSetServoCurrentLimit: true,
    toolGetServoSlewStatus: true,
    toolSetWatchdog: true, toolClearFaults: true, toolReset: true
};

// Bus commands that write servo EEPROM: these also need the control password.
// writeEndToolRegister sits behind the same gate: the Calibration page's one
// "Enable Editing" password covers the end tool's registers too.
const EEPROM_WRITE_COMMANDS = { writeServoEeprom: true, writeServoEepromRaw: true, writeEndToolRegister: true, setServoCentreHere: true, nudgePositionCorrection: true };

// Moves/stops bypass the write queue and run on the bus immediately.
// moveJointsBatch: every joint's goal in one bus slot (Gamepad page streaming,
// server linear paths). The worker keeps only the newest pending batch.
const IMMEDIATE_BUS_COMMANDS = {
    moveJoint: true, moveJointsBatch: true, stopJoint: true, stopAll: true, stopAllJoints: true
};

const CONTROL_IDLE_TIMEOUT_MS       = 5 * 60 * 1000;
const CONTROL_IDLE_CHECK_INTERVAL_MS = 30 * 1000;

// "Lock control" — holds the control session exclusively (no other client can
// take/force-take it, and the idle timeout is suspended) until released or
// the lock duration expires. Requires the control password to set.
//
// The control password also gates servo EEPROM writes (Calibration tab). It is
// kept in a file on the Pi, never in the repo, so students who can read the
// source cannot find it. Set or change it with set-control-password.sh. Read
// on every check, so a change takes effect without restarting the server.
// If the file is missing, every password check fails (locked out, not open).
const CONTROL_PASSWORD_FILE    = process.env.ROBOT_ARM_CONTROL_PASSWORD_FILE || '/etc/robot-arm-st3215/control-password';
const CONTROL_LOCK_DEFAULT_MS  = 15 * 60 * 1000;
const CONTROL_LOCK_MAX_MS      = 60 * 60 * 1000;

let controlPasswordMissingLogged = false;

// True if `supplied` matches the control password file. False if it doesn't,
// or if no password has been set up on this Pi.
function controlPasswordMatches(supplied) {
    if (typeof supplied !== 'string' || supplied === '') return false;
    let expected;
    try {
        expected = fs.readFileSync(CONTROL_PASSWORD_FILE, 'utf8').replace(/[\r\n]+$/, '');
        controlPasswordMissingLogged = false;
    } catch (e) {
        if (!controlPasswordMissingLogged) {
            debugLog('Control password file ' + CONTROL_PASSWORD_FILE + ' cannot be read (' + e.code + ') - '
                + 'password-protected features are disabled. Run: sudo bash set-control-password.sh');
            controlPasswordMissingLogged = true;
        }
        return false;
    }
    if (expected === '') return false;
    const a = Buffer.from(supplied, 'utf8');
    const b = Buffer.from(expected, 'utf8');
    return a.length === b.length && crypto.timingSafeEqual(a, b);
}

// Linear path execution state — only one path runs at a time.
let linearPathRunning = false;
let linearPathClientWs = null;

// LED state tracking
let ledIsBooting       = true;   // true until the worker first signals ready
let ledIsRecovering    = false;  // true while worker has crashed and is restarting
let ledThermalFaultUntil = 0;   // epoch ms — thermal flash active until this time

function computeLedState() {
    if (ledIsRecovering)                          return 'recovering';
    if (ledThermalFaultUntil > Date.now())        return 'thermal';
    if (ledIsBooting)                             return 'booting';

    const liveJoints = lastKnownStatusJoints.filter(j => j && !j.readStale);
    if (liveJoints.length > 0 && liveJoints.every(j => !j.torqueEnabled)) return 'torque_off';

    if (linearPathRunning)                        return 'linear_path';
    if (lastKnownStatusJoints.some(j => j && j.isMoving)) return 'moving';

    if (controlSession.ws && controlSession.ws.readyState === WebSocket.OPEN) return 'connected';

    // Purple if the arm is only partially connected (some servos missing).
    if (lastKnownJointConfigs.count < lastKnownJointConfigs.total &&
        lastKnownJointConfigs.total > 0)          return 'partial';

    return 'online';
}

function updateLed() {
    ledController.setState(computeLedState());
}

// ===== Logging =====
function debugLog(message, isError) {
    const text = String(message);
    const line = '[' + new Date().toISOString() + '] ' + (isError ? '[ERROR] ' : '') + text;
    if (isError) { console.error(text); } else { console.log(text); }
    if (!DEBUG_LOG_FILE) return;
    try {
        const dir = path.dirname(DEBUG_LOG_FILE);
        if (!fs.existsSync(dir)) fs.mkdirSync(dir, { recursive: true });
        fs.appendFileSync(DEBUG_LOG_FILE, line + '\n');
    } catch (e) { console.error('Could not write debug log:', e.message); }
}

debugLog('Server process starting (pid ' + process.pid + ', build ' + SERVER_BUILD_ID + ')');
if (DEBUG_LOG_FILE) debugLog('Debug log file: ' + DEBUG_LOG_FILE);

process.on('unhandledRejection', (reason) => {
    const msg = reason && reason.stack ? reason.stack : String(reason);
    debugLog('Unhandled promise rejection: ' + msg, true);
});
process.on('uncaughtException', (error) => {
    debugLog('Uncaught exception: ' + (error.stack || error), true);
    process.exit(1);
});
process.on('exit', (code) => { debugLog('Process exit, code=' + code); });

// ===== URDF: load at startup so kinematics are ready before any client connects =====

// ===== End Tool Kinematics =====
// The ESP32 end tool reports what it is in register 3 (servo ID 64). That ID
// selects one of the <end_tool> entries in kinematics.urdf, which is what
// makes the reported TCP and the IK target the real working point of whatever
// is fitted. Register 3 is the only source of truth: nothing here guesses.
const END_TOOL_PROBE_CLIENT_ID = '__server_end_tool__';
const END_TOOL_PROBE_INTERVAL_MS = 15000;
// A single bus read timeout used to drop a fitted tool straight to "bare
// mount" until the next probe 15 s later. In that window the TCP is the mount
// face, ~120 mm above the real tip, so a move could drive the tool into the
// table. Before believing a tool has gone, re-check it a few times quickly;
// only an unbroken run of failures counts as removed.
const END_TOOL_LOST_RETRIES = 3;
const END_TOOL_RETRY_DELAY_MS = 250;
let endToolLostRetryCount = 0;

let endToolState = {
    present: false,          // did the tool answer the last probe?
    toolTypeId: null,        // register 3, or null if it did not answer
    known: false,            // does the URDF describe that ID?
    tool: null,              // the resolved tool definition
    lastProbeAt: null,
    lastError: null
};
let endToolProbeTimer = null;

/**
 * Asks the end tool what it is. The reply comes back through
 * handleWorkerMessage as a commandResponse carrying our internal client ID.
 */
function probeEndTool() {
    if (!servoWorker) return;
    servoWorker.send({
        type: 'busCommand',
        clientId: END_TOOL_PROBE_CLIENT_ID,
        command: 'toolGetIdentity'
    });
}

/**
 * Applies a tool type ID to the kinematics and tells clients, but only when
 * something actually changed.
 * @param {number|null} toolTypeId - Register 3 value, or null if unreachable
 * @param {string|null} errorMessage - Why it was unreachable, if it was
 */
function applyEndToolTypeId(toolTypeId, errorMessage) {
    const previousId = endToolState.toolTypeId;
    const previousPresent = endToolState.present;

    const present = toolTypeId !== null && toolTypeId !== undefined;
    let resolved = null;
    try {
        // With no tool answering, fall back to the bare mount (ID 0) so the
        // TCP stays at the mount face rather than keeping a stale tool length.
        resolved = robotKinematics.setActiveEndTool(present ? toolTypeId : 0);
    } catch (e) {
        debugLog('End tool: could not apply tool type to kinematics: ' + e.message, true);
    }

    endToolState = {
        present: present,
        toolTypeId: present ? toolTypeId : null,
        // "known" means the URDF describes the ID the tool reported. With no
        // tool answering there is no ID to know, whatever we fall back to.
        known: present && !!resolved,
        tool: resolved,
        lastProbeAt: Date.now(),
        lastError: errorMessage || null
    };

    if (previousId !== endToolState.toolTypeId || previousPresent !== present) {
        if (present && resolved) {
            debugLog('End tool: type ' + toolTypeId + ' ("' + resolved.label + '", ' +
                     resolved.lengthMm.toFixed(1) + ' mm) — kinematics updated');
            if (resolved.provisional) {
                debugLog('End tool: "' + resolved.label + '" has an unmeasured length ' +
                         '(' + resolved.lengthMm.toFixed(1) + ' mm is a placeholder). ' +
                         'Positions to its tip will be wrong until kinematics.urdf is corrected.', true);
            }
        } else if (present) {
            debugLog('End tool: type ' + toolTypeId + ' is not described in kinematics.urdf — ' +
                     'using the bare mount. Add an <end_tool id="' + toolTypeId + '"/> joint.', true);
        } else {
            debugLog('End tool: not responding — using the bare mount' +
                     (errorMessage ? ' (' + errorMessage + ')' : ''));
        }
        broadcastEndTool();
    }
}

/**
 * @returns {Object} The end tool payload sent to clients
 */
function buildEndToolPayload() {
    return {
        type: 'endTool',
        present: endToolState.present,
        toolTypeId: endToolState.toolTypeId,
        known: endToolState.known,
        tool: endToolState.tool,
        tools: robotKinematics.isConfigured() ? robotKinematics.getEndTools() : [],
        lastProbeAt: endToolState.lastProbeAt,
        lastError: endToolState.lastError
    };
}

function broadcastEndTool() {
    const payload = JSON.stringify(buildEndToolPayload());
    connectedClients.forEach((ws) => {
        if (ws.readyState === WebSocket.OPEN) ws.send(payload);
    });
}

function startEndToolProbing() {
    if (endToolProbeTimer) return;
    probeEndTool();
    endToolProbeTimer = setInterval(probeEndTool, END_TOOL_PROBE_INTERVAL_MS);
}

const URDF_PATH = path.join(__dirname, 'kinematics.urdf');
let serverUrdfText = null;
try {
    serverUrdfText = fs.readFileSync(URDF_PATH, 'utf8');
    const info = robotKinematics.loadURDF(serverUrdfText);
    debugLog('Loaded URDF from ' + URDF_PATH + ' — ' + info.jointCount + ' joints, maxReach=' + (info.maxReachMm || '?') + ' mm');
} catch (e) {
    debugLog('WARNING: Could not load URDF from ' + URDF_PATH + ': ' + e.message + ' — kinematics will be unavailable until a client uploads one', true);
}

// ===== Shared State =====
let wss                   = null;
let servoWorker           = null;
let serverShuttingDown    = false;
let shutdownInProgress    = false;
const serverStartedAt     = Date.now();

const connectedClients    = new Set();
let nextClientId          = 1;
const clientMap           = new Map(); // clientId → WebSocket

// Caches populated by the worker; served to clients without touching the bus.
let lastKnownStatusJoints  = [];
let lastKnownCacheAgeMs    = null;
let lastKnownJointConfigs  = { count: 0, total: 6, joints: [] };
let lastWorkerDiagnostics  = {};

// Control session (one app at a time can move the arm).
const controlSession = { ws: null, label: '', hostname: null, clientIp: null, since: null, lastActivityAt: null, locked: false, lockedUntil: null };

// ===== Control Session =====
function normalizeClientIp(raw) {
    if (!raw || typeof raw !== 'string') return null;
    if (raw.startsWith('::ffff:')) return raw.substring(7);
    if (raw === '::1') return '127.0.0.1';
    return raw;
}
function isLocalClientIp(ip) { return !ip || ip === '127.0.0.1'; }
function getWsClientHostname(ws) {
    if (ws && ws.clientHostname) return ws.clientHostname;
    if (ws && ws.clientIp && isLocalClientIp(ws.clientIp)) {
        try { return os.hostname(); } catch (e) { return null; }
    }
    return null;
}
function assignControlSession(ws, label) {
    controlSession.ws        = ws;
    controlSession.label     = (typeof label === 'string' && label) ? label : 'client';
    controlSession.clientIp  = ws ? ws.clientIp : null;
    controlSession.hostname  = ws ? getWsClientHostname(ws) : null;
    controlSession.since     = Date.now();
    controlSession.lastActivityAt = Date.now();
}
// Any command that needed the control session counts as activity for the
// idle timeout - moves, stops, tool commands, calibration reads/writes and
// linear paths alike. Cache reads (getStatus etc.) do not.
function touchControlActivity(ws) {
    if (controlSession.ws === ws) controlSession.lastActivityAt = Date.now();
}
function releaseControlSession(ws) {
    if (controlSession.ws === ws) {
        controlSession.ws = null; controlSession.label = '';
        controlSession.hostname = null; controlSession.clientIp = null;
        controlSession.since = null; controlSession.lastActivityAt = null;
        controlSession.locked = false; controlSession.lockedUntil = null;
    }
}
function isControlLocked() {
    if (!controlSession.locked) return false;
    if (controlSession.lockedUntil && Date.now() >= controlSession.lockedUntil) {
        controlSession.locked = false;
        controlSession.lockedUntil = null;
        return false;
    }
    return true;
}
function checkControlLockExpiry() {
    if (controlSession.locked && controlSession.lockedUntil && Date.now() >= controlSession.lockedUntil) {
        controlSession.locked = false;
        controlSession.lockedUntil = null;
        broadcastControlStatus({ ws: controlSession.ws, data: { message: 'Arm control lock expired' } });
        debugLog('Arm control lock expired');
    }
}
function pruneStaleControlSession() {
    if (controlSession.ws && controlSession.ws.readyState !== WebSocket.OPEN) {
        debugLog('Releasing arm control from disconnected client');
        releaseControlSession(controlSession.ws);
    }
}
function requireControl(ws) {
    pruneStaleControlSession();
    // Control is only ever granted by an explicit takeControl / lockControl.
    // A bus write from a client that has not asked for it is refused, even
    // when nobody holds control - otherwise any button in any app could
    // start moving the arm without the operator meaning to take it over.
    if (!controlSession.ws) {
        return { ok: false, message: 'No app has arm control. Use Take control first.' };
    }
    if (controlSession.ws !== ws) {
        const who = formatControlHolder(controlSession) || 'another client';
        return { ok: false, message: 'Arm control is held by ' + who + '. Only one app can move the arm at a time.' };
    }
    return { ok: true };
}
function requireControlForCommand(ws, command) {
    if (!BUS_WRITE_COMMANDS[command]) return { ok: true };
    return requireControl(ws);
}
function formatControlHolder(info) {
    if (!info || !info.ws) return null;
    const hostname = info.hostname || getWsClientHostname(info.ws);
    const ip       = info.clientIp || (info.ws ? info.ws.clientIp : null);
    const label    = info.label;
    if (hostname && ip && !isLocalClientIp(ip)) return hostname + ' (' + ip + ')';
    if (hostname) return isLocalClientIp(ip) ? hostname + ' (this Pi)' : hostname;
    if (ip && !isLocalClientIp(ip)) return ip;
    if (ip && isLocalClientIp(ip)) { try { return os.hostname() + ' (this Pi)'; } catch (e) { return 'this Pi'; } }
    if (label && label !== 'auto' && label !== 'client' && label !== 'electron') return label;
    return 'another app';
}
function getControlStatusPayload(ws, extra) {
    const locked = isControlLocked();
    const payload = {
        type: 'controlStatus',
        hasControl:      controlSession.ws === ws,
        youHaveControl:  controlSession.ws === ws,
        hasHolder:       !!controlSession.ws,
        holder:          controlSession.ws ? formatControlHolder(controlSession) : null,
        holderHostname:  controlSession.hostname || null,
        holderIp:        controlSession.clientIp || null,
        holderLabel:     controlSession.label || null,
        locked:          locked,
        lockedUntil:     locked ? controlSession.lockedUntil : null
    };
    if (extra) Object.assign(payload, extra);
    return payload;
}
function broadcastControlStatus(extraForClient) {
    connectedClients.forEach((clientWs) => {
        if (clientWs.readyState !== WebSocket.OPEN) return;
        const payload = getControlStatusPayload(clientWs);
        if (extraForClient && extraForClient.ws === clientWs) Object.assign(payload, extraForClient.data);
        clientWs.send(JSON.stringify(payload));
    });
    updateLed();
}
function releaseControlForIdle() {
    if (!controlSession.ws || !controlSession.lastActivityAt) return;
    if (isControlLocked()) return; // locked sessions are exempt from the idle timeout
    if (Date.now() - controlSession.lastActivityAt < CONTROL_IDLE_TIMEOUT_MS) return;
    const idleWs = controlSession.ws;
    releaseControlSession(idleWs);
    broadcastControlStatus({ ws: idleWs, data: { message: 'Arm control released automatically after 5 minutes with no commands' } });
    debugLog('Arm control released due to idle timeout');
}

// ===== Worker Status Broadcast =====
function broadcastStatusToClients() {
    if (connectedClients.size === 0) return;
    const payload = JSON.stringify({ type: 'status', joints: lastKnownStatusJoints, cacheAgeMs: lastKnownCacheAgeMs, pushed: true });
    connectedClients.forEach((ws) => {
        if (ws.readyState === WebSocket.OPEN) ws.send(payload);
    });
}
function broadcastJointConfigs() {
    if (connectedClients.size === 0) return;
    const payload = JSON.stringify({ type: 'jointConfigs', count: lastKnownJointConfigs.count, total: lastKnownJointConfigs.total, joints: lastKnownJointConfigs.joints });
    connectedClients.forEach((ws) => {
        if (ws.readyState === WebSocket.OPEN) ws.send(payload);
    });
}

// ===== Worker Message Routing =====
function handleWorkerMessage(msg) {
    if (!msg || !msg.type) return;

    if (msg.type === 'status') {
        lastKnownStatusJoints = msg.joints || [];
        lastKnownCacheAgeMs   = msg.cacheAgeMs;
        if (msg.diagnostics)  lastWorkerDiagnostics = msg.diagnostics;
        broadcastStatusToClients();
        updateLed();
        return;
    }

    if (msg.type === 'ready') {
        if (msg.jointConfigs) lastKnownJointConfigs = msg.jointConfigs;
        debugLog('Servo worker ready — starting WebSocket server');
        const firstBoot = ledIsBooting;
        ledIsBooting    = false;
        ledIsRecovering = false;
        updateLed();
        if (firstBoot) startServer();
        // Ask the end tool what it is, and keep asking so a tool change is
        // picked up without restarting anything.
        startEndToolProbing();
        return;
    }

    if (msg.type === 'jointConfigs') {
        lastKnownJointConfigs = { count: msg.count, total: msg.total, joints: msg.joints };
        broadcastJointConfigs();
        updateLed();
        return;
    }

    if (msg.type === 'commandResponse' && msg.clientId === END_TOOL_PROBE_CLIENT_ID) {
        const payload = msg.payload || {};
        if (payload.type === 'toolIdentity' && Number.isFinite(payload.toolTypeId)) {
            endToolLostRetryCount = 0;
            applyEndToolTypeId(payload.toolTypeId, null);
        } else if (endToolState.present && endToolLostRetryCount < END_TOOL_LOST_RETRIES) {
            // Sanity check: a tool was there a moment ago. Re-probe before
            // dropping it, so one lost frame cannot shorten the kinematics.
            endToolLostRetryCount++;
            debugLog('End tool: probe failed (' + (payload.message || 'no response') + ') — ' +
                     're-checking ' + endToolLostRetryCount + '/' + END_TOOL_LOST_RETRIES +
                     ' before declaring it removed');
            setTimeout(probeEndTool, END_TOOL_RETRY_DELAY_MS);
        } else {
            endToolLostRetryCount = 0;
            applyEndToolTypeId(null, payload.message || 'end tool did not respond');
        }
        return;
    }

    if (msg.type === 'commandResponse') {
        const ws = clientMap.get(msg.clientId);
        if (ws && ws.readyState === WebSocket.OPEN) {
            ws.send(JSON.stringify(msg.payload));
        }
        return;
    }

    if (msg.type === 'initError') {
        debugLog('Servo worker failed to initialize: ' + msg.message, true);
        ledIsRecovering = true;
        updateLed();
        process.exit(1);
    }

    if (msg.type === 'servoThermalFault') {
        const warning = JSON.stringify({ type: 'servoThermalFault', joint: msg.joint, message: msg.message });
        connectedClients.forEach((ws) => { if (ws.readyState === WebSocket.OPEN) ws.send(warning); });
        debugLog('[THERMAL] ' + msg.message, true);
        ledThermalFaultUntil = Date.now() + 30000;
        updateLed();
        setTimeout(updateLed, 30000); // re-evaluate once fault window expires
        return;
    }

    // Joint 2's second motor was made limp (out of line, not answering, or its
    // main servo missing). The joint keeps working on its main servo; tell
    // every client so the user knows it is running on one motor.
    if (msg.type === 'jointFollowerFault') {
        const warning = JSON.stringify({ type: 'jointFollowerFault', joint: msg.joint, servoId: msg.servoId, message: msg.message });
        connectedClients.forEach((ws) => { if (ws.readyState === WebSocket.OPEN) ws.send(warning); });
        debugLog('[FOLLOWER] ' + msg.message, true);
        return;
    }

    if (msg.type === 'workerFault') {
        debugLog('[WORKER FAULT] ' + msg.message, true);
        return;
    }
}

// ===== Child Process Setup =====

// Exponential-backoff restart counter for the servo worker.
let workerRestartCount   = 0;
let workerLastStartedAt  = 0;

function startServoWorker() {
    workerLastStartedAt = Date.now();
    // TEMPORARY: --heapsnapshot-signal lets `kill -USR2 <servoWorker pid>`
    // write a .heapsnapshot on demand, to chase a confirmed ~15-17MB/hour
    // leak that two targeted Buffer-copy fixes didn't resolve. Written to
    // /tmp (world-writable) rather than this process's default cwd —
    // this service runs as root but with a CapabilityBoundingSet stripped
    // down to just CAP_SYS_RAWIO, which drops root's usual CAP_DAC_OVERRIDE
    // file-permission bypass, so it can't write into the (mxadmin-owned)
    // app directory. Remove once the leak is found and fixed.
    servoWorker = fork(path.join(__dirname, 'servoWorker.js'), [], { execArgv: ['--heapsnapshot-signal=SIGUSR2'], cwd: '/tmp' });
    servoWorker.on('message', handleWorkerMessage);
    servoWorker.on('error', (err) => {
        debugLog('Servo worker error: ' + (err.message || err), true);
    });
    servoWorker.on('exit', (code) => {
        if (serverShuttingDown) return;

        debugLog(`Servo worker exited unexpectedly with code ${code} — scheduling restart`, true);

        ledIsRecovering = true;
        updateLed();

        // Broadcast a warning so any connected UI can display it.
        const crashMsg = JSON.stringify({ type: 'servoWorkerCrashed', code: code });
        connectedClients.forEach((ws) => { if (ws.readyState === WebSocket.OPEN) ws.send(crashMsg); });

        // Exponential backoff: 2s → 4s → 8s … capped at 30s.
        // Reset the counter if the worker ran for > 30s (a healthy-ish run).
        const uptime = Date.now() - workerLastStartedAt;
        if (uptime > 30000) workerRestartCount = 0;

        const delayMs = Math.min(2000 * Math.pow(2, workerRestartCount), 30000);
        workerRestartCount++;
        debugLog(`Restarting servo worker in ${delayMs} ms (attempt ${workerRestartCount})`, true);

        setTimeout(() => {
            if (!serverShuttingDown) {
                debugLog('Restarting servo worker now…', true);
                startServoWorker();
            }
        }, delayMs);
    });
}

// ===== Ethernet / Network Helpers =====
function subnetMaskToPrefix(mask) {
    if (typeof mask !== 'string') return null;
    const parts = mask.trim().split('.');
    if (parts.length !== 4) return null;
    let prefix = 0;
    for (let i = 0; i < 4; i++) {
        const num = parseInt(parts[i], 10);
        if (isNaN(num) || num < 0 || num > 255) return null;
        let bits = num.toString(2);
        while (bits.length < 8) bits = '0' + bits;
        for (const b of bits) { if (b === '1') prefix++; }
    }
    return prefix;
}
function prefixToSubnetMask(prefix) {
    const p = parseInt(prefix, 10);
    if (isNaN(p) || p < 0 || p > 32) return null;
    let bits = '';
    for (let i = 0; i < 32; i++) bits += i < p ? '1' : '0';
    const parts = [];
    for (let i = 0; i < 4; i++) parts.push(parseInt(bits.slice(i * 8, i * 8 + 8), 2));
    return parts.join('.');
}
async function runNmcli(args) {
    const result = await execFileAsync('nmcli', args, { timeout: 5000 });
    return (result.stdout || '').trim();
}
async function getEthernetSettings() {
    const runningText = await runNmcli(['-t', '-f', 'RUNNING', 'general', 'status']);
    if (runningText.toLowerCase() !== 'running') throw new Error('NetworkManager is not running');
    const statusText = await runNmcli(['-t', '-f', 'DEVICE,TYPE,STATE,CONNECTION', 'device', 'status']);
    const lines = statusText.split('\n').filter(l => l.trim().length > 0);
    let selected = null;
    for (const line of lines) {
        const parts = line.split(':');
        if (parts.length < 4) continue;
        const [device, type, state] = parts;
        const connectionName = parts.slice(3).join(':');
        if (type === 'ethernet') { selected = { device, type, state, connectionName }; if (device === 'eth0') break; }
    }
    if (!selected || !selected.connectionName || selected.connectionName === '--') throw new Error('No ethernet NetworkManager connection found');
    const conn = selected.connectionName;
    const connDataText = await runNmcli(['-g', 'ipv4.method,ipv4.addresses,ipv4.gateway,ipv4.dns', 'connection', 'show', conn]);
    const connLines = connDataText.split('\n');
    const ipv4Method    = (connLines[0] || '').trim();
    const ipv4Addresses = (connLines[1] || '').trim();
    const ipv4Gateway   = (connLines[2] || '').trim();
    const ipv4Dns       = (connLines[3] || '').trim();
    let ipAddress = '', prefix = '', subnetMask = '';
    if (ipv4Addresses) {
        const first = ipv4Addresses.split(',')[0].trim();
        const ap = first.split('/');
        ipAddress = (ap[0] || '').trim();
        prefix    = (ap[1] || '').trim();
        subnetMask = prefixToSubnetMask(prefix) || '';
    }
    return { connectionName: conn, device: selected.device, state: selected.state, method: ipv4Method || 'auto', ipAddress, subnetMask, prefix, gateway: ipv4Gateway, dns: ipv4Dns };
}
async function setEthernetSettings(input) {
    const current = await getEthernetSettings();
    const conn = current.connectionName;
    const mode = (input && typeof input.mode === 'string') ? input.mode.trim().toLowerCase() : '';
    if (mode !== 'dhcp' && mode !== 'static') throw new Error('Mode must be "dhcp" or "static"');
    if (mode === 'dhcp') {
        await runNmcli(['connection', 'modify', conn, 'ipv4.method', 'auto', 'ipv4.addresses', '', 'ipv4.gateway', '', 'ipv4.dns', '']);
        await runNmcli(['connection', 'up', conn]);
        return await getEthernetSettings();
    }
    const ipAddress  = (input && typeof input.ipAddress  === 'string') ? input.ipAddress.trim()  : '';
    const subnetMask = (input && typeof input.subnetMask === 'string') ? input.subnetMask.trim() : '';
    const gateway    = (input && typeof input.gateway    === 'string') ? input.gateway.trim()    : '';
    const dns        = (input && typeof input.dns        === 'string') ? input.dns.trim()        : '';
    if (!ipAddress)  throw new Error('IP address is required for static mode');
    if (!subnetMask) throw new Error('Subnet mask is required for static mode');
    if (!gateway)    throw new Error('Gateway is required for static mode');
    const prefix = subnetMaskToPrefix(subnetMask);
    if (prefix === null) throw new Error('Invalid subnet mask');
    const args = ['connection', 'modify', conn, 'ipv4.method', 'manual', 'ipv4.addresses', `${ipAddress}/${prefix}`, 'ipv4.gateway', gateway];
    if (dns) args.push('ipv4.dns', dns); else args.push('ipv4.dns', '');
    await runNmcli(args);
    await runNmcli(['connection', 'up', conn]);
    return await getEthernetSettings();
}

// ===== Instant Command Handler =====
async function handleCommand(ws, data) {
    const command   = data.command;
    const requestId = data.requestId;
    const sendResponse = (payload) => {
        if (requestId !== undefined) payload.requestId = requestId;
        ws.send(JSON.stringify(payload));
    };

    switch (command) {

        case 'getStatus': {
            sendResponse({ type: 'status', joints: lastKnownStatusJoints, cacheAgeMs: lastKnownCacheAgeMs });
            break;
        }

        case 'getJointConfigs': {
            sendResponse({ type: 'jointConfigs', count: lastKnownJointConfigs.count, total: lastKnownJointConfigs.total, joints: lastKnownJointConfigs.joints });
            break;
        }

        case 'getServerDiagnostics': {
            sendResponse({ type: 'serverDiagnostics', diagnostics: { ...lastWorkerDiagnostics, wsClients: connectedClients.size, uptimeMs: Date.now() - serverStartedAt, serverBuildId: SERVER_BUILD_ID } });
            break;
        }

        case 'takeControl': {
            pruneStaleControlSession();
            const forceTake        = data.force === true;
            const suppliedPassword = typeof data.password === 'string' ? data.password : null;
            const locked           = isControlLocked();
            const heldByOther      = !!(controlSession.ws && controlSession.ws !== ws);
            const previousWs       = controlSession.ws;
            const previousHolder   = controlSession.ws ? formatControlHolder(controlSession) : null;

            if (typeof data.hostname === 'string' && data.hostname.trim()) ws.clientHostname = data.hostname.trim();

            if (heldByOther && locked && !controlPasswordMatches(suppliedPassword)) {
                const until = controlSession.lockedUntil ? new Date(controlSession.lockedUntil).toLocaleTimeString() : null;
                sendResponse(getControlStatusPayload(ws, {
                    message: 'Arm control is locked by ' + (previousHolder || 'another client') + (until ? (' until ' + until) : '') + '.'
                }));
                return;
            }
            if (heldByOther && !locked && !forceTake) { sendResponse(getControlStatusPayload(ws)); return; }

            const label = (typeof data.label === 'string' && data.label) ? data.label : 'client';
            assignControlSession(ws, label);
            controlSession.locked = false;
            controlSession.lockedUntil = null;
            if (previousWs && previousWs !== ws) {
                try { previousWs.send(JSON.stringify(getControlStatusPayload(previousWs, { message: 'Another app took arm control' }))); } catch (e) { /* disconnected */ }
            }
            sendResponse(getControlStatusPayload(ws, { takenFrom: (previousWs && previousWs !== ws) ? previousHolder : null }));
            break;
        }

        case 'releaseControl': {
            if (controlSession.ws === ws) releaseControlSession(ws);
            sendResponse(getControlStatusPayload(ws));
            break;
        }

        case 'lockControl': {
            const suppliedPassword = typeof data.password === 'string' ? data.password : null;
            if (!controlPasswordMatches(suppliedPassword)) {
                sendResponse({ type: 'lockControlResult', ok: false, message: 'Incorrect lock password' });
                return;
            }
            pruneStaleControlSession();
            if (controlSession.ws && controlSession.ws !== ws) {
                sendResponse({ type: 'lockControlResult', ok: false, message: 'Arm control is held by ' + (formatControlHolder(controlSession) || 'another client') + ' — take control first.' });
                return;
            }
            if (!controlSession.ws) {
                if (typeof data.hostname === 'string' && data.hostname.trim()) ws.clientHostname = data.hostname.trim();
                const label = (typeof data.label === 'string' && data.label) ? data.label : 'client';
                assignControlSession(ws, label);
            }
            let durationMs = Number(data.durationMs);
            if (!Number.isFinite(durationMs) || durationMs <= 0) durationMs = CONTROL_LOCK_DEFAULT_MS;
            durationMs = Math.min(durationMs, CONTROL_LOCK_MAX_MS);
            controlSession.locked = true;
            controlSession.lockedUntil = Date.now() + durationMs;
            broadcastControlStatus();
            sendResponse(getControlStatusPayload(ws, { ok: true }));
            break;
        }

        case 'unlockControl': {
            const suppliedPassword = typeof data.password === 'string' ? data.password : null;
            const isHolder = controlSession.ws === ws;
            if (!isHolder && !controlPasswordMatches(suppliedPassword)) {
                sendResponse({ type: 'unlockControlResult', ok: false, message: 'Incorrect password' });
                return;
            }
            controlSession.locked = false;
            controlSession.lockedUntil = null;
            broadcastControlStatus();
            sendResponse(getControlStatusPayload(ws, { ok: true }));
            break;
        }

        case 'getControlStatus': {
            sendResponse(getControlStatusPayload(ws));
            break;
        }

        case 'verifyPassword': {
            // Side-effect-free check of the control-lock password, so a UI can
            // gate its edit controls on the real password rather than on the
            // field merely being non-empty. Does not take or lock control.
            const ok = controlPasswordMatches(data.password);
            const message = ok ? 'Password accepted'
                : (fs.existsSync(CONTROL_PASSWORD_FILE) ? 'Incorrect password'
                    : 'No control password has been set up on the Pi yet - run set-control-password.sh on the Pi');
            sendResponse({ type: 'verifyPasswordResult', ok: ok, message: message });
            break;
        }

        case 'getPiNetworkInfo': {
            try {
                const hostname   = os.hostname();
                const interfaces = os.networkInterfaces() || {};
                const ifaceSummaries = [];
                Object.keys(interfaces).forEach((name) => {
                    (interfaces[name] || []).forEach((info) => {
                        if (info && info.family === 'IPv4' && !info.internal) ifaceSummaries.push({ name, address: info.address, mac: info.mac || null });
                    });
                });
                let gateway = null;
                try {
                    const routeText = fs.readFileSync('/proc/net/route', 'utf8');
                    for (const line of routeText.trim().split('\n').slice(1)) {
                        const parts = line.trim().split(/\s+/);
                        if (parts.length >= 3 && parts[1] === '00000000' && (parseInt(parts[3] || '0', 16) & 0x2)) {
                            const n = parseInt(parts[2], 16);
                            gateway = `${n & 0xFF}.${(n >> 8) & 0xFF}.${(n >> 16) & 0xFF}.${(n >> 24) & 0xFF}`;
                            break;
                        }
                    }
                } catch (e) { /* not Linux or no route file */ }
                sendResponse({ type: 'networkInfo', hostname, interfaces: ifaceSummaries, gateway });
            } catch (error) {
                sendResponse({ type: 'error', message: 'Failed to read network info: ' + (error.message || error) });
            }
            break;
        }

        case 'getPiEthernetSettings': {
            try {
                sendResponse({ type: 'ethernetSettings', ethernet: await getEthernetSettings() });
            } catch (error) {
                sendResponse({ type: 'error', message: 'Failed to get ethernet settings: ' + (error.message || error) });
            }
            break;
        }

        case 'setPiEthernetSettings': {
            try {
                sendResponse({ type: 'ethernetSettingsUpdated', ethernet: await setEthernetSettings(data || {}), message: 'Ethernet settings updated' });
            } catch (error) {
                sendResponse({ type: 'error', message: 'Failed to set ethernet settings: ' + (error.message || error) });
            }
            break;
        }

        // A Bluetooth controller pairs with the Pi, so it is only any use to a
        // browser running on the Pi (the kiosk). Remote clients pair with
        // their own computer instead.
        case 'bluetoothScan':
        case 'bluetoothPair':
        case 'bluetoothRemove': {
            if (!isLocalClientIp(ws.clientIp)) {
                sendResponse({ type: 'error', message: 'Bluetooth pairing on the Pi is only available on the Pi\'s own screen. Pair the controller with this computer instead.' });
                break;
            }
            try {
                if (command === 'bluetoothScan') {
                    sendResponse({ type: 'bluetoothDevices', devices: await bluetoothManager.scan(data.durationMs) });
                } else if (command === 'bluetoothPair') {
                    sendResponse({ type: 'bluetoothPaired', ...(await bluetoothManager.pair(data.mac)) });
                } else {
                    sendResponse({ type: 'bluetoothRemoved', ...(await bluetoothManager.remove(data.mac)) });
                }
            } catch (error) {
                // Keep a record for diagnosis: journalctl -u st3215-server
                console.error('[bluetooth] ' + command + (data.mac ? ' ' + data.mac : '') + ' failed: ' + (error.message || error));
                if (error.transcript) {
                    console.error('[bluetooth] bluetoothctl transcript:\n' +
                        error.transcript.split('\n')
                            .filter(l => l.trim() && !/RSSI|ManufacturerData|ServiceData|TxPower|AdvertisingFlags/.test(l))
                            .slice(-80).join('\n'));
                }
                sendResponse({ type: 'error', message: error.message || String(error) });
            }
            break;
        }

        case 'updatePiServerFromGit': {
            exec('git pull --ff-only', { cwd: __dirname }, (error, stdout, stderr) => {
                if (error) {
                    sendResponse({ type: 'updateResult', ok: false, target: 'st3215', message: 'git pull failed: ' + (stderr || error.message) });
                } else {
                    sendResponse({ type: 'updateResult', ok: true, target: 'st3215', message: stdout.trim() });
                    setTimeout(() => { try { process.exit(0); } catch (e) { /* ignore */ } }, 500);
                }
            });
            break;
        }

        case 'kinematicsLoadURDF': {
            try {
                const urdfXml = data.urdfXml;
                if (typeof urdfXml !== 'string' || !urdfXml.trim()) throw new Error('URDF text is empty');
                const info = robotKinematics.loadURDF(urdfXml);
                serverUrdfText = urdfXml; // update in-memory copy so future connects get this
                sendResponse({ type: 'kinematicsLoaded', configured: info.configured, jointCount: info.jointCount, joints: info.joints, urdfData: info.urdfData, maxReachMm: info.maxReachMm });
            } catch (error) {
                sendResponse({ type: 'error', message: `Failed to load URDF: ${error.message}` });
            }
            break;
        }

        case 'kinematicsForwardKinematics': {
            try {
                sendResponse({ type: 'kinematicsForwardResult', result: robotKinematics.forwardKinematics(data.jointAngles) });
            } catch (error) {
                sendResponse({ type: 'error', message: `Forward kinematics failed: ${error.message}` });
            }
            break;
        }

        case 'kinematicsForwardKinematicsSteps': {
            try {
                sendResponse({ type: 'kinematicsForwardStepsResult', result: robotKinematics.getForwardKinematicsSteps(data.jointAngles) });
            } catch (error) {
                sendResponse({ type: 'error', message: `Forward kinematics steps failed: ${error.message}` });
            }
            break;
        }

        case 'kinematicsForwardKinematicsBatch': {
            try {
                if (!Array.isArray(data.jointAnglesList)) throw new Error('jointAnglesList must be an array');
                const positions = data.jointAnglesList.map(a => robotKinematics.forwardKinematics(a).position);
                sendResponse({ type: 'kinematicsForwardBatchResult', positions });
            } catch (error) {
                sendResponse({ type: 'error', message: `Forward kinematics batch failed: ${error.message}` });
            }
            break;
        }

        case 'kinematicsInverseKinematics': {
            try {
                sendResponse({ type: 'kinematicsInverseResult', result: robotKinematics.inverseKinematics(data.targetPose, data.initialAngles) });
            } catch (error) {
                sendResponse({ type: 'error', message: `Inverse kinematics failed: ${error.message}` });
            }
            break;
        }

        case 'kinematicsRefineOrientationWithAccuracy': {
            try {
                sendResponse({ type: 'kinematicsRefineOrientationResult', result: robotKinematics.refineOrientationWithAccuracy(data.targetPose, data.baseAngles, data.desiredOrientation, data.referenceAngles) });
            } catch (error) {
                sendResponse({ type: 'error', message: `Refine orientation failed: ${error.message}` });
            }
            break;
        }

        case 'kinematicsApplyToolSpin': {
            // Sets joint 6 on the given angles so the tool X axis matches
            // orientation.rotation, leaving joints 1-5 untouched. Lets a client
            // spin the tool in place without a lossy XYZ round trip.
            try {
                sendResponse({ type: 'kinematicsApplyToolSpinResult', result: robotKinematics.applyToolSpin(data.angles, data.orientation) });
            } catch (error) {
                sendResponse({ type: 'error', message: `Apply tool spin failed: ${error.message}` });
            }
            break;
        }

        case 'getEndTool': {
            sendResponse(buildEndToolPayload());
            break;
        }

        case 'refreshEndTool': {
            probeEndTool();
            sendResponse({ type: 'success', message: 'End tool probe requested' });
            break;
        }

        case 'kinematicsGetInfo': {
            try {
                const info = robotKinematics.getKinematicsInfo();
                sendResponse({ type: 'kinematicsInfo', configured: info.configured, jointCount: info.jointCount, joints: info.joints, urdfData: info.urdfData, maxReachMm: info.maxReachMm });
            } catch (error) {
                sendResponse({ type: 'error', message: `Failed to get kinematics info: ${error.message}` });
            }
            break;
        }

        case 'executeLinearMove': {
            // Compute a Cartesian-linear path on the server and execute it with precise timing.
            // Requires the caller to hold the control session.
            if (!controlSession || controlSession.ws !== ws) {
                sendResponse({ type: 'error', message: 'Control session required for linear move. Call takeControl first.', controlRequired: true });
                break;
            }
            touchControlActivity(ws);
            if (linearPathRunning) {
                sendResponse({ type: 'error', message: 'A linear path is already running. Abort it first.' });
                break;
            }
            try {
                const { startAngles, targetPose, desiredOrientation, stepMm, speedMmPerSec } = data;
                const pathResult = robotKinematics.computeLinearPath(startAngles, targetPose, desiredOrientation || null, stepMm || 2.0);
                const { steps, totalDistanceMm } = pathResult;

                if (!steps || steps.length === 0) {
                    sendResponse({ type: 'error', message: 'Linear path computation produced no waypoints' });
                    break;
                }

                const speed     = (typeof speedMmPerSec === 'number' && speedMmPerSec > 0) ? speedMmPerSec : 50;
                const stepDist  = (typeof stepMm === 'number' && stepMm > 0) ? stepMm : 2.0;
                const intervalMs = Math.max(20, Math.round((stepDist / speed) * 1000));
                // Stretch only the waypoints whose joint jump would need more than
                // LINEAR_MAX_JOINT_DEG_PER_SEC, so no servo is asked for more than it can do.
                const timing = linearTiming.planWaypointTiming(startAngles, steps, intervalMs, { maxJointDegPerSec: LINEAR_MAX_JOINT_DEG_PER_SEC });

                linearPathRunning  = true;
                linearPathClientWs = ws;
                updateLed();

                // Acknowledge immediately — client can display progress.
                // durationMs is the planned time (sum of the per-waypoint delays);
                // intervalMs is the nominal one, kept for existing clients.
                sendResponse({
                    type: 'linearPathStarted', totalSteps: steps.length, totalDistanceMm, intervalMs,
                    durationMs: timing.totalMs, slowedSteps: timing.slowedSteps,
                    peakJointDegPerSec: Math.round(timing.peakJointDegPerSec), requestId
                });

                // Execute asynchronously so stop commands can be processed between steps
                (async () => {
                    let prevAngles = startAngles;
                    const stepsPerDeg = 11.37; // ST3215 steps per degree
                    // Each waypoint is sent as ONE batch for all joints, so the
                    // worker writes every goal in the same bus slot. Sending six
                    // separate moveJoint commands made the worker update joints
                    // one at a time (with a status read-back and quiet gaps for
                    // each), which took longer than the waypoint interval - the
                    // joints fell out of step and the tip bowed off the line.
                    // A small speed margin lets each joint reach its goal just
                    // before the next waypoint despite the servo's acceleration
                    // ramp, so lag does not build up differently per joint.
                    const SPEED_MARGIN = 1.25;
                    let dueAt = Date.now();

                    for (let i = 0; i < steps.length; i++) {
                        if (!linearPathRunning) break;

                        const angles = steps[i];
                        const stepMs = timing.dtMs[i];
                        const moves = [];
                        for (let j = 0; j < angles.length; j++) {
                            // Fallback one-step speed; the worker recomputes it from the
                            // real distance to the goal it last wrote (see servoWorker.js)
                            const travel = Math.abs(angles[j] - (prevAngles[j] || 0));
                            const spd = Math.max(50, Math.round(SPEED_MARGIN * travel * stepsPerDeg / (stepMs / 1000)));
                            moves.push({ joint: j + 1, angle: angles[j], speed: spd });
                        }
                        if (servoWorker) {
                            servoWorker.send({
                                type: 'immediateBusCommand',
                                command: 'moveJointsBatch',
                                moves: moves,
                                seq: i + 1,
                                total: steps.length,
                                first: i === 0,
                                final: i === steps.length - 1,
                                dtMs: stepMs,
                                prevAngles: i === 0 ? startAngles : undefined,
                                clientId: ws.clientId
                            });
                        }
                        prevAngles = angles;
                        // Pace against the wall clock so timer drift does not stretch
                        // the move; each waypoint has its own delay.
                        dueAt += stepMs;
                        await new Promise(resolve => setTimeout(resolve, Math.max(0, dueAt - Date.now())));
                    }

                    linearPathRunning  = false;
                    linearPathClientWs = null;
                    updateLed();
                    if (ws.readyState === 1 /* OPEN */) {
                        ws.send(JSON.stringify({ type: 'linearPathComplete' }));
                    }
                })();

            } catch (error) {
                linearPathRunning  = false;
                linearPathClientWs = null;
                sendResponse({ type: 'error', message: `Linear move failed: ${error.message}` });
            }
            break;
        }

        case 'abortLinearPath': {
            linearPathRunning  = false;
            linearPathClientWs = null;
            updateLed();
            sendResponse({ type: 'success', message: 'Linear path aborted' });
            break;
        }

        default:
            ws.send(JSON.stringify({ type: 'error', message: `Unknown command: ${command}` }));
    }
}

// ===== WebSocket Server =====
function startServer() {
    debugLog('Starting WebSocket server on port ' + PORT + '...');
    wss = new WebSocket.Server({ port: PORT });

    wss.on('connection', function connection(ws, req) {
        const clientIp = normalizeClientIp(req.socket.remoteAddress);
        ws.clientIp       = clientIp;
        ws.clientHostname = null;
        ws.clientId       = nextClientId++;
        connectedClients.add(ws);
        clientMap.set(ws.clientId, ws);
        debugLog('Client connected from ' + (clientIp || 'unknown') + ' (id=' + ws.clientId + ')');

        // Welcome message
        ws.send(JSON.stringify({ type: 'connected', message: 'Connected to Robot Arm Server (ST3215)', pushesStatus: true, statusIntervalMs: parseInt(process.env.STATUS_POLL_INTERVAL_MS || '20', 10), busTickIntervalMs: parseInt(process.env.STATUS_POLL_INTERVAL_MS || '20', 10), serverBuildId: SERVER_BUILD_ID }));

        // Send cached state immediately (no bus hit)
        ws.send(JSON.stringify({ type: 'status', joints: lastKnownStatusJoints, cacheAgeMs: lastKnownCacheAgeMs, pushed: true }));
        ws.send(JSON.stringify(buildEndToolPayload()));
        ws.send(JSON.stringify({ type: 'jointConfigs', count: lastKnownJointConfigs.count, total: lastKnownJointConfigs.total, joints: lastKnownJointConfigs.joints }));
        ws.send(JSON.stringify(getControlStatusPayload(ws)));
        // Push URDF so client can configure its local kinematics without uploading a file
        if (serverUrdfText) {
            ws.send(JSON.stringify({ type: 'urdfConfig', urdfText: serverUrdfText }));
        }

        ws.on('message', async function incoming(message) {
            try {
                const data = JSON.parse(message);
                if (!data || typeof data.command !== 'string') return;

                // Instant commands are handled entirely in this thread.
                if (INSTANT_SERVER_COMMANDS[data.command]) {
                    await handleCommand(ws, data);
                    return;
                }

                // Control check before forwarding any bus-write command.
                if (BUS_WRITE_COMMANDS[data.command]) {
                    const controlCheck = requireControlForCommand(ws, data.command);
                    if (!controlCheck.ok) {
                        const errPayload = { type: 'error', message: controlCheck.message, controlRequired: true };
                        if (data.requestId !== undefined) errPayload.requestId = data.requestId;
                        ws.send(JSON.stringify(errPayload));
                        return;
                    }
                    touchControlActivity(ws);
                }

                // Servo EEPROM writes additionally require the control password, on
                // top of holding the control session — they change the servo itself
                // (PID, limits, zero point) for every future user of the arm, so they
                // get their own explicit gate. Students calibrate with the
                // password-free trainee zero trim instead (setJointZeroTrim).
                if (EEPROM_WRITE_COMMANDS[data.command] && !controlPasswordMatches(data.password)) {
                    const errPayload = { type: 'error', message: 'Incorrect password' };
                    if (data.requestId !== undefined) errPayload.requestId = data.requestId;
                    ws.send(JSON.stringify(errPayload));
                    return;
                }

                if (!servoWorker) {
                    const errPayload = { type: 'error', message: 'Servo worker not ready' };
                    if (data.requestId !== undefined) errPayload.requestId = data.requestId;
                    ws.send(JSON.stringify(errPayload));
                    return;
                }

                // Streamed batch from a client (Gamepad page): sanity-check the
                // payload here so a bad message never reaches the bus.
                if (data.command === 'moveJointsBatch') {
                    const moves = data.moves;
                    const valid = Array.isArray(moves) && moves.length > 0 && moves.length <= 16 && moves.every(m =>
                        m && Number.isInteger(m.joint) && m.joint >= 1 &&
                        typeof m.angle === 'number' && isFinite(m.angle) && Math.abs(m.angle) <= 360 &&
                        typeof m.speed === 'number' && isFinite(m.speed) && m.speed >= 0 && m.speed <= 4000);
                    if (!valid) {
                        const errPayload = { type: 'error', message: 'Invalid moveJointsBatch payload' };
                        if (data.requestId !== undefined) errPayload.requestId = data.requestId;
                        ws.send(JSON.stringify(errPayload));
                        return;
                    }
                    // A client stream replaces any server linear path in progress.
                    linearPathRunning  = false;
                    linearPathClientWs = null;
                }

                // A stop command also aborts any in-progress linear path.
                if (data.command === 'stopAll' || data.command === 'stopAllJoints') {
                    linearPathRunning  = false;
                    linearPathClientWs = null;
                }

                // Moves and stops bypass the bus write queue.
                const msgType = IMMEDIATE_BUS_COMMANDS[data.command] ? 'immediateBusCommand' : 'busCommand';
                servoWorker.send({ type: msgType, clientId: ws.clientId, ...data });

            } catch (error) {
                ws.send(JSON.stringify({ type: 'error', message: error.message }));
            }
        });

        ws.on('close', () => {
            connectedClients.delete(ws);
            clientMap.delete(ws.clientId);
            releaseControlSession(ws);
            updateLed();
            debugLog('Client disconnected from ' + clientIp + ' (id=' + ws.clientId + ')');
        });

        ws.on('error', (error) => {
            console.error('WebSocket error:', error.message || error);
        });
    });

    setInterval(releaseControlForIdle, CONTROL_IDLE_CHECK_INTERVAL_MS);
    setInterval(checkControlLockExpiry, CONTROL_IDLE_CHECK_INTERVAL_MS);
    debugLog('WebSocket server listening on port ' + PORT);
}

// ===== Shutdown =====
async function cleanup(signalName) {
    if (shutdownInProgress) return;
    shutdownInProgress = true;
    serverShuttingDown = true;
    debugLog('Shutting down... (signal: ' + (signalName || 'unknown') + ')');

    const forceExitTimer = setTimeout(() => {
        debugLog('Shutdown timeout — forcing exit', true);
        process.exit(0);
    }, 8000);

    try {
        ledController.shutdown();
        if (servoWorker) {
            servoWorker.send({ type: 'shutdown' });
            await new Promise(resolve => servoWorker.once('exit', resolve));
        }
        if (wss) { try { wss.close(); } catch (e) { /* ignore */ } }
    } catch (error) {
        debugLog('Shutdown error: ' + (error.message || error), true);
    } finally {
        clearTimeout(forceExitTimer);
        process.exit(0);
    }
}

process.on('SIGINT',  () => cleanup('SIGINT'));
process.on('SIGTERM', () => cleanup('SIGTERM'));

// ===== Main =====
startServoWorker();
// WebSocket server starts once the worker signals 'ready'.
