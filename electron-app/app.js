/**
 * Sets the global tool orientation vector.
 * The vector describes the desired direction of the tool's local Z-axis
 * in world coordinates. The vector is normalised internally.
 *
 * @param {number} x - X component
 * @param {number} y - Y component
 * @param {number} z - Z component
 */
function setToolOrientationVector(x, y, z, rotation) {
    const vx = typeof x === 'number' ? x : 0;
    const vy = typeof y === 'number' ? y : 0;
    const vz = typeof z === 'number' ? z : -1;
    const length = Math.sqrt(vx * vx + vy * vy + vz * vz);

    if (length < 1e-6) {
        console.warn('setToolOrientationVector: vector too small, keeping previous orientation');
        return;
    }

    currentToolOrientation = {
        x: vx / length,
        y: vy / length,
        z: vz / length,
        rotation: typeof rotation === 'number' ? rotation : ((currentToolOrientation && currentToolOrientation.rotation) || 0)
    };

    console.log('Tool orientation set to:', currentToolOrientation);
}

/**
 * Main Application Logic
 * 
 * This file ties everything together and handles the UI interactions.
 * It's simple and beginner-friendly with clear step-by-step code.
 */

// Global variables
let statusUpdateInterval = null;
let statusWatchdogInterval = null;
let statusSetupTimer = null;
const STATUS_WATCHDOG_CHECK_MS = 150;
const STATUS_WATCHDOG_MAX_GAP_MS = 400;
const STATUS_FALLBACK_POLL_MAX_MS = 250;
let controlStatusInterval = null;
let serverDiagnosticsInterval = null;
let pendingStatusJoints = null;
let statusUiFramePending = false;
let lastHeavyUiUpdateAt = 0;
const HEAVY_UI_INTERVAL_MS = 100;
// Last good joint status from server (avoids UI flicker if a poll times out)
let lastGoodJointStatus = [];
// Tracks the angle we last commanded for jog buttons (avoids stale UI reads)
let jogCommandedAngles = [];
// Whether the Accel field defaults have been pushed to the servos for the
// current control session (reset when control is lost, so a later takeControl
// re-syncs - the servo's STS_ACC register otherwise keeps whatever value it
// last had, which is not necessarily what the UI shows).
let accelerationDefaultsSynced = false;
// Servo acceleration sent to every joint on connect (ST3215 register 0x29,
// units of 100 steps/s^2). The old default of 5 (500 steps/s^2) needed 114
// degrees of travel just to reach 100 deg/s, so on typical 20-60 degree moves
// every joint ran a pure accelerate/decelerate triangle peaking near 45 deg/s
// and the speed on Blockly / G-code / RAPID moves made no visible difference.
// 30 (3000 steps/s^2) reaches 40 deg/s in 0.15 s and 100 deg/s in 0.38 s
// (about 19 degrees), keeping a soft start without swallowing the speed.
const DEFAULT_JOINT_ACCELERATION = 30;
let robotArm3D = null; // 3D visualization instance
let useSimulatedAngles = false; // Whether to use simulated angles instead of real robot angles
let simulatedAngles = [0, 0, 0, 0]; // Simulated joint angles
const PI_SERVER_PORT = 8080; // ST3215 server port is fixed

/**
 * Formats a number for display, guarding against null/Infinity. IK
 * refinement reports Infinity when it can't find a solution (e.g. an
 * unreachable target) - that value becomes null after a JSON round-trip
 * over the WebSocket (JSON has no Infinity), so accuracy figures can
 * arrive as null even though the server never intended to send one.
 * @param {*} value
 * @param {number} decimals
 * @returns {string}
 */
function formatFiniteNumber(value, decimals) {
    return (typeof value === 'number' && isFinite(value)) ? value.toFixed(decimals) : 'unreachable';
}

// Movement mode - 'ptp' (point-to-point, all joints simultaneously) or
// 'linear' (Cartesian straight-line interpolation computed on the server).
let movementMode         = 'ptp';
let linearSpeedMmPerSec  = 50;
let linearStepMm         = 10.0;

// Cached raw URDF text - stored when loaded locally so it can be sent to the
// server after a WebSocket connection is established (the server needs it too).
let cachedUrdfText = null;

// If the preload bridge did not run, we provide a simple fallback here
// so that window.electronAPI is still available when nodeIntegration is enabled.
try {
    if (typeof window !== 'undefined' && typeof window.electronAPI === 'undefined' && typeof require === 'function') {
        const { ipcRenderer } = require('electron');
        const fs = require('fs');
        const path = require('path');

        window.electronAPI = {
            platform: process.platform,
            version: process.versions.electron,
            readTextFile: function(relativePath) {
                const bases = [
                    __dirname,
                    process.cwd(),
                    path.join(process.cwd(), 'electron-app')
                ];
                for (let i = 0; i < bases.length; i++) {
                    const fullPath = path.join(bases[i], relativePath);
                    try {
                        if (fs.existsSync(fullPath)) {
                            const content = fs.readFileSync(fullPath, 'utf8');
                            if (i > 0) {
                                console.log('[renderer fallback] readTextFile: loaded from', fullPath);
                            }
                            return content;
                        }
                    } catch (e) {
                        // try next base
                    }
                }
                console.error('[renderer fallback] readTextFile: not found for', relativePath);
                return null;
            },
            openVisualisationWindow: function() {
                try {
                    ipcRenderer.invoke('open-visualisation-window');
                } catch (e) {
                    console.error('[renderer fallback] openVisualisationWindow failed:', e);
                }
            }
        };

        console.log('[renderer] electronAPI fallback initialised.');
    }
} catch (e) {
    console.warn('[renderer] Failed to initialise electronAPI fallback:', e);
}

// Movement trace configuration (for 3D visualisation)
// We keep the last 100 samples of the end effector and each joint position.
const MOVEMENT_TRACE_MAX_POINTS = 100;
let endEffectorTraceEnabled = false;
let jointTracesEnabled = false;
let endEffectorTracePoints = []; // Array of { x, y, z } in mm
let jointTracesPoints = [];      // Array of arrays: one array per joint, each with { x, y, z } in mm

// Dead zone configuration (stored in memory and persisted to localStorage)
const DEAD_ZONES_STORAGE_KEY = 'robotArmDeadZones';
const SAFE_Z_STORAGE_KEY = 'robotArmSafeZHeight';
let deadZones = [];
let nextDeadZoneId = 1;
let safeZHeight = 300; // Default safe Z height in mm for routing over dead zones

// Tool orientation (direction vector for the tool's local Z-axis + optional spin rotation).
// Physical home (all joints 0°) has the tool pointing DOWN = {0,0,-1} in world frame.
// toolZAxisFromMatrix returns the negative Z column, matching this physical convention.
// rotation: degrees of spin around the tool Z-axis (0 = consistent world-aligned reference).
// null = free (no orientation constraint; all 6 joints used for positioning).
// {x,y,z,rotation} = locked to that tool vector.
let currentToolOrientation = null;

// Gripper servo positions shared by every programming paradigm: Blockly
// Open/Close Gripper, G-code M10/M11 and RAPID GripperOpen/GripperClose.
// The end tool maps angle -> 8-bit servo position as angle * 255 / 180, so
// 180° is the full 255 travel (fully open). Lower it (e.g. 141° ≈ 200/255)
// if the gripper should stop short of its end stop.
const GRIPPER_OPEN_ANGLE = 180;
const GRIPPER_CLOSED_ANGLE = 0;

function openGripper() { moveEndToolServo(GRIPPER_OPEN_ANGLE); }
function closeGripper() { moveEndToolServo(GRIPPER_CLOSED_ANGLE); }

// Exact commanded XYZ for jog moves - updated with precise step sizes so errors
// do not accumulate across sequential jogs. Reset to null after any non-jog move
// so the next jog sequence re-initialises from the actual arm position.
let jogCommandedPose = null;

/**
 * Updates stored position markers in 3D view if visualization and kinematics are ready.
 */
function update3DStoredPositionsIfAvailable() {
    try {
        if (!robotArm3D || typeof robotArm3D.updateStoredPositions !== 'function') {
            return;
        }
        if (typeof robotKinematics === 'undefined' || !robotKinematics.isConfigured || !robotKinematics.isConfigured()) {
            return;
        }
        if (typeof getAllPositions !== 'function') {
            return;
        }

        const positions = getAllPositions();
        const points = [];

        const keys = Object.keys(positions);
        for (let i = 0; i < keys.length; i++) {
            const num = keys[i];
            const pos = positions[num];
            if (!pos) continue;

            // XYZ-type positions already have their tool-tip coordinates -
            // no FK needed (and no dependence on the currently active tool).
            if (pos.type === 'xyz') {
                if (!pos.xyz) continue;
                points.push({ label: pos.label || `P${num}`, x: pos.xyz.x, y: pos.xyz.y, z: pos.xyz.z });
                continue;
            }

            if (!Array.isArray(pos.angles) || pos.angles.length === 0) {
                continue;
            }
            try {
                const pose = robotKinematics.forwardKinematics(pos.angles);
                if (!pose || !pose.position) continue;
                points.push({
                    label: pos.label || `P${num}`,
                    x: pose.position.x,
                    y: pose.position.y,
                    z: pose.position.z
                });
            } catch (e) {
                console.warn('Error computing FK for stored position', num, e);
            }
        }

        robotArm3D.updateStoredPositions(points);
    } catch (error) {
        console.error('update3DStoredPositionsIfAvailable error:', error);
    }
}

/**
 * Resolves a stored position object to a joint-angle array, regardless of
 * whether it was saved as angles or as an XYZ tool-tip target.
 *
 * For an XYZ-type position, this runs inverse kinematics AT CALL TIME against
 * whichever end tool is currently active (robotKinematics.getActiveEndTool()),
 * so the same stored XYZ point produces different joint angles depending on
 * which tool is attached - that's the whole point of storing it as XYZ rather
 * than as angles. Orientation is intentionally NOT part of the stored
 * position (per design) - it comes from whatever the caller's current
 * orientation context is (currentToolOrientation, same as manual XYZ jogging).
 *
 * @param {object} position - A stored position object from getPosition()/getPositionByName().
 * @returns {number[]|null} Joint angles in degrees, or null if it can't be resolved
 *   (missing data, kinematics not configured, or the XYZ target is unreachable).
 */
function resolvePositionToAngles(position) {
    if (!position) return null;
    const numJoints = getNumJoints();

    if (position.type === 'xyz') {
        if (!position.xyz || typeof robotKinematics === 'undefined' || !robotKinematics.isConfigured()) {
            return null;
        }
        // Seed IK from the arm's actual current pose when known (best convergence),
        // falling back to this position's last-computed preview angles.
        let seed;
        if (Array.isArray(lastGoodJointStatus) && lastGoodJointStatus.length > 0) {
            seed = lastGoodJointStatus.map(j => (j && typeof j.angleDegrees === 'number' && !isNaN(j.angleDegrees)) ? j.angleDegrees : 0);
        } else if (Array.isArray(position.angles)) {
            seed = position.angles.slice();
        } else {
            seed = new Array(numJoints).fill(0);
        }
        const target = currentToolOrientation
            ? { x: position.xyz.x, y: position.xyz.y, z: position.xyz.z, orientation: currentToolOrientation }
            : { x: position.xyz.x, y: position.xyz.y, z: position.xyz.z };
        try {
            return robotKinematics.inverseKinematics(target, seed) || null;
        } catch (e) {
            console.warn('IK failed resolving XYZ stored position:', e);
            return null;
        }
    }

    // Angles type (also the default for legacy positions saved before this field existed).
    if (!Array.isArray(position.angles) || position.angles.length === 0) return null;
    const targetAngles = [];
    for (let i = 0; i < numJoints; i++) {
        targetAngles.push(typeof position.angles[i] === 'number' ? position.angles[i] : 0);
    }
    return targetAngles;
}

/**
 * Looks up a stored position by number and resolves it to joint angles.
 * Convenience wrapper around resolvePositionToAngles() for callers (Blockly
 * generated code, in particular) that only have the position number at hand.
 * @param {number} positionNumber
 * @returns {number[]|null}
 */
function resolveStoredPositionAngles(positionNumber) {
    if (typeof getPosition !== 'function') return null;
    return resolvePositionToAngles(getPosition(positionNumber));
}

/**
 * Moves the arm to a stored position object. In PTP mode this is a dead-zone
 * aware joint move that approaches descents from above, exactly as the
 * programming modes do (they all share moveToStoredAnglesWithApproach). In
 * Linear mode (Pendant Control card) the tool tip instead travels in a
 * straight line to the position's XYZ via moveToXYZ. Works for both
 * angles-type and XYZ-type positions (see resolvePositionToAngles).
 * @param {object} position
 * @param {number} [speedDegreesPerSecond=40]
 * @returns {Promise<boolean>} true if the move was dispatched, false if the position couldn't be resolved or was refused
 */
async function moveToStoredPositionEntry(position, speedDegreesPerSecond = 40) {
    const targetAngles = resolvePositionToAngles(position);
    if (!targetAngles) {
        const label = position && position.label ? `"${position.label}"` : 'position';
        const reason = position && position.type === 'xyz'
            ? 'its XYZ target is unreachable with the current tool'
            : 'it has no joint angles saved';
        showAppMessage(`Could not move to ${label} - ${reason}.`);
        return false;
    }

    // Linear mode (Pendant Control card): the tool tip travels in a straight
    // line to the stored position's XYZ through the same Cartesian mover the
    // XYZ jog uses, at the card's tool speed and with the card's tool
    // orientation. The joint-space move below is PTP: every joint heads for
    // its taught angle at once and the tip sweeps a curve.
    if (movementMode === 'linear' && typeof robotKinematics !== 'undefined' && robotKinematics.isConfigured()) {
        let target = null;
        if (position.type === 'xyz' && position.xyz) {
            target = { x: position.xyz.x, y: position.xyz.y, z: position.xyz.z };
        } else {
            try {
                target = robotKinematics.forwardKinematics(targetAngles).position;
            } catch (e) {
                target = null;
            }
        }
        if (target && [target.x, target.y, target.z].every(v => typeof v === 'number' && isFinite(v))) {
            await moveToXYZ(target.x, target.y, target.z, currentToolOrientation, false);
            return true;
        }
        console.warn('moveToStoredPositionEntry: could not derive an XYZ target, falling back to joint move');
    }

    return moveToStoredAnglesWithApproach(null, targetAngles, speedDegreesPerSecond, showAppMessage);
}

/**
 * Updates the kinematics matrices panel for the current pose.
 * If jointAnglesOverride is provided, uses that; otherwise tries to use the latest joint angles.
 * @param {Array} jointAnglesOverride - Optional array of joint angles in degrees
 */
function updateKinematicsMatrices(jointAnglesOverride) {
    const display = document.getElementById('kinematicsMatricesDisplay');
    if (!display) {
        return;
    }

    const showPlainMessage = function (message) {
        display.textContent = message;
        delete display.dataset.layoutKey;
    };

    if (!robotKinematics || typeof robotKinematics.isConfigured !== 'function' || !robotKinematics.isConfigured()) {
        showPlainMessage('Kinematics not configured. Load a URDF configuration first.');
        return;
    }

    let angles = jointAnglesOverride;

    // If not provided, try to use current joint angles from the visualization
    if (!angles || !Array.isArray(angles) || angles.length === 0) {
        if (robotArm3D && Array.isArray(robotArm3D.jointAngles) && robotArm3D.jointAngles.length > 0) {
            angles = robotArm3D.jointAngles.slice();
        } else {
            // Still draw the cards (at 0°) so the layout and End Tool panel are there before the first status arrives
            angles = new Array(robotKinematics.getJointCount()).fill(0);
        }
    }

    try {
        const fkSteps = robotKinematics.getForwardKinematicsSteps(angles);
        const steps = fkSteps.steps || [];

        if (steps.length === 0) {
            display.textContent = 'No steps available.';
            return;
        }

        // The cards are built once per step layout and then updated in place:
        // this runs on every status push, and rebuilding the DOM each time
        // would be wasteful and would kill the End Tool panel (which lives
        // inside the last card) and any angle box the user is typing in.
        const revoluteCount = robotKinematics.getJointCount();
        const layoutKey = steps.map(s => s.name + '@' + s.index).join('|') + '#' + (useSimulatedAngles ? 'sim' : 'live');
        if (display.dataset.layoutKey !== layoutKey) {
            buildKinematicsStepCards(display, steps, revoluteCount);
            display.dataset.layoutKey = layoutKey;
        }

        steps.forEach((step, s) => {
            const card = document.getElementById(`kinStep${s}`);
            if (!card) return;
            const isJoint = s < revoluteCount;
            const T = step.transform || [];
            const px = ((T[0] && T[0][3]) || 0) * 1000;
            const py = ((T[1] && T[1][3]) || 0) * 1000;
            const pz = ((T[2] && T[2][3]) || 0) * 1000;

            if (isJoint) {
                const liveEl = document.getElementById(`kinStep${s}Live`);
                if (liveEl) liveEl.textContent = (step.angleInput != null ? step.angleInput : 0).toFixed(1) + '°';
                const inputEl = document.getElementById(`kinStep${s}Input`);
                // Don't fight the user: only refresh a simulated-angle box when it isn't focused
                if (inputEl && document.activeElement !== inputEl) {
                    const v = step.angleInput != null ? step.angleInput : 0;
                    if (parseFloat(inputEl.value) !== v) inputEl.value = Number(v.toFixed(2));
                }
                const usedEl = document.getElementById(`kinStep${s}Used`);
                if (usedEl) usedEl.textContent = ((step.angleUsed != null ? step.angleUsed : 0) * Math.PI / 180).toFixed(4) + ' rad';
                const thetaRad = (step.angleUsed != null ? step.angleUsed : 0) * Math.PI / 180;
                const thetaEl = document.getElementById(`kinStep${s}Theta`);
                if (thetaEl) thetaEl.textContent = 'θ = ' + thetaRad.toFixed(3) + ' rad';
                const cosEl = document.getElementById(`kinStep${s}Cos`);
                if (cosEl) cosEl.textContent = Math.cos(thetaRad).toFixed(3);
                const sinEl = document.getElementById(`kinStep${s}Sin`);
                if (sinEl) sinEl.textContent = Math.sin(thetaRad).toFixed(3);
                const vEl = document.getElementById(`kinStep${s}V`);
                if (vEl) vEl.textContent = (1 - Math.cos(thetaRad)).toFixed(3);
            }
            const posEl = document.getElementById(`kinStep${s}Pos`);
            if (posEl) posEl.textContent = `X=${px.toFixed(1)}, Y=${py.toFixed(1)}, Z=${pz.toFixed(1)}`;

            // Fill the four matrices: Origin (O), Rotation (R), Joint = O×R (J), Running product (M)
            fillKinematicsMatrix(`kinStep${s}O`, step.originMatrix);
            fillKinematicsMatrix(`kinStep${s}R`, step.rotationMatrix);
            fillKinematicsMatrix(`kinStep${s}J`, step.jointMatrix);
            fillKinematicsMatrix(`kinStep${s}M`, T);
        });
    } catch (error) {
        console.error('updateKinematicsMatrices error:', error);
        showPlainMessage('Error calculating matrices: ' + error.message);
    }
}

/**
 * Builds the step cards for the Kinematics tab (structure only; values are
 * filled in by updateKinematicsMatrices). Revolute-joint cards carry that
 * joint's angle - a text box when simulating, a live read-out otherwise -
 * so the angles can be worked with right next to their matrices. The last
 * (tool) card's title carries the fitted-tool status and a Re-check button.
 * @param {HTMLElement} display
 * @param {Array} steps
 * @param {number} revoluteCount
 */
function buildKinematicsStepCards(display, steps, revoluteCount) {
    const swatch = (cls, text) => `<span class="kin-key ${cls}">${text}</span>`;

    let html = '';
    html += '<div class="kinematics-steps">';
    const infoAttr = (text) => ` data-info="${String(text).replace(/&/g, '&amp;').replace(/"/g, '&quot;')}"`;
    html += `<h3${infoAttr(
        'Each joint contributes one transform Combined<sub>i</sub> = Translation<sub>i</sub> × Rotation(axis<sub>i</sub>, θ<sub>i</sub>). ' +
        'The running product T<sub>0…i</sub> = T<sub>0…i−1</sub> × Combined<sub>i</sub> is where that joint\'s frame ends up in the base frame, ' +
        'and the last card\'s running product is the tool-tip pose the rest of the app uses. ' +
        'Rotation entries are unitless; the last column is translation in millimetres. ' +
        'Each card is colour-coded: origin values from the URDF, the axis the joint turns about, the entries the angle θ changes, ' +
        'and the resulting position of that frame. Open the (i) on a card for what its matrices mean for that joint.'
    )}>Forward Kinematics Matrices (Base → Joint / Tool)</h3>`;
    html += '<p class="kin-colour-key">Colour key: ' +
        swatch('kin-hl-origin', 'Origin (URDF xyz / rpy)') + ' ' +
        swatch('kin-hl-axis', 'Axis (the component the joint turns about)') + ' ' +
        swatch('kin-hl-angle', 'Angle θ (entries that change as the joint moves)') + ' ' +
        swatch('kin-hl-position', 'Resulting position of this frame') + '</p>';

    steps.forEach((step, s) => {
        const name = step.name || `Step ${step.index}`;
        const isJoint = s < revoluteCount;
        const origin = step.origin || { x: 0, y: 0, z: 0 };
        const axis = step.axis || { x: 0, y: 0, z: 0 };
        const hasRpy = Math.abs(origin.roll || 0) > 1e-9 || Math.abs(origin.pitch || 0) > 1e-9 || Math.abs(origin.yaw || 0) > 1e-9;

        // Which rotation-matrix entries the angle drives depends on the axis:
        // for an axis-aligned joint the row and column of that axis stay fixed
        // (its diagonal entry is the 1), and the other 2×2 block holds cos/sin.
        const comps = [Math.abs(axis.x || 0), Math.abs(axis.y || 0), Math.abs(axis.z || 0)];
        const nonZero = comps.filter(v => v > 1e-9).length;
        const k = comps.indexOf(Math.max(...comps));
        const rotationClass = (r, c) => {
            if (r === 3 || c === 3) return '';
            if (nonZero !== 1) return 'kin-hl-angle';
            if (r === k && c === k) return 'kin-hl-axis';
            if (r !== k && c !== k) return 'kin-hl-angle';
            return '';
        };
        const originClass = (r, c) => (r < 3 && c === 3) ? 'kin-hl-origin' : (hasRpy && r < 3 && c < 3 ? 'kin-hl-origin-rot' : '');
        // Combined_i = Translation × Rotation: the translation is the origin's (a pure
        // rotation adds none); the 3×3 is Origin's rpy rotation × Rotation(axis, θ).
        const jointClass = (r, c) => (r < 3 && c === 3) ? 'kin-hl-origin' : (r < 3 && c < 3 ? 'kin-hl-angle' : '');
        const runningClass = (r, c) => (r < 3 && c === 3) ? 'kin-hl-position' : '';

        html += `<div class="kinematics-step" id="kinStep${s}">`;
        const stepInfo = infoAttr(kinematicsStepInfoText(s, isJoint, name, axis, nonZero, k, hasRpy, s === steps.length - 1));
        if (s === steps.length - 1) {
            html += `<h4 class="kin-tool-title"${stepInfo}><span>${isJoint ? `Joint ${s + 1}` : 'Tool'} - ${name} (step ${step.index})</span>` +
                `<span class="end-tool-state" id="endToolState" title="">–</span>` +
                `<button class="btn btn-small btn-secondary" onclick="refreshEndTool()">Re-check tool</button></h4>`;
        } else {
            html += `<h4${stepInfo}>${isJoint ? `Joint ${s + 1}` : 'Tool'} - ${name} (step ${step.index})</h4>`;
        }
        html += '<div class="kin-step-top">';
        html += '<table class="kinematics-step-info"><tbody>';
        if (isJoint) {
            if (useSimulatedAngles) {
                html += `<tr><td>${swatch('kin-hl-angle', 'Simulated angle')}</td><td><input type="number" class="kinematics-angle-input" id="kinStep${s}Input" step="0.1" min="-180" max="180" value="0" onchange="setKinematicsSimulatedAngle(${s}, this.value)"> °</td></tr>`;
            } else {
                html += `<tr><td>${swatch('kin-hl-angle', 'Live angle')}</td><td><span class="kinematics-angle-live" id="kinStep${s}Live">–</span></td></tr>`;
            }
            html += `<tr><td>${swatch('kin-hl-angle', 'θ')} (radians)</td><td id="kinStep${s}Used">–</td></tr>`;
        }
        html += `<tr><td>${swatch('kin-hl-origin', 'Origin')} xyz (m)</td><td>(${(origin.x || 0).toFixed(3)}, ${(origin.y || 0).toFixed(3)}, ${(origin.z || 0).toFixed(3)})` +
            (hasRpy ? ` &nbsp; rpy (rad) (${(origin.roll || 0).toFixed(3)}, ${(origin.pitch || 0).toFixed(3)}, ${(origin.yaw || 0).toFixed(3)})` : '') + '</td></tr>';
        if (isJoint) {
            html += `<tr><td>${swatch('kin-hl-axis', 'Axis')}</td><td>(${(axis.x || 0).toFixed(3)}, ${(axis.y || 0).toFixed(3)}, ${(axis.z || 0).toFixed(3)})` +
                (nonZero === 1 ? ` - turns about ${['X', 'Y', 'Z'][k]}` : '') + '</td></tr>';
        }
        html += `<tr><td>${swatch('kin-hl-position', 'Position')} (mm)</td><td id="kinStep${s}Pos">–</td></tr>`;
        html += '</tbody></table>';
        html += '<div class="kin-schematic-wrap">' + kinematicsArmSchematicSvg(steps, s, revoluteCount) + '</div>';
        html += '</div>';

        // How θ produces the nine rotation entries: the symbolic R for this axis,
        // with the live cos θ / sin θ values it is evaluated from.
        if (isJoint) {
            html += kinematicsRotationDerivationHtml(s, axis, nonZero, k, rotationClass);
        }

        // Joint transform: Translation × Rotation = Combined_i   (tool steps have no rotation)
        html += '<div class="kin-matrix-row">';
        if (isJoint) {
            html += kinematicsMatrixHtml(`kinStep${s}O`, 'Translation<sub>' + (s + 1) + '</sub> (URDF origin)', originClass);
            html += '<div class="kin-op">×</div>';
            html += kinematicsMatrixHtml(`kinStep${s}R`, `Rotation(axis, <span id="kinStep${s}Theta">–</span>)`, rotationClass);
            html += '<div class="kin-op">=</div>';
            html += kinematicsMatrixHtml(`kinStep${s}J`, 'Combined<sub>' + (s + 1) + '</sub> (this joint)', jointClass);
        } else {
            html += kinematicsMatrixHtml(`kinStep${s}J`, 'T<sub>tool</sub> (fixed offset)', originClass);
        }
        html += '</div>';

        // Running product
        html += '<div class="kin-matrix-row kin-running-row">';
        html += `<div class="kin-op kin-running-label">${s === 0 ? 'T<sub>0…1</sub> = Combined<sub>1</sub>' : `T<sub>0…${isJoint ? s + 1 : 'tool'}</sub> = T<sub>0…${s}</sub> × Combined<sub>${isJoint ? s + 1 : 'tool'}</sub>`} →</div>`;
        html += kinematicsMatrixHtml(`kinStep${s}M`, 'Running product (base → this frame)', runningClass);
        html += '</div>';

        html += '</div>';
    });

    html += '</div>';
    display.innerHTML = html;

    // The headings were just re-created - give them their (i) buttons
    if (typeof decorateInfoTitles === 'function') decorateInfoTitles(display);

    // The status span was just re-created - fill it in
    if (typeof renderEndToolPanel === 'function') renderEndToolPanel();
}

/**
 * A small static side-view schematic of the arm (URDF X to the right, Z up,
 * zero pose) for a Kinematics step card, with one joint - or the tool tip -
 * highlighted. Link positions are accumulated from the step origins, so the
 * drawing follows whatever URDF is loaded. Nothing animates.
 * @param {Array} steps - FK steps (origin xyz in metres, axis)
 * @param {number} highlight - index into steps to highlight
 * @param {number} revoluteCount - steps before this index are joints
 * @returns {string} SVG markup
 */
function kinematicsArmSchematicSvg(steps, highlight, revoluteCount) {
    // Frame positions at zero pose: running sum of the origins (x and z only).
    const pts = [];
    let x = 0, z = 0;
    steps.forEach(function (step) {
        const o = step.origin || {};
        x += (o.x || 0) * 1000;
        z += (o.z || 0) * 1000;
        pts.push({ x: x, z: z });
    });
    if (!pts.length) return '';

    // Fit into the view box with a margin, keeping the base at the bottom.
    const W = 180, H = 200, M = 22;
    const xs = pts.map(function (p) { return p.x; }).concat([0]);
    const zs = pts.map(function (p) { return p.z; }).concat([0]);
    const minX = Math.min.apply(null, xs), maxX = Math.max.apply(null, xs);
    const minZ = Math.min.apply(null, zs), maxZ = Math.max.apply(null, zs);
    const scale = Math.min((W - 2 * M) / Math.max(maxX - minX, 1), (H - 2 * M) / Math.max(maxZ - minZ, 1));
    const sx = function (v) { return M + (v - minX) * scale + ((W - 2 * M) - (maxX - minX) * scale) / 2; };
    const sz = function (v) { return H - M - (v - minZ) * scale; };

    const hl = steps[highlight];
    const hlIsJoint = highlight < revoluteCount;
    const hlPt = pts[highlight];
    const baseX = sx(0), baseZ = sz(0);

    let svg = '<svg class="kin-schematic" viewBox="0 0 ' + W + ' ' + H + '" width="' + W + '" height="' + H + '" ' +
        'role="img" aria-label="Arm schematic highlighting ' + (hlIsJoint ? 'joint ' + (highlight + 1) : 'the tool') + '">';

    // Ground and base plinth
    svg += '<line x1="' + (baseX - 40) + '" y1="' + baseZ + '" x2="' + (baseX + 40) + '" y2="' + baseZ + '" class="kin-sch-ground"/>';
    svg += '<rect x="' + (baseX - 14) + '" y="' + (baseZ - 6) + '" width="28" height="6" rx="2" class="kin-sch-base"/>';

    // Links: base -> frame 1 -> ... -> last frame
    let prev = { x: baseX, z: baseZ };
    pts.forEach(function (p, i) {
        const cx = sx(p.x), cz = sz(p.z);
        const active = i === highlight || i === highlight - 1 && false;
        svg += '<line x1="' + prev.x + '" y1="' + prev.z + '" x2="' + cx + '" y2="' + cz + '" class="kin-sch-link' +
            (i === highlight ? ' kin-sch-link-active' : '') + '"/>';
        prev = { x: cx, z: cz };
    });

    // Joints (circles) and tool tip (triangle)
    pts.forEach(function (p, i) {
        const cx = sx(p.x), cz = sz(p.z);
        const isJoint = i < revoluteCount;
        const active = i === highlight;
        if (isJoint) {
            svg += '<circle cx="' + cx + '" cy="' + cz + '" r="' + (active ? 7 : 4.5) + '" class="kin-sch-joint' + (active ? ' kin-sch-active' : '') + '"/>';
        } else if (i === pts.length - 1) {
            svg += '<path d="M' + (cx - 6) + ' ' + (cz - 9) + ' L' + (cx + 6) + ' ' + (cz - 9) + ' L' + cx + ' ' + (cz + 3) + ' Z" class="kin-sch-tool' +
                (active ? ' kin-sch-active' : '') + '"/>';
        } else {
            svg += '<circle cx="' + cx + '" cy="' + cz + '" r="3" class="kin-sch-fixed' + (active ? ' kin-sch-active' : '') + '"/>';
        }
    });

    // Highlight: glow ring, axis cue and label
    if (hlPt) {
        const cx = sx(hlPt.x), cz = sz(hlPt.z);
        svg += '<circle cx="' + cx + '" cy="' + cz + '" r="13" class="kin-sch-ring"/>';
        if (hlIsJoint && hl.axis) {
            const a = hl.axis;
            const comps = [Math.abs(a.x || 0), Math.abs(a.y || 0), Math.abs(a.z || 0)];
            const k = comps.indexOf(Math.max.apply(null, comps));
            if (k === 1) {
                // Pitch about Y (out of the page): rotation arc in the drawing plane
                svg += '<path d="M' + (cx - 17) + ' ' + (cz + 6) + ' A18 18 0 1 1 ' + (cx + 17) + ' ' + (cz + 6) + '" class="kin-sch-axis"/>';
                svg += '<path d="M' + (cx + 17) + ' ' + (cz + 6) + ' l-6 -1 l4 5 z" class="kin-sch-axis-head"/>';
            } else if (k === 2) {
                // Yaw/roll about Z: vertical dashed axis with a small ellipse
                svg += '<line x1="' + cx + '" y1="' + (cz - 26) + '" x2="' + cx + '" y2="' + (cz + 26) + '" class="kin-sch-axis kin-sch-axis-line"/>';
                svg += '<ellipse cx="' + cx + '" cy="' + (cz - 18) + '" rx="12" ry="4" class="kin-sch-axis"/>';
            } else {
                // Roll about X: horizontal dashed axis with a small ellipse
                svg += '<line x1="' + (cx - 26) + '" y1="' + cz + '" x2="' + (cx + 26) + '" y2="' + cz + '" class="kin-sch-axis kin-sch-axis-line"/>';
                svg += '<ellipse cx="' + (cx + 18) + '" cy="' + cz + '" rx="4" ry="12" class="kin-sch-axis"/>';
            }
        }
        const label = hlIsJoint ? 'J' + (highlight + 1) : 'Tool';
        const lx = Math.min(W - 22, Math.max(18, cx + (cx > W / 2 ? -30 : 30)));
        const lz = Math.max(12, cz - 20);
        svg += '<text x="' + lx + '" y="' + lz + '" class="kin-sch-label">' + label + '</text>';
    }

    // Axis key in the corner
    svg += '<text x="6" y="' + (H - 5) + '" class="kin-sch-key">X →  Z ↑</text>';
    svg += '</svg>';
    return svg;
}

/**
 * Explanation shown by the (i) on a kinematics step card: what this joint's
 * origin, axis, rotation, T_i and running product mean, worded for the
 * axis it actually turns about.
 * @param {number} s - step index
 * @param {boolean} isJoint - revolute joint (true) or fixed tool step (false)
 * @param {string} name - URDF joint name
 * @param {{x:number,y:number,z:number}} axis
 * @param {number} nonZero - non-zero axis components
 * @param {number} k - dominant axis component index
 * @param {boolean} hasRpy - origin carries a roll/pitch/yaw rotation
 * @param {boolean} isLast - last card (tool tip)
 * @returns {string} HTML
 */
function kinematicsStepInfoText(s, isJoint, name, axis, nonZero, k, hasRpy, isLast) {
    if (!isJoint) {
        return 'The tool step has no joint angle: <strong>T<sub>tool</sub></strong> is a fixed offset holding where the end tool\'s ' +
            'tip sits relative to the last joint\'s frame, taken from the active end tool\'s entry in the URDF. ' +
            'Multiplying it onto the running product gives the tool-tip position used for XYZ moves, stored XYZ positions and the ' +
            '3D view. A different end tool changes this offset and nothing else - Re-check tool re-reads which one is fitted.';
    }
    const n = s + 1;
    const axisName = ['X', 'Y', 'Z'][k];
    const neg = [axis.x, axis.y, axis.z][k] < 0;
    const prev = s === 0 ? 'the base' : 'joint ' + s + '\'s frame';
    let text = '<strong>Joint ' + n + '</strong> (' + name + ') turns about ';
    if (nonZero === 1) {
        text += 'its own <strong>' + (neg ? '−' : '') + axisName + '</strong> axis. ';
    } else {
        text += 'a tilted axis, so its rotation matrix uses Rodrigues\' formula with c = cos θ, s = sin θ and v = 1 − c. ';
    }
    text += '<strong>Translation<sub>' + n + '</sub></strong> is the fixed offset from ' + prev + ' given by the URDF origin: the xyz (in metres, ' +
        'shown here in mm) is the link length' + (hasRpy ? ', and its rpy turns the frame before the joint rotates' : '') + '. ';
    text += '<strong>Rotation(axis, θ)</strong> is built from the joint angle, θ = angle × π/180. ';
    if (nonZero === 1) {
        text += 'The ' + axisName + ' row and column stay fixed (the diagonal entry is 1) and cos θ and sin θ fill the other 2×2 block' +
            (neg ? ' with the sine signs swapped, because a negative axis direction rotates by −θ' : '') + '. ';
    }
    text += '<strong>Combined<sub>' + n + '</sub> = Translation<sub>' + n + '</sub> × Rotation</strong> is this joint\'s complete transform. ' +
        'The <strong>running product</strong> ' + (s === 0 ? 'T<sub>0…1</sub> = Combined<sub>1</sub>' :
            'T<sub>0…' + n + '</sub> = T<sub>0…' + s + '</sub> × Combined<sub>' + n + '</sub>') +
        ' chains every transform from the base; its last column is where this joint\'s frame sits in base coordinates (the Position row). ' +
        'Change the angle and only the highlighted entries move' + (isLast ? '; this is the final frame, so it is the tool-tip pose' : '') + '.';
    return text;
}

/**
 * HTML showing how a joint's 3×3 rotation entries are derived from θ: the
 * symbolic matrix for its axis plus the live cos θ / sin θ values.
 *
 * Axis-aligned joints get the familiar single-axis forms (a negative axis
 * direction flips the sign of the sin entries, since it rotates by −θ):
 *   X: [1 0 0; 0 c −s; 0 s c]   Y: [c 0 s; 0 1 0; −s 0 c]   Z: [c −s 0; s c 0; 0 0 1]
 * Any other axis uses Rodrigues' formula with c = cos θ, s = sin θ, v = 1 − c.
 * @param {number} s - step index (for element ids)
 * @param {{x:number,y:number,z:number}} axis
 * @param {number} nonZero - how many axis components are non-zero
 * @param {number} k - index of the dominant axis component
 * @param {function(number, number): string} rotationClass - highlight class for a cell
 */
function kinematicsRotationDerivationHtml(s, axis, nonZero, k, rotationClass) {
    const C = 'cos θ', S = 'sin θ', NS = '−sin θ';
    let sym, about, values;
    if (nonZero === 1) {
        const neg = [axis.x, axis.y, axis.z][k] < 0;
        const sp = neg ? NS : S, sn = neg ? S : NS; // sin entries swap sign for a negative axis
        sym = [
            [['1', '0', '0'], ['0', C, sn], ['0', sp, C]],
            [[C, '0', sp], ['0', '1', '0'], [sn, '0', C]],
            [[C, sn, '0'], [sp, C, '0'], ['0', '0', '1']]
        ][k];
        about = `Rotation about ${neg ? '−' : ''}${['X', 'Y', 'Z'][k]} by θ`;
        values = `cos θ = <span id="kinStep${s}Cos">–</span> &nbsp; sin θ = <span id="kinStep${s}Sin">–</span>`;
    } else {
        // Rodrigues' rotation formula for a unit axis (x, y, z)
        sym = [
            ['c + x²v', 'xyv − zs', 'xzv + ys'],
            ['xyv + zs', 'c + y²v', 'yzv − xs'],
            ['xzv − ys', 'yzv + xs', 'c + z²v']
        ];
        const len = Math.hypot(axis.x || 0, axis.y || 0, axis.z || 0) || 1;
        about = 'Rotation about a general axis (Rodrigues)';
        values = `x, y, z = ${(axis.x / len).toFixed(3)}, ${(axis.y / len).toFixed(3)}, ${(axis.z / len).toFixed(3)} &nbsp; ` +
            `c = cos θ = <span id="kinStep${s}Cos">–</span> &nbsp; s = sin θ = <span id="kinStep${s}Sin">–</span> &nbsp; v = 1 − c = <span id="kinStep${s}V">–</span>`;
    }

    let html = '<div class="kin-derivation">';
    html += `<div class="kin-derivation-label">${about} - the 9 rotation entries come from θ:</div>`;
    html += '<table class="kinematics-matrix kin-symbolic"><tbody>';
    for (let r = 0; r < 3; r++) {
        html += '<tr>';
        for (let c = 0; c < 3; c++) {
            const cls = rotationClass ? rotationClass(r, c) : '';
            html += `<td${cls ? ` class="${cls}"` : ''}>${sym[r][c]}</td>`;
        }
        html += '</tr>';
    }
    html += '</tbody></table>';
    html += `<div class="kin-derivation-values">${values}</div>`;
    html += '</div>';
    return html;
}

/**
 * HTML for one captioned 4×4 matrix with per-cell ids (`${idPrefix}${r}${c}`)
 * and highlight classes chosen by cellClass(r, c).
 */
function kinematicsMatrixHtml(idPrefix, caption, cellClass) {
    let html = '<div class="kin-matrix-block">';
    html += `<div class="kin-matrix-caption">${caption}</div>`;
    html += '<table class="kinematics-matrix"><tbody>';
    for (let r = 0; r < 4; r++) {
        html += '<tr>';
        for (let c = 0; c < 4; c++) {
            const cls = cellClass ? cellClass(r, c) : '';
            html += `<td id="${idPrefix}${r}${c}"${cls ? ` class="${cls}"` : ''}>–</td>`;
        }
        html += '</tr>';
    }
    html += '</tbody></table></div>';
    return html;
}

/**
 * Writes a 4×4 matrix (metres) into the cells created by kinematicsMatrixHtml.
 */
function fillKinematicsMatrix(idPrefix, M) {
    if (!M) return;
    for (let r = 0; r < 4; r++) {
        const row = M[r] || [0, 0, 0, 0];
        for (let c = 0; c < 4; c++) {
            const cell = document.getElementById(`${idPrefix}${r}${c}`);
            if (!cell) continue;
            const v = row[c] || 0;
            cell.textContent = c === 3 ? (r === 3 ? '1' : (v * 1000).toFixed(1)) : v.toFixed(3);
        }
    }
}

/**
 * A simulated angle was edited in a Kinematics step card.
 * @param {number} jointIndex - 0-based
 * @param {string|number} value
 */
function setKinematicsSimulatedAngle(jointIndex, value) {
    const numJoints = getRevoluteJointCount();
    while (simulatedAngles.length < numJoints) simulatedAngles.push(0);
    const v = parseFloat(value);
    simulatedAngles[jointIndex] = isFinite(v) ? v : 0;
    // Keep the 3D tab's simulation boxes in step so updateSimulatedVisualization reads the same values
    const simInput = document.getElementById(`simJoint${jointIndex + 1}`);
    if (simInput) simInput.value = simulatedAngles[jointIndex];
    updateKinematicsMatrices(simulatedAngles);
    if (useSimulatedAngles && typeof updateSimulatedVisualization === 'function') {
        updateSimulatedVisualization();
    }
}

// ===== Helper Functions =====

/** Default number of motorised joints (servos) on the arm */
const DEFAULT_NUM_JOINTS = 6;

/**
 * Gets the number of controllable joints (servos) from settings.
 * @returns {number} Number of joints (default: 6)
 */
function getNumJoints() {
    const numJointsInput = document.getElementById('numJoints');
    if (numJointsInput) {
        const num = parseInt(numJointsInput.value, 10);
        return isNaN(num) || num < 1 ? DEFAULT_NUM_JOINTS : num;
    }
    return DEFAULT_NUM_JOINTS;
}

/**
 * Revolute joint count from loaded URDF, or settings if URDF not loaded.
 * @returns {number}
 */
function getRevoluteJointCount() {
    if (typeof robotKinematics !== 'undefined' &&
        robotKinematics &&
        typeof robotKinematics.isConfigured === 'function' &&
        robotKinematics.isConfigured()) {
        return robotKinematics.getJointCount();
    }
    return getNumJoints();
}

/**
 * Build a joint-angle array sized for URDF forward/inverse kinematics.
 * @param {Array<number>} jointAngles - Raw angles (e.g. from joint status)
 * @returns {Array<number>}
 */
function getJointAnglesForKinematics(jointAngles) {
    const fkJointCount = getRevoluteJointCount();
    const anglesForFk = [];

    for (let i = 0; i < fkJointCount; i++) {
        const angle = jointAngles[i];
        if (typeof angle === 'number' && !isNaN(angle)) {
            anglesForFk.push(angle);
        } else {
            anglesForFk.push(0);
        }
    }

    return anglesForFk;
}

/**
 * True when URDF defines a fixed tool-mount frame (7th kinematic coordinate, not a servo).
 * @returns {boolean}
 */
function hasToolMountCoordinate() {
    return typeof robotKinematics !== 'undefined' &&
        robotKinematics &&
        robotKinematics.fixedToolJoints &&
        robotKinematics.fixedToolJoints.length > 0;
}

/**
 * Total kinematic coordinates: revolute joints plus optional fixed tool mount.
 * @returns {number}
 */
function getKinematicCoordinateCount() {
    let count = getRevoluteJointCount();
    if (hasToolMountCoordinate()) {
        count += 1;
    }
    return count;
}

/**
 * How many joint angle inputs to show (revolute only; tool mount has no angle).
 * @returns {number}
 */
function getJointAngleControlCount() {
    return getRevoluteJointCount();
}

/**
 * True if a G-code command specifies any J1..Jn joint angles.
 * @param {Object} params
 * @returns {boolean}
 */
function commandHasJointAngleParams(params) {
    if (!params) {
        return false;
    }
    const numJoints = getNumJoints();
    for (let i = 1; i <= numJoints; i++) {
        if (params['J' + i] !== undefined) {
            return true;
        }
    }
    return false;
}

/**
 * Updates the UI to reflect the current number of joints setting
 * This regenerates all joint-related UI elements
 */
function updateJointUI() {
    const numJoints = getNumJoints();
    
    // Update simulated angles array to match number of joints
    while (simulatedAngles.length < numJoints) {
        simulatedAngles.push(0);
    }
    while (simulatedAngles.length > numJoints) {
        simulatedAngles.pop();
    }
    
    // Regenerate joint status cards
    generateJointStatusCards();
    
    // Regenerate joint controls
    generateJointControls();
    
    // Regenerate quick movement buttons
    generateQuickMovementButtons();
    
    // Regenerate simulated angle controls
    generateSimulatedAngleControls();
}

/**
 * Generates combined joint status + control cards dynamically
 * Uses joint limits from the URDF (via robotKinematics) when available,
 * so each joint's input range matches its real allowed angles.
 */
function generateJointStatusCards() {
    const container = document.getElementById('jointStatusGrid');
    if (!container) return;
    
    const numJoints = getNumJoints();

    // Try to read joint limits from kinematics (URDF) so we can
    // show them in the UI and also use them when clamping in moveJoint.
    let jointConfigsForLimits = [];
    try {
        if (typeof robotKinematics !== 'undefined' &&
            robotKinematics &&
            typeof robotKinematics.isConfigured === 'function' &&
            robotKinematics.isConfigured() &&
            typeof robotKinematics.getJointConfigs === 'function') {
            jointConfigsForLimits = robotKinematics.getJointConfigs() || [];
        }
    } catch (e) {
        console.warn('generateJointStatusCards: could not read kinematics joint limits, falling back to open range', e);
    }

    let html = '';
    
    for (let i = 1; i <= numJoints; i++) {
        // Angle label includes URDF min-max when available.
        let angleLabel = 'Angle:';
        const cfg = jointConfigsForLimits[i - 1];
        if (cfg && cfg.limits) {
            const lower = (typeof cfg.limits.lowerDegrees === 'number') ? cfg.limits.lowerDegrees.toFixed(1) : null;
            const upper = (typeof cfg.limits.upperDegrees === 'number') ? cfg.limits.upperDegrees.toFixed(1) : null;
            if (lower !== null && upper !== null) {
                angleLabel = `Angle ${lower} to ${upper}:`;
            }
        }

        html += `
            <div class="joint-status-card joint-card-compact">
                <div class="joint-card-header">
                    <span class="joint-card-title">J${i}</span>
                    <button type="button" class="joint-details-toggle" data-joint-details-toggle="${i}" onclick="toggleJointDetails(${i})" aria-expanded="false" title="Show position, load, voltage, temperature, speed and acceleration">${document.body.classList.contains('touch-mode') ? '+ Details' : '+'}</button>
                </div>
                <div class="joint-status-summary">
                    <div class="joint-angle-line"><span id="joint${i}Angle" class="joint-angle-value">0.0</span>°</div>
                    <div class="status-value compact">Moving: <span id="joint${i}Moving">No</span></div>
                    <div class="status-value compact">Torque: <span id="joint${i}Torque">Off</span></div>
                    <div class="status-value compact" id="joint${i}FollowerRow" hidden>Motor 2: <span id="joint${i}Follower">-</span></div>
                </div>
                <div class="joint-status-details" id="joint${i}Details" hidden>
                    <div class="status-value compact">Position: <span id="joint${i}Position">0</span></div>
                    <div class="status-value compact">Speed: <span id="joint${i}SpeedDisplay">0</span>°/s</div>
                    <div class="status-value compact">Load: <span id="joint${i}Load">0.0</span>%</div>
                    <div class="status-value compact">Voltage: <span id="joint${i}Voltage">0.0</span>V</div>
                    <div class="status-value compact">Temperature: <span id="joint${i}Temperature">0</span>°C</div>
                    <div class="joint-field-group compact">
                        <label for="joint${i}Speed">Speed (deg/s):</label>
                        <input type="number" id="joint${i}Speed" value="40" min="0" max="300" step="1">
                    </div>
                    <div class="joint-field-group compact">
                        <label for="joint${i}Acceleration">Accel (0-254):</label>
                        <input type="number" id="joint${i}Acceleration" value="${DEFAULT_JOINT_ACCELERATION}" min="0" max="254" step="1" onchange="applyJointAcceleration(${i})">
                    </div>
                </div>
                <div class="joint-control-fields joint-control-compact">
                    <div class="joint-field-group compact joint-angle-field">
                        <label for="joint${i}Target">${angleLabel}</label>
                        <input type="number" id="joint${i}Target" value="0" step="0.1" onkeydown="moveJointOnEnter(event, ${i})">
                    </div>
                    <button class="btn btn-small joint-go-button" onclick="moveJoint(${i})">Go</button>
                </div>
            </div>
        `;
    }
    
    container.innerHTML = html;
}

/**
 * Legacy joint controls container
 * Now just shows an information message, because controls are combined with status cards.
 */
function generateJointControls() {
    const container = document.getElementById('jointControlsContainer');
    if (!container) return;

    container.innerHTML = '';
}

/**
 * Show or hide extra joint details (position, load, voltage, temperature).
 * @param {number} jointNumber - Joint number (1-based)
 */
function toggleJointDetails(jointNumber) {
    const details = document.getElementById('joint' + jointNumber + 'Details');
    const button = document.querySelector('[data-joint-details-toggle="' + jointNumber + '"]');

    if (!details || !button) {
        return;
    }

    const willShow = details.hidden;
    details.hidden = !willShow;
    // Under touch sizing the toggle is a full-width strip with room for a
    // word; in the compact desktop corner it stays a single glyph.
    const wide = document.body.classList.contains('touch-mode');
    button.textContent = willShow ? (wide ? '− Hide' : '−') : (wide ? '+ Details' : '+');
    button.setAttribute('aria-expanded', willShow ? 'true' : 'false');
    button.title = willShow ? 'Hide details' : 'Show position, load, voltage, temperature, speed and acceleration';
}

/**
 * Generates quick movement buttons dynamically
 */
function generateQuickMovementButtons() {
    const container = document.getElementById('quickMovementButtons');
    if (!container) return;
    
    const numJoints = getNumJoints();
    let html = '';
    
    for (let i = 1; i <= numJoints; i++) {
        html += `
            <button class="direction-btn joint-jog-minus" onclick="quickMove(${i}, -1)">J${i} −</button>
            <button class="direction-btn joint-jog-plus" onclick="quickMove(${i}, 1)">J${i} +</button>
        `;
    }
    
    container.innerHTML = html;
}

/**
 * Generates simulated angle controls dynamically
 */
function generateSimulatedAngleControls() {
    const container = document.getElementById('simulatedAnglesGrid');
    if (!container) return;
    
    const numJoints = getJointAngleControlCount();
    let html = '';
    
    for (let i = 1; i <= numJoints; i++) {
        const currentValue = simulatedAngles[i - 1] || 0;
        html += `
            <div class="simulated-angle-control">
                <label>Joint ${i} (degrees):</label>
                <input type="number" id="simJoint${i}" value="${currentValue}" min="-180" max="180" step="0.1" onchange="updateSimulatedVisualization()">
            </div>
        `;
    }
    
    container.innerHTML = html;
}

// ===== Initialization =====

// Wait for the page to load completely
document.addEventListener('DOMContentLoaded', function() {
    console.log('Application loaded');
    
    // Detect screen size and apply optimizations
    detectScreenSize();
    
    // Initialize the UI
    decorateTabButtons();
    initializeVisibilityPanel();
    initializeTabs();
    initializeConnection();
    initializeFileInput();
    initializeStatusUpdates();
    // 3D visualization is initialised lazily when the user first opens the
    // visualization tab - by then the container has real dimensions and the
    // Three.js renderer can size itself correctly.
    initializePositions();
    initializeGCodeEditor();
    initializeInfoPopovers();

    // Put the last saved G-Code / RAPID programs back in their editors
    restoreSavedPrograms();

    // Show the end tools the URDF describes, before any controller reports in
    renderEndToolPanel();
    applyEndToolControlVisibility();
    initializeDeadZones();
    if (typeof initializeCameraTab === 'function') {
        initializeCameraTab();
    }
    initializeKinematicsTab();
    
    // Load saved settings
    loadSettings();
    loadMovementSettings();

    // Initialize joint UI based on settings
    updateJointUI();
    
    // Automatically load demo kinematics (URDF) on startup
    try {
        if (typeof loadDemoConfig === 'function') {
            loadDemoConfig();
        }
    } catch (error) {
        console.error('Failed to auto-load demo kinematics:', error);
    }

    // In-app dialog wiring: replaces window.confirm/prompt, whose buttons
    // are drawn by the OS at a fixed, untouchable size.
    const dialogOk = document.getElementById('appDialogConfirm');
    const dialogCancel = document.getElementById('appDialogCancel');
    const dialogInput = document.getElementById('appDialogInput');
    const dialogBackdrop = document.getElementById('appDialogBackdrop');
    if (dialogOk && dialogCancel && dialogInput && dialogBackdrop) {
        dialogOk.addEventListener('click', function () {
            closeAppDialog(dialogInput.hidden ? true : dialogInput.value);
        });
        dialogCancel.addEventListener('click', function () {
            closeAppDialog(dialogInput.hidden ? false : null);
        });
        dialogBackdrop.addEventListener('click', function (e) {
            if (e.target === dialogBackdrop) {
                closeAppDialog(dialogInput.hidden ? false : null);
            }
        });
        dialogInput.addEventListener('keydown', function (e) {
            if (e.key === 'Enter') {
                closeAppDialog(dialogInput.value);
            }
        });
        document.addEventListener('keydown', function (e) {
            if (e.key === 'Escape' && !dialogBackdrop.hidden) {
                closeAppDialog(dialogInput.hidden ? false : null);
            }
        });
    }

    // Touch sizing: driven by what the hardware actually is, not by how the
    // page was opened. The Electron build loads index.html with no query
    // string, so keying this off ?kiosk=1 alone left every touchscreen PC on
    // desktop-sized controls. Override with ?touch=1 / ?touch=0, or from the
    // Settings tab, which stores the choice in localStorage.
    applyTouchMode();

    // Chromium kiosk on the Pi (?kiosk=1): connect to local WebSocket server
    if (window.location.search.indexOf('kiosk=1') >= 0) {
        document.body.classList.add('kiosk-mode');
        document.body.classList.add('small-display');

        const addrInput = document.getElementById('piAddress');
        if (addrInput) {
            addrInput.value = '127.0.0.1';
        }

        // Shorten tab labels to fit the narrower kiosk sidebar
        const kioskLabels = {
            'connection': 'Connect',
            'pendant': 'Joints',
            'pendant-ui': 'Pendant',
            'gamepad': 'Gamepad',
            'positions': 'Positions',
            'camera': 'Camera',
            'visualization': '3D View',
            'blockly': 'Blocks'
        };
        // Change only the label span - setting the button's textContent
        // would also wipe the tab icon that decorateTabButtons() added.
        document.querySelectorAll('.tab-button[data-tab]').forEach(function (btn) {
            const label = kioskLabels[btn.getAttribute('data-tab')];
            if (!label) return;
            const labelEl = btn.querySelector('.tab-label');
            if (labelEl) {
                labelEl.textContent = label;
            } else {
                btn.textContent = label;
            }
            btn.title = label;
        });

        // Open Joint Control automatically in kiosk mode
        setTimeout(function () {
            const btn = document.querySelector('.tab-button[data-tab="pendant"]');
            if (btn) btn.click();
            // Kiosk layout is in place: let index.html take the loading screen down
            setTimeout(function () {
                if (typeof window.kioskUiReady === 'function') window.kioskUiReady();
            }, 200);
        }, 300);

        setTimeout(function () {
            if (typeof useLocalPiConnectionSettings === 'function') {
                useLocalPiConnectionSettings();
            }
        }, 1500);

        // Drag-to-scroll on the touchscreen: see kioskTouchScroll.js
    } else if (window.location.protocol === 'http:' || window.location.protocol === 'https:') {
        // Accessed remotely over the network (not the Electron desktop app,
        // which loads index.html via file://, and not the kiosk build above).
        // This page is always served by the same Pi that runs the WebSocket
        // control server, so the controller address is just this page's own
        // host - skip the manual "enter the address, click Connect" step.
        const addrInput = document.getElementById('piAddress');
        if (addrInput && window.location.hostname) {
            addrInput.value = window.location.hostname;
        }
        setTimeout(function () {
            const connectButton = document.getElementById('connectButton');
            if (connectButton) connectButton.click();
        }, 500);
    }

    // Local Raspberry Pi panel (only shown on the Pi)
    try {
        if (typeof toggleLocalPiEthernetModeFields === 'function') {
            toggleLocalPiEthernetModeFields();
        }
        // Give the DOM a moment to settle, then check local server.
        setTimeout(function () {
            if (typeof checkLocalPiServer === 'function') {
                checkLocalPiServer();
            }
        }, 200);
    } catch (e) {
        console.warn('Failed to check local Pi server:', e);
    }
    
    // Re-check screen size on window resize
    window.addEventListener('resize', detectScreenSize);
});

// ===== End Tool Kinematics =====
// The ESP32 end tool reports its type in register 3 (servo ID 64). The Pi reads
// that, resolves it against the <end_tool> entries in kinematics.urdf, and
// tells us. We apply the same tool locally so the app's FK/IK, the 3D view and
// the reported XYZ all measure to the same working tip as the controller.

let lastEndToolState = null;

/**
 * Applies an end tool report from the Pi.
 * @param {Object} payload - endTool message from the server
 */
function applyEndToolState(payload) {
    if (!payload) {
        return;
    }
    lastEndToolState = payload;

    // Follow the controller: it owns register 3, we mirror it
    if (typeof robotKinematics !== 'undefined' && robotKinematics &&
        typeof robotKinematics.setActiveEndTool === 'function') {
        robotKinematics.setActiveEndTool(payload.present ? payload.toolTypeId : 0);
    }

    renderEndToolPanel();
    applyEndToolControlVisibility();

    // The tool changes where the tip is, so anything showing a position or a
    // 3D pose needs recomputing.
    if (typeof update3DVisualization === 'function' && typeof robotArm3D !== 'undefined' && robotArm3D) {
        try {
            update3DVisualization();
        } catch (e) {
            console.warn('End tool: could not refresh the 3D view:', e);
        }
    }
}

/**
 * Shows only the end tool controls the fitted tool actually has.
 *
 * Which controls a tool has is declared in kinematics.urdf next to its
 * geometry (controls="pump,solenoid"), so adding a tool is still a URDF edit
 * and nothing here needs changing.
 *
 * The rules, in order:
 *   nothing reported yet   -> show everything (we cannot know yet)
 *   no tool responding     -> hide everything, there is nothing to drive
 *   tool type not in URDF  -> show everything, since we cannot tell what it has
 *   tool with no controls  -> hide everything (a pen has nothing to switch)
 *   tool with controls     -> show exactly those
 */
function applyEndToolControlVisibility() {
    const cards = document.querySelectorAll('[data-end-tool-control]');
    const notes = document.querySelectorAll('[data-end-tool-note]');
    if (!cards.length) {
        return;
    }

    const s = lastEndToolState;
    let allowed = null;   // null means "show everything"
    let note = '';

    if (!s) {
        allowed = null;
    } else if (!s.present) {
        allowed = [];
        note = 'No end tool detected. Fit a tool to use these controls.';
    } else if (!s.known || !s.tool) {
        allowed = null;
        note = 'Tool type ' + s.toolTypeId + ' is not described in kinematics.urdf, ' +
               'so every control is shown.';
    } else if (!s.tool.controls) {
        // Tool is known but does not say what it has - do not hide anything
        allowed = null;
    } else {
        allowed = s.tool.controls;
        if (allowed.length === 0) {
            note = '"' + s.tool.label + '" has no powered controls.';
        }
    }

    cards.forEach(function (card) {
        const control = card.getAttribute('data-end-tool-control');
        const show = (allowed === null) || allowed.indexOf(control) >= 0;
        card.hidden = !show;
    });

    notes.forEach(function (el) {
        el.textContent = note;
        el.hidden = !note;
    });
}

/**
 * Fills in the fitted-tool status shown in the tool step card's title on
 * the Kinematics tab (the detail text goes in its hover tooltip).
 */
function renderEndToolPanel() {
    const stateEl = document.getElementById('endToolState');
    if (!stateEl) {
        return;
    }
    // Detail text goes into the tooltip; the tool table is no longer shown.
    const detailEl = { set textContent(v) { stateEl.title = v; } };
    const tbody = document.getElementById('endToolTableBody');

    const s = lastEndToolState;

    if (!s) {
        stateEl.textContent = 'Not connected';
        stateEl.className = 'end-tool-state';
        detailEl.textContent = 'Connect to the controller to read the fitted tool.';
    } else if (!s.present) {
        stateEl.textContent = 'No tool responding';
        stateEl.className = 'end-tool-state end-tool-state-absent';
        detailEl.textContent = 'Positions are measured to the bare mount face.' +
            (s.lastError ? ' (' + s.lastError + ')' : '');
    } else if (!s.known) {
        stateEl.textContent = 'Tool type ' + s.toolTypeId + ' - not in the URDF';
        stateEl.className = 'end-tool-state end-tool-state-unknown';
        detailEl.textContent = 'The tool reports type ' + s.toolTypeId + ', which kinematics.urdf ' +
            'does not describe. Add an <end_tool id="' + s.toolTypeId + '"/> joint to it. ' +
            'Until then positions are measured to the bare mount face.';
    } else {
        const t = s.tool;
        stateEl.textContent = t.label + (t.provisional ? ' - length not measured' : '');
        stateEl.className = 'end-tool-state ' +
            (t.provisional ? 'end-tool-state-unknown' : 'end-tool-state-known');
        detailEl.textContent = 'Type ' + t.id + ' · ' + t.lengthMm.toFixed(1) + ' mm from the mount face' +
            ' · frame "' + t.jointName + '"' +
            (t.provisional
                ? ' - this length is a placeholder, so the tip position is only as good as the guess. ' +
                  'Measure the tool and correct kinematics.urdf.'
                : '');
    }

    const tools = (s && s.tools && s.tools.length)
        ? s.tools
        : (typeof robotKinematics !== 'undefined' && robotKinematics &&
           typeof robotKinematics.getEndTools === 'function' ? robotKinematics.getEndTools() : []);

    if (!tbody) return;
    if (!tools.length) {
        tbody.innerHTML = '<tr><td colspan="4" class="end-tool-empty">' +
            'No end tools defined in kinematics.urdf.</td></tr>';
        return;
    }

    const activeId = s && s.present ? s.toolTypeId : null;
    tbody.innerHTML = tools.map(function (t) {
        const active = t.id === activeId;
        return '<tr class="' + (active ? 'end-tool-row-active' : '') + '">' +
            '<td class="end-tool-id">' + t.id + (active ? ' <span class="end-tool-badge">fitted</span>' : '') + '</td>' +
            '<td>' + escapeHtml(t.label) +
                (t.provisional ? ' <span class="end-tool-badge end-tool-badge-warn">not measured</span>' : '') +
            '</td>' +
            '<td class="end-tool-offset">' +
                t.offsetMm.x.toFixed(1) + ', ' + t.offsetMm.y.toFixed(1) + ', ' + t.offsetMm.z.toFixed(1) +
            '</td>' +
            '<td class="end-tool-offset">' + t.lengthMm.toFixed(1) + ' mm</td>' +
        '</tr>';
    }).join('');
}

/**
 * Asks the controller to read register 3 again, for when a tool is swapped
 * and you would rather not wait for the next poll.
 */
function refreshEndTool() {
    if (!robotArmClient || !robotArmClient.isConnected) {
        showAppMessage('Not connected to the controller.');
        return;
    }
    robotArmClient.sendCommand('refreshEndTool');
    showAppMessage('Re-reading the end tool...');
}

// ===== Saving G-Code and RAPID Programs =====

const GCODE_STORAGE_KEY = 'robotArmGcodeProgram';
const RAPID_STORAGE_KEY = 'robotArmRapidProgram';

/**
 * Offers a text file to the browser as a download.
 * @param {string} filename - Name to save as
 * @param {string} text - File contents
 * @param {string} mimeType - Content type
 */
function downloadTextFile(filename, text, mimeType) {
    const blob = new Blob([text], { type: mimeType || 'text/plain' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    URL.revokeObjectURL(url);
}

/**
 * Appends a line to a log <pre>/<div>, trimming from the front once it
 * passes maxChars. G-code and Blockly programs can log for a long-running
 * or looping job with no natural end, and textContent += with no cap grows
 * without bound - each append also gets slower as the string grows, since
 * the whole text node is rebuilt every time.
 * @param {HTMLElement} element - Log container (uses textContent)
 * @param {string} line - Text to append (newline added automatically)
 * @param {number} [maxChars] - Trim point, defaults to ~200KB of scrollback
 */
function appendCappedLog(element, line, maxChars) {
    if (!element) return;
    const limit = maxChars || 200000;
    let next = element.textContent + line + '\n';
    if (next.length > limit) {
        // Cut at the next newline after the trim point so we don't leave a
        // partial line dangling at the top of the log.
        const cut = next.indexOf('\n', next.length - limit);
        next = next.slice(cut >= 0 ? cut + 1 : next.length - limit);
    }
    element.textContent = next;
    element.scrollTop = element.scrollHeight;
}

/**
 * Makes a filename safe to write to disk.
 * @param {string} name - Proposed name
 * @param {string} extension - Extension to enforce, including the dot
 * @returns {string} A usable filename
 */
function normaliseProgramFilename(name, extension) {
    let clean = String(name || '').trim().replace(/[\\/:*?"<>|]/g, '_');
    if (!clean) {
        clean = 'program';
    }
    if (clean.toLowerCase().slice(-extension.length) !== extension) {
        clean += extension;
    }
    return clean;
}

/**
 * Saves the editor contents: kept in this browser so the program is still
 * there next time, and offered as a file so it can be kept or moved.
 * @param {Object} options - textareaId, storageKey, defaultName, extension, mimeType, label
 */
function saveProgramFromEditor(options) {
    const textarea = document.getElementById(options.textareaId);
    if (!textarea) {
        showAppMessage(options.label + ' editor not found');
        return;
    }

    const content = textarea.value;
    if (!content.trim()) {
        showAppMessage('Nothing to save - the ' + options.label + ' editor is empty.');
        return;
    }

    showPrompt('Save ' + options.label + ' program as:', options.defaultName).then(name => {
        if (name === null) {
            return;
        }

        const filename = normaliseProgramFilename(name, options.extension);

        try {
            localStorage.setItem(options.storageKey, JSON.stringify({
                filename: filename,
                savedAt: new Date().toISOString(),
                content: content
            }));
        } catch (e) {
            console.warn('Could not save ' + options.label + ' program locally:', e);
        }

        downloadTextFile(filename, content, options.mimeType);
        showAppMessage(options.label + ' program saved as ' + filename);
    });
}

// Table Z=0 in the robot's own frame (see robotArm3D.js) is the assumed pick
// height when a program doesn't specify one.
const DEFAULT_BLOCK_PICK_Z_MM = 0;

/**
 * Saves a detected block's position into a Stored Position slot (0-99).
 * G-code and RAPID have no variables in this app, so a command can't hand a
 * value to a later line - writing to a position slot is the one mechanism
 * all three programming modes (G-code, RAPID, Blockly) can already read
 * from, so it's the common path for all of them here too.
 *
 * Assumes the camera's calibrated world frame (from ArUco corner markers,
 * see camera-vision.py) shares its origin/axes with the robot's own
 * kinematic frame - nothing in this app cross-checks that independently.
 * Jog to a known block once and confirm before trusting this for
 * unattended picking.
 *
 * @param {number} blockIndex - Index from getSortedDetectedBlocks() order
 * @param {number} slotNumber - Position slot 0-99 to write into
 * @param {number} [zMm] - Pick height in mm, defaults to DEFAULT_BLOCK_PICK_Z_MM
 * @returns {Promise<{block: Object, xyz: Object, angles: Array}>}
 */
async function saveDetectedBlockToPositionSlot(blockIndex, slotNumber, zMm) {
    if (isNaN(slotNumber) || slotNumber < 0 || slotNumber > 99) {
        throw new Error('Position slot must be 0-99');
    }
    const block = await getDetectedBlockAt(blockIndex);
    if (!block) {
        throw new Error('No detected block at index ' + blockIndex);
    }
    if (!block.hasWorldCoords) {
        throw new Error('Block ' + blockIndex + ' has no world coordinates - ArUco markers must be visible first');
    }

    const z = (typeof zMm === 'number' && !isNaN(zMm)) ? zMm : DEFAULT_BLOCK_PICK_Z_MM;
    const xyz = { x: block.worldX, y: block.worldY, z: z };

    if (typeof robotKinematics === 'undefined' || !robotKinematics.isConfigured()) {
        throw new Error('Kinematics not configured - cannot convert block position to joint angles');
    }
    const currentAngles = lastGoodJointStatus.map(function (j) {
        return (j && typeof j.angleDegrees === 'number') ? j.angleDegrees : 0;
    });
    const angles = robotKinematics.inverseKinematics(xyz, currentAngles);
    if (!angles) {
        throw new Error('Block position (' + xyz.x + ', ' + xyz.y + ', ' + xyz.z + ') mm is unreachable');
    }

    const positions = getAllPositions();
    positions[slotNumber] = {
        label: 'Block ' + blockIndex + ' (' + block.color + ')',
        angles: angles,
        xyz: xyz,
        timestamp: new Date().toISOString()
    };
    if (!saveAllPositions(positions)) {
        throw new Error('Failed to save position slot ' + slotNumber);
    }

    refreshPositionsList();
    if (typeof update3DStoredPositionsIfAvailable === 'function') {
        update3DStoredPositionsIfAvailable();
    }
    if (typeof updateBlocklyPositionBlocks === 'function') {
        setTimeout(updateBlocklyPositionBlocks, 100);
    }

    return { block: block, xyz: xyz, angles: angles };
}

/**
 * Saves the G-Code editor contents.
 */
function saveGCodeProgram() {
    const fileNameEl = document.getElementById('fileName');
    const loaded = fileNameEl ? fileNameEl.textContent : '';
    const isRealFile = loaded && loaded !== 'No file selected' && loaded.indexOf('(loaded)') === -1;

    saveProgramFromEditor({
        textareaId: 'gcodeContent',
        storageKey: GCODE_STORAGE_KEY,
        defaultName: isRealFile ? loaded : 'program.gcode',
        extension: '.gcode',
        mimeType: 'text/plain',
        label: 'G-Code'
    });
}

/**
 * Saves the RAPID editor contents. ".mod" is ABB's module extension.
 */
function saveRapidProgram() {
    saveProgramFromEditor({
        textareaId: 'rapidContent',
        storageKey: RAPID_STORAGE_KEY,
        defaultName: 'program.mod',
        extension: '.mod',
        mimeType: 'text/plain',
        label: 'RAPID'
    });
}

/**
 * Loads a G-Code or RAPID program from a file on disk.
 * @param {Object} options - accept, textareaId, label, afterLoad
 */
function openProgramFile(options) {
    const input = document.createElement('input');
    input.type = 'file';
    input.accept = options.accept;
    input.onchange = function (event) {
        const file = event.target.files[0];
        if (!file) {
            return;
        }
        const reader = new FileReader();
        reader.onload = function (e) {
            const textarea = document.getElementById(options.textareaId);
            if (!textarea) {
                return;
            }
            textarea.value = e.target.result;
            if (typeof options.afterLoad === 'function') {
                options.afterLoad(file.name, e.target.result);
            }
            showAppMessage(options.label + ' program loaded from ' + file.name);
        };
        reader.readAsText(file);
    };
    input.click();
}

/**
 * Opens a RAPID program file. The RAPID tab had no way to load one back in,
 * which would have made saving a dead end.
 */
function loadRapidProgramFile() {
    openProgramFile({
        accept: '.mod,.prg,.txt',
        textareaId: 'rapidContent',
        label: 'RAPID'
    });
}

/**
 * Puts the last saved programs back in their editors at startup, so Save
 * survives closing the app. Anything already in an editor is left alone.
 */
function restoreSavedPrograms() {
    const restore = (storageKey, textareaId, after) => {
        let saved = null;
        try {
            saved = JSON.parse(localStorage.getItem(storageKey) || 'null');
        } catch (e) {
            return null;
        }
        if (!saved || !saved.content) {
            return null;
        }
        const textarea = document.getElementById(textareaId);
        if (!textarea || textarea.value.trim()) {
            return null;
        }
        textarea.value = saved.content;
        if (typeof after === 'function') {
            after(saved);
        }
        return saved.filename || true;
    };

    const gcode = restore(GCODE_STORAGE_KEY, 'gcodeContent', saved => {
        const fileNameEl = document.getElementById('fileName');
        if (fileNameEl) {
            fileNameEl.textContent = (saved.filename || 'Saved program') + ' (restored)';
        }
        if (typeof applyGCodeChanges === 'function') {
            applyGCodeChanges();
        }
    });

    const rapid = restore(RAPID_STORAGE_KEY, 'rapidContent');

    if (gcode || rapid) {
        console.log('Restored saved program(s):',
                    [gcode ? 'G-Code' : null, rapid ? 'RAPID' : null].filter(Boolean).join(', '));
    }
}

// ===== In-App Dialogs and Touch Controls =====

let appDialogResolve = null;

/**
 * Escapes text before it goes into innerHTML.
 * @param {string} text - Raw text
 * @returns {string} HTML-safe text
 */
function escapeHtml(text) {
    return String(text === null || text === undefined ? '' : text)
        .replace(/&/g, '&amp;')
        .replace(/</g, '&lt;')
        .replace(/>/g, '&gt;')
        .replace(/"/g, '&quot;')
        .replace(/'/g, '&#39;');
}

/**
 * Closes the dialog and settles the promise.
 * @param {*} result - Value to resolve with
 */
function closeAppDialog(result) {
    const backdrop = document.getElementById('appDialogBackdrop');
    if (backdrop) {
        backdrop.hidden = true;
    }
    const resolve = appDialogResolve;
    appDialogResolve = null;
    if (resolve) {
        resolve(result);
    }
}

/**
 * Shows the in-app dialog. window.confirm and window.prompt draw their
 * buttons through the OS, which cannot be made touch-sized, so those are
 * replaced by this.
 * @param {Object} options - message, confirmLabel, cancelLabel, danger, input, defaultValue
 * @returns {Promise<*>} false/null on cancel, true or the typed string on confirm
 */
function showAppDialog(options) {
    const opts = options || {};
    const backdrop = document.getElementById('appDialogBackdrop');
    const messageEl = document.getElementById('appDialogMessage');
    const inputEl = document.getElementById('appDialogInput');
    const okBtn = document.getElementById('appDialogConfirm');
    const cancelBtn = document.getElementById('appDialogCancel');

    // Without the dialog markup, fall back so callers still work
    if (!backdrop || !messageEl || !inputEl || !okBtn || !cancelBtn) {
        if (opts.input) {
            return Promise.resolve(window.prompt(opts.message, opts.defaultValue || ''));
        }
        return Promise.resolve(window.confirm(opts.message));
    }

    // A second dialog cancels the first rather than orphaning its promise
    if (appDialogResolve) {
        closeAppDialog(opts.input ? null : false);
    }

    messageEl.textContent = opts.message || '';
    okBtn.textContent = opts.confirmLabel || 'OK';
    cancelBtn.textContent = opts.cancelLabel || 'Cancel';
    okBtn.className = 'btn btn-major ' + (opts.danger ? 'btn-danger' : 'btn-primary');

    inputEl.hidden = !opts.input;
    inputEl.value = opts.input ? (opts.defaultValue || '') : '';

    backdrop.hidden = false;

    setTimeout(function () {
        if (opts.input) {
            inputEl.focus();
            inputEl.select();
        } else {
            okBtn.focus();
        }
    }, 30);

    return new Promise(function (resolve) {
        appDialogResolve = resolve;
    });
}

/**
 * Asks a yes/no question.
 * @param {string} message - The question
 * @param {Object} [options] - confirmLabel, danger
 * @returns {Promise<boolean>} True if confirmed
 */
function showConfirm(message, options) {
    const opts = Object.assign({}, options || {}, { message: message, input: false });
    return showAppDialog(opts);
}

/**
 * Asks for a value.
 * @param {string} message - The question
 * @param {string} [defaultValue] - Pre-filled value
 * @returns {Promise<string|null>} The typed value, or null if cancelled
 */
function showPrompt(message, defaultValue) {
    return showAppDialog({ message: message, input: true, defaultValue: defaultValue });
}

/**
 * Shows or hides a secondary button group.
 * @param {string} drawerId - Element id of the drawer
 * @param {HTMLElement} button - The button that toggles it
 */
function toggleControlDrawer(drawerId, button) {
    const drawer = document.getElementById(drawerId);
    if (!drawer) {
        return;
    }
    const open = drawer.hasAttribute('hidden');
    if (open) {
        drawer.removeAttribute('hidden');
    } else {
        drawer.setAttribute('hidden', '');
    }
    if (button) {
        button.setAttribute('aria-expanded', open ? 'true' : 'false');
        button.classList.toggle('active', open);
    }
}

/**
 * Puts minus and plus buttons either side of a number field so values can
 * be changed without a keyboard. Only touches the tabs where the fields
 * are set once and read often.
 */
function enhanceNumberInputs() {
    const selectors = [
        '#settings-tab input[type="number"]',
        '#positions-tab input[type="number"]',
        '#deadzones-tab input[type="text"][id^="deadZone"]'
    ];

    document.querySelectorAll(selectors.join(', ')).forEach(function (input) {
        if (input.dataset.stepperApplied === '1' || input.id === 'deadZoneName') {
            return;
        }
        input.dataset.stepperApplied = '1';

        const wrap = document.createElement('div');
        wrap.className = 'stepper';
        input.parentNode.insertBefore(wrap, input);

        const minus = document.createElement('button');
        minus.type = 'button';
        minus.className = 'stepper-btn';
        minus.textContent = '−';
        minus.setAttribute('aria-label', 'Decrease');

        const plus = document.createElement('button');
        plus.type = 'button';
        plus.className = 'stepper-btn';
        plus.textContent = '+';
        plus.setAttribute('aria-label', 'Increase');

        wrap.appendChild(minus);
        wrap.appendChild(input);
        wrap.appendChild(plus);

        const nudge = function (direction) {
            const step = parseFloat(input.step) || 1;
            const current = parseFloat(input.value);
            let next = (isNaN(current) ? 0 : current) + direction * step;

            const min = parseFloat(input.min);
            const max = parseFloat(input.max);
            if (!isNaN(min)) next = Math.max(min, next);
            if (!isNaN(max)) next = Math.min(max, next);

            // Keep the decimals the step implies, so 0.1 steps do not drift
            const decimals = (String(step).split('.')[1] || '').length;
            input.value = decimals ? next.toFixed(decimals) : String(next);

            // Inline onchange handlers listen for this
            input.dispatchEvent(new Event('change', { bubbles: true }));
            input.dispatchEvent(new Event('input', { bubbles: true }));
        };

        minus.addEventListener('click', function () { nudge(-1); });
        plus.addEventListener('click', function () { nudge(1); });
    });
}

// ===== Touch Mode =====

const TOUCH_MODE_STORAGE_KEY = 'robotArmTouchMode';

/**
 * Decides whether the app should use touch-sized controls.
 * Order of precedence: URL override, saved preference, then the hardware.
 * @returns {boolean} True if touch sizing should be applied
 */
function detectTouchCapability() {
    const search = window.location.search;

    if (search.indexOf('touch=1') >= 0) {
        return true;
    }
    if (search.indexOf('touch=0') >= 0) {
        return false;
    }

    let saved = null;
    try {
        saved = localStorage.getItem(TOUCH_MODE_STORAGE_KEY);
    } catch (e) {
        // localStorage can be unavailable in some kiosk profiles
    }
    if (saved === 'on') {
        return true;
    }
    if (saved === 'off') {
        return false;
    }

    // The Pi kiosk is always a touchscreen
    if (search.indexOf('kiosk=1') >= 0) {
        return true;
    }

    if (navigator.maxTouchPoints > 0) {
        return true;
    }

    return !!(window.matchMedia && window.matchMedia('(pointer: coarse)').matches);
}

/**
 * Applies or removes the touch-sized control layer and syncs the
 * Connection tab buttons that set it.
 * @returns {boolean} Whether touch mode ended up on
 */
function applyTouchMode() {
    const on = detectTouchCapability();
    document.body.classList.toggle('touch-mode', on);

    if (on) {
        enhanceNumberInputs();
    }

    // The expand toggle is a corner glyph on desktop and a labelled strip
    // under touch, so its text has to follow the mode.
    document.querySelectorAll('[data-joint-details-toggle]').forEach(function (btn) {
        const open = btn.getAttribute('aria-expanded') === 'true';
        btn.textContent = open ? (on ? '− Hide' : '−') : (on ? '+ Details' : '+');
    });

    let saved = null;
    try {
        saved = localStorage.getItem(TOUCH_MODE_STORAGE_KEY);
    } catch (e) {
        // ignore
    }
    const preference = saved === 'on' || saved === 'off' ? saved : 'auto';

    document.querySelectorAll('[data-touch-mode]').forEach(function (btn) {
        btn.classList.toggle('active', btn.getAttribute('data-touch-mode') === preference);
    });

    const status = document.getElementById('touchModeStatus');
    if (status) {
        status.textContent = on
            ? 'Touch sizing is on - controls are at least 44 px.'
            : 'Touch sizing is off - desktop control sizes.';
    }

    return on;
}

/**
 * Sets the touch sizing preference from the Connection tab.
 * @param {string} preference - 'auto', 'on' or 'off'
 */
function setTouchModePreference(preference) {
    try {
        if (preference === 'auto') {
            localStorage.removeItem(TOUCH_MODE_STORAGE_KEY);
        } else {
            localStorage.setItem(TOUCH_MODE_STORAGE_KEY, preference);
        }
    } catch (e) {
        console.warn('Could not save touch mode preference:', e);
    }
    applyTouchMode();
}

// ===== Screen Size Detection =====

/**
 * Detects screen size and applies optimizations for small displays
 */
function detectScreenSize() {
    const width = window.innerWidth;
    const height = window.innerHeight;
    
    // Check if this is a small display (800x480 or similar)
    const isSmallDisplay = width <= 800 || height <= 600;
    
    // Add class to body for CSS targeting
    if (isSmallDisplay) {
        document.body.classList.add('small-display');
        console.log(`Small display detected: ${width}x${height}`);
    } else {
        document.body.classList.remove('small-display');
    }
    
    // Adjust 3D visualization height for small screens
    if (robotArm3D && isSmallDisplay) {
        const container = document.getElementById('robotArm3DContainer');
        if (container) {
            // Make 3D visualization smaller on small screens
            container.style.height = '250px';
        }
    }
}

// ===== Tab Management =====

/**
 * Initializes the tab switching functionality
 */
function initializeTabs() {
    const tabButtons = document.querySelectorAll('.tab-button');
    const tabContents = document.querySelectorAll('.tab-content');
    
    // Add click handlers to all tab buttons
    tabButtons.forEach(button => {
        button.addEventListener('click', function() {
            const targetTab = this.getAttribute('data-tab');
            
            // Remove active class from all buttons and contents
            tabButtons.forEach(btn => btn.classList.remove('active'));
            tabContents.forEach(content => content.classList.remove('active'));
            
            // Add active class to clicked button and corresponding content
            this.classList.add('active');
            const targetContent = document.getElementById(targetTab + '-tab');
            if (targetContent) {
            targetContent.classList.add('active');
            } else {
                console.error(`Tab content not found: ${targetTab}-tab`);
            }
            
            // If visualization tab is opened, ensure it's initialized and updated
            if (targetTab === 'visualization') {
                // Wait a bit for tab to be visible, then check/update visualization
                setTimeout(() => {
                    // robotArm3D may exist but have a null scene if init gave up (container
                    // was 0×0 for > 6 s before the tab was ever opened). Reset and retry.
                    if (!robotArm3D || !robotArm3D.scene) {
                        console.log('Initializing 3D visualization (tab opened)');
                        robotArm3D = null;
                        initialize3DVisualization();
                    } else {
                        // Tab is now visible, update visualization if configs are loaded
                        const configs = getVisualizationJointConfigs();
                        if (configs.length > 0) {
                            const numJoints = getNumJoints();
                            const angles = useSimulatedAngles && simulatedAngles.length === numJoints 
                                ? simulatedAngles 
                                : Array(numJoints).fill(0);
                            robotArm3D.update(configs, angles);
                            console.log('Updated visualization when tab opened');
                        }
                        
                        // Always refresh dead zones when tab is opened
                        if (typeof robotArm3D.updateDeadZones === 'function') {
                            console.log('Refreshing dead zones in 3D visualization');
                            robotArm3D.updateDeadZones(deadZones);
                        }
                    }
                }, 100);
            }
            
            // Gamepad tab - run its control loop only while it is showing
            if (window.gamepadPage) {
                if (targetTab === 'gamepad') window.gamepadPage.activate();
                else window.gamepadPage.deactivate();
            }

            // Camera tab - start or stop MJPEG stream
            if (targetTab === 'camera') {
                if (typeof startCameraView === 'function') {
                    setTimeout(startCameraView, 100);
                }
            } else {
                if (typeof stopCameraView === 'function') {
                    stopCameraView();
                }
            }

            // If Positions tab is opened, ensure it's initialized
            if (targetTab === 'positions') {
                setTimeout(() => {
                    if (typeof initializePositions === 'function') {
                        initializePositions();
                    }
                }, 100);
            }
            
            // If Blockly tab is opened, ensure it's initialized
            if (targetTab === 'blockly') {
                setTimeout(() => {
                    // Check if Blockly is already initialized
                    const workspaceDiv = document.getElementById('blockly-workspace');
                    const alreadyInitialized = workspaceDiv && (
                        workspaceDiv.querySelector('.blocklyMainBackground') || 
                        workspaceDiv.querySelector('.blocklyWorkspace') ||
                        (typeof blocklyWorkspace !== 'undefined' && blocklyWorkspace !== null) ||
                        (typeof window !== 'undefined' && typeof window.blocklyWorkspace !== 'undefined' && window.blocklyWorkspace !== null)
                    );
                    
                    if (alreadyInitialized) {
                        console.log('Blockly workspace already initialized, skipping');
                        return;
                    }
                    
                    // Wait a bit longer for Blockly library to load if needed
                    if (typeof Blockly === 'undefined') {
                        console.log('Waiting for Blockly library to load...');
                        // Try again after a delay
                        setTimeout(() => {
                            if (typeof Blockly !== 'undefined') {
                                console.log('Initializing Blockly workspace (tab opened)');
                                // Try both global and window.initializeBlockly
                                const initFunc = typeof initializeBlockly !== 'undefined' ? initializeBlockly : 
                                                (typeof window !== 'undefined' && typeof window.initializeBlockly !== 'undefined' ? window.initializeBlockly : null);
                                if (typeof initFunc === 'function') {
                                    initFunc();
                                } else {
                                    console.error('initializeBlockly function not available. blocklyRobotArm.js may not have loaded.');
                                }
                            } else {
                                console.error('Blockly library still not loaded after delay');
                                const statusDiv = document.getElementById('blocklyStatus');
                                if (statusDiv) {
                                    statusDiv.textContent = 'Error: Blockly library failed to load. Please refresh the page.';
                                    statusDiv.style.color = '#e74c3c';
                                }
                            }
                        }, 500);
                    } else {
                        console.log('Initializing Blockly workspace (tab opened)');
                        // Try both global and window.initializeBlockly
                        const initFunc = typeof initializeBlockly !== 'undefined' ? initializeBlockly : 
                                        (typeof window !== 'undefined' && typeof window.initializeBlockly !== 'undefined' ? window.initializeBlockly : null);
                        if (typeof initFunc === 'function') {
                            initFunc();
                        } else {
                            console.error('initializeBlockly function not available. blocklyRobotArm.js may not have loaded.');
                            // Try to initialize after a short delay
                            setTimeout(() => {
                                const retryFunc = typeof initializeBlockly !== 'undefined' ? initializeBlockly : 
                                                 (typeof window !== 'undefined' && typeof window.initializeBlockly !== 'undefined' ? window.initializeBlockly : null);
                                if (typeof retryFunc === 'function') {
                                    retryFunc();
                                } else {
                                    console.error('initializeBlockly still not available after delay');
                                }
                            }, 200);
                        }
                    }
                }, 100);
            }
        });
    });

    // If this window was opened as a visualisation-only popup, auto-select
    // the 3D Visualisation tab when the page loads.
    try {
        const params = new URLSearchParams(window.location.search || '');
        if (params.get('visualisationOnly') === '1') {
            const vizButton = document.querySelector('.tab-button[data-tab="visualization"]');
            if (vizButton) {
                vizButton.click();
            }
        }
    } catch (e) {
        console.warn('initializeTabs: failed to auto-select visualisation tab from query string:', e);
    }
}

// ===== Visualisation Popup =====

/**
 * Opens the 3D visualisation in a separate always-on-top window.
 * Prefers the Electron IPC bridge; falls back to window.open() when
 * running as a web page or when the bridge is unavailable.
 */
function openVisualisationPopup() {
    try {
        if (window.electronAPI && typeof window.electronAPI.openVisualisationWindow === 'function') {
            window.electronAPI.openVisualisationWindow();
        } else {
            // Fallback: works in browser and in Electron when nodeIntegration is on
            const popup = window.open(
                'index.html?visualisationOnly=1',
                'robotArm3DVisualisation',
                'width=800,height=600,resizable=yes'
            );
            if (!popup) {
                showAppMessage('Pop-up was blocked. Please allow pop-ups for this page and try again.');
            }
        }
    } catch (e) {
        console.error('openVisualisationPopup failed:', e);
        showAppMessage('Failed to open 3D window.');
    }
}

/**
 * Opens the curriculum in its own window, on the page the embedded tab is
 * currently showing, so a module can sit beside the app while it is used.
 * Electron opens a real BrowserWindow via the preload bridge; the
 * browser-served kiosk falls back to window.open.
 */
function openCurriculumPopup() {
    let page = 'Curriculum/index.html';
    try {
        const frame = document.getElementById('curriculum-iframe');
        const href = frame && frame.contentWindow && frame.contentWindow.location
            ? frame.contentWindow.location.href : '';
        const m = href.match(/Curriculum\/[A-Za-z0-9_.-]+\.html(?:[#?].*)?$/);
        if (m) page = m[0];
    } catch (e) {
        // Cross-origin or not loaded yet - open the index
    }
    try {
        if (window.electronAPI && typeof window.electronAPI.openCurriculumWindow === 'function') {
            window.electronAPI.openCurriculumWindow(page);
        } else {
            const popup = window.open(page, 'robotArmCurriculum', 'width=1100,height=800,resizable=yes,scrollbars=yes');
            if (!popup) {
                showAppMessage('Pop-up was blocked. Please allow pop-ups for this page and try again.');
            }
        }
    } catch (e) {
        console.error('openCurriculumPopup failed:', e);
        showAppMessage('Failed to open curriculum window.');
    }
}

// ===== URDF file viewer =====

/**
 * Opens the loaded kinematics.urdf text in a separate read-only window, from
 * the "View the URDF file" link on the Kinematics tab (curriculum Module 2
 * sends students here for the real link lengths). The text is written into
 * the popup directly rather than linking to the file, so it works the same
 * in Electron (file://, where a bare .urdf link would download) and in the
 * browser-served kiosk, and always shows exactly what the app has loaded.
 */
function openUrdfFileWindow() {
    const text = (typeof cachedUrdfText === 'string' && cachedUrdfText.trim())
        ? cachedUrdfText
        : (typeof DEFAULT_URDF === 'string' ? DEFAULT_URDF : '');
    if (!text) {
        showAppMessage('The URDF has not loaded yet - try again in a moment.');
        return;
    }
    const popup = window.open('', 'robotArmUrdfFile', 'width=900,height=700,resizable=yes,scrollbars=yes');
    if (!popup) {
        showAppMessage('Pop-up was blocked. Please allow pop-ups for this page and try again.');
        return;
    }
    const escaped = text.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
    popup.document.open();
    popup.document.write(
        '<!DOCTYPE html><html><head><meta charset="utf-8"><title>kinematics.urdf</title>' +
        '<style>body{margin:0;font-family:system-ui,sans-serif;background:#1e1e1e;color:#ddd;}' +
        'header{padding:10px 16px;background:#2b2b2b;border-bottom:1px solid #444;font-size:14px;}' +
        'header b{color:#fff;} pre{margin:0;padding:16px;font:13px/1.45 Consolas,Menlo,monospace;white-space:pre;overflow:auto;}</style></head>' +
        '<body><header><b>kinematics.urdf</b> - the arm geometry the app has loaded. Link lengths are the ' +
        '<code>origin xyz</code> values on each joint, in <b>metres</b> (multiply by 1000 for mm); joint ' +
        '<code>limit lower/upper</code> values are in <b>radians</b> (multiply by 57.3 for degrees).</header>' +
        '<pre>' + escaped + '</pre></body></html>'
    );
    popup.document.close();
}

// ===== Simple Message Helper =====

let appMessageTimeoutId = null;

/**
 * Shows a small non-blocking message in the bottom-right corner.
 * This replaces most uses of window.alert so that popups do not
 * interfere with keyboard focus.
 * @param {string} message - Message to show
 * @param {number} [durationMs] - How long to show it (default 3000ms)
 */
function toggleSidebar() {
    const tabs = document.querySelector('.tabs');
    const layout = document.querySelector('.main-layout');
    if (tabs) tabs.classList.toggle('collapsed');
    if (layout) layout.classList.toggle('sidebar-collapsed');
}

function showAppMessage(message, durationMs) {
    const box = document.getElementById('appMessage');
    if (!box) {
        // Fallback: if the box is missing, use standard alert
        window.alert(message);
        return;
    }

    box.textContent = message;
    box.style.display = 'block';

    if (appMessageTimeoutId) {
        clearTimeout(appMessageTimeoutId);
    }

    const timeout = typeof durationMs === 'number' ? durationMs : 3000;
    appMessageTimeoutId = setTimeout(function () {
        box.style.display = 'none';
    }, timeout);
}

// ===== Dead Zones UI =====

/**
 * Initializes the Dead Zones tab UI
 */
function initializeDeadZones() {
    // Safe Z height input
    const safeZInput = document.getElementById('deadZoneSafeZ');
    if (safeZInput) {
        // Load saved safe Z height from localStorage if available
        const savedSafeZ = localStorage.getItem(SAFE_Z_STORAGE_KEY);
        if (savedSafeZ !== null) {
            const parsed = parseFloat(savedSafeZ);
            if (!isNaN(parsed)) {
                safeZHeight = parsed;
            }
        }
        // Set initial value from global safeZHeight
        safeZInput.value = safeZHeight;
        safeZInput.addEventListener('change', function () {
            const value = parseFloat(this.value);
            if (!isNaN(value)) {
                safeZHeight = value;
                try {
                    localStorage.setItem(SAFE_Z_STORAGE_KEY, String(value));
                } catch (e) {
                    console.warn('Failed to save safe Z height:', e);
                }
            }
        });
    }

    // Add / update button
    const addButton = document.getElementById('addDeadZoneButton');
    if (addButton) {
        addButton.addEventListener('click', addDeadZoneFromForm);
    }

    // Load dead zones from localStorage if available
    try {
        const savedZones = localStorage.getItem(DEAD_ZONES_STORAGE_KEY);
        if (savedZones) {
            const parsedZones = JSON.parse(savedZones);
            if (Array.isArray(parsedZones)) {
                deadZones = parsedZones;
                // Ensure nextDeadZoneId is higher than any existing id
                const maxId = deadZones.reduce((max, z) => (z && typeof z.id === 'number' && z.id > max) ? z.id : max, 0);
                nextDeadZoneId = maxId + 1;
            }
        }
    } catch (e) {
        console.warn('Failed to load dead zones from storage:', e);
        deadZones = [];
        nextDeadZoneId = 1;
    }

    // Render any existing zones
    renderDeadZonesTable();

    // Update 3D visualization if available
    if (robotArm3D && typeof robotArm3D.updateDeadZones === 'function') {
        robotArm3D.updateDeadZones(deadZones);
    }
}

/**
 * Initialises the Kinematics tab (first matrices view; the step cards carry
 * the angle controls - see buildKinematicsStepCards)
 */
function initializeKinematicsTab() {
    refreshKinematicsSourceUi();
    updateKinematicsMatrices();
}

/**
 * Reflects the simulate/live choice in the Kinematics tab's own controls and
 * rebuilds the step cards for that mode.
 */
function refreshKinematicsSourceUi() {
    const checkbox = document.getElementById('kinematicsUseSimulated');
    if (checkbox) checkbox.checked = useSimulatedAngles;
    const text = document.getElementById('kinematicsSourceText');
    if (text) {
        text.textContent = useSimulatedAngles
            ? 'Simulating: type an angle into any step card below and the matrices, XYZ positions and 3D view follow it.'
            : 'Showing the arm\'s live joint angles - each step below updates in real time as the arm moves. Tick to type your own angles into the step cards instead (shared with the 3D view\'s simulation mode).';
    }
    const buttons = document.getElementById('kinematicsSimButtons');
    if (buttons) buttons.style.display = useSimulatedAngles ? '' : 'none';

    // Mode is part of the card layout, so this re-renders with inputs or live read-outs
    if (useSimulatedAngles) {
        const n = getRevoluteJointCount();
        while (simulatedAngles.length < n) simulatedAngles.push(0);
        updateKinematicsMatrices(simulatedAngles);
    } else {
        updateKinematicsMatrices(Array.isArray(lastGoodJointStatus) && lastGoodJointStatus.length > 0
            ? lastGoodJointStatus.map(j => (j && typeof j.angleDegrees === 'number') ? j.angleDegrees : 0)
            : null);
    }
}

/**
 * Resets the simulated angles to 0° (Kinematics tab button)
 */
function resetSimulatedAnglesForKinematics() {
    if (typeof resetSimulatedAngles === 'function') resetSimulatedAngles();
    updateKinematicsMatrices(simulatedAngles);
}

/**
 * Copies the arm's current angles into the simulated angles (Kinematics tab button)
 */
function copyRealAnglesToSimForKinematics() {
    if (typeof copyRealAnglesToSim === 'function') copyRealAnglesToSim();
    updateKinematicsMatrices(simulatedAngles);
}

/**
 * Reads form inputs and adds a new dead zone
 */
function addDeadZoneFromForm() {
    const nameInput = document.getElementById('deadZoneName');
    const minXInput = document.getElementById('deadZoneMinX');
    const maxXInput = document.getElementById('deadZoneMaxX');
    const minYInput = document.getElementById('deadZoneMinY');
    const maxYInput = document.getElementById('deadZoneMaxY');
    const minZInput = document.getElementById('deadZoneMinZ');
    const maxZInput = document.getElementById('deadZoneMaxZ');

    if (!nameInput || !minXInput || !maxXInput || !minYInput || !maxYInput || !minZInput || !maxZInput) {
        return;
    }

    const name = nameInput.value.trim() || `Zone ${nextDeadZoneId}`;
    const minX = parseFloat(minXInput.value);
    const maxX = parseFloat(maxXInput.value);
    const minY = parseFloat(minYInput.value);
    const maxY = parseFloat(maxYInput.value);
    const minZ = parseFloat(minZInput.value);
    const maxZ = parseFloat(maxZInput.value);

    if (
        isNaN(minX) || isNaN(maxX) ||
        isNaN(minY) || isNaN(maxY) ||
        isNaN(minZ) || isNaN(maxZ)
    ) {
        showAppMessage('Please enter valid numeric values for all min/max fields.');
        return;
    }

    const zone = {
        id: nextDeadZoneId++,
        name: name,
        minX: minX,
        maxX: maxX,
        minY: minY,
        maxY: maxY,
        minZ: minZ,
        maxZ: maxZ,
        enabled: true
    };

    deadZones.push(zone);

    // Persist to localStorage
    try {
        localStorage.setItem(DEAD_ZONES_STORAGE_KEY, JSON.stringify(deadZones));
    } catch (e) {
        console.warn('Failed to save dead zones:', e);
    }

    // Clear name so the user can enter a new one easily
    nameInput.value = '';

    renderDeadZonesTable();

    // Update 3D visualization if available
    if (robotArm3D && typeof robotArm3D.updateDeadZones === 'function') {
        robotArm3D.updateDeadZones(deadZones);
    }
}

/**
 * Renders the dead zones table
 */
function renderDeadZonesTable() {
    const list = document.getElementById('deadZonesList');
    if (!list) {
        return;
    }

    if (!deadZones || deadZones.length === 0) {
        list.innerHTML = '<p class="deadzone-empty">No dead zones defined.</p>';
        return;
    }

    let html = '';
    deadZones.forEach(zone => {
        const name = escapeHtml(zone.name);
        html += `
            <div class="deadzone-card${zone.enabled ? '' : ' deadzone-card-off'}">
                <div class="deadzone-card-head">
                    <span class="deadzone-name">${name}</span>
                    <label class="switch">
                        <input type="checkbox" ${zone.enabled ? 'checked' : ''}
                               onchange="toggleDeadZoneEnabled(${zone.id}, this.checked)">
                        <span class="switch-track"><span class="switch-thumb"></span></span>
                        <span class="switch-text">${zone.enabled ? 'Enabled' : 'Disabled'}</span>
                    </label>
                </div>
                <div class="deadzone-bounds">
                    <div class="deadzone-axis"><span>X</span><b>${zone.minX} to ${zone.maxX}</b></div>
                    <div class="deadzone-axis"><span>Y</span><b>${zone.minY} to ${zone.maxY}</b></div>
                    <div class="deadzone-axis"><span>Z</span><b>${zone.minZ} to ${zone.maxZ}</b></div>
                </div>
                <div class="deadzone-card-actions">
                    <button class="btn btn-secondary" onclick="editDeadZone(${zone.id})">Edit</button>
                    <button class="btn btn-danger" onclick="deleteDeadZone(${zone.id})">Delete</button>
                </div>
            </div>
        `;
    });

    list.innerHTML = html;
}

/**
 * Enables or disables a dead zone
 * @param {number} id - Dead zone ID
 * @param {boolean} enabled - Whether the zone is enabled
 */
function toggleDeadZoneEnabled(id, enabled) {
    const zone = deadZones.find(z => z.id === id);
    if (zone) {
        zone.enabled = enabled;
        try {
            localStorage.setItem(DEAD_ZONES_STORAGE_KEY, JSON.stringify(deadZones));
        } catch (e) {
            console.warn('Failed to save dead zones:', e);
        }
        if (robotArm3D && typeof robotArm3D.updateDeadZones === 'function') {
            robotArm3D.updateDeadZones(deadZones);
        }
    }
}

/**
 * Loads a dead zone into the form for editing
 * @param {number} id - Dead zone ID
 */
function editDeadZone(id) {
    const zone = deadZones.find(z => z.id === id);
    if (!zone) return;

    const nameInput = document.getElementById('deadZoneName');
    const minXInput = document.getElementById('deadZoneMinX');
    const maxXInput = document.getElementById('deadZoneMaxX');
    const minYInput = document.getElementById('deadZoneMinY');
    const maxYInput = document.getElementById('deadZoneMaxY');
    const minZInput = document.getElementById('deadZoneMinZ');
    const maxZInput = document.getElementById('deadZoneMaxZ');

    if (!nameInput || !minXInput || !maxXInput || !minYInput || !maxYInput || !minZInput || !maxZInput) {
        return;
    }

    nameInput.value = zone.name;
    minXInput.value = zone.minX;
    maxXInput.value = zone.maxX;
    minYInput.value = zone.minY;
    maxYInput.value = zone.maxY;
    minZInput.value = zone.minZ;
    maxZInput.value = zone.maxZ;
}

/**
 * Deletes a dead zone
 * @param {number} id - Dead zone ID
 */
function deleteDeadZone(id) {
    const zone = deadZones.find(z => z.id === id);
    const label = zone ? zone.name : 'this dead zone';

    showConfirm(`Delete dead zone "${label}"?`, {
        confirmLabel: 'Delete',
        danger: true
    }).then(confirmed => {
        if (confirmed) {
            removeDeadZone(id);
        }
    });
}

/**
 * Removes a dead zone once deletion has been confirmed.
 * @param {number} id - Dead zone ID
 */
function removeDeadZone(id) {
    deadZones = deadZones.filter(z => z.id !== id);
    renderDeadZonesTable();
    if (robotArm3D && typeof robotArm3D.updateDeadZones === 'function') {
        robotArm3D.updateDeadZones(deadZones);
    }

    try {
        localStorage.setItem(DEAD_ZONES_STORAGE_KEY, JSON.stringify(deadZones));
    } catch (e) {
        console.warn('Failed to save dead zones:', e);
    }
}

// ===== Connection Management =====

/**
 * Initializes connection controls
 */
function initializeConnection() {
    console.log('Initializing connection handlers...');
    const connectButton = document.getElementById('connectButton');
    const autoDetectButton = document.getElementById('autoDetectButton');
    const disconnectButton = document.getElementById('disconnectButton');
    
    console.log('Buttons found:', {
        connect: !!connectButton,
        autoDetect: !!autoDetectButton,
        disconnect: !!disconnectButton
    });
    
    if (!connectButton) {
        console.error('Connect button not found in DOM');
        return;
    }
    
    if (!disconnectButton) {
        console.error('Disconnect button not found in DOM');
        return;
    }
    
    // Auto-detect button handler
    if (autoDetectButton) {
        autoDetectButton.addEventListener('click', async function() {
            autoDetectButton.disabled = true;
            const statusDiv = document.getElementById('autoDetectStatus');
            statusDiv.textContent = 'Searching for robot arm controller...';
            statusDiv.style.display = 'block';

            try {
                const foundAddress = await autoDetectRaspberryPi();
                if (foundAddress) {
                    document.getElementById('piAddress').value = foundAddress;
                    statusDiv.textContent = `Found controller at ${foundAddress}`;
                    statusDiv.style.color = '#27ae60';
                    // Optionally auto-connect
                    setTimeout(() => {
                        connectButton.click();
                    }, 500);
                } else {
                    statusDiv.textContent = 'Controller not found. Make sure it is on the same network.';
                    statusDiv.style.color = '#e74c3c';
                }
            } catch (error) {
                statusDiv.textContent = `Error during detection: ${error.message}`;
                statusDiv.style.color = '#e74c3c';
            } finally {
                autoDetectButton.disabled = false;
            }
        });
    } else {
        console.warn('Auto-detect button not found');
    }
    
    // Connect button handler
    if (connectButton) {
    connectButton.addEventListener('click', async function() {
            console.log('Connect button clicked');
        const address = document.getElementById('piAddress').value;
        const port = PI_SERVER_PORT;
            
            console.log('Connection parameters:', { address, port });
        
        if (!address) {
            showAppMessage('Please enter controller address');
            return;
        }
        
        // Disable connect button, enable disconnect button
        connectButton.disabled = true;
            if (disconnectButton) disconnectButton.disabled = false;
        
        try {
                console.log(`Attempting to connect to ${address}:${port}`);
            await robotArmClient.connect(address, port);
            
            // Set up status update callback
            robotArmClient.onStatusUpdate = scheduleStatusUiUpdate;

            robotArmClient.onPushModeReady = function() {
                if (robotArmClient.isConnected) {
                    startStatusUpdates();
                }
            };
            
            // Set up configuration update callback
            robotArmClient.onConfigUpdate = onJointConfigsLoaded;

            robotArmClient.onControlUpdate = updateArmControlDisplay;

            // Connecting never takes control: a page refresh on a remote
            // device used to grab the arm from whoever had it. Control is
            // taken only by the Take control button (or restored below if
            // this same client held it when the link dropped).
            robotArmClient.onReconnected = async function() {
                const isKioskView = window.location.search.indexOf('kiosk=1') >= 0;
                if (isKioskView || !robotArmClient.hadArmControlBeforeDrop) {
                    await refreshArmControlStatus();
                    showAppMessage('Reconnected');
                    return;
                }
                try {
                    const control = await robotArmClient.takeControl('electron', true);
                    updateArmControlDisplay(control);
                    showAppMessage('Reconnected - arm control restored');
                } catch (reconnectControlError) {
                    console.warn('Reconnect: could not restore arm control:', reconnectControlError.message);
                    await refreshArmControlStatus();
                    showAppMessage('Reconnected (read-only): ' + reconnectControlError.message);
                }
            };

            const isKioskView = window.location.search.indexOf('kiosk=1') >= 0;
            const control = await refreshArmControlStatus();
            if (isKioskView) {
                console.log('Kiosk view: read-only - not taking arm control');
                showAppMessage('Connected (read-only): kiosk view does not take arm control');
            } else if (control && anotherClientHasControl(control)) {
                showAppMessage('Connected (read-only): arm is controlled by ' + formatControlHolderLabel(control));
            } else {
                showAppMessage('Connected - press Take control on the Connection tab to move the arm');
            }

            startControlStatusUpdates();

            // Status: server pushes updates; app also polls cached status at Settings interval
            startStatusUpdates(isKioskView);
            startServerDiagnosticsUpdates();
            startEndToolCurrentPolling();
            
            // Joint configs are sent on connect; request again if needed
            if (!robotArmClient.jointConfigs || robotArmClient.jointConfigs.length === 0) {
                robotArmClient.requestJointConfigs();
            }

        } catch (error) {
                console.error('Connection error:', error);
            showAppMessage('Failed to connect: ' + error.message);
            connectButton.disabled = false;
                if (disconnectButton) disconnectButton.disabled = true;
        }
    });
        console.log('Connect button handler attached successfully');
    } else {
        console.error('Connect button not found!');
    }
    
    // Disconnect button handler
    if (disconnectButton) {
    disconnectButton.addEventListener('click', function() {
        robotArmClient.disconnect();
        stopStatusUpdates();
        stopServerDiagnosticsUpdates();
        stopControlStatusUpdates();
        stopEndToolCurrentPolling();
            if (connectButton) connectButton.disabled = false;
        disconnectButton.disabled = true;
    });

    const releaseControlButton = document.getElementById('releaseControlButton');
    if (releaseControlButton) {
        releaseControlButton.addEventListener('click', function() {
            releaseArmControl();
        });
    }

    const takeControlButton = document.getElementById('takeControlButton');
    if (takeControlButton) {
        takeControlButton.addEventListener('click', function() {
            requestArmControl();
        });
    }

    const lockControlButton = document.getElementById('lockControlButton');
    if (lockControlButton) {
        lockControlButton.addEventListener('click', function() {
            lockArmControl();
        });
    }

    const unlockControlButton = document.getElementById('unlockControlButton');
    if (unlockControlButton) {
        unlockControlButton.addEventListener('click', function() {
            unlockArmControl();
        });
    }
    } else {
        console.warn('Disconnect button not found');
    }
    
    console.log('Connection initialization complete');
}

// ===== Status Updates =====

/**
 * Starts periodic status updates
 */
function startStatusUpdates(isKioskView) {
    stopStatusUpdates();
    robotArmClient.requestStatus();

    // Wait briefly so the server's "connected" message (pushesStatus) arrives first.
    statusSetupTimer = setTimeout(function() {
        statusSetupTimer = null;
        if (!robotArmClient.isConnected) {
            return;
        }

        if (robotArmClient.serverPushesStatus) {
            statusWatchdogInterval = setInterval(function() {
                if (!robotArmClient.isConnected) {
                    stopStatusUpdates();
                    return;
                }
                const gapMs = Date.now() - robotArmClient.lastStatusPushAt;
                if (gapMs > STATUS_WATCHDOG_MAX_GAP_MS) {
                    robotArmClient.requestStatus();
                }
            }, STATUS_WATCHDOG_CHECK_MS);
            return;
        }

        // Older servers without push: poll cached status often (cap slow saved settings).
        let interval = parseInt(document.getElementById('updateInterval')?.value || '200', 10);
        if (isNaN(interval)) {
            interval = 200;
        } else if (interval < 100) {
            interval = 100;
        } else if (interval > STATUS_FALLBACK_POLL_MAX_MS) {
            interval = STATUS_FALLBACK_POLL_MAX_MS;
        }

        statusUpdateInterval = setInterval(function() {
            if (!robotArmClient.isConnected) {
                stopStatusUpdates();
                return;
            }
            robotArmClient.requestStatus();
        }, interval);
    }, 250);
}

/**
 * Stops periodic status updates
 */
function stopStatusUpdates() {
    if (statusUpdateInterval) {
        clearInterval(statusUpdateInterval);
        statusUpdateInterval = null;
    }
    if (statusWatchdogInterval) {
        clearInterval(statusWatchdogInterval);
        statusWatchdogInterval = null;
    }
    if (statusSetupTimer) {
        clearTimeout(statusSetupTimer);
        statusSetupTimer = null;
    }
}

/**
 * Format server bus diagnostics for the Connection tab.
 * @param {Object} diag
 * @returns {string}
 */
function formatServerDiagnosticsText(diag) {
    if (!diag) {
        return 'No diagnostics yet';
    }

    const lines = [];
    lines.push('Bus tick target period: ' + (diag.busTickIntervalMs || '?') + ' ms');
    lines.push('Cache age (oldest joint): ' + (diag.cacheAgeMs != null ? diag.cacheAgeMs + ' ms' : ' - '));
    lines.push('Write queue depth: ' + (diag.busWriteQueueLength != null ? diag.busWriteQueueLength : 0));
    lines.push('Last tick duration: ' + (diag.lastBusTickDurationMs != null ? diag.lastBusTickDurationMs + ' ms' : ' - '));
    lines.push('Last joint read: ' + (diag.lastStatusPollDurationMs != null ? diag.lastStatusPollDurationMs + ' ms' : ' - '));
    lines.push('Status round-robin index: ' + (diag.statusPollJointIndex != null ? diag.statusPollJointIndex : ' - '));
    lines.push('Ticks: ' + (diag.busTicks || 0) + ' (skipped ' + (diag.busTicksSkipped || 0) + ')');
    lines.push('Server build: ' + (diag.buildId || 'unknown'));
    if (robotArmClient.lastStatusPushAt > 0) {
        lines.push('Last status push from server: ' + (Date.now() - robotArmClient.lastStatusPushAt) + ' ms ago');
    } else {
        lines.push('Last status push from server: never');
    }
    lines.push('Server push mode: ' + (robotArmClient.serverPushesStatus ? 'yes' : 'no (fallback poll)'));
    lines.push('Moves completed: ' + (diag.busMovesCompleted != null ? diag.busMovesCompleted : ' - '));
    lines.push('Immediate bus commands: ' + (diag.immediateBusCommands != null ? diag.immediateBusCommands : ' - '));
    lines.push('Write timeouts: ' + (diag.writeTimeouts != null ? diag.writeTimeouts : ' - '));
    lines.push('Bus commands done / failed / rejected: ' +
        (diag.busWritesCompleted || 0) + ' / ' +
        (diag.busWritesFailed || 0) + ' / ' +
        (diag.busWritesRejected || 0));
    lines.push('Instant WS commands (cache, kinematics): ' + (diag.instantCommands || 0));
    lines.push('Connected clients: ' + (diag.wsClients != null ? diag.wsClients : 0));
    lines.push('Server uptime: ' + Math.round((diag.uptimeMs || 0) / 1000) + ' s');
    return lines.join('\n');
}

/**
 * Update the diagnostics panel on the Connection tab.
 */
async function refreshServerDiagnosticsDisplay() {
    const panel = document.getElementById('serverDiagnosticsPanel');
    const display = document.getElementById('serverDiagnosticsDisplay');

    if (!panel || !display) {
        return;
    }

    if (!robotArmClient.isConnected) {
        panel.style.display = 'none';
        display.textContent = 'Not connected';
        return;
    }

    panel.style.display = 'block';

    try {
        const response = await robotArmClient.getServerDiagnostics();
        display.textContent = formatServerDiagnosticsText(response.diagnostics);
    } catch (error) {
        display.textContent = 'Diagnostics unavailable: ' + error.message;
    }
}

/**
 * Poll server bus diagnostics every 2 seconds while connected.
 */
function startServerDiagnosticsUpdates() {
    stopServerDiagnosticsUpdates();
    refreshServerDiagnosticsDisplay();

    serverDiagnosticsInterval = setInterval(function() {
        if (!robotArmClient.isConnected) {
            stopServerDiagnosticsUpdates();
            return;
        }
        refreshServerDiagnosticsDisplay();
    }, 2000);
}

/**
 * Stop polling server diagnostics.
 */
function stopServerDiagnosticsUpdates() {
    if (serverDiagnosticsInterval) {
        clearInterval(serverDiagnosticsInterval);
        serverDiagnosticsInterval = null;
    }

    const panel = document.getElementById('serverDiagnosticsPanel');
    const display = document.getElementById('serverDiagnosticsDisplay');
    if (panel) {
        panel.style.display = 'none';
    }
    if (display) {
        display.textContent = 'Not connected';
    }
}

/**
 * True when another client currently holds arm control.
 * @param {Object|null} controlInfo - From server controlStatus
 * @returns {boolean}
 */
function anotherClientHasControl(controlInfo) {
    if (controlInfo && controlInfo.hasHolder !== undefined) {
        return !!controlInfo.hasHolder;
    }
    if (controlInfo && (controlInfo.holder || controlInfo.holderHostname || controlInfo.holderIp)) {
        return true;
    }
    if (robotArmClient.controlHolder) {
        return true;
    }
    return false;
}

/**
 * Builds a user-friendly label for who holds arm control.
 * @param {Object|null} controlInfo - From server controlStatus
 * @returns {string}
 */
function formatControlHolderLabel(controlInfo) {
    if (!controlInfo) {
        return 'another app';
    }

    if (controlInfo.holder) {
        return controlInfo.holder;
    }

    const hostname = controlInfo.holderHostname;
    const ip = controlInfo.holderIp;

    if (hostname && ip) {
        return hostname + ' (' + ip + ')';
    }
    if (hostname) {
        return hostname;
    }
    if (ip) {
        return ip;
    }
    if (controlInfo.holderLabel) {
        return controlInfo.holderLabel;
    }

    return 'another app';
}

/**
 * Updates the arm control indicator in the header.
 * @param {Object|null} controlInfo - From server controlStatus, or null when disconnected
 */
function updateArmControlDisplay(controlInfo) {
    const indicator = document.getElementById('controlIndicator');
    const text = document.getElementById('controlText');
    const releaseButton = document.getElementById('releaseControlButton');

    if (!indicator || !text) {
        return;
    }

    indicator.classList.remove(
        'control-active',
        'control-readonly',
        'control-unknown',
        'control-available',
        'control-held-by-other'
    );

    if (!robotArmClient.isConnected) {
        text.textContent = 'Control: - ';
        indicator.classList.add('control-unknown');
        if (releaseButton) {
            releaseButton.style.display = 'none';
        }
        updateControlLockDisplay(null, false);
        accelerationDefaultsSynced = false;
        return;
    }

    const iHaveControl = robotArmClient.hasArmControl ||
        (controlInfo && (controlInfo.youHaveControl || controlInfo.hasControl));

    updateControlLockDisplay(controlInfo, iHaveControl);

    if (iHaveControl) {
        text.textContent = 'In control';
        indicator.classList.add('control-active');
        if (releaseButton) {
            releaseButton.style.display = 'inline-block';
        }
        updateTakeControlButtonState();
        updateEndToolServoButtonsState();
        updateEndToolPneumaticButtonsState();
        if (!accelerationDefaultsSynced) {
            accelerationDefaultsSynced = true;
            syncJointAccelerationDefaults();
        }
        return;
    }

    accelerationDefaultsSynced = false;

    if (!anotherClientHasControl(controlInfo)) {
        text.textContent = 'Robot available for control';
        indicator.classList.add('control-available');
        if (releaseButton) {
            releaseButton.style.display = 'none';
        }
        updateTakeControlButtonState();
        updateEndToolServoButtonsState();
        updateEndToolPneumaticButtonsState();
        return;
    }

    let holderLabel = formatControlHolderLabel(controlInfo);
    if (holderLabel === 'another app' && robotArmClient.controlHolder) {
        holderLabel = robotArmClient.controlHolder;
    }

    text.textContent = 'Read-only (' + holderLabel + ')';
    indicator.classList.add('control-held-by-other');
    if (releaseButton) {
        releaseButton.style.display = 'none';
    }

    updateTakeControlButtonState();
    updateEndToolServoButtonsState();
    updateEndToolPneumaticButtonsState();
}

/**
 * Enable/disable the Connection tab "Take control" button.
 */
function updateTakeControlButtonState() {
    const takeButton = document.getElementById('takeControlButton');
    if (takeButton) {
        if (!robotArmClient.isConnected) {
            takeButton.disabled = true;
        } else {
            takeButton.disabled = robotArmClient.hasArmControl;
        }
    }

    // Commissioning writes/reads are bus commands like moves - they need this
    // app to hold arm control, same requirement as the buttons above.
    const commissionButtonIds = ['commissionAllButton', 'calibrationReadButton', 'posCorrectionUpButton', 'posCorrectionDownButton', 'copyToFollowerButton', 'centreHereButton',
        'zeroTrimSetButton', 'zeroTrimResetButton', 'zeroTrimResetAllButton'];
    const commissionEnabled = robotArmClient.isConnected && robotArmClient.hasArmControl;
    for (const id of commissionButtonIds) {
        const btn = document.getElementById(id);
        if (btn) btn.disabled = !commissionEnabled;
    }
}

/**
 * Updates the "Lock control" status text and Lock/Unlock button visibility.
 * @param {Object|null} controlInfo - From server controlStatus
 * @param {boolean} iHaveControl - Whether this app currently holds arm control
 */
function updateControlLockDisplay(controlInfo, iHaveControl) {
    const statusEl = document.getElementById('controlLockStatus');
    const lockButton = document.getElementById('lockControlButton');
    const unlockButton = document.getElementById('unlockControlButton');
    if (!statusEl) {
        return;
    }

    if (!robotArmClient.isConnected) {
        statusEl.textContent = '';
        if (lockButton) lockButton.disabled = true;
        if (unlockButton) unlockButton.style.display = 'none';
        return;
    }

    const locked = controlInfo ? !!controlInfo.locked : robotArmClient.controlLocked;
    const lockedUntil = controlInfo ? controlInfo.lockedUntil : robotArmClient.controlLockedUntil;

    if (locked) {
        const untilText = lockedUntil ? new Date(lockedUntil).toLocaleTimeString() : null;
        const holderLabel = iHaveControl ? 'you' : formatControlHolderLabel(controlInfo);
        statusEl.textContent = 'Locked by ' + holderLabel + (untilText ? (' until ' + untilText) : '') + '.';
    } else {
        statusEl.textContent = '';
    }

    if (lockButton) lockButton.disabled = false;
    if (unlockButton) unlockButton.style.display = (locked && iHaveControl) ? 'inline-block' : 'none';
}

/**
 * Take arm control from another app instance (Connection tab).
 */
async function requestArmControl() {
    if (!robotArmClient.isConnected) {
        showAppMessage('Connect to the robot arm controller first');
        return;
    }

    try {
        const passwordField = document.getElementById('controlLockPassword');
        const password = passwordField && passwordField.value ? passwordField.value : undefined;
        const info = await robotArmClient.takeControl('electron', true, password);
        updateArmControlDisplay(info);

        if (info && info.youHaveControl) {
            if (passwordField) passwordField.value = '';
            if (info.takenFrom) {
                showAppMessage('Arm control taken from ' + info.takenFrom + '.');
            } else {
                showAppMessage('You have arm control.');
            }
        } else {
            showAppMessage(info && info.message ? info.message : ('Could not take control - held by ' + formatControlHolderLabel(info)));
        }
    } catch (error) {
        showAppMessage('Take control failed: ' + error.message);
    }
}

/**
 * Take control (if free) and lock it exclusively - see index.html "Lock control".
 */
async function lockArmControl() {
    if (!robotArmClient.isConnected) {
        showAppMessage('Connect to the robot arm controller first');
        return;
    }

    const passwordField = document.getElementById('controlLockPassword');
    const password = passwordField ? passwordField.value : '';
    if (!password) {
        showAppMessage('Enter the lock password first');
        return;
    }

    try {
        const info = await robotArmClient.lockControl(password, undefined, 'electron');
        if (info && info.ok !== false) {
            if (passwordField) passwordField.value = '';
            updateArmControlDisplay(info);
            showAppMessage('Arm control locked.');
        } else {
            showAppMessage(info && info.message ? info.message : 'Could not lock control');
        }
    } catch (error) {
        showAppMessage('Lock control failed: ' + error.message);
    }
}

/**
 * Clear the control lock (no password needed if this app is the holder).
 */
async function unlockArmControl() {
    if (!robotArmClient.isConnected) {
        showAppMessage('Connect to the robot arm controller first');
        return;
    }

    try {
        const info = await robotArmClient.unlockControl();
        if (info && info.ok !== false) {
            updateArmControlDisplay(info);
            showAppMessage('Arm control unlocked.');
        } else {
            showAppMessage(info && info.message ? info.message : 'Could not unlock control');
        }
    } catch (error) {
        showAppMessage('Unlock control failed: ' + error.message);
    }
}

/**
 * Ask the server who has arm control and refresh the header indicator.
 */
async function refreshArmControlStatus() {
    if (!robotArmClient.isConnected) {
        updateArmControlDisplay(null);
        return null;
    }

    try {
        const info = await robotArmClient.getControlStatus();
        updateArmControlDisplay(info);
        return info;
    } catch (error) {
        console.warn('Could not refresh arm control status:', error.message);
        updateArmControlDisplay(null);
        return null;
    }
}

/**
 * Poll control status so the UI updates after auto-grant or another app takes over.
 */
function startControlStatusUpdates() {
    stopControlStatusUpdates();
    refreshArmControlStatus();
    controlStatusInterval = setInterval(function() {
        if (robotArmClient.isConnected) {
            refreshArmControlStatus();
        } else {
            stopControlStatusUpdates();
        }
    }, 3000);
}

function stopControlStatusUpdates() {
    if (controlStatusInterval) {
        clearInterval(controlStatusInterval);
        controlStatusInterval = null;
    }
    updateArmControlDisplay(null);
}

/**
 * Release arm control so another app instance can move the arm.
 */
async function releaseArmControl() {
    if (!robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }

    try {
        await robotArmClient.releaseControl();
        await refreshArmControlStatus();
        showAppMessage('Arm control released.');
    } catch (error) {
        showAppMessage('Could not release control: ' + error.message);
    }
}

/**
 * Initializes status update system
 */
function initializeStatusUpdates() {
    // Set up G-code processor logging
    gcodeProcessor.onLog = function(message) {
        const logElement = document.getElementById('gcodeLog');
        if (logElement) {
            appendCappedLog(logElement, message);
        }
    };
    
    gcodeProcessor.onProgress = function(progress, current, total) {
        document.getElementById('gcodeProgress').textContent = progress;
        document.getElementById('currentLine').textContent = current;
        document.getElementById('totalLines').textContent = total;
    };
    
    // Set up callback for current line changes to highlight in editor
    gcodeProcessor.onLineChange = function(lineIndex, lineText) {
        highlightCurrentGCodeLine(lineIndex, lineText);
    };
}

/**
 * Coalesce rapid status pushes into one UI refresh per animation frame.
 * @param {Array} joints
 */
function scheduleStatusUiUpdate(joints) {
    pendingStatusJoints = joints;
    if (statusUiFramePending) {
        return;
    }
    statusUiFramePending = true;
    requestAnimationFrame(function() {
        statusUiFramePending = false;
        const snapshot = pendingStatusJoints;
        pendingStatusJoints = null;
        if (snapshot) {
            updateJointStatus(snapshot);
        }
    });
}

/**
 * Updates the joint status display in the UI
 * @param {Array} joints - Array of joint status objects
 */
function updateJointStatus(joints) {
    // Update each joint's status
    const jointAngles = [];
    const numJoints = getNumJoints();
    
    // Only process up to the configured number of joints
    for (let i = 0; i < Math.min(joints.length, numJoints); i++) {
        const jointNumber = i + 1;
        let joint = joints[i];

        // Server keeps last good values when a bus read fails (readStale).
        // Extra safety: if we still get a bad/empty reading, reuse the last UI values.
        const hasFreshAngle = joint
            && joint.available !== false
            && !joint.readStale
            && typeof joint.angleDegrees === 'number'
            && !isNaN(joint.angleDegrees);

        const angleDegrees =
            (joint && typeof joint.angleDegrees === 'number' && !isNaN(joint.angleDegrees))
                ? joint.angleDegrees
                : (lastGoodJointStatus[i] && typeof lastGoodJointStatus[i].angleDegrees === 'number')
                    ? lastGoodJointStatus[i].angleDegrees
                    : 0;

        // True if we have ever received a good read for this joint.
        const hasAnyGoodData = !!lastGoodJointStatus[i];

        if (hasFreshAngle) {
            lastGoodJointStatus[i] = joint;
            jogCommandedAngles[i] = angleDegrees;
        } else if (lastGoodJointStatus[i]) {
            joint = Object.assign({}, lastGoodJointStatus[i], { readStale: true });
        }

        // readUnknown: servo is not responding to reads and we have no cached data.
        // Display '?' rather than the misleading default values (0° / torque Off).
        const readUnknown = !hasFreshAngle && !hasAnyGoodData;

        jointAngles.push(angleDegrees);

        // Update angle display
        const angleElement = document.getElementById(`joint${jointNumber}Angle`);
        if (angleElement) {
            angleElement.textContent = readUnknown ? '?' : angleDegrees.toFixed(2);
        }

        // Update moving status
        const movingElement = document.getElementById(`joint${jointNumber}Moving`);
        if (movingElement) {
            if (readUnknown) {
                movingElement.textContent = '?';
                movingElement.style.color = '#f39c12';
            } else {
                movingElement.textContent = joint.isMoving ? 'Yes' : 'No';
                movingElement.style.color = joint.isMoving ? '#e74c3c' : '#27ae60';
            }
        }
        
        // Update position display
        const positionElement = document.getElementById(`joint${jointNumber}Position`);
        if (positionElement) {
            // ST3215 server sends `position`; older I2C code used `stepPosition`.
            // Support both so the UI keeps working across both backends.
            const stepPosition =
                (joint && typeof joint.stepPosition === 'number') ? joint.stepPosition
                : (joint && typeof joint.position === 'number') ? joint.position
                : 0;
            positionElement.textContent = stepPosition;
        }
        
        // Update speed display (status card)
        // Convert steps/s to degrees/s for display
        const speedDisplayElement = document.getElementById(`joint${jointNumber}SpeedDisplay`);
        if (speedDisplayElement && joint && typeof joint.speed === 'number') {
            // Convert steps/s to degrees/s for display
            let speedDegreesPerSecond;
            if (typeof stepsPerSecondToDegreesPerSecond === 'function') {
                speedDegreesPerSecond = stepsPerSecondToDegreesPerSecond(joint.speed);
            } else if (typeof window !== 'undefined' && typeof window.stepsPerSecondToDegreesPerSecond === 'function') {
                speedDegreesPerSecond = window.stepsPerSecondToDegreesPerSecond(joint.speed);
            } else {
                // Fallback: use conversion factor directly (1 degree ≈ 11.37 steps)
                speedDegreesPerSecond = Math.round((joint.speed / 11.37) * 100) / 100;
            }
            speedDisplayElement.textContent = speedDegreesPerSecond;
        }
        
        // Update load display
        const loadElement = document.getElementById(`joint${jointNumber}Load`);
        if (loadElement && joint && typeof joint.load === 'number') {
            loadElement.textContent = joint.load.toFixed(1);
        }
        
        // Update voltage display
        const voltageElement = document.getElementById(`joint${jointNumber}Voltage`);
        if (voltageElement && joint && typeof joint.voltage === 'number') {
            voltageElement.textContent = joint.voltage.toFixed(1);
        }
        
        // Update temperature display
        const temperatureElement = document.getElementById(`joint${jointNumber}Temperature`);
        if (temperatureElement && joint && typeof joint.temperature === 'number') {
            temperatureElement.textContent = joint.temperature;
        }

        // Second motor on this joint (joint 2 can have two - see JOINT_FOLLOWERS
        // in servoWorker.js). Shown only when one is fitted; red when the
        // server has made it limp, with the reason on hover.
        const followerRow = document.getElementById(`joint${jointNumber}FollowerRow`);
        if (followerRow) {
            const follower = joint && joint.follower;
            if (!follower || !follower.present) {
                followerRow.hidden = true;
            } else {
                followerRow.hidden = false;
                const followerElement = document.getElementById(`joint${jointNumber}Follower`);
                if (follower.parked) {
                    followerElement.textContent = `ID ${follower.servoId} off (limp)`;
                    followerElement.style.color = '#e74c3c';
                    followerRow.title = follower.fault || `The second motor on joint ${jointNumber} is switched off`;
                } else {
                    followerElement.textContent = `ID ${follower.servoId}`
                        + (typeof follower.load === 'number' ? ` · ${follower.load.toFixed(1)}%` : '')
                        + (typeof follower.temperature === 'number' ? ` · ${follower.temperature}°C` : '');
                    followerElement.style.color = '';
                    followerRow.title = `Second motor on joint ${jointNumber}, mirroring the main one: load and temperature`;
                }
            }
        }
        
        // Update torque display
        const torqueElement = document.getElementById(`joint${jointNumber}Torque`);
        if (torqueElement) {
            if (readUnknown) {
                // Servo not responding to reads and no cached data - show '?' in amber
                // so the user knows it's a communication problem, not that torque is off.
                torqueElement.textContent = '?';
                torqueElement.style.color = '#f39c12';
            } else if (joint && typeof joint.torqueEnabled === 'boolean') {
                torqueElement.textContent = joint.torqueEnabled ? 'On' : 'Off';
                torqueElement.style.color = joint.torqueEnabled ? '#27ae60' : '#e74c3c';

                // Update global torque state and button if all joints have the same state
                if (jointNumber === 1) {
                    let allSame = true;
                    for (let j = 0; j < Math.min(joints.length, numJoints); j++) {
                        if (joints[j] && typeof joints[j].torqueEnabled === 'boolean') {
                            if (joints[j].torqueEnabled !== joint.torqueEnabled) {
                                allSame = false;
                                break;
                            }
                        }
                    }
                    if (allSame) {
                        torqueEnabled = joint.torqueEnabled;
                        const button = document.getElementById('torqueToggleButton');
                        if (button) {
                            button.textContent = `Torque: ${torqueEnabled ? 'On' : 'Off'}`;
                            button.classList.remove(torqueEnabled ? 'btn-secondary' : 'btn-warning');
                            button.classList.add(torqueEnabled ? 'btn-warning' : 'btn-secondary');
                        }
                    }
                }
            }
        }
    }
    
    // Pad with zeros if we have fewer joints than configured
    while (jointAngles.length < numJoints) {
        jointAngles.push(0);
    }
    
    // When simulation mode is on, use simulated angles so position display matches the sliders
    const anglesForDisplay = (useSimulatedAngles && simulatedAngles.length >= numJoints)
        ? simulatedAngles
        : jointAngles;
    
    const now = Date.now();
    if (now - lastHeavyUiUpdateAt >= HEAVY_UI_INTERVAL_MS) {
        lastHeavyUiUpdateAt = now;
        update3DVisualizationWithAngles(anglesForDisplay);
        updateXYZPosition(anglesForDisplay);
        // update3DVisualizationWithAngles also refreshes the Kinematics tab's
        // step cards; keep them live even if the 3D view never initialised.
        if (!robotArm3D && !useSimulatedAngles) {
            updateKinematicsMatrices(getJointAnglesForKinematics(jointAngles));
        }
    }
}

// ===== Joint Control Functions =====

/**
 * Press Enter in a joint angle box to run that joint's Go button.
 * @param {KeyboardEvent} event
 * @param {number} jointNumber - Joint number (1, 2, 3, etc.)
 */
function moveJointOnEnter(event, jointNumber) {
    if (event.key === 'Enter') {
        event.preventDefault();
        moveJoint(jointNumber);
    }
}

/**
 * Moves a joint to the target angle specified in the input field
 * @param {number} jointNumber - Joint number (1, 2, 3, etc.)
 */
function moveJoint(jointNumber) {
    if (!robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }

    if (!robotArmClient.hasArmControl) {
        showAppMessage('Read-only - use Take control on the Connection tab first');
        return;
    }
    
    // Get the target angle from the input field
    const inputElement = document.getElementById(`joint${jointNumber}Target`);
    if (!inputElement) {
        return;
    }
    
    let targetAngle = parseFloat(inputElement.value);
    
    if (isNaN(targetAngle)) {
        showAppMessage('Please enter a valid angle');
        return;
    }

    // Clamp to URDF joint limits if available so we never command
    // angles outside the configured range for this joint.
    try {
        if (typeof robotKinematics !== 'undefined' &&
            robotKinematics &&
            typeof robotKinematics.isConfigured === 'function' &&
            robotKinematics.isConfigured() &&
            typeof robotKinematics.getJointConfiguration === 'function') {
            const cfg = robotKinematics.getJointConfiguration(jointNumber - 1);
            if (cfg && cfg.limits) {
                let clamped = targetAngle;
                if (typeof cfg.limits.lowerDegrees === 'number' && clamped < cfg.limits.lowerDegrees) {
                    clamped = cfg.limits.lowerDegrees;
                }
                if (typeof cfg.limits.upperDegrees === 'number' && clamped > cfg.limits.upperDegrees) {
                    clamped = cfg.limits.upperDegrees;
                }
                if (clamped !== targetAngle) {
                    console.warn(`moveJoint: requested angle ${targetAngle}° for joint ${jointNumber} clamped to URDF range [${cfg.limits.lowerDegrees}, ${cfg.limits.upperDegrees}] → ${clamped}°`);
                    targetAngle = clamped;
                    inputElement.value = clamped.toFixed(2);
                }
            }
        }
    } catch (e) {
        console.warn('moveJoint: failed to clamp to URDF limits, sending raw angle', e);
    }
    
    // Get the speed from the input field (optional, defaults to 40 degrees/s)
    const speedInputElement = document.getElementById(`joint${jointNumber}Speed`);
    let speedDegreesPerSecond = 40; // Default speed in degrees/s
    if (speedInputElement) {
        // Check if it's an input element (not a span)
        if (speedInputElement.tagName === 'INPUT') {
            const speedValue = parseFloat(speedInputElement.value);
            if (!isNaN(speedValue) && speedValue >= 0 && speedValue <= 300) {
                speedDegreesPerSecond = speedValue;
            } else if (speedInputElement.value !== '') {
                console.warn(`Invalid speed value for joint ${jointNumber}: ${speedInputElement.value}, using default 40 degrees/s`);
            }
        } else {
            console.error(`Element joint${jointNumber}Speed is not an input field (found ${speedInputElement.tagName})`);
        }
    } else {
        console.warn(`Speed input element not found for joint ${jointNumber}`);
    }
    
    // Convert degrees/s to steps/s for the API
    // Use the conversion function if available, otherwise calculate directly
    let speedStepsPerSecond;
    if (typeof degreesPerSecondToStepsPerSecond === 'function') {
        speedStepsPerSecond = degreesPerSecondToStepsPerSecond(speedDegreesPerSecond);
    } else if (typeof window !== 'undefined' && typeof window.degreesPerSecondToStepsPerSecond === 'function') {
        speedStepsPerSecond = window.degreesPerSecondToStepsPerSecond(speedDegreesPerSecond);
    } else {
        // Fallback: use conversion factor directly (1 degree ≈ 11.37 steps)
        speedStepsPerSecond = Math.round(speedDegreesPerSecond * 11.37);
    }
    
    // Get the acceleration from the input field (optional, defaults to DEFAULT_JOINT_ACCELERATION)
    let accelerationValue = DEFAULT_JOINT_ACCELERATION;
    const accelerationInputElement = document.getElementById(`joint${jointNumber}Acceleration`);
    if (accelerationInputElement) {
        if (accelerationInputElement.tagName === 'INPUT') {
            const acc = parseInt(accelerationInputElement.value, 10);
            if (!isNaN(acc) && acc >= 0 && acc <= 254) {
                accelerationValue = acc;
            } else if (accelerationInputElement.value !== '') {
                console.warn(`Invalid acceleration value for joint ${jointNumber}: ${accelerationInputElement.value}, using default 5`);
            }
        } else {
            console.error(`Element joint${jointNumber}Acceleration is not an input field (found ${accelerationInputElement.tagName})`);
        }
    } else {
        console.warn(`Acceleration input element not found for joint ${jointNumber}`);
    }

    // For single joint movements, move directly without dead zone checking.
    // Acceleration is applied on the server when you change it in Settings; do not
    // queue a separate bus command here (it delayed moves on the shared bus).
    jogCommandedAngles[jointNumber - 1] = targetAngle;

    robotArmClient.moveJoint(jointNumber, targetAngle, speedStepsPerSecond)
        .catch(function(error) {
            showAppMessage('Move failed (joint ' + jointNumber + '): ' + error.message);
        });
}

/**
 * Pushes the per-joint Accel (0-254) field to the servo. Acceleration is a
 * sticky servo setting, not a per-move parameter, so this fires on change
 * of the input rather than being sent with every move command.
 * @param {number} jointNumber - Joint number (1-based)
 */
function applyJointAcceleration(jointNumber) {
    if (!robotArmClient || !robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }
    if (!robotArmClient.hasArmControl) {
        showAppMessage('Read-only - use Take control on the Connection tab first');
        return;
    }
    const accelerationInputElement = document.getElementById(`joint${jointNumber}Acceleration`);
    if (!accelerationInputElement) return;

    const acc = parseInt(accelerationInputElement.value, 10);
    if (isNaN(acc) || acc < 0 || acc > 254) {
        showAppMessage(`Invalid acceleration value for joint ${jointNumber}: must be 0-254`);
        return;
    }

    // setAcceleration is fire-and-forget (sendCommand), not a Promise - no .catch to chain.
    robotArmClient.setAcceleration(jointNumber, acc);
}

/**
 * Pushes every joint's Accel field to its servo. The ST3215's acceleration
 * register is sticky (survives independently of what the UI shows) and is
 * otherwise only written when a user manually edits an Accel field, so a
 * servo that has never had it touched runs with whatever acceleration it last
 * had - including 0, which some Feetech firmware treats as no ramp at all,
 * jumping straight to goal speed. Called once per control session (see
 * accelerationDefaultsSynced in updateArmControlDisplay) so jog/moves always
 * start from a known acceleration rather than leftover servo state.
 */
async function syncJointAccelerationDefaults() {
    const numJoints = getNumJoints();
    for (let i = 1; i <= numJoints; i++) {
        const accelerationInputElement = document.getElementById(`joint${i}Acceleration`);
        if (!accelerationInputElement) continue;
        const acc = parseInt(accelerationInputElement.value, 10);
        if (isNaN(acc) || acc < 0 || acc > 254) continue;
        try {
            await robotArmClient.setAcceleration(i, acc);
        } catch (error) {
            console.warn(`syncJointAccelerationDefaults: failed to set joint ${i} acceleration:`, error.message);
        }
        await new Promise(resolve => setTimeout(resolve, 50));
    }
}

/**
 * Stops all joints immediately
 */
function stopAllJoints() {
    if (!robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }
    
    robotArmClient.stopAllJoints();
}

let homingInProgress = false;

/**
 * Homes all joints (moves them to 0 degrees)
 */
async function homeAllJoints() {
    if (!robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }

    if (!robotArmClient.hasArmControl) {
        showAppMessage('Read-only - use Take control on the Connection tab first');
        return;
    }

    if (homingInProgress) {
        showAppMessage('Homing already in progress - please wait');
        return;
    }
    homingInProgress = true;
    jogCommandedPose = null; // arm is moving to a known position; next jog re-initialises

    // Convert default speed from degrees/s to steps/s
    const defaultSpeedDegreesPerSecond = 40;
    let speedStepsPerSecond;
    if (typeof degreesPerSecondToStepsPerSecond === 'function') {
        speedStepsPerSecond = degreesPerSecondToStepsPerSecond(defaultSpeedDegreesPerSecond);
    } else if (typeof window !== 'undefined' && typeof window.degreesPerSecondToStepsPerSecond === 'function') {
        speedStepsPerSecond = window.degreesPerSecondToStepsPerSecond(defaultSpeedDegreesPerSecond);
    } else {
        speedStepsPerSecond = Math.round(defaultSpeedDegreesPerSecond * 11.37);
    }

    const numJoints = getNumJoints();
    showAppMessage('Homing ' + numJoints + ' joints to 0°...');

    let homedCount = 0;
    const skippedJoints = [];
    const faultedJoints = [];

    try {
        for (let i = 1; i <= numJoints; i++) {
            let success = false;
            let lastError = null;
            for (let attempt = 0; attempt < 3 && !success; attempt++) {
                try {
                    await robotArmClient.moveJoint(i, 0, speedStepsPerSecond);
                    success = true;
                } catch (error) {
                    lastError = error;
                    if (attempt < 2) await new Promise(r => setTimeout(r, 200));
                }
            }
            if (success) {
                homedCount++;
            } else {
                const msg = lastError && lastError.message ? lastError.message : String(lastError);
                if (msg.indexOf('not available') >= 0) {
                    skippedJoints.push(i);
                } else {
                    faultedJoints.push('J' + i + ': ' + msg);
                    console.warn('Home failed on joint ' + i + ' after 3 attempts:', msg);
                }
            }
        }
    } finally {
        homingInProgress = false;
    }

    const parts = [];
    if (homedCount > 0) parts.push('Homed ' + homedCount + ' joint(s)');
    if (skippedJoints.length > 0) parts.push('unavailable: ' + skippedJoints.join(', '));
    if (faultedJoints.length > 0) parts.push('faulted: ' + faultedJoints.join('; '));
    showAppMessage(parts.join(' - ') || 'No joints homed');
}

/**
 * Initialize G-Code editor functionality
 */
let gcodeOriginalContent = ''; // Content as last loaded from a file (for Reload from File)

function initializeGCodeEditor() {
    const gcodeTextarea = document.getElementById('gcodeContent');
    if (!gcodeTextarea) return;

    // There is no "Apply" step: the processor always mirrors the editor.
    // Typing re-parses (cheap) unless a program is running, in which case the
    // running program keeps its own copy until it finishes.
    gcodeTextarea.addEventListener('input', function() {
        if (!gcodeProcessor.isRunning) {
            applyGCodeChanges();
        }
        updateGCodeBuilderCurrentLine();
    });
    gcodeTextarea.addEventListener('click', updateGCodeBuilderCurrentLine);
    gcodeTextarea.addEventListener('keyup', updateGCodeBuilderCurrentLine);
    gcodeTextarea.addEventListener('focus', updateGCodeBuilderCurrentLine);
}

/**
 * Loads whatever is in the editor into the processor and refreshes the
 * line/command counts. Called on every edit and again by Start Execution,
 * so the program that runs is always the one on screen.
 */
function applyGCodeChanges() {
    const gcodeTextarea = document.getElementById('gcodeContent');
    if (!gcodeTextarea) {
        return;
    }

    const result = gcodeProcessor.loadGCode(gcodeTextarea.value);

    const lineCountEl = document.getElementById('gcodeLineCount');
    const cmdCountEl = document.getElementById('gcodeCommandCount');
    if (lineCountEl) lineCountEl.textContent = result.lines;
    if (cmdCountEl) cmdCountEl.textContent = result.commands;
}

/**
 * Reloads the G-Code from the original file (if one was loaded)
 */
function reloadGCodeFromEditor() {
    if (gcodeOriginalContent) {
        document.getElementById('gcodeContent').value = gcodeOriginalContent;
        applyGCodeChanges();
    } else {
        showAppMessage('No original file loaded. Please load a G-Code file first.');
    }
}

/**
 * Highlights the current line being executed in the G-Code editor
 * @param {number} lineIndex - Index of the command being executed
 * @param {string} lineText - Text of the line being executed
 */
function highlightCurrentGCodeLine(lineIndex, lineText) {
    const textarea = document.getElementById('gcodeContent');
    if (!textarea) return;
    
    // Get all lines from the textarea
    const allLines = textarea.value.split('\n');
    
    // Get the command line from processor
    const processorLines = gcodeProcessor.getLines();
    if (lineIndex < 0 || lineIndex >= processorLines.length) {
        return;
    }
    
    const commandLine = processorLines[lineIndex];
    
    // Find this line in the textarea (accounting for comments and empty lines)
    // We need to match the command line to the actual line in the textarea
    let lineNumber = -1;
    let processedLineCount = 0;
    
    for (let i = 0; i < allLines.length; i++) {
        const textareaLine = allLines[i].trim();
        
        // Skip empty lines
        if (textareaLine.length === 0) {
            continue;
        }
        
        // Remove comments for comparison
        const textareaLineNoComment = textareaLine.split(';')[0].trim();
        
        // Skip if line is now empty after removing comments
        if (textareaLineNoComment.length === 0) {
            continue;
        }
        
        // Check if this processed line matches our command line
        if (processedLineCount === lineIndex) {
            // This should be our line - verify it matches
            if (textareaLineNoComment === commandLine || textareaLine.includes(commandLine)) {
                lineNumber = i;
                break;
            }
        }
        
        processedLineCount++;
    }
    
    // If we found the line, highlight it
    if (lineNumber >= 0 && lineNumber < allLines.length) {
        // Calculate the character position of the line start
        let lineStart = 0;
        for (let i = 0; i < lineNumber; i++) {
            lineStart += allLines[i].length + 1; // +1 for newline
        }
        
        // Calculate line end
        const lineEnd = lineStart + allLines[lineNumber].length;
        
        // Scroll to the line (center it in the viewport)
        const lineHeight = parseInt(window.getComputedStyle(textarea).lineHeight) || 20;
        const scrollTop = lineNumber * lineHeight - (textarea.clientHeight / 2) + lineHeight;
        textarea.scrollTop = Math.max(0, scrollTop);
        
        // Select the entire line to highlight it
        // This provides a visual indicator of the current line
        textarea.setSelectionRange(lineStart, lineEnd);
        
        // Focus the textarea so the selection is visible
        textarea.focus();
    }
}

/**
 * Toggles torque on/off for all joints
 */
let torqueEnabled = true; // Track current torque state

function updateTorqueButtons() {
    const buttons = document.querySelectorAll('.torque-toggle-button');
    buttons.forEach(function (button) {
        button.textContent = `Torque: ${torqueEnabled ? 'On' : 'Off'}`;
        button.classList.remove(torqueEnabled ? 'btn-secondary' : 'btn-warning');
        button.classList.add(torqueEnabled ? 'btn-warning' : 'btn-secondary');
    });
}

function toggleTorqueAll() {
    if (!robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }
    
    // Toggle torque state
    torqueEnabled = !torqueEnabled;
    
    // Update all torque buttons
    updateTorqueButtons();
    
    // Send command to server
    robotArmClient.setTorqueAll(torqueEnabled)
        .then(() => {
            console.log(`Torque ${torqueEnabled ? 'enabled' : 'disabled'} for all joints`);
        })
        .catch(error => {
            console.error('Failed to toggle torque:', error);
            showAppMessage('Failed to toggle torque: ' + error.message);
            // Revert button state on error
            torqueEnabled = !torqueEnabled;
            updateTorqueButtons();
        });
}

/**
 * Moves the robot to the stored position selected on the Pendant tab.
 * Uses the joint angles saved in the Stored Positions page.
 */
async function moveToStoredPositionFromPendant() {
    const select = document.getElementById('pendantPositionSelect');
    if (!select) {
        showAppMessage('Stored position selector not found.');
        return;
    }

    const value = select.value;
    if (value === '') {
        showAppMessage('Please select a stored position first.');
        return;
    }

    const positionNumber = parseInt(value, 10);
    if (isNaN(positionNumber) || positionNumber < 0 || positionNumber > 99) {
        showAppMessage('Invalid stored position number.');
        return;
    }

    if (!robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }

    if (typeof getPosition !== 'function') {
        showAppMessage('Stored positions are not available.');
        return;
    }

    const position = getPosition(positionNumber);
    if (!position) {
        showAppMessage(`Stored position ${positionNumber} not found.`);
        return;
    }

    showAppMessage(`Moving to stored position ${positionNumber}...`);
    await moveToStoredPositionEntry(position, 40);
}

/**
 * Performs a quick movement (increment or decrement)
 * @param {number} jointNumber - Joint number
 * @param {number} direction - 1 for positive, -1 for negative
 */
function setStepSize(degrees) {
    const input = document.getElementById('stepSize');
    if (input) input.value = degrees;
    document.querySelectorAll('.step-preset-btn').forEach(btn => {
        btn.classList.toggle('active', btn.textContent === degrees + '°');
    });
}

function quickMove(jointNumber, direction) {
    if (!robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }

    if (!robotArmClient.hasArmControl) {
        showAppMessage('Read-only - use Take control on the Connection tab first');
        return;
    }
    
    const jointIndex = jointNumber - 1;
    const stepSizeInput = document.getElementById('stepSize');
    const stepSize = parseFloat(stepSizeInput?.value || '1');
    if (isNaN(stepSize) || stepSize <= 0) {
        showAppMessage('Please enter a valid step size');
        return;
    }

    let currentAngle = jogCommandedAngles[jointIndex];
    if (typeof currentAngle !== 'number' || isNaN(currentAngle)) {
        const angleElement = document.getElementById('joint' + jointNumber + 'Angle');
        currentAngle = parseFloat(angleElement ? angleElement.textContent : '0') || 0;
    }

    const newAngle = currentAngle + (direction * stepSize);
    jogCommandedAngles[jointIndex] = newAngle;

    const angleElement = document.getElementById('joint' + jointNumber + 'Angle');
    if (angleElement) {
        angleElement.textContent = newAngle.toFixed(2);
    }

    const speedInputElement = document.getElementById(`joint${jointNumber}Speed`);
    let speedDegreesPerSecond = 40; // Default speed in degrees/s
    if (speedInputElement && speedInputElement.tagName === 'INPUT') {
        const speedValue = parseFloat(speedInputElement.value);
        if (!isNaN(speedValue) && speedValue >= 0 && speedValue <= 300) {
            speedDegreesPerSecond = speedValue;
        }
    }

    const speedStepsPerSecond = (typeof degreesPerSecondToStepsPerSecond === 'function') ?
        degreesPerSecondToStepsPerSecond(speedDegreesPerSecond) :
        (typeof window !== 'undefined' && typeof window.degreesPerSecondToStepsPerSecond === 'function' ?
            window.degreesPerSecondToStepsPerSecond(speedDegreesPerSecond) : Math.round(speedDegreesPerSecond * 11.37));

    robotArmClient.moveJointJog(jointNumber, newAngle, speedStepsPerSecond);
}

// ===== XYZ Position Control Functions =====

/**
 * Updates the XYZ position display based on current joint angles
 * @param {Array} jointAngles - Array of joint angles in degrees
 */
async function updateXYZPosition(jointAngles) {
    const clearDisplay = function() {
        const currentXSpan = document.getElementById('currentX');
        const currentYSpan = document.getElementById('currentY');
        const currentZSpan = document.getElementById('currentZ');
        if (currentXSpan) currentXSpan.textContent = '-';
        if (currentYSpan) currentYSpan.textContent = '-';
        if (currentZSpan) currentZSpan.textContent = '-';

        const pendantXSpan = document.getElementById('pendantX');
        const pendantYSpan = document.getElementById('pendantY');
        const pendantZSpan = document.getElementById('pendantZ');
        if (pendantXSpan) pendantXSpan.textContent = '-';
        if (pendantYSpan) pendantYSpan.textContent = '-';
        if (pendantZSpan) pendantZSpan.textContent = '-';
    };

    if (!jointAngles || jointAngles.length === 0) {
        clearDisplay();
        return;
    }

    const anglesForFk = getJointAnglesForKinematics(jointAngles);
    const canUseLocalFk = robotKinematics.isConfigured();
    const canUseServerFk = robotArmClient &&
        robotArmClient.isConnected &&
        typeof robotArmClient.forwardKinematics === 'function';

    if (!canUseLocalFk && !canUseServerFk) {
        clearDisplay();
        return;
    }

    try {
        // Use local URDF kinematics for the live display (fast and always available after load).
        // Fall back to the Pi server only if local kinematics is not configured yet.
        let pose = null;
        if (canUseLocalFk) {
            pose = robotKinematics.forwardKinematics(anglesForFk);
        } else {
            pose = await robotArmClient.forwardKinematics(anglesForFk);
        }
        const pos = pose.position;
        
        // Update main XYZ display (Joint Control tab)
        const posX = pos.x.toFixed(1);
        const posY = pos.y.toFixed(1);
        const posZ = pos.z.toFixed(1);

        const currentXSpan = document.getElementById('currentX');
        const currentYSpan = document.getElementById('currentY');
        const currentZSpan = document.getElementById('currentZ');
        if (currentXSpan) currentXSpan.textContent = posX;
        if (currentYSpan) currentYSpan.textContent = posY;
        if (currentZSpan) currentZSpan.textContent = posZ;

        // Also update the Pendant touchscreen display if present
        const pendantXSpan = document.getElementById('pendantX');
        const pendantYSpan = document.getElementById('pendantY');
        const pendantZSpan = document.getElementById('pendantZ');
        if (pendantXSpan) pendantXSpan.textContent = posX;
        if (pendantYSpan) pendantYSpan.textContent = posY;
        if (pendantZSpan) pendantZSpan.textContent = posZ;

        // ===== Movement trace data (end effector and per-joint) =====
        // End effector trace: store last MOVEMENT_TRACE_MAX_POINTS XYZ samples
        // In simulation mode traces are recorded per animation frame (see recordSimulatedTraceSample)
        if (endEffectorTraceEnabled && !useSimulatedAngles) {
            const newPoint = {
                x: pos.x,
                y: pos.y,
                z: pos.z
            };
            endEffectorTracePoints.push(newPoint);
            // Trim to maximum number of points
            if (endEffectorTracePoints.length > MOVEMENT_TRACE_MAX_POINTS) {
                endEffectorTracePoints.shift();
            }

            // Update 3D end effector trace if available
            if (robotArm3D && typeof robotArm3D.updateEndEffectorTrace === 'function') {
                robotArm3D.updateEndEffectorTrace(endEffectorTracePoints);
            }
        }

        // Joint traces: use step-by-step forward kinematics to get each joint position
        if (jointTracesEnabled && !useSimulatedAngles) {
            try {
                let fkSteps = null;
                if (canUseLocalFk) {
                    fkSteps = robotKinematics.getForwardKinematicsSteps(anglesForFk);
                } else if (robotArmClient && robotArmClient.isConnected && typeof robotArmClient.forwardKinematicsSteps === 'function') {
                    fkSteps = await robotArmClient.forwardKinematicsSteps(anglesForFk);
                } else {
                    fkSteps = robotKinematics.getForwardKinematicsSteps(anglesForFk);
                }
                const steps = fkSteps.steps || [];

                // Ensure jointTracesPoints has one array per step
                if (!Array.isArray(jointTracesPoints)) {
                    jointTracesPoints = [];
                }
                while (jointTracesPoints.length < steps.length) {
                    jointTracesPoints.push([]);
                }

                for (let i = 0; i < steps.length; i++) {
                    const T = steps[i].transform || [];
                    const px_m = (T[0] && T[0][3]) || 0;
                    const py_m = (T[1] && T[1][3]) || 0;
                    const pz_m = (T[2] && T[2][3]) || 0;
                    const px = px_m * 1000;
                    const py = py_m * 1000;
                    const pz = pz_m * 1000;

                    const jointPoint = { x: px, y: py, z: pz };

                    if (!Array.isArray(jointTracesPoints[i])) {
                        jointTracesPoints[i] = [];
                    }
                    jointTracesPoints[i].push(jointPoint);
                    if (jointTracesPoints[i].length > MOVEMENT_TRACE_MAX_POINTS) {
                        jointTracesPoints[i].shift();
                    }
                }

                // Update 3D joint traces if available
                if (robotArm3D && typeof robotArm3D.updateJointTraces === 'function') {
                    robotArm3D.updateJointTraces(jointTracesPoints);
                }
            } catch (e) {
                console.warn('Error calculating joint trace positions:', e);
            }
        }
    } catch (error) {
        console.error('Error calculating XYZ position:', error);
        const currentXSpan = document.getElementById('currentX');
        const currentYSpan = document.getElementById('currentY');
        const currentZSpan = document.getElementById('currentZ');
        if (currentXSpan) currentXSpan.textContent = 'Error';
        if (currentYSpan) currentYSpan.textContent = 'Error';
        if (currentZSpan) currentZSpan.textContent = 'Error';

        const pendantXSpan = document.getElementById('pendantX');
        const pendantYSpan = document.getElementById('pendantY');
        const pendantZSpan = document.getElementById('pendantZ');
        if (pendantXSpan) pendantXSpan.textContent = 'Error';
        if (pendantYSpan) pendantYSpan.textContent = 'Error';
        if (pendantZSpan) pendantZSpan.textContent = 'Error';
    }
}

/**
 * Moves the end effector to the specified XYZ position
 */
// Helper: read the current displayed XYZ position from whichever elements exist.
function getCurrentDisplayXYZ() {
    const tryRead = (id) => {
        const el = document.getElementById(id);
        return el ? parseFloat(el.textContent) : NaN;
    };
    const pick = (a, b) => isFinite(a) ? a : b;
    return {
        x: pick(tryRead('currentX'), tryRead('pendantX')),
        y: pick(tryRead('currentY'), tryRead('pendantY')),
        z: pick(tryRead('currentZ'), tryRead('pendantZ'))
    };
}

/**
 * Moves the end effector to the specified XYZ position.
 * When called with no arguments the target is read from the #targetX/Y/Z inputs.
 * Pass explicit x, y, z numbers to bypass the DOM reads (used by quickMoveXYZ).
 * orientationOverride: optional {x,y,z} unit vector - if provided, overrides currentToolOrientation for this move only.
 * skipRefinement: if true, skip refineOrientationWithAccuracy and use IK base result directly (better for jogging).
 */
async function moveToXYZ(xArg, yArg, zArg, orientationOverride, skipRefinement) {
    if (!robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }

    if (!robotKinematics.isConfigured()) {
        showAppMessage('Kinematics not configured. Please load joint configurations from the Settings tab first.');
        return;
    }

    // Accept direct coordinates or fall back to DOM input fields
    const domVal = (id) => { const el = document.getElementById(id); return el ? parseFloat(el.value) : NaN; };
    let x = (typeof xArg === 'number' && !isNaN(xArg)) ? xArg : domVal('targetX');
    let y = (typeof yArg === 'number' && !isNaN(yArg)) ? yArg : domVal('targetY');
    let z = (typeof zArg === 'number' && !isNaN(zArg)) ? zArg : domVal('targetZ');

    if (isNaN(x) || isNaN(y) || isNaN(z)) {
        showAppMessage('Please enter valid X, Y, Z coordinates');
        return;
    }

    try {
        // Determine current position for dead-zone path planning.
        // Try the kinematics-tab elements first, then the pendant elements.
        let { x: currentX, y: currentY, z: currentZ } = getCurrentDisplayXYZ();
        if (!isFinite(currentX)) currentX = x;
        if (!isFinite(currentY)) currentY = y;
        if (!isFinite(currentZ)) currentZ = z;

        const startPose = { x: currentX, y: currentY, z: currentZ };
        const targetPose = { x: x, y: y, z: z };

        // Plan a simple safe path that avoids dead zones (up-over-down if needed)
        const waypoints = planSafePathAroundDeadZones(startPose, targetPose, deadZones, safeZHeight);
        if (!waypoints) {
            showAppMessage(`Target position (${x}, ${y}, ${z}) lies inside a dead zone. Move cancelled.`);
            return;
        }
        
        // A deliberate move-to-target resets the jog sequence so the next jog
        // re-initialises from the actual arm position after this move completes.
        if (!skipRefinement) jogCommandedPose = null;

        // Capture current arm angles (used for both modes as starting reference).
        let moveToXyzInitialAngles = null;
        if (Array.isArray(lastGoodJointStatus) && lastGoodJointStatus.length > 0) {
            moveToXyzInitialAngles = lastGoodJointStatus.map(j =>
                (j && typeof j.angleDegrees === 'number' && !isNaN(j.angleDegrees)) ? j.angleDegrees : 0
            );
        }

        // Resolve which tool orientation to aim for this move.
        // orientationOverride lets callers (e.g. quickMoveXYZ) pass the FK-derived
        // current orientation so jog moves maintain the arm's existing pose.
        const effectiveOrientation = orientationOverride || currentToolOrientation;

        // ── Linear Cartesian mode ──────────────────────────────────────────────
        if (movementMode === 'linear' && moveToXyzInitialAngles) {
            if (!robotArmClient.hasArmControl) {
                // Same rule as everywhere else: control is taken only by the
                // Take control button, never grabbed by a move.
                showAppMessage('Read-only - use Take control on the Connection tab first');
                return;
            }
            let prevAngles = moveToXyzInitialAngles;
            for (let w = 0; w < waypoints.length; w++) {
                const wp = waypoints[w];
                showAppMessage(`Linear move to waypoint ${w + 1}/${waypoints.length}...`);
                const ok = await executeLinearMoveToXYZ(wp, prevAngles);
                if (!ok) return;
                // Update prevAngles from status for accurate next-segment start
                try {
                    const st = await robotArmClient.getStatus();
                    prevAngles = st.map(j => (j && typeof j.angleDegrees === 'number') ? j.angleDegrees : 0);
                } catch (e) { /* keep previous */ }
            }
            showAppMessage(`Linear move complete.`);
            return;
        }

        // ── PTP mode ──────────────────────────────────────────────────────────
        // For each waypoint, run IK on the Pi server and move the joints.
        // Seed IK with previous waypoint angles to keep motion consistent.
        let lastAccuracy = null;
        // Seed IK from actual current joint angles, not from zero.
        // This keeps the solution near the current arm pose on every move.
        let previousRefinedAngles = moveToXyzInitialAngles ? moveToXyzInitialAngles.slice() : null;

        for (let w = 0; w < waypoints.length; w++) {
            const wp = waypoints[w];
            let baseAngles = null;
            let refined = null;

            if (!robotKinematics || !robotKinematics.isConfigured()) {
                showAppMessage('Kinematics not configured. Load joint configurations first.');
                return;
            }

            baseAngles = robotKinematics.inverseKinematics(
                // Jog moves: position-only (orientation preserved by warm-start from current angles).
                // Deliberate moves: pass orientation so the IK gradient converges on both.
                // refineOrientationWithAccuracy is NOT called - diagnostic showed it consistently
                // produces worse results by forcing J5 to its limit.
                skipRefinement
                    ? { x: wp.x, y: wp.y, z: wp.z }
                    : { x: wp.x, y: wp.y, z: wp.z, orientation: effectiveOrientation },
                previousRefinedAngles
            );

            const jointAngles = baseAngles;

            if (!jointAngles) {
                showAppMessage(`Target position (${wp.x}, ${wp.y}, ${wp.z}) is unreachable. Please choose a different position.`);
                return;
            }

            const refAngles = previousRefinedAngles || moveToXyzInitialAngles || null;
            previousRefinedAngles = jointAngles.slice();
            lastAccuracy = refined || { positionErrorMm: 0, orientationErrorDeg: 0 };

            console.log(`Moving to XYZ waypoint ${w + 1}/${waypoints.length}: (${wp.x}, ${wp.y}, ${wp.z})`);
            console.log(`IK commanded angles: ${jointAngles.map((a, i) => `J${i+1}:${a.toFixed(2)}°`).join(', ')}`);
            // Verify what position the IK thinks those angles achieve
            const ikFkCheck = robotKinematics.forwardKinematics(jointAngles);
            console.log(`IK FK verify - target: X:${wp.x.toFixed(2)} Y:${wp.y.toFixed(2)} Z:${wp.z.toFixed(2)} | IK result: X:${ikFkCheck.position.x.toFixed(2)} Y:${ikFkCheck.position.y.toFixed(2)} Z:${ikFkCheck.position.z.toFixed(2)}`);

            // Dispatch all joints simultaneously with proportional speeds so they
            // arrive together, paced so the tool tip covers this segment at about
            // the Movement Mode card's tool speed (mm/s) - the same number Linear
            // mode uses, so PTP and Linear moves are directly comparable. The tip
            // follows a curve in PTP, so its true path speed is a little higher.
            const segmentStart = w === 0 ? startPose : waypoints[w - 1];
            const segmentDistanceMm = Math.hypot(wp.x - segmentStart.x, wp.y - segmentStart.y, wp.z - segmentStart.z);
            const coordSpeeds = computeTipSpeeds(refAngles, jointAngles, segmentDistanceMm, linearSpeedMmPerSec);
            const fallbackStepsPerSec = typeof degreesPerSecondToStepsPerSecond === 'function'
                ? degreesPerSecondToStepsPerSecond(40) : 455;
            const xyzMovePromises = [];
            for (let i = 0; i < jointAngles.length; i++) {
                xyzMovePromises.push(robotArmClient.moveJoint(i + 1, jointAngles[i], coordSpeeds[i] || fallbackStepsPerSec));
            }
            await Promise.allSettled(xyzMovePromises);
            await robotArmClient.waitForMotionComplete(30000);

            // Log actual servo angles vs commanded - reveals whether servos reached target
            if (Array.isArray(lastGoodJointStatus) && lastGoodJointStatus.length > 0) {
                const actualAngles = lastGoodJointStatus.map(j => (j && typeof j.angleDegrees === 'number') ? j.angleDegrees : 0);
                const actualFk = robotKinematics.forwardKinematics(actualAngles);
                console.log(`Post-move servo angles: ${actualAngles.map((a, i) => `J${i+1}:${a.toFixed(2)}°`).join(', ')}`);
                console.log(`Post-move FK: X:${actualFk.position.x.toFixed(2)} Y:${actualFk.position.y.toFixed(2)} Z:${actualFk.position.z.toFixed(2)}`);
                const maxErr = actualAngles.reduce((m, a, i) => Math.max(m, Math.abs(a - jointAngles[i])), 0);
                console.log(`Max servo tracking error: ${maxErr.toFixed(2)}°`);
            }
        }

        if (lastAccuracy) {
            const msg = `Move complete. Position error: ${formatFiniteNumber(lastAccuracy.positionErrorMm, 2)} mm, orientation: ${formatFiniteNumber(lastAccuracy.orientationErrorDeg, 1)}°`;
            showAppMessage(msg);
        }
        
    } catch (error) {
        showAppMessage(`Error moving to position: ${error.message}`);
        console.error('Error in moveToXYZ:', error);
    }
}

/**
 * Performs a quick movement along X, Y, or Z axis
 * @param {string} axis - 'X', 'Y', or 'Z'
 * @param {number} direction - 1 for positive, -1 for negative
 */
async function quickMoveXYZ(axis, direction) {
    if (!robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }
    
    if (!robotKinematics.isConfigured()) {
        showAppMessage('Kinematics not configured. Please load joint configurations first.');
        return;
    }
    
    // Initialise the exact commanded pose from the actual arm position on the first
    // jog of a sequence, then step it precisely so errors never accumulate.
    if (!jogCommandedPose) {
        const { x: currentX, y: currentY, z: currentZ } = getCurrentDisplayXYZ();
        if (!isFinite(currentX) || !isFinite(currentY) || !isFinite(currentZ)) {
            showAppMessage('Current position not available. Please wait for status update.');
            return;
        }
        jogCommandedPose = { x: currentX, y: currentY, z: currentZ };
    }

    const stepSizeInput = document.getElementById('xyzStepSize');
    const stepSize = parseFloat(stepSizeInput?.value || '5');

    // Step the commanded pose exactly - no readback drift.
    jogCommandedPose = {
        x: jogCommandedPose.x + (axis === 'X' ? direction * stepSize : 0),
        y: jogCommandedPose.y + (axis === 'Y' ? direction * stepSize : 0),
        z: jogCommandedPose.z + (axis === 'Z' ? direction * stepSize : 0)
    };
    const { x: newX, y: newY, z: newZ } = jogCommandedPose;

    // Use the user's selected tool orientation as the IK constraint so J5/J6
    // actively maintain that orientation while J1-J4 handle XYZ positioning.
    await moveToXYZ(newX, newY, newZ, currentToolOrientation, false);
}

/**
 * Set tool orientation from the pendant UI.
 * 'free' → null; all 6 joints free for positioning, no orientation constraint.
 * 'down' → {0,0,-1} world Z-down.
 * 'up'   → {0,0,+1} world Z-up.
 * 'rotation' → update spin angle only, keep current direction lock.
 */
function pendantSetOrientation(mode) {
    const display = document.getElementById('pendantOrientationDisplay');
    const rotInput = document.getElementById('pendantOrientationRotation');

    const getRotation = () => {
        if (!rotInput) return (currentToolOrientation && currentToolOrientation.rotation) || 0;
        const v = parseFloat(rotInput.value);
        return isFinite(v) ? v : 0;
    };

    const updateButtonStates = (activeMode) => {
        ['free', 'down', 'up'].forEach(m => {
            const btn = document.getElementById(`pendantOrientBtn_${m}`);
            if (btn) btn.classList.toggle('active', m === activeMode);
        });
    };

    const updateDisplay = () => {
        if (!display) return;
        // Free needs no line (the card's (i) explains it); a lock shows the
        // live target direction and spin as a warning-coloured readout.
        if (!currentToolOrientation) {
            display.textContent = '';
            display.hidden = true;
        } else {
            const { x, y, z, rotation } = currentToolOrientation;
            display.hidden = false;
            display.textContent = `⚠ Locked: X:${x.toFixed(2)} Y:${y.toFixed(2)} Z:${z.toFixed(2)} rot:${rotation.toFixed(1)}\xb0`;
            display.style.color = '#e67e22';
            display.style.fontStyle = 'normal';
            display.style.fontWeight = 'bold';
        }
    };

    if (mode === 'free') {
        currentToolOrientation = null;
        updateButtonStates('free');
        updateDisplay();
        showAppMessage('Orientation unlocked - all joints free for XYZ positioning');
    } else if (mode === 'down') {
        const rot = getRotation();
        currentToolOrientation = { x: 0, y: 0, z: -1, rotation: rot };
        updateButtonStates('down');
        updateDisplay();
        showAppMessage('Tool orientation locked: pointing down (0, 0, -1)');
    } else if (mode === 'up') {
        const rot = getRotation();
        currentToolOrientation = { x: 0, y: 0, z: 1, rotation: rot };
        updateButtonStates('up');
        updateDisplay();
        showAppMessage('Tool orientation locked: pointing up (0, 0, +1)');
    } else if (mode === 'rotation') {
        const rot = getRotation();
        if (currentToolOrientation) {
            currentToolOrientation = { ...currentToolOrientation, rotation: rot };
            updateDisplay();
        }
        // The value used to sit idle until the next XYZ jog (and was ignored
        // entirely in Free mode), so typing a spin looked like it did nothing.
        // Apply it to the arm now. Debounced: the field fires on every
        // keystroke, and "90" must not send 9 then 90 to a real arm.
        clearTimeout(pendantSpinApplyTimer);
        pendantSpinApplyTimer = setTimeout(() => applyPendantSpinRotation(rot), 400);
    }
}

let pendantSpinApplyTimer = null;

/**
 * Drives the arm to the pendant's spin rotation.
 *  - Orientation locked (Tool Down/Up): re-solve IK at the current XYZ with
 *    the new spin, so the wrist turns the tool in place around its own axis.
 *  - Free: no orientation constraint exists to solve against, so the spin is
 *    sent straight to the last revolute joint (joint 6) as its target angle.
 * @param {number} rotationDeg
 */
async function applyPendantSpinRotation(rotationDeg) {
    if (!robotArmClient.isConnected) {
        return; // nothing to drive; the value is kept for the next move
    }
    if (currentToolOrientation) {
        const pose = jogCommandedPose || getCurrentDisplayXYZ();
        if (!isFinite(pose.x) || !isFinite(pose.y) || !isFinite(pose.z)) {
            showAppMessage('Current position not available. Please wait for status update.');
            return;
        }
        await moveToXYZ(pose.x, pose.y, pose.z, currentToolOrientation, false);
        return;
    }
    const spinJoint = getRevoluteJointCount();
    const targetInput = document.getElementById(`joint${spinJoint}Target`);
    if (!targetInput) {
        return;
    }
    targetInput.value = rotationDeg;
    moveJoint(spinJoint); // reuses limit clamping, speed and control-session checks
}

function setPendantStep(value, btn) {
    const input = document.getElementById('xyzStepSize');
    if (input) input.value = value;
    document.querySelectorAll('.pendant2-step-btn').forEach(b => b.classList.remove('active'));
    if (btn) btn.classList.add('active');
}

/**
 * Copies current XYZ position to target inputs
 */
function copyCurrentXYZ() {
    const { x, y, z } = getCurrentDisplayXYZ();

    if (!isFinite(x) || !isFinite(y) || !isFinite(z)) {
        showAppMessage('Current position not available. Please wait for status update.');
        return;
    }

    const setVal = (id, v) => { const el = document.getElementById(id); if (el) el.value = v.toFixed(1); };
    setVal('targetX', x);
    setVal('targetY', y);
    setVal('targetZ', z);
}

// ===== Dead Zone Path Planning =====

/**
 * Returns true if a point (x,y,z) lies inside an enabled dead zone.
 * @param {{x:number,y:number,z:number}} p
 * @param {Object} zone
 */
function pointInZone(p, zone) {
    if (!zone || !zone.enabled) return false;
    return (
        p.x >= zone.minX && p.x <= zone.maxX &&
        p.y >= zone.minY && p.y <= zone.maxY &&
        p.z >= zone.minZ && p.z <= zone.maxZ
    );
}

/**
 * Returns true if a point lies in any enabled zone.
 * @param {{x:number,y:number,z:number}} p
 * @param {Array} zones
 */
function pointInAnyZone(p, zones) {
    if (!zones || zones.length === 0) return false;
    for (let i = 0; i < zones.length; i++) {
        if (pointInZone(p, zones[i])) {
            return true;
        }
    }
    return false;
}

/**
 * Returns true if the straight segment from start to end passes through any enabled dead zone.
 * This uses simple sampling along the line for robustness.
 * @param {{x:number,y:number,z:number}} start
 * @param {{x:number,y:number,z:number}} end
 * @param {Array} zones
 */
function segmentIntersectsAnyZone(start, end, zones) {
    if (!zones || zones.length === 0) return false;
    const steps = 40;
    for (let i = 0; i <= steps; i++) {
        const t = i / steps;
        const p = {
            x: start.x + (end.x - start.x) * t,
            y: start.y + (end.y - start.y) * t,
            z: start.z + (end.z - start.z) * t
        };
        for (let zIndex = 0; zIndex < zones.length; zIndex++) {
            if (pointInZone(p, zones[zIndex])) {
                return true;
            }
        }
    }
    return false;
}

/**
 * Plans a simple safe path from start to target that avoids dead zones.
 * If a straight line does not intersect any enabled zone, returns [target].
 * If it does, returns up-over-down waypoints using the provided safeZ height.
 * If the final target lies inside a dead zone, returns null to indicate
 * that the move is not allowed.
 * Validates that all waypoints are reachable before returning them.
 * @param {{x:number,y:number,z:number}} start
 * @param {{x:number,y:number,z:number}} target
 * @param {Array} zones
 * @param {number} safeZMm
 * @returns {Array<{x:number,y:number,z:number}>}
 */
function planSafePathAroundDeadZones(start, target, zones, safeZMm) {
    if (!zones || zones.length === 0) {
        return [target];
    }

    // If the final target is inside any enabled dead zone, refuse the move
    if (pointInAnyZone(target, zones)) {
        console.warn('planSafePathAroundDeadZones: Target position', target, 'is inside a dead zone');
        // Log which zone it's in for debugging
        zones.forEach(function(zone, idx) {
            if (zone && zone.enabled && pointInZone(target, zone)) {
                console.warn(`  Inside zone ${idx}: X[${zone.minX},${zone.maxX}] Y[${zone.minY},${zone.maxY}] Z[${zone.minZ},${zone.maxZ}]`);
            }
        });
        return null;
    }

    // If straight line is clear, just go there directly
    if (!segmentIntersectsAnyZone(start, target, zones)) {
        return [target];
    }

    // Compute a safe Z that is at least above all zone maxZ, plus a small margin
    let highestZoneZ = safeZMm;
    zones.forEach(function (zone) {
        if (zone && zone.enabled && typeof zone.maxZ === 'number') {
            if (zone.maxZ + 20 > highestZoneZ) {
                highestZoneZ = zone.maxZ + 20;
            }
        }
    });

    const safeZ = highestZoneZ;

    // Strategy: Try multiple safe Z heights to find reachable waypoints
    // Start with the minimum safe Z (dead zone max + margin)
    // Then try progressively higher Z values if waypoints are unreachable
    const minReachableZ = Math.max(start.z || 0, target.z || 0);
    
    // Try different safe Z heights, starting from the minimum required
    const safeZOptions = [
        Math.max(highestZoneZ, minReachableZ + 10),  // Minimum safe Z
        Math.max(highestZoneZ, minReachableZ + 30),  // Medium safe Z
        Math.max(highestZoneZ, minReachableZ + 50),  // Higher safe Z
        highestZoneZ + 50,  // Maximum safe Z
    ];

    // Helper function to check if a waypoint is reachable
    // Beginner-friendly reachability check:
    // Instead of running full IK (slow / async), we use an approximate
    // distance-to-reach heuristic based on the URDF-derived max reach.
    const isReachable = function(wp) {
        if (!robotKinematics || typeof robotKinematics.maxReachMm !== 'number' || !isFinite(robotKinematics.maxReachMm)) {
            return true; // Can't check, assume reachable
        }
        const dx = wp.x || 0;
        const dy = wp.y || 0;
        const dz = wp.z || 0;
        const distance = Math.sqrt(dx * dx + dy * dy + dz * dz);
        return distance <= robotKinematics.maxReachMm + 20;
    };

    // Try each safe Z option until we find reachable waypoints
    for (let zIdx = 0; zIdx < safeZOptions.length; zIdx++) {
        const finalSafeZ = safeZOptions[zIdx];
        
        // Waypoints: up from start, over in XY at safe Z, then down to target
        const wp1 = { x: start.x, y: start.y, z: finalSafeZ };
        const wp2 = { x: target.x, y: target.y, z: finalSafeZ };

        const waypoints = [];

        // Only include wp1 if we are not already near safe Z
        if (Math.abs(start.z - finalSafeZ) > 1) {
            // Check if wp1 is reachable
            if (!isReachable(wp1)) {
                continue; // Try next safe Z option
            }
            waypoints.push(wp1);
        }
        
        // Only include wp2 if we need to move horizontally and target is not already at safe Z
        if ((Math.abs(target.x - start.x) > 0.1 || Math.abs(target.y - start.y) > 0.1) &&
            Math.abs(target.z - finalSafeZ) > 1) {
            // Check if wp2 is reachable
            if (!isReachable(wp2)) {
                // wp2 (target.x, target.y, safeZ) is unreachable
                // Check if we can go directly from lifted position to target without hitting dead zone
                const lastWp = waypoints.length > 0 ? waypoints[waypoints.length - 1] : start;
                if (segmentIntersectsAnyZone(lastWp, target, zones)) {
                    // Path would hit dead zone, try next safe Z option
                    continue;
                }
                // Path is clear, skip wp2 and go directly to target
            } else {
                waypoints.push(wp2);
            }
        }
        
        // Final target - always check if it's reachable
        if (!isReachable(target)) {
            continue; // Try next safe Z option
        }
        
        // Check if path from last waypoint to target avoids dead zone
        const lastWp = waypoints.length > 0 ? waypoints[waypoints.length - 1] : start;
        if (segmentIntersectsAnyZone(lastWp, target, zones)) {
            // Path would hit dead zone, try next safe Z option
            continue;
        }
        
        // Final target (only if it's different from the last waypoint)
        if (waypoints.length === 0 || 
            Math.abs(target.x - waypoints[waypoints.length - 1].x) > 0.1 ||
            Math.abs(target.y - waypoints[waypoints.length - 1].y) > 0.1 ||
            Math.abs(target.z - waypoints[waypoints.length - 1].z) > 0.1) {
            waypoints.push(target);
        }

        // If we got here, all waypoints are reachable
        return waypoints;
    }

    // If we couldn't find any reachable path, check if target is actually in a zone
    // If target is not in a zone, try smarter path planning with intermediate waypoints
    if (!pointInAnyZone(target, zones)) {
        console.warn('planSafePathAroundDeadZones: Could not find reachable waypoints with complex path, but target is not in a zone. Trying smarter path planning.');
        
        // Strategy: Find intermediate waypoints that:
        // 1. Are reachable
        // 2. Avoid the dead zone
        // 3. Help navigate around the dead zone
        
        // Calculate the center of the dead zone (for reference)
        let deadZoneCenterX = 0, deadZoneCenterY = 0, deadZoneCenterZ = 0;
        let deadZoneCount = 0;
        zones.forEach(function(zone) {
            if (zone && zone.enabled) {
                deadZoneCenterX += (zone.minX + zone.maxX) / 2;
                deadZoneCenterY += (zone.minY + zone.maxY) / 2;
                deadZoneCenterZ += (zone.minZ + zone.maxZ) / 2;
                deadZoneCount++;
            }
        });
        if (deadZoneCount > 0) {
            deadZoneCenterX /= deadZoneCount;
            deadZoneCenterY /= deadZoneCount;
            deadZoneCenterZ /= deadZoneCount;
        }
        
        // Try incremental Z heights, starting from just above the dead zone
        const minZ = Math.max(start.z || 0, target.z || 0);
        const maxZ = highestZoneZ + 100; // Try up to 100mm above dead zone
        
        // Try Z heights in increments of 20mm
        for (let testZ = highestZoneZ; testZ <= maxZ; testZ += 20) {
            // Strategy 1: Try lifting straight up from start, then moving to target
            const liftWp = { x: start.x, y: start.y, z: testZ };
            
            if (isReachable(liftWp)) {
                    // Found a reachable lift height!
                    // Check if path from lift to target avoids dead zone
                    if (!segmentIntersectsAnyZone(liftWp, target, zones)) {
                        const simpleWaypoints = [];
                        if (Math.abs(start.z - testZ) > 1) {
                            simpleWaypoints.push(liftWp);
                        }
                        simpleWaypoints.push(target);
                        console.log(`planSafePathAroundDeadZones: Using simple lift-and-move path at Z=${testZ}:`, simpleWaypoints);
                        return simpleWaypoints;
                    }
                    
                    // Path from lift to target would hit dead zone
                    // Strategy 2: Find reachable intermediate waypoint by scaling back X,Y towards start
                    // Calculate direction from start to target
                    const dx = target.x - start.x;
                    const dy = target.y - start.y;
                    const distance = Math.sqrt(dx * dx + dy * dy);
                    
                    if (distance > 0) {
                        // Try to find a reachable intermediate waypoint
                        // Start with target X,Y at safe Z, then scale back towards start if unreachable
                        let bestIntermediateWp = null;
                        
                        // Try scale factors from 1.0 (target position) down to 0.1 (close to start)
                        // Start with target X,Y at safe Z, then scale back if unreachable
                        // This finds the furthest reachable point towards the target
                        const scaleFactors = [1.0, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1];
                        let bestScale = 0;
                        
                        for (let scaleIdx = 0; scaleIdx < scaleFactors.length; scaleIdx++) {
                            const scale = scaleFactors[scaleIdx];
                            const intermediateX = start.x + dx * scale;
                            const intermediateY = start.y + dy * scale;
                            const intermediateWp = { x: intermediateX, y: intermediateY, z: testZ };
                            
                            // Check if intermediate waypoint avoids dead zone
                            if (!pointInAnyZone(intermediateWp, zones)) {
                                if (isReachable(intermediateWp)) {
                                    // Found a reachable intermediate waypoint!
                                    // Check if paths avoid dead zone
                                    if (!segmentIntersectsAnyZone(liftWp, intermediateWp, zones) &&
                                        !segmentIntersectsAnyZone(intermediateWp, target, zones)) {
                                        // Use the furthest reachable waypoint (closest to target)
                                        if (!bestIntermediateWp || scale > bestScale) {
                                            bestIntermediateWp = intermediateWp;
                                            bestScale = scale;
                                        }
                                    }
                                }
                            }
                        }
                        
                        if (bestIntermediateWp) {
                            const waypoints = [];
                            if (Math.abs(start.z - testZ) > 1) {
                                waypoints.push(liftWp);
                            }
                            waypoints.push(bestIntermediateWp);
                            waypoints.push(target);
                            console.log(`planSafePathAroundDeadZones: Using scaled intermediate waypoint at Z=${testZ}, scale=${bestScale.toFixed(2)}:`, waypoints);
                            return waypoints;
                        }
                    }
                    
                    // Strategy 3: Try moving horizontally at this Z first, then down to target
                    const horizontalWp = { x: target.x, y: target.y, z: testZ };
                    if (isReachable(horizontalWp) && !segmentIntersectsAnyZone(horizontalWp, target, zones)) {
                        const simpleWaypoints = [];
                        if (Math.abs(start.z - testZ) > 1) {
                            simpleWaypoints.push(liftWp);
                        }
                        simpleWaypoints.push(horizontalWp);
                        simpleWaypoints.push(target);
                        console.log(`planSafePathAroundDeadZones: Using lift-horizontal-down path at Z=${testZ}:`, simpleWaypoints);
                        return simpleWaypoints;
                    }
                }
        }
        
        // If we still couldn't find a reachable path, try going directly to target
        // (target is not in a dead zone, so this is safe even if path intersects)
        console.warn('planSafePathAroundDeadZones: Could not find any reachable safe path. Target is safe, but path may intersect dead zone.');
    }
    
    // If we still couldn't find a path, return null
    console.warn('planSafePathAroundDeadZones: Could not find reachable waypoints to avoid dead zone');
    return null;
}

/**
 * Checks whether the interpolated joint path between two joint-angle vectors
 * causes the TCP to pass through any enabled dead zone.
 * This samples along the joint-space path and uses forward kinematics to test
 * each intermediate TCP position against all zones.
 *
 * @param {Array<number>} currentAngles - Current joint angles in degrees
 * @param {Array<number>} targetAngles - Target joint angles in degrees
 * @param {Array} zones - Dead zone list
 * @param {number} [samples=40] - Number of interpolation samples
 * @returns {boolean} True if any sample lies inside a dead zone
 */
async function jointPathIntersectsDeadZone(currentAngles, targetAngles, zones, samples) {
    if (!zones || zones.length === 0) return false;
    if (!robotKinematics || !robotKinematics.isConfigured()) return false;

    const numJoints = robotKinematics.getJointCount();
    const steps = typeof samples === 'number' && samples > 0 ? samples : 40;

    // Ensure angle arrays have the correct length
    const cur = [];
    const tgt = [];
    for (let i = 0; i < numJoints; i++) {
        cur.push(typeof currentAngles[i] === 'number' ? currentAngles[i] : 0);
        tgt.push(typeof targetAngles[i] === 'number' ? targetAngles[i] : 0);
    }

    // If we have the Pi server connected, ask it to compute all FK positions in one batch.
    const canUseServer = robotArmClient &&
        robotArmClient.isConnected &&
        typeof robotArmClient.forwardKinematicsBatch === 'function';

    const interpAnglesList = [];
    for (let s = 0; s <= steps; s++) {
        const t = s / steps;
        const interpAngles = [];
        for (let j = 0; j < numJoints; j++) {
            interpAngles.push(cur[j] + (tgt[j] - cur[j]) * t);
        }
        interpAnglesList.push(interpAngles);
    }

    if (canUseServer) {
        try {
            const positions = await robotArmClient.forwardKinematicsBatch(interpAnglesList);
            for (let i = 0; i < positions.length; i++) {
                if (pointInAnyZone(positions[i], zones)) {
                    return true;
                }
            }
            return false;
        } catch (e) {
            console.warn('jointPathIntersectsDeadZone: server batch FK failed, falling back to local FK', e);
        }
    }

    // Fallback: compute locally sample-by-sample.
    for (let s = 0; s <= steps; s++) {
        const t = s / steps;
        const interpAngles = interpAnglesList[s];
        try {
            const fk = robotKinematics.forwardKinematics(interpAngles);
            const p = fk.position;
            if (pointInAnyZone(p, zones)) {
                return true;
            }
        } catch (e) {
            console.warn('jointPathIntersectsDeadZone: FK failed at sample', s, e);
        }
    }

    return false;
}

/**
 * Returns an array of per-joint speeds (steps/s) scaled so all joints arrive
 * at their targets simultaneously. The joint with the most travel runs at
 * baseStepsPerSecond; all others are proportionally reduced.
 * A minimum of 50 steps/s is enforced so no servo gets a zero-speed command.
 */
// ===== Movement Mode =====

function setMovementMode(mode) {
    movementMode = mode;
    try { localStorage.setItem('movementMode', mode); } catch (e) {}
    updateMovementModeUI();
}

function saveLinearSettings() {
    const sp = parseFloat(document.getElementById('linearSpeedMmPerSec') && document.getElementById('linearSpeedMmPerSec').value);
    const st = parseFloat(document.getElementById('linearStepMm') && document.getElementById('linearStepMm').value);
    if (!isNaN(sp) && sp > 0) { linearSpeedMmPerSec = sp; try { localStorage.setItem('linearSpeedMmPerSec', sp); } catch (e) {} }
    if (!isNaN(st) && st > 0) { linearStepMm = st; try { localStorage.setItem('linearStepMm', st); } catch (e) {} }
}

function updateMovementModeUI() {
    const ptpBtn    = document.getElementById('movementModePtp');
    const linBtn    = document.getElementById('movementModeLinear');
    const linPanel  = document.getElementById('linearMoveSettings');
    if (ptpBtn)   ptpBtn.classList.toggle('active', movementMode === 'ptp');
    if (linBtn)   linBtn.classList.toggle('active', movementMode === 'linear');
    if (linPanel) linPanel.style.display = movementMode === 'linear' ? '' : 'none';
}

function loadMovementSettings() {
    try {
        movementMode        = localStorage.getItem('movementMode')        || 'ptp';
        linearSpeedMmPerSec = parseFloat(localStorage.getItem('linearSpeedMmPerSec')) || 50;
        // Default 10 mm; anything saved below the 1 mm field minimum is raised to it
        linearStepMm        = Math.max(1, parseFloat(localStorage.getItem('linearStepMm')) || 10.0);
    } catch (e) {}
    const spEl = document.getElementById('linearSpeedMmPerSec');
    const stEl = document.getElementById('linearStepMm');
    if (spEl) spEl.value = linearSpeedMmPerSec;
    if (stEl) stEl.value = linearStepMm;
    updateMovementModeUI();
}

/**
 * Perform a single Cartesian-linear move to targetPose using the server-side path planner.
 * Requires control session; returns true on success.
 */
async function executeLinearMoveToXYZ(targetPose, startAngles) {
    if (!robotArmClient || !robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return false;
    }
    if (!Array.isArray(startAngles) || startAngles.length === 0) {
        showAppMessage('Cannot start linear move: current joint angles unknown');
        return false;
    }
    try {
        await robotArmClient.executeLinearMove(
            startAngles,
            targetPose,
            currentToolOrientation,
            linearStepMm,
            linearSpeedMmPerSec
        );
        return true;
    } catch (e) {
        console.warn('Linear move error:', e);
        showAppMessage('Linear move error: ' + e.message);
        return false;
    }
}

function computeCoordinatedSpeeds(currentAngles, targetAngles, baseStepsPerSecond) {
    if (!Array.isArray(targetAngles) || targetAngles.length === 0) {
        return [];
    }
    // If current position is unknown, scaling would use wrong reference angles and produce
    // wildly incorrect speed ratios - fall back to uniform speed so all joints move
    // independently at the same rate rather than desynchronising.
    if (!Array.isArray(currentAngles) || currentAngles.length === 0) {
        return targetAngles.map(() => Math.max(baseStepsPerSecond, 50));
    }
    const n = Math.min(currentAngles.length, targetAngles.length);
    const travels = [];
    for (let i = 0; i < n; i++) {
        travels.push(Math.abs((targetAngles[i] || 0) - (currentAngles[i] || 0)));
    }
    const maxTravel = Math.max(...travels);
    if (maxTravel < 0.01) {
        return travels.map(() => Math.max(baseStepsPerSecond, 50));
    }
    return travels.map(t => Math.max(Math.round(baseStepsPerSecond * t / maxTravel), 50));
}

/**
 * Per-joint speeds (steps/s) for a joint-interpolated move whose tool tip
 * should cover distanceMm at about mmPerSec, with every joint arriving
 * together. The move duration is distance / speed, capped so no joint has
 * to exceed MAX_TIP_MOVE_JOINT_DEG_PER_S (e.g. a pure wrist re-pose with
 * near-zero tip travel). Used by every Cartesian move: Blockly Move TCP,
 * G-code G1 X/Y/Z and RAPID MoveL.
 * @param {Array<number>|null} currentAngles - degrees, may be null if unknown
 * @param {Array<number>} targetAngles - degrees
 * @param {number} distanceMm - straight-line tip travel for this segment
 * @param {number} mmPerSec - requested tip speed
 * @returns {Array<number>} steps/s per joint
 */
const MAX_TIP_MOVE_JOINT_DEG_PER_S = 120;
function computeTipSpeeds(currentAngles, targetAngles, distanceMm, mmPerSec) {
    if (!Array.isArray(targetAngles) || targetAngles.length === 0) return [];
    // The joint with the most travel sets the pace and is never asked to go
    // slower than MIN_LEAD_STEPS; the others scale below it in proportion to
    // their travel, down to MIN_ANY_STEPS, so they still arrive together. A
    // single 50 steps/s floor on every joint used to break synchronisation on
    // slow moves (the 15 mm/s approach leg): shoulder and elbow finished half a
    // second before the wrist and the tip dipped below the target meanwhile.
    const MIN_ANY_STEPS  = 12;   // ~1 deg/s, for joints with a sliver of travel
    const MIN_LEAD_STEPS = 50;   // ~4.4 deg/s, keeps slow moves from crawling
    const MAX_STEPS = Math.round(MAX_TIP_MOVE_JOINT_DEG_PER_S * DEGREES_TO_STEPS_RATIO);
    const speed = (typeof mmPerSec === 'number' && mmPerSec > 0) ? mmPerSec : 40;
    if (!Array.isArray(currentAngles) || currentAngles.length === 0) {
        // Unknown start: no travel information, so fall back to a uniform
        // moderate joint speed rather than guessing ratios.
        const uniform = Math.min(MAX_STEPS, Math.max(MIN_LEAD_STEPS, Math.round(speed * DEGREES_TO_STEPS_RATIO)));
        return targetAngles.map(() => uniform);
    }
    const n = Math.min(currentAngles.length, targetAngles.length);
    const travels = [];
    for (let i = 0; i < n; i++) travels.push(Math.abs((targetAngles[i] || 0) - (currentAngles[i] || 0)));
    const maxTravel = Math.max(...travels);
    if (maxTravel < 0.01) return travels.map(() => MIN_LEAD_STEPS);
    const dist = (typeof distanceMm === 'number' && isFinite(distanceMm)) ? Math.abs(distanceMm) : 0;
    let durationS = dist / speed;
    // The lead joint must not crawl below MIN_LEAD_STEPS ...
    durationS = Math.min(durationS, (maxTravel * DEGREES_TO_STEPS_RATIO) / MIN_LEAD_STEPS);
    // ... and must never exceed the cap; this also handles segments with
    // (almost) no tip travel but real joint travel.
    durationS = Math.max(durationS, maxTravel / MAX_TIP_MOVE_JOINT_DEG_PER_S);
    return travels.map(t => Math.min(MAX_STEPS, Math.max(MIN_ANY_STEPS, Math.round((t / durationS) * DEGREES_TO_STEPS_RATIO))));
}

// ===== Approach from above =====
// Joint-interpolated moves do not dip below their target geometrically, but
// under gravity the shoulder and wrist droop behind their commanded angles
// while descending and settle slowly afterwards, so a fast descent to a low
// target can touch the table and drag before it rises to position. Every
// program Cartesian move (Blockly Move TCP, G-code G1 XYZ, RAPID MoveL) now
// finishes a descent the way a pick should: travel at the requested speed to
// APPROACH_HEIGHT_MM above the target, let the arm settle, then descend the
// last stretch at no more than APPROACH_SPEED_MM_PER_S.
const APPROACH_HEIGHT_MM       = 30;
const APPROACH_SPEED_MM_PER_S  = 15;
const APPROACH_SETTLE_MS       = 300;
const APPROACH_MIN_DESCENT_MM  = 5;   // smaller descents are not treated as approaches

/**
 * Inserts an approach waypoint before a final descending segment and marks the
 * final waypoint `approach: true` so the caller slows it down and settles first.
 * Segments that descend less than APPROACH_HEIGHT_MM become a slow approach
 * in full; those that descend more get an extra point APPROACH_HEIGHT_MM above
 * the target (same X/Y) with the fast leg ending there.
 * @param {Array<{x:number,y:number,z:number}>|null} waypoints - planner output
 * @param {{x:number,y:number,z:number}} startPose - where the move starts
 * @returns {Array<{x:number,y:number,z:number,approach?:boolean}>|null}
 */
function insertApproachWaypoints(waypoints, startPose) {
    if (!Array.isArray(waypoints) || waypoints.length === 0) return waypoints;
    const out = waypoints.map(w => ({ x: w.x, y: w.y, z: w.z }));
    const last = out[out.length - 1];
    const prev = out.length >= 2 ? out[out.length - 2] : startPose;
    if (!prev || !isFinite(prev.z) || !isFinite(last.z)) return out;
    const descent = prev.z - last.z;
    if (descent < APPROACH_MIN_DESCENT_MM) return out;
    if (descent > APPROACH_HEIGHT_MM + 1) {
        out.splice(out.length - 1, 0, { x: last.x, y: last.y, z: last.z + APPROACH_HEIGHT_MM });
    }
    out[out.length - 1].approach = true;
    return out;
}

/**
 * Moves to a taught set of joint angles (a stored position). This is THE
 * stored-position move - the pendant, Blockly, G-code and RAPID all call it,
 * so they behave identically:
 *
 *  - Dead zones: every leg travels via moveJointsToAnglesWithDeadZones, which
 *    goes straight in joint space when the swept path is clear and otherwise
 *    re-routes up-and-over as a Cartesian path (see planSafePathAroundDeadZones).
 *    A target whose tool tip sits inside a dead zone is refused.
 *  - Approach from above: if the target tip is lower than the current tip by
 *    at least APPROACH_MIN_DESCENT_MM, the move is split - travel at
 *    speedDegreesPerSecond to a point APPROACH_HEIGHT_MM above the target
 *    (solved by IK, same tool direction and spin, seeded from the target so
 *    the arm keeps its configuration), a settle pause, then the last stretch
 *    straight down at no more than APPROACH_SPEED_MM_PER_S, ending exactly on
 *    the stored angles.
 *
 * Waits for the motion to finish before returning.
 * @param {Array<number>|null} currentAngles - current joint angles (read from status if null)
 * @param {Array<number>} targetAngles
 * @param {number} speedDegreesPerSecond
 * @param {(msg:string)=>void} [log]
 * @returns {Promise<boolean>} false if the move was refused (e.g. target in a dead zone)
 */
async function moveToStoredAnglesWithApproach(currentAngles, targetAngles, speedDegreesPerSecond, log) {
    const say = typeof log === 'function' ? log : function (m) { showAppMessage(m); };
    const n = targetAngles.length;
    const kinematicsReady = typeof robotKinematics !== 'undefined' && robotKinematics.isConfigured();

    if (!Array.isArray(currentAngles) || currentAngles.length !== n) {
        currentAngles = null;
        try {
            const st = await robotArmClient.getStatus();
            currentAngles = [];
            for (let i = 0; i < n; i++) currentAngles.push((st[i] && typeof st[i].angleDegrees === 'number') ? st[i].angleDegrees : 0);
        } catch (e) { currentAngles = null; }
    }

    const sendDescent = async function (fromAngles, toAngles, descentMm) {
        const promises = [];
        const speeds = computeTipSpeeds(fromAngles, toAngles, descentMm, APPROACH_SPEED_MM_PER_S);
        for (let i = 0; i < n; i++) {
            if (typeof toAngles[i] !== 'number' || isNaN(toAngles[i])) continue;
            promises.push(robotArmClient.moveJoint(i + 1, toAngles[i], speeds[i]));
        }
        await Promise.allSettled(promises);
        await robotArmClient.waitForMotionComplete(30000);
    };

    let plan = null;
    try {
        if (kinematicsReady && Array.isArray(currentAngles)) {
            const fkNow = robotKinematics.forwardKinematics(currentAngles);
            const fkTarget = robotKinematics.forwardKinematics(targetAngles);

            if (Array.isArray(deadZones) && deadZones.length > 0 && pointInAnyZone(fkTarget.position, deadZones)) {
                say(`Move cancelled: the stored position's tool tip (${fkTarget.position.x.toFixed(0)}, ${fkTarget.position.y.toFixed(0)}, ${fkTarget.position.z.toFixed(0)}) is inside a dead zone.`);
                return false;
            }

            const descent = fkNow.position.z - fkTarget.position.z;
            if (descent >= APPROACH_MIN_DESCENT_MM) {
                plan = { descent: descent, target: fkTarget.position, viaAngles: null, finalMm: descent };
                if (descent > APPROACH_HEIGHT_MM + 1) {
                    const R = fkTarget.rotation;
                    const toolZ = { x: -R[0][2], y: -R[1][2], z: -R[2][2] };
                    const viaPose = { x: fkTarget.position.x, y: fkTarget.position.y, z: fkTarget.position.z + APPROACH_HEIGHT_MM, orientation: toolZ };
                    const via = robotKinematics.inverseKinematics(viaPose, targetAngles);
                    if (via && via.length === n) {
                        if (n > 5) via[5] = targetAngles[5]; // keep the taught spin
                        // The final 30 mm is a straight vertical drop; refuse it if that line clips a zone.
                        if (Array.isArray(deadZones) && deadZones.length > 0 &&
                            segmentIntersectsAnyZone(viaPose, fkTarget.position, deadZones)) {
                            say('Move cancelled: the final descent onto the stored position would pass through a dead zone.');
                            return false;
                        }
                        plan.viaAngles = via;
                        plan.finalMm = APPROACH_HEIGHT_MM;
                    }
                }
            }
        }
    } catch (e) {
        console.warn('moveToStoredAnglesWithApproach: planning failed, moving directly:', e.message);
        plan = null;
    }

    if (!plan || !plan.viaAngles) {
        // Single leg, dead-zone aware. (A short descent with no via point is
        // still treated as the slow final approach so it lands gently.)
        if (plan && Array.isArray(currentAngles)) {
            const clear = !(Array.isArray(deadZones) && deadZones.length > 0) ||
                !(await jointPathIntersectsDeadZone(currentAngles, targetAngles, deadZones, 40));
            if (clear) {
                say('Final approach: descending ' + plan.finalMm.toFixed(0) + ' mm at ' + APPROACH_SPEED_MM_PER_S + ' mm/s');
                await new Promise(function (resolve) { setTimeout(resolve, APPROACH_SETTLE_MS); });
                await sendDescent(currentAngles, targetAngles, plan.finalMm);
                return true;
            }
        }
        await moveJointsToAnglesWithDeadZones(targetAngles, speedDegreesPerSecond);
        return true;
    }

    say('Approach: moving to ' + APPROACH_HEIGHT_MM + ' mm above the target first');
    await moveJointsToAnglesWithDeadZones(plan.viaAngles, speedDegreesPerSecond);
    say('Final approach: descending ' + plan.finalMm.toFixed(0) + ' mm at ' + APPROACH_SPEED_MM_PER_S + ' mm/s');
    await new Promise(function (resolve) { setTimeout(resolve, APPROACH_SETTLE_MS); });
    await sendDescent(plan.viaAngles, targetAngles, plan.finalMm);
    return true;
}

/**
 * Moves all joints to the specified target angles, respecting dead zones.
 * If the joint-space path does not intersect any dead zone, this will move
 * directly in joint space. If it does, the move is converted into a
 * dead-zone-aware Cartesian path using the up-over-down planner.
 *
 * @param {Array<number>} targetAngles - Target joint angles in degrees
 * @param {number} speedDegreesPerSecond - Base speed in degrees/s
 */
async function moveJointsToAnglesWithDeadZones(targetAngles, speedDegreesPerSecond) {
    if (!robotArmClient || !robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }

    const numJoints = getNumJoints();
    const baseSpeed = speedDegreesPerSecond || 40;

    // Convert speed to steps/s
    let speedStepsPerSecond;
    if (typeof degreesPerSecondToStepsPerSecond === 'function') {
        speedStepsPerSecond = degreesPerSecondToStepsPerSecond(baseSpeed);
    } else if (typeof window !== 'undefined' && typeof window.degreesPerSecondToStepsPerSecond === 'function') {
        speedStepsPerSecond = window.degreesPerSecondToStepsPerSecond(baseSpeed);
    } else {
        speedStepsPerSecond = Math.round(baseSpeed * 11.37);
    }

    // Pad / trim target angles
    const tgt = [];
    for (let i = 0; i < numJoints; i++) {
        const a = typeof targetAngles[i] === 'number' ? targetAngles[i] : 0;
        tgt.push(a);
    }

    // If we have no kinematics or no dead zones, move directly in joint space
    if (!robotKinematics || !robotKinematics.isConfigured() || !deadZones || deadZones.length === 0) {
        const directCurrent = Array.isArray(lastGoodJointStatus) && lastGoodJointStatus.length > 0
            ? lastGoodJointStatus.map(j => (j && typeof j.angleDegrees === 'number') ? j.angleDegrees : 0)
            : tgt.map(() => 0);
        const directSpeeds = computeCoordinatedSpeeds(directCurrent, tgt, speedStepsPerSecond);
        const directPromises = [];
        for (let i = 0; i < numJoints; i++) {
            directPromises.push(robotArmClient.moveJoint(i + 1, tgt[i], directSpeeds[i] || speedStepsPerSecond));
        }
        await Promise.allSettled(directPromises);
        await robotArmClient.waitForMotionComplete(30000);
        return;
    }

    // Get current joint angles from status
    let currentAngles = [];
    try {
        const status = await robotArmClient.getStatus();
        for (let i = 0; i < numJoints; i++) {
            if (status[i] && typeof status[i].angleDegrees === 'number') {
                currentAngles.push(status[i].angleDegrees);
            } else {
                currentAngles.push(0);
            }
        }
    } catch (e) {
        console.warn('moveJointsToAnglesWithDeadZones: failed to read current status; moving directly.', e);
        const fallbackCurrent = Array.isArray(lastGoodJointStatus) && lastGoodJointStatus.length > 0
            ? lastGoodJointStatus.map(j => (j && typeof j.angleDegrees === 'number') ? j.angleDegrees : 0)
            : tgt.map(() => 0);
        const fallbackSpeeds = computeCoordinatedSpeeds(fallbackCurrent, tgt, speedStepsPerSecond);
        const fallbackPromises = [];
        for (let i = 0; i < numJoints; i++) {
            fallbackPromises.push(robotArmClient.moveJoint(i + 1, tgt[i], fallbackSpeeds[i] || speedStepsPerSecond));
        }
        await Promise.allSettled(fallbackPromises);
        await robotArmClient.waitForMotionComplete(30000);
        return;
    }

    // Check if the joint-space path intersects any dead zone
    const intersects = await jointPathIntersectsDeadZone(currentAngles, tgt, deadZones, 40);

    if (!intersects) {
        // Straight joint-space move is safe - scale speeds so all joints arrive together
        const safeSpeeds = computeCoordinatedSpeeds(currentAngles, tgt, speedStepsPerSecond);
        const safePromises = [];
        for (let i = 0; i < numJoints; i++) {
            safePromises.push(robotArmClient.moveJoint(i + 1, tgt[i], safeSpeeds[i] || speedStepsPerSecond));
        }
        await Promise.allSettled(safePromises);
        await robotArmClient.waitForMotionComplete(30000);
        return;
    }

    // Joint path would go through a dead zone: convert to a Cartesian safe path
    try {
        if (!robotArmClient || !robotArmClient.isConnected || typeof robotArmClient.forwardKinematics !== 'function') {
            showAppMessage('Server kinematics is not available. Connect to the robot arm controller and reload URDF.');
            return;
        }
        const startFk = await robotArmClient.forwardKinematics(currentAngles);
        const targetFk = await robotArmClient.forwardKinematics(tgt);
        const startPose = startFk.position;
        const targetPose = targetFk.position;

        console.log('moveJointsToAnglesWithDeadZones: Planning path from', startPose, 'to', targetPose);
        console.log('moveJointsToAnglesWithDeadZones: Dead zones:', deadZones);
        
        const waypoints = planSafePathAroundDeadZones(startPose, targetPose, deadZones, safeZHeight);
        if (!waypoints) {
            console.error('moveJointsToAnglesWithDeadZones: planSafePathAroundDeadZones returned null');
            console.error('  Start pose:', startPose);
            console.error('  Target pose:', targetPose);
            console.error('  Dead zones:', deadZones);
            // Check if target is actually in a zone
            if (pointInAnyZone(targetPose, deadZones)) {
                console.error('  Target IS inside a dead zone according to pointInAnyZone');
                deadZones.forEach(function(zone, idx) {
                    if (zone && zone.enabled && pointInZone(targetPose, zone)) {
                        console.error(`  Inside zone ${idx}: X[${zone.minX},${zone.maxX}] Y[${zone.minY},${zone.maxY}] Z[${zone.minZ},${zone.maxZ}]`);
                    }
                });
                showAppMessage(`Target joint configuration would place the TCP inside a dead zone. Move cancelled. Target: (${targetPose.x.toFixed(1)}, ${targetPose.y.toFixed(1)}, ${targetPose.z.toFixed(1)})`);
                return;
            } else {
                // Target is NOT in a dead zone, but we couldn't find a safe path
                // Check if the direct path would go through the dead zone
                if (segmentIntersectsAnyZone(startPose, targetPose, deadZones)) {
                    // Direct path would go through dead zone - we must find a safe path
                    console.error('  Target is NOT inside a dead zone, but direct path would intersect dead zone.');
                    console.error('  Cannot proceed - no reachable safe path found.');
                    showAppMessage(`Cannot move: Target position is safe, but no reachable path found that avoids the dead zone. Try adjusting the target position or dead zone settings.`);
                    return;
                } else {
                    // Direct path is clear - safe to proceed
                    console.warn('  Target is NOT inside a dead zone, and direct path is clear.');
                    console.warn('  Proceeding with direct move.');
                    showAppMessage('Moving directly to target (path is clear).');
                    // Fall back to direct joint movement
                    const directFallbackPromises = [];
                    for (let i = 0; i < numJoints; i++) {
                        directFallbackPromises.push(robotArmClient.moveJoint(i + 1, tgt[i], speedStepsPerSecond));
                    }
                    await Promise.allSettled(directFallbackPromises);
                    await robotArmClient.waitForMotionComplete(30000);
                    return;
                }
            }
        }
        console.log('moveJointsToAnglesWithDeadZones: Generated waypoints:', waypoints);

        let initialAngles = currentAngles.slice();

        for (let w = 0; w < waypoints.length; w++) {
            const wp = waypoints[w];
            let baseAngles = null;
            let refined = null;

            if (!robotKinematics || !robotKinematics.isConfigured()) {
                showAppMessage('Kinematics not configured. Load joint configurations first.');
                return;
            }

            baseAngles = robotKinematics.inverseKinematics(
                { x: wp.x, y: wp.y, z: wp.z, orientation: currentToolOrientation },
                initialAngles
            );
            if (baseAngles) {
                refined = robotKinematics.refineOrientationWithAccuracy(
                    { x: wp.x, y: wp.y, z: wp.z },
                    baseAngles,
                    currentToolOrientation,
                    initialAngles
                );
            }

            const ikAngles = refined && Array.isArray(refined.angles) ? refined.angles : baseAngles;
            if (!ikAngles) {
                if (w < waypoints.length - 1) {
                    console.warn(`Waypoint ${w + 1} (${wp.x}, ${wp.y}, ${wp.z}) is unreachable, trying to skip to target`);
                    const finalWp = waypoints[waypoints.length - 1];
                    let finalBaseAngles = null;
                    let finalRefined = null;

                    if (!robotKinematics || !robotKinematics.isConfigured()) {
                        showAppMessage('Kinematics not configured. Load joint configurations first.');
                        return;
                    }

                    finalBaseAngles = robotKinematics.inverseKinematics(
                        { x: finalWp.x, y: finalWp.y, z: finalWp.z, orientation: currentToolOrientation },
                        initialAngles
                    );
                    if (finalBaseAngles) {
                        finalRefined = robotKinematics.refineOrientationWithAccuracy(
                            { x: finalWp.x, y: finalWp.y, z: finalWp.z },
                            finalBaseAngles,
                            currentToolOrientation,
                            initialAngles
                        );
                    }

                    const finalIk = finalRefined && Array.isArray(finalRefined.angles) ? finalRefined.angles : finalBaseAngles;
                    if (finalIk) {
                        const finalSpeeds = computeCoordinatedSpeeds(initialAngles, finalIk, speedStepsPerSecond);
                        const skipToFinalPromises = [];
                        for (let i = 0; i < numJoints && i < finalIk.length; i++) {
                            skipToFinalPromises.push(robotArmClient.moveJoint(i + 1, finalIk[i], finalSpeeds[i] || speedStepsPerSecond));
                        }
                        await Promise.allSettled(skipToFinalPromises);
                        await robotArmClient.waitForMotionComplete(30000);
                        return;
                    }
                }
                showAppMessage(`Failed to find IK solution for waypoint ${w + 1} (${wp.x}, ${wp.y}, ${wp.z}). Move cancelled.`);
                return;
            }

            const waypointSpeeds = computeCoordinatedSpeeds(initialAngles, ikAngles, speedStepsPerSecond);
            const waypointPromises = [];
            for (let i = 0; i < numJoints && i < ikAngles.length; i++) {
                waypointPromises.push(robotArmClient.moveJoint(i + 1, ikAngles[i], waypointSpeeds[i] || speedStepsPerSecond));
            }
            await Promise.allSettled(waypointPromises);
            await robotArmClient.waitForMotionComplete(30000);

            initialAngles = ikAngles.slice();
        }
    } catch (e) {
        console.warn('moveJointsToAnglesWithDeadZones: error during safe path execution; falling back to direct move.', e);
        const catchCurrent = Array.isArray(lastGoodJointStatus) && lastGoodJointStatus.length > 0
            ? lastGoodJointStatus.map(j => (j && typeof j.angleDegrees === 'number') ? j.angleDegrees : 0)
            : tgt.map(() => 0);
        const catchSpeeds = computeCoordinatedSpeeds(catchCurrent, tgt, speedStepsPerSecond);
        const catchPromises = [];
        for (let i = 0; i < numJoints; i++) {
            catchPromises.push(robotArmClient.moveJoint(i + 1, tgt[i], catchSpeeds[i] || speedStepsPerSecond));
        }
        await Promise.allSettled(catchPromises);
        await robotArmClient.waitForMotionComplete(30000);
    }
}

// ===== File Input =====

/**
 * Loads the default G-code example script
 */
function loadDefaultGCode() {
    // Default G-code script demonstrating joint movements and speed control
    const defaultGCode = `; Default G-Code Example for Robot Arm
; This script demonstrates basic joint movements and speed control
; 
; Commands used:
;   J1=angle J2=angle J3=angle J4=angle J5=angle J6=angle - Move individual or multiple joints simultaneously
;   F speed - Set movement speed in degrees/s (0-300, default: 40)
;   G28 - Home all joints to 0 degrees
;   M0 - Pause (default: 2 seconds)
;   M0 P milliseconds - Pause for specified time (e.g., M0 P5000 = pause 5 seconds)
;   M204 A<value> - Set acceleration for all joints (0-254, unit: 100 step/s²)
;   M204 J<joint> A<value> - Set acceleration for specific joint (0-254, unit: 100 step/s²)
;   #1 = value / N100 / GOTO 100 / IF [#1 LT 3] GOTO 100 - Variables, labels and loops
;   M30 - Program end

; Start at home position
G28 F45
M0

; Set acceleration for all joints to medium value (50 = 5000 step/s²)
M204 A50
M0

; Move Joint 1 to 45 degrees at slow speed
J1=45 F30
M0

; Move Joint 1 back to 0 degrees
J1=0 F30
M0

; Move Joint 2 to 30 degrees at medium speed
J2=30 F45
M0

; Move Joint 2 back to 0 degrees
J2=0 F45
M0

; Move multiple joints simultaneously at medium speed
J1=45 J2=30 F45
M0

; Move all 6 joints simultaneously at fast speed
J1=30 J2=20 J3=15 J4=10 J5=0 J6=0 F60
M0

; Move joints to negative angles
J1=-30 J2=-20 J3=-15 F50
M0

; Loop: wave Joint 1 three times using a counter variable
#1 = 0
N100
IF [#1 GE 3] GOTO 110
J1=20 F60
J1=-20 F60
#1 = #1 + 1
GOTO 100
N110

; Return to home position
G28 F45
M0

; Program complete
M30`;

    // Load the default G-code
    const result = gcodeProcessor.loadGCode(defaultGCode);
    
    // Update UI
    document.getElementById('gcodeContent').value = defaultGCode;
    document.getElementById('gcodeLineCount').textContent = result.lines;
    document.getElementById('gcodeCommandCount').textContent = result.commands;
    
    // Store original content for change detection
    gcodeOriginalContent = defaultGCode;
    
    // Clear modified indicator
    document.getElementById('fileName').textContent = 'Default Example (loaded)';
    document.getElementById('startGcodeButton').disabled = false;
    
    gcodeProcessor.log('Default G-code example loaded');
}

/**
 * Initializes the G-code file input
 */
function initializeFileInput() {
    const fileInput = document.getElementById('gcodeFileInput');
    
    fileInput.addEventListener('change', function(event) {
        const file = event.target.files[0];
        
        if (!file) {
            return;
        }
        
        // Display file name
        document.getElementById('fileName').textContent = file.name;
        
        // Read the file
        const reader = new FileReader();
        
        reader.onload = function(e) {
            const content = e.target.result;
            
            // Load the G-code
            const result = gcodeProcessor.loadGCode(content);
            
            // Display the content
            document.getElementById('gcodeContent').value = content;
            document.getElementById('gcodeLineCount').textContent = result.lines;
            document.getElementById('gcodeCommandCount').textContent = result.commands;
            
            // Store original content for change detection
            gcodeOriginalContent = content;
            
            // Clear modified indicator
            
            // Enable start button
            document.getElementById('startGcodeButton').disabled = false;
        };
        
        reader.readAsText(file);
    });
}

// ===== G-Code Control Functions =====

/**
 * Starts G-code execution
 */
async function startGcode() {
    if (!robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }

    if (gcodeProcessor.isRunning) {
        return;
    }

    // Always run what is in the editor - no separate "apply" step.
    applyGCodeChanges();

    if (gcodeProcessor.getCommands().length === 0) {
        showAppMessage('No G-code to run - type a program or use the G-Code Builder');
        return;
    }
    
    // Clear the log
    document.getElementById('gcodeLog').textContent = '';
    
    // Update UI buttons
    document.getElementById('startGcodeButton').disabled = true;
    const pauseButton = document.getElementById('pauseGcodeButton');
    pauseButton.disabled = false;
    pauseButton.textContent = 'Pause';
    pauseButton.classList.remove('btn-success');
    pauseButton.classList.add('btn-warning');
    document.getElementById('stopGcodeButton').disabled = false;
    
    // Update status
    document.getElementById('gcodeStatus').textContent = 'Running';
    
    // Execute the G-code
    await gcodeProcessor.start(executeGCodeCommand);
    
    // Reset UI when done
    document.getElementById('startGcodeButton').disabled = false;
    pauseButton.disabled = true;
    pauseButton.textContent = 'Pause';
    pauseButton.classList.remove('btn-success');
    pauseButton.classList.add('btn-warning');
    document.getElementById('stopGcodeButton').disabled = true;
    document.getElementById('gcodeStatus').textContent = 'Ready';
    
    // Clear line highlighting
    const textarea = document.getElementById('gcodeContent');
    if (textarea) {
        textarea.setSelectionRange(0, 0);
    }
}

/**
 * Toggles between pause and resume for G-code execution
 */
function togglePauseResume() {
    const pauseButton = document.getElementById('pauseGcodeButton');
    const status = gcodeProcessor.getStatus();
    
    if (status.isPaused) {
        // Resume execution
        gcodeProcessor.resume();
        document.getElementById('gcodeStatus').textContent = 'Running';
        pauseButton.textContent = 'Pause';
        pauseButton.classList.remove('btn-success');
        pauseButton.classList.add('btn-warning');
    } else {
        // Pause execution
    gcodeProcessor.pause();
    document.getElementById('gcodeStatus').textContent = 'Paused';
        pauseButton.textContent = 'Resume';
        pauseButton.classList.remove('btn-warning');
        pauseButton.classList.add('btn-success');
    }
}

/**
 * Pauses G-code execution (kept for backwards compatibility, now uses toggle)
 */
function pauseGcode() {
    togglePauseResume();
}

/**
 * Stops G-code execution
 */
function stopGcode() {
    gcodeProcessor.stop();
    document.getElementById('gcodeStatus').textContent = 'Ready';
    document.getElementById('startGcodeButton').disabled = false;
    const pauseButton = document.getElementById('pauseGcodeButton');
    pauseButton.disabled = true;
    pauseButton.textContent = 'Pause';
    pauseButton.classList.remove('btn-success');
    pauseButton.classList.add('btn-warning');
    document.getElementById('stopGcodeButton').disabled = true;
    
    // Clear line highlighting
    const textarea = document.getElementById('gcodeContent');
    if (textarea) {
        textarea.setSelectionRange(0, 0);
    }
}

/**
 * Executes a single G-code command
 * This function is called by the G-code processor for each command
 * @param {Object} command - Parsed G-code command object
 */
async function executeGCodeCommand(command) {
    // Handle different G-code commands
    if (command.code === 'G0' || command.code === 'G1') {
        // G0 = rapid movement, G1 = linear movement
        // For now we support:
        //   - Stored position moves using P parameter (e.g., G1 P5 F45)
        //   - Joint-space moves using J1..J5 parameters (same as "J" commands)
        //   - Simple Cartesian X/Y/Z moves using a numeric inverse kinematics placeholder
        
        // Check if P parameter (position number or name) is specified
        if (command.params.P !== undefined) {
            let position = null;
            let positionNumber = null;
            let positionLabel = null;
            
            // Check if getPosition function is available
            if (typeof getPosition !== 'function') {
                gcodeProcessor.log(`Error: Stored positions are not available. Cannot execute G1 P${command.params.P}.`);
                return;
            }
            
            // Check if P is a string (position name) or number (position index)
            if (typeof command.params.P === 'string') {
                // P parameter is a position name (e.g., P"Home" or P'Home')
                const positionName = command.params.P.trim();
                
                // Check if getPositionByName function is available
                if (typeof getPositionByName !== 'function') {
                    gcodeProcessor.log(`Error: Position lookup by name is not available. Cannot execute G1 P"${positionName}".`);
                    return;
                }
                
                // Look up position by name
                const positionResult = getPositionByName(positionName);
                if (!positionResult || !positionResult.position) {
                    gcodeProcessor.log(`Error: Stored position "${positionName}" not found.`);
                    return;
                }
                
                position = positionResult.position;
                positionNumber = positionResult.number;
                positionLabel = position.label || positionName;
            } else {
                // P parameter is a number (position index)
                positionNumber = Math.round(command.params.P);
                
                // Get the stored position
                position = getPosition(positionNumber);
                if (!position) {
                    gcodeProcessor.log(`Error: Stored position ${positionNumber} not found.`);
                    return;
                }

                positionLabel = position.label || `Position ${positionNumber}`;
            }

            // Get speed from F parameter (feed rate) - F parameter is in degrees/s
            const speedDegreesPerSecond = command.params.F || 40; // Default speed in degrees/s

            // Resolve to joint angles - works whether the position was saved as
            // angles or as an XYZ tool-tip target (resolved via IK for the
            // currently active tool in the latter case).
            const targetAngles = resolvePositionToAngles(position);
            if (!targetAngles) {
                gcodeProcessor.log(`Error: Stored position ${positionNumber} (${positionLabel}) could not be resolved to joint angles` +
                    (position.type === 'xyz' ? ' - XYZ target may be unreachable with the current tool.' : ' - no joint angles saved.'));
                return;
            }

            gcodeProcessor.log(`Moving to stored position ${positionNumber} (${positionLabel}) at speed ${speedDegreesPerSecond} degrees/s`);
            
            // Taught positions are approached from above (see moveToStoredAnglesWithApproach).
            if (typeof moveToStoredAnglesWithApproach === 'function' && robotArmClient.isConnected) {
                let currentAnglesForApproach = null;
                try {
                    const st = await robotArmClient.getStatus();
                    currentAnglesForApproach = [];
                    for (let i = 0; i < targetAngles.length; i++) {
                        currentAnglesForApproach.push(st[i] && typeof st[i].angleDegrees === 'number' ? st[i].angleDegrees : 0);
                    }
                } catch (e) { currentAnglesForApproach = null; }
                await moveToStoredAnglesWithApproach(currentAnglesForApproach, targetAngles, speedDegreesPerSecond, function (m) { gcodeProcessor.log(m); });
            } else if (typeof moveJointsToAnglesWithDeadZones === 'function') {
                await moveJointsToAnglesWithDeadZones(targetAngles, speedDegreesPerSecond);
            } else {
                // Fallback: direct joint movement
                const numJoints = getNumJoints();
                let speedStepsPerSecond;
                if (typeof degreesPerSecondToStepsPerSecond === 'function') {
                    speedStepsPerSecond = degreesPerSecondToStepsPerSecond(speedDegreesPerSecond);
                } else if (typeof window !== 'undefined' && typeof window.degreesPerSecondToStepsPerSecond === 'function') {
                    speedStepsPerSecond = window.degreesPerSecondToStepsPerSecond(speedDegreesPerSecond);
                } else {
                    speedStepsPerSecond = Math.round(speedDegreesPerSecond * 11.37);
                }
                
                const storedPosPromises = [];
                for (let i = 0; i < Math.min(targetAngles.length, numJoints); i++) {
                    if (robotArmClient.isConnected) {
                        storedPosPromises.push(robotArmClient.moveJoint(i + 1, targetAngles[i], speedStepsPerSecond));
                    }
                }
                await Promise.allSettled(storedPosPromises);
                await robotArmClient.waitForMotionComplete(30000);
            }
            
            return;
        }
        
        // If the command specifies joint angles (J1..J6), treat this as a joint move.
        const hasJointParams = commandHasJointAngleParams(command.params);
        
        if (hasJointParams) {
            // Reuse the existing joint-move handler by creating a "J" command
            const jointCommand = {
                code: 'J',
                params: Object.assign({}, command.params),
                line: command.line
            };
            await executeGCodeCommand(jointCommand);
            return;
        }
        
        // Optional orientation vector (I, J, K) for the tool's Z-axis, plus an
        // optional spin rotation R in degrees. Combined with X/Y/Z it applies
        // to that move; on its own it turns the tool in place right now (F in
        // deg/s, default 90) - the same behaviour as the Blockly block and
        // RAPID's SetToolOri.
        const hasOrientation = typeof command.params.I === 'number' ||
            typeof command.params.J === 'number' ||
            typeof command.params.K === 'number';
        if (hasOrientation) {
            const oriX = typeof command.params.I === 'number' ? command.params.I : 0;
            const oriY = typeof command.params.J === 'number' ? command.params.J : 0;
            const oriZ = typeof command.params.K === 'number' ? command.params.K : 0;
            const rot = typeof command.params.R === 'number' ? command.params.R : undefined;
            setToolOrientationVector(oriX, oriY, oriZ, rot);
            if (command.params.X === undefined && command.params.Y === undefined && command.params.Z === undefined) {
                const degPerSec = (typeof command.params.F === 'number' && command.params.F > 0) ? command.params.F : 90;
                gcodeProcessor.log(`Tool orientation (${oriX}, ${oriY}, ${oriZ})${rot !== undefined ? ` rotation ${rot}°` : ''} - turning tool in place at ${degPerSec} deg/s`);
                await applyToolOrientationInPlace(degreesPerSecondToStepsPerSecond(degPerSec), (m) => gcodeProcessor.log(m));
                return;
            }
        }

        // Check if kinematics is configured
        if (!robotKinematics.isConfigured()) {
            gcodeProcessor.log(`Warning: Kinematics not configured. Skipping ${command.code} command.`);
            return;
        }
        
        // Get target position from G-code parameters
        const x = command.params.X;
        const y = command.params.Y;
        const z = command.params.Z;
        
        // If no position is specified at all, there is nothing to do
        if (x === undefined && y === undefined && z === undefined) {
            gcodeProcessor.log(`No position specified in ${command.code} command`);
            return;
        }

        // Cartesian move: F is a feed rate in mm/min (G-code convention),
        // converted to a tool-tip speed in mm/s. Default 2400 mm/min = 40 mm/s.
        const feedMmPerMin = (typeof command.params.F === 'number' && command.params.F > 0) ? command.params.F : 2400;
        const tipMmPerSec = feedMmPerMin / 60;
        
        try {
            // Work out the target XYZ in mm.
            // If any axis is not specified, we try to keep the current value from the UI.
            const currentPos = getCurrentDisplayXYZ();
            let currentX = isFinite(currentPos.x) ? currentPos.x : 0;
            let currentY = isFinite(currentPos.y) ? currentPos.y : 0;
            let currentZ = isFinite(currentPos.z) ? currentPos.z : 0;

            const startPose = { x: currentX, y: currentY, z: currentZ };
            const targetPose = {
                x: x !== undefined ? x : currentX,
                y: y !== undefined ? y : currentY,
                z: z !== undefined ? z : currentZ
            };

            // Plan dead-zone-aware path
            const waypoints = insertApproachWaypoints(planSafePathAroundDeadZones(startPose, targetPose, deadZones, safeZHeight), startPose);
            if (!waypoints) {
                gcodeProcessor.log(`Error: Target position (${targetPose.x}, ${targetPose.y}, ${targetPose.z}) lies inside a dead zone. Move cancelled.`);
                return;
            }

            // G1 = linear move; G0 = rapid (PTP). Use linear mode for G1 when enabled.
            const useLinearForGCode = (command.code === 'G1') && (movementMode === 'linear');
            if (useLinearForGCode && robotArmClient.hasArmControl) {
                let prevAngles = initialAngles;
                for (let w = 0; w < waypoints.length; w++) {
                    const wp = waypoints[w];
                    gcodeProcessor.log(`G1 linear move waypoint ${w + 1}/${waypoints.length}: X${wp.x} Y${wp.y} Z${wp.z}`);
                    const ok = await executeLinearMoveToXYZ(wp, prevAngles || []);
                    if (!ok) { gcodeProcessor.log('G1 linear move failed'); return; }
                    try { const st = await robotArmClient.getStatus(); prevAngles = st.map(j => (j && typeof j.angleDegrees === 'number') ? j.angleDegrees : 0); } catch (e) {}
                    initialAngles = prevAngles;
                }
                return;
            }

            // For each waypoint, run IK and move joints (PTP)
            for (let w = 0; w < waypoints.length; w++) {
                const wp = waypoints[w];

                // Get a starting guess for IK from the real robot status if available
                let initialAngles = null;
                if (robotArmClient && robotArmClient.isConnected) {
                    try {
                        const status = await robotArmClient.getStatus();
                        const numJoints = robotKinematics.getJointCount();
                        initialAngles = [];
                        for (let i = 0; i < numJoints; i++) {
                            if (status[i] && typeof status[i].angleDegrees === 'number') {
                                initialAngles.push(status[i].angleDegrees);
                            } else {
                                initialAngles.push(0);
                            }
                        }
                    } catch (statusError) {
                        console.warn('G-code: Failed to get status for IK starting guess, using zeros:', statusError);
                        initialAngles = null;
                    }
                }

                // First solve for position (and optionally orientation), then refine.
                let baseAngles = null;
                let jointAngles = null;

                if (!robotKinematics || !robotKinematics.isConfigured()) {
                    gcodeProcessor.log('Error: Kinematics not configured. Load joint configurations first.');
                    return;
                }
                baseAngles = robotKinematics.inverseKinematics(
                    { x: wp.x, y: wp.y, z: wp.z, orientation: currentToolOrientation },
                    initialAngles
                );
                if (baseAngles) {
                    const refined = robotKinematics.refineOrientationWithAccuracy(
                        { x: wp.x, y: wp.y, z: wp.z },
                        baseAngles,
                        currentToolOrientation,
                        initialAngles
                    );
                    jointAngles = refined && Array.isArray(refined.angles) ? refined.angles : null;
                }

                if (!jointAngles) {
                    gcodeProcessor.log(`Error: Target waypoint (${wp.x}, ${wp.y}, ${wp.z}) is unreachable`);
                    return;
                }

                // `jointAngles` now contains the final IK solution

                gcodeProcessor.log(`Moving to waypoint ${w + 1}/${waypoints.length}: X${wp.x} Y${wp.y} Z${wp.z} at ${tipMmPerSec.toFixed(1)} mm/s (F${feedMmPerMin})`);
                gcodeProcessor.log(`Joint angles: ${jointAngles.map((a, i) => `J${i+1}:${a.toFixed(2)}°`).join(', ')}`);

                // Dispatch all joints simultaneously, each at the speed that makes
                // the tool tip cover this segment at tipMmPerSec with all joints
                // arriving together.
                if (robotArmClient.isConnected) {
                    const segStart = w === 0 ? startPose : waypoints[w - 1];
                    const segMm = Math.hypot(wp.x - segStart.x, wp.y - segStart.y, wp.z - segStart.z);
                    const segMmPerSec = wp.approach ? Math.min(tipMmPerSec, APPROACH_SPEED_MM_PER_S) : tipMmPerSec;
                    if (wp.approach) {
                        gcodeProcessor.log(`Final approach: descending ${segMm.toFixed(0)} mm at ${segMmPerSec.toFixed(0)} mm/s`);
                        await new Promise(resolve => setTimeout(resolve, APPROACH_SETTLE_MS));
                    }
                    const gcodeSpeeds = computeTipSpeeds(initialAngles || null, jointAngles, segMm, segMmPerSec);
                    const movePromises = [];
                    for (let i = 0; i < jointAngles.length; i++) {
                        movePromises.push(robotArmClient.moveJoint(i + 1, jointAngles[i], gcodeSpeeds[i]));
                    }
                    await Promise.allSettled(movePromises);
                    await robotArmClient.waitForMotionComplete(30000);
                }

                // Update initial angles for next waypoint's speed calculation
                initialAngles = jointAngles.slice();
            }
        } catch (error) {
            gcodeProcessor.log(`Error executing ${command.code}: ${error.message}`);
        }
        
    } else if (command.code === 'G28') {
        // G28 = Home all joints (move to 0 degrees)
        gcodeProcessor.log('Homing all joints to 0 degrees');
        
        // Get speed from F parameter (in degrees/s)
        const speedDegreesPerSecond = command.params.F || 40; // Default speed in degrees/s

        if (robotArmClient.isConnected) {
            // Coordinated, dead-zone aware (same mover as Blockly / RAPID / pendant)
            await moveJointsToAnglesWithDeadZones(new Array(getNumJoints()).fill(0), speedDegreesPerSecond);
        }

    } else if (command.code.startsWith('J') || commandHasJointAngleParams(command.params)) {
        // Joint command: J1..J6 to move individual joints or multiple joints simultaneously
        // Format: J1=angle J2=angle J3=angle F=speed or J1=45 F45
        // Example: J1=45 J2=-30 F45 (move joints 1 and 2 simultaneously at 45 degrees/s)
        // Joints not named keep their current angle. Runs through the shared
        // dead-zone-aware mover (same as Blockly, RAPID and the pendant), which
        // scales speeds so all joints arrive together.
        const speedDegreesPerSecond = command.params.F || 40; // Default speed in degrees/s
        const numJoints = getNumJoints();
        const requested = {};
        for (let i = 1; i <= numJoints; i++) {
            if (command.params[`J${i}`] !== undefined) requested[i] = command.params[`J${i}`];
        }
        // A bare "J1=45" line parses as code J1 with the angle only in the text
        if (Object.keys(requested).length === 0 && command.code.startsWith('J')) {
            const m = command.line.match(/J(d+)s*=s*([-+]?d*.?d+)/i);
            if (m) requested[parseInt(m[1], 10)] = parseFloat(m[2]);
        }
        const jointsToMove = Object.keys(requested).map(Number).filter(j => j >= 1 && j <= numJoints);
        if (jointsToMove.length === 0) {
            gcodeProcessor.log(`Warning: No joint angles specified in ${command.code} command`);
            return;
        }
        if (!robotArmClient.isConnected) return;

        let targetAngles;
        try {
            const status = await robotArmClient.getStatus();
            targetAngles = [];
            for (let i = 0; i < numJoints; i++) {
                targetAngles.push((status[i] && typeof status[i].angleDegrees === 'number') ? status[i].angleDegrees : 0);
            }
        } catch (error) {
            console.warn('Failed to get joint status for joint move, assuming unnamed joints are at 0:', error);
            targetAngles = new Array(numJoints).fill(0);
        }
        jointsToMove.forEach(j => { targetAngles[j - 1] = requested[j]; });
        gcodeProcessor.log(`Moving joint${jointsToMove.length > 1 ? 's' : ''} ${jointsToMove.map(j => `${j}→${requested[j]}°`).join(', ')} at ${speedDegreesPerSecond} degrees/s (dead-zone aware)`);
        await moveJointsToAnglesWithDeadZones(targetAngles, speedDegreesPerSecond);
        
    } else if (command.code.startsWith('M')) {
        // M codes (miscellaneous commands)
        if (command.code === 'M0' || command.code === 'M1') {
            // M0 = Program pause (wait for user), M1 = Optional stop
            const pauseTime = command.params.P || 2000; // P parameter = pause time in milliseconds (default 2 seconds)
            gcodeProcessor.log(`M-code: ${command.code} (pausing for ${pauseTime}ms)`);
            await new Promise(resolve => setTimeout(resolve, pauseTime));
        } else if (command.code === 'M3' || command.code === 'M4') {
            // Spindle on - not applicable to our robot
            gcodeProcessor.log(`M-code: ${command.code} (spindle on - ignored)`);
        } else if (command.code === 'M5') {
            // Spindle off - not applicable
            gcodeProcessor.log(`M-code: ${command.code} (spindle off - ignored)`);
        } else if (command.code === 'M204') {
            // M204 = Set acceleration
            // Format: M204 A<value> - Set acceleration for all joints
            // Format: M204 J<joint> A<value> - Set acceleration for specific joint
            // Acceleration range: 0-254 (unit: 100 step/s²)
            
            const acceleration = command.params.A;
            const joint = command.params.J;
            
            if (acceleration === undefined) {
                gcodeProcessor.log('Warning: M204 requires A parameter (acceleration value 0-254)');
                return;
            }
            
            // Validate acceleration range
            const accValue = Math.max(0, Math.min(254, Math.round(acceleration)));
            
            if (joint !== undefined) {
                // Set acceleration for specific joint
                const jointNumber = Math.round(joint);
                if (jointNumber >= 1 && jointNumber <= getNumJoints()) {
                    gcodeProcessor.log(`Setting acceleration for Joint ${jointNumber} to ${accValue} (unit: 100 step/s²)`);
                    if (robotArmClient.isConnected) {
                        robotArmClient.setAcceleration(jointNumber, accValue);
                    }
                } else {
                    gcodeProcessor.log(`Error: Invalid joint number ${jointNumber} in M204 command`);
                }
            } else {
                // Set acceleration for all joints
                gcodeProcessor.log(`Setting acceleration for all joints to ${accValue} (unit: 100 step/s²)`);
                if (robotArmClient.isConnected) {
                    const numJoints = getNumJoints();
                    for (let i = 1; i <= numJoints; i++) {
                        robotArmClient.setAcceleration(i, accValue);
                        await new Promise(resolve => setTimeout(resolve, 50));
                    }
                }
            }
            
        } else if (command.code === 'M10') {
            // M10 = Gripper open (servo to GRIPPER_OPEN_ANGLE)
            gcodeProcessor.log('M10: Gripper open');
            if (robotArmClient.isConnected) {
                await robotArmClient.sendRequest('toolSetServoEnabledAndAngle', { angle: GRIPPER_OPEN_ANGLE });
                await new Promise(resolve => setTimeout(resolve, 500));
            }
        } else if (command.code === 'M11') {
            // M11 = Gripper close (servo to GRIPPER_CLOSED_ANGLE)
            gcodeProcessor.log('M11: Gripper close');
            if (robotArmClient.isConnected) {
                await robotArmClient.sendRequest('toolSetServoEnabledAndAngle', { angle: GRIPPER_CLOSED_ANGLE });
                await new Promise(resolve => setTimeout(resolve, 500));
            }
        } else if (command.code === 'M12') {
            // M12 P<angle> = End tool servo to angle
            const angle = command.params.P;
            if (angle === undefined) {
                gcodeProcessor.log('M12: missing P parameter (angle 0-180)');
            } else {
                const a = Math.max(0, Math.min(180, Math.round(angle)));
                gcodeProcessor.log(`M12: Servo to ${a}°`);
                if (robotArmClient.isConnected) {
                    await robotArmClient.sendRequest('toolSetServoEnabledAndAngle', { angle: a });
                    await new Promise(resolve => setTimeout(resolve, 500));
                }
            }
        } else if (command.code === 'M62') {
            // M62 = Vacuum on (pump + solenoid valve)
            gcodeProcessor.log('M62: Vacuum on (pump + solenoid)');
            setVacuum(true);
        } else if (command.code === 'M63') {
            // M63 = Vacuum off (pump + solenoid valve)
            gcodeProcessor.log('M63: Vacuum off (pump + solenoid)');
            setVacuum(false);
        } else if (command.code === 'M64') {
            // M64 = Solenoid valve on (independent of pump)
            gcodeProcessor.log('M64: Solenoid on');
            setEndToolSolenoidEnabled(true);
        } else if (command.code === 'M65') {
            // M65 = Solenoid valve off (independent of pump)
            gcodeProcessor.log('M65: Solenoid off');
            setEndToolSolenoidEnabled(false);
        } else if (command.code === 'M780') {
            // M780 [V<n>] = report how many coloured blocks the camera currently
            // sees, optionally storing the count in variable #n (M780 V1)
            try {
                const count = await getDetectedBlockCount();
                if (typeof command.params.V === 'number') {
                    gcodeProcessor.setVar(Math.round(command.params.V), count);
                    gcodeProcessor.log(`M780: ${count} block(s) detected → #${Math.round(command.params.V)}`);
                } else {
                    gcodeProcessor.log(`M780: ${count} block(s) detected`);
                }
            } catch (e) {
                gcodeProcessor.log(`M780: vision error - ${e.message}`);
            }
        } else if (command.code === 'M782' || command.code === 'M783') {
            // M782 P<block index> V<n> = store detected block's world X (mm) in #n
            // M783 P<block index> V<n> = store detected block's world Y (mm) in #n
            const idx = command.params.P;
            const varNumber = command.params.V;
            if (typeof idx !== 'number' || typeof varNumber !== 'number') {
                gcodeProcessor.log(`${command.code}: needs P<block index> and V<variable>, e.g. ${command.code} P0 V1`);
            } else {
                try {
                    const value = command.code === 'M782'
                        ? await getDetectedBlockXAt(Math.round(idx))
                        : await getDetectedBlockYAt(Math.round(idx));
                    gcodeProcessor.setVar(Math.round(varNumber), value);
                    gcodeProcessor.log(`${command.code}: block ${Math.round(idx)} ${command.code === 'M782' ? 'X' : 'Y'} = ${value.toFixed(1)} mm → #${Math.round(varNumber)}`);
                } catch (e) {
                    gcodeProcessor.log(`${command.code}: ${e.message}`);
                    throw e; // stop the program - a move using this value would go somewhere wrong
                }
            }
        } else if (command.code === 'M781') {
            // M781 P<block index> L<position slot> [Z<height mm>]
            // Saves the detected block's position into a Stored Position
            // slot, e.g. M781 P0 L10 or M781 P0 L10 Z50
            const idx = command.params.P;
            const slot = command.params.L;
            const z = command.params.Z;
            if (typeof idx !== 'number' || typeof slot !== 'number') {
                gcodeProcessor.log('M781: needs P<block index> and L<position slot>, e.g. M781 P0 L10');
            } else {
                try {
                    const result = await saveDetectedBlockToPositionSlot(idx, slot, z);
                    gcodeProcessor.log(`M781: block ${idx} (${result.block.color}) saved to position ${slot} - X${result.xyz.x} Y${result.xyz.y} Z${result.xyz.z}`);
                } catch (e) {
                    gcodeProcessor.log(`M781: ${e.message}`);
                }
            }
        } else if (command.code === 'M30' || command.code === 'M2') {
            // Program end
            gcodeProcessor.log(`M-code: ${command.code} (program end)`);
        } else {
            gcodeProcessor.log(`M-code: ${command.code} (not implemented)`);
        }
    } else {
        // Unknown command
        gcodeProcessor.log(`Unknown command: ${command.code}`);
    }
}

// ===== RAPID Control Functions (Simple Subset) =====

/**
 * Loads a simple example RAPID program into the editor
 */
function loadDefaultRapid() {
    const example = `! Simple RAPID example for the robot arm
! Lines starting with "!" are comments and are ignored.

! Move to a safe starting pose (same as Home)
Home;

! Raise the arm a little with an absolute joint move
MoveAbsJ [[0,10,20,0,0,0]];

! Move by joint offsets relative to the current pose
! (Here we lower joint 2 by 5 degrees and joint 3 by 10)
MoveJOffs [[0,-5,-10,0,0,0]];

! Wait for 2 seconds
WaitTime 2;

! Turn on a (simulated) digital output 1
SetDO 1, 1;

! Loop: wave joint 1 three times using a variable
VAR num count := 0;
WHILE count < 3 DO
  MoveAbsJ [[20,0,0,0,0,0]], v60;
  MoveAbsJ [[-20,0,0,0,0,0]], v60;
  count := count + 1;
  TPWrite "Wave " \\Num:=count;
ENDWHILE

! Return to home
Home;`;

    const textarea = document.getElementById('rapidContent');
    if (textarea) {
        textarea.value = example;
    }
}

/**
 * Parses a simple RAPID MoveJ line of the form:
 *   MoveJ [[J1,J2,J3,J4,J5]];
 * Returns an array of joint angles in degrees, or null if parsing fails.
 * @param {string} line - RAPID source line
 * @returns {Array<number>|null}
 */
async function parseRapidMoveJ(line) {
    if (!line) {
        return null;
    }

    // Basic format: MoveJ [[a,b,c,d,e]]; - each entry may be an expression
    const moveMatch = line.match(/MoveJ\s*\[\s*\[\s*([^\]]+)\s*\]\s*\]/i);
    if (!moveMatch) {
        return null;
    }

    const parts = await rapidProcessor.evaluateList(moveMatch[1]);

    if (parts.length === 0) {
        return null;
    }

    const numJoints = getNumJoints();
    const angles = [];

    for (let i = 0; i < numJoints; i++) {
        if (typeof parts[i] === 'number' && !isNaN(parts[i])) {
            angles.push(parts[i]);
        } else {
            angles.push(0);
        }
    }

    return angles;
}

/**
 * Parses a simple RAPID XYZ line of the form:
 *   MoveLXYZ [[X,Y,Z]];
 * or:
 *   MoveLOffs [[dX,dY,dZ]];
 * Returns an array [X, Y, Z] (in mm) or null if parsing fails.
 * @param {string} line - RAPID source line
 * @param {string} keyword - Command name to match (e.g. 'MoveLXYZ', 'MoveLOffs')
 * @returns {Array<number>|null}
 */
/**
 * Tool-tip speed for a RAPID MoveL line. Real RAPID uses speed data such as
 * v100 (100 mm/s); here an optional trailing ", v<number>" is accepted:
 *   MoveLXYZ [[150,0,200]], v100;
 * Default 40 mm/s when absent.
 * @param {string} line
 * @returns {number} mm/s
 */
const RAPID_DEFAULT_TIP_MM_PER_SEC = 40;
function parseRapidSpeedMmPerSec(line) {
    const m = String(line || '').match(/\]\s*\]\s*,\s*v\s*(\d+(?:\.\d+)?)/i);
    const v = m ? parseFloat(m[1]) : NaN;
    return (isFinite(v) && v > 0) ? v : RAPID_DEFAULT_TIP_MM_PER_SEC;
}

async function parseRapidXYZ(line, keyword) {
    if (!line) {
        return null;
    }

    const regex = new RegExp(keyword + '\\s*\\[\\s*\\[\\s*([^\\]]+)\\s*\\]\\s*\\]', 'i');
    const match = line.match(regex);
    if (!match) {
        return null;
    }

    // Each entry may be an expression using RAPID variables
    const parts = await rapidProcessor.evaluateList(match[1]);

    if (parts.length < 3) {
        return null;
    }

    const values = [];
    for (let i = 0; i < 3; i++) {
        if (typeof parts[i] === 'number' && !isNaN(parts[i])) {
            values.push(parts[i]);
        } else {
            return null;
        }
    }

    return values;
}

/**
 * Runs the RAPID program written in the RAPID editor.
 *
 * Language features (variables, WHILE/FOR/IF, GOTO, expressions) live in
 * rapidProcessor.js; this file executes the arm commands:
 *   - MoveJ / MoveAbsJ [[J1..J6]][, v<deg/s>];
 *   - MoveJOffs [[dJ1..dJ6]][, v<deg/s>];
 *   - MoveToPos <slot>[, v<deg/s>];        (stored position)
 *   - MoveLXYZ [[X,Y,Z]][, v<mm/s>];
 *   - MoveLOffs [[dX,dY,dZ]][, v<mm/s>];
 *   - SetToolOri [[ux,uy,uz]][,rot];
 *   - WaitTime t;   SetAcc j, a;   SetDO n, v;   Home;
 *   - GripperOpen/GripperClose; PumpOn/PumpOff; SolenoidOn/SolenoidOff; ServoTo a;
 *   - GetBlockCount;  SaveBlockToPos i, slot[, z];
 * Every numeric argument may be an expression using variables, e.g.
 *   MoveAbsJ [[i * 10, 0, 20, 0, 0, 0]], v60;
 */
async function runRapidProgram() {
    if (!robotArmClient || !robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }

    const textarea = document.getElementById('rapidContent');
    if (!textarea) {
        showAppMessage('RAPID editor not found in the page.');
        return;
    }

    if (rapidProcessor.isRunning) {
        showAppMessage('A RAPID program is already running - press Stop first.');
        return;
    }

    try {
        const info = rapidProcessor.load(textarea.value || '');
        if (info.statements === 0) {
            showAppMessage('No RAPID code to run.');
            return;
        }
    } catch (e) {
        setRapidStatus('Error: ' + e.message, true);
        showAppMessage('RAPID: ' + e.message);
        return;
    }

    // Functions usable inside RAPID expressions
    rapidProcessor.functions = {
        getblockcount: async () => getDetectedBlockCount(),
        getblockx: async (args) => getDetectedBlockXAt(Math.round(args[0] || 0)),
        getblocky: async (args) => getDetectedBlockYAt(Math.round(args[0] || 0)),
    };
    rapidProcessor.onLog = (m) => setRapidStatus(m);
    rapidProcessor.onLineChange = (lineNumber) => {
        const el = document.getElementById('rapidCurrentLine');
        if (el) el.textContent = String(lineNumber);
    };

    updateRapidButtonStates(true);
    try {
        await rapidProcessor.start(executeRapidCommand);
    } finally {
        updateRapidButtonStates(false);
    }
}

function stopRapidProgram() {
    if (!rapidProcessor.isRunning) return;
    rapidProcessor.stop();
    if (robotArmClient && robotArmClient.isConnected && typeof robotArmClient.stopAllJoints === 'function') {
        try { robotArmClient.stopAllJoints(); } catch (e) { /* best effort */ }
    }
    setRapidStatus('Stop requested…');
}

function setRapidStatus(message, isError) {
    const el = document.getElementById('rapidStatus');
    if (el) {
        el.textContent = message;
        el.style.color = isError ? '#c00' : '';
    }
    const logEl = document.getElementById('rapidOutput');
    if (logEl && typeof appendCappedLog === 'function') {
        appendCappedLog(logEl, `[${new Date().toLocaleTimeString()}] ${message}`);
    }
}

function updateRapidButtonStates(running) {
    const runBtn = document.getElementById('rapidRunButton');
    const stopBtn = document.getElementById('rapidStopButton');
    if (runBtn) runBtn.disabled = !!running;
    if (stopBtn) stopBtn.disabled = !running;
}

/**
 * Default joint speed for RAPID joint moves when no ", v<deg/s>" is given.
 */
const RAPID_DEFAULT_JOINT_DEG_PER_SEC = 40;

/**
 * Joint speed (deg/s) from an optional trailing ", v<number>" on a joint move.
 * @param {string} line
 * @returns {number}
 */
function parseRapidJointSpeed(line) {
    const m = String(line || '').match(/\]\s*\]\s*,\s*v\s*(\d+(?:\.\d+)?)/i);
    const v = m ? parseFloat(m[1]) : NaN;
    return (isFinite(v) && v > 0) ? v : RAPID_DEFAULT_JOINT_DEG_PER_SEC;
}

/**
 * Executes one RAPID arm command. Called by rapidProcessor for every
 * statement that is not control flow or a variable operation.
 * @param {{keyword: string, line: string, lineNumber: number}} stmt
 */
async function executeRapidCommand(stmt) {
    const line = stmt.line;
    const lineNumber = stmt.lineNumber;
    const numJoints = getNumJoints();
    const speedDegreesPerSecond = parseRapidJointSpeed(line);

    // Absolute joint move: MoveJ and MoveAbsJ
    if (/^MoveJ\b/i.test(line) || /^MoveAbsJ\b/i.test(line)) {
        const angles = await parseRapidMoveJ(line);
        if (!angles) {
            console.warn('RAPID: Could not parse MoveJ/MoveAbsJ on line', lineNumber, ':', line);
            return;
        }

        console.log('RAPID: MoveJ/MoveAbsJ on line', lineNumber, 'angles:', angles);
        
        // Use dead-zone-aware joint movement helper
        const targetAngles = [];
        for (let j = 0; j < numJoints; j++) {
            if (typeof angles[j] === 'number' && !isNaN(angles[j])) {
                targetAngles.push(angles[j]);
            } else {
                targetAngles.push(0);
            }
        }
        await moveJointsToAnglesWithDeadZones(targetAngles, speedDegreesPerSecond);
    } else if (/^MoveJOffs\b/i.test(line)) {
        // Incremental joint move: offsets added to current joint angles
        const offsets = await parseRapidMoveJ(line);
        if (!offsets) {
            console.warn('RAPID: Could not parse MoveJOffs on line', lineNumber, ':', line);
            return;
        }

        console.log('RAPID: MoveJOffs on line', lineNumber, 'offsets:', offsets);

        let currentAngles = new Array(numJoints).fill(0);
        try {
            const status = await robotArmClient.getStatus();
            for (let j = 0; j < numJoints; j++) {
                if (status[j] && typeof status[j].angleDegrees === 'number') {
                    currentAngles[j] = status[j].angleDegrees;
                }
            }
        } catch (err) {
            console.warn('RAPID: Failed to read current joint angles for MoveJOffs, using zeros:', err);
        }

        const targetAngles = [];
        for (let j = 0; j < numJoints; j++) {
            const offset = typeof offsets[j] === 'number' && !isNaN(offsets[j]) ? offsets[j] : 0;
            targetAngles.push(currentAngles[j] + offset);
        }
        
        // Use dead-zone-aware joint movement helper
        await moveJointsToAnglesWithDeadZones(targetAngles, speedDegreesPerSecond);
    } else if (/^MoveLXYZ\b/i.test(line)) {
        // Cartesian move to an absolute XYZ position in mm
        if (!robotKinematics.isConfigured()) {
            console.warn('RAPID: Kinematics not configured, cannot run MoveLXYZ.');
            return;
        }

        const xyz = await parseRapidXYZ(line, 'MoveLXYZ');
        if (!xyz) {
            console.warn('RAPID: Could not parse MoveLXYZ on line', lineNumber, ':', line);
            return;
        }

        const targetPose = { x: xyz[0], y: xyz[1], z: xyz[2] };
        const rapidTipMmPerSec = parseRapidSpeedMmPerSec(line);
        console.log('RAPID: MoveLXYZ on line', lineNumber, 'target XYZ:', targetPose, 'at', rapidTipMmPerSec, 'mm/s');

        // Get current XYZ from the UI as a starting pose
        const _cp1 = getCurrentDisplayXYZ();
        const startPose = {
            x: isFinite(_cp1.x) ? _cp1.x : targetPose.x,
            y: isFinite(_cp1.y) ? _cp1.y : targetPose.y,
            z: isFinite(_cp1.z) ? _cp1.z : targetPose.z,
        };

        const waypointsRapid = insertApproachWaypoints(planSafePathAroundDeadZones(startPose, targetPose, deadZones, safeZHeight), startPose);
        if (!waypointsRapid) {
            console.warn('RAPID: MoveLXYZ target lies inside a dead zone. Move cancelled.');
            return;
        }

        // MoveLXYZ - linear Cartesian if mode is 'linear' and we have control
        if (movementMode === 'linear' && robotArmClient.hasArmControl) {
            let prevRapidAngles = null;
            try {
                const st0 = await robotArmClient.getStatus();
                prevRapidAngles = st0.map(j => (j && typeof j.angleDegrees === 'number') ? j.angleDegrees : 0);
            } catch (e) { prevRapidAngles = null; }
            for (let w = 0; w < waypointsRapid.length; w++) {
                const wp = waypointsRapid[w];
                if (!prevRapidAngles) break;
                const ok = await executeLinearMoveToXYZ(wp, prevRapidAngles);
                if (!ok) break;
                try { const st = await robotArmClient.getStatus(); prevRapidAngles = st.map(j => (j && typeof j.angleDegrees === 'number') ? j.angleDegrees : 0); } catch (e) {}
            }
            return;
        }

        for (let w = 0; w < waypointsRapid.length; w++) {
            const wp = waypointsRapid[w];

            // Try to get a starting guess from the real robot
            let initialAngles = null;
            try {
                const status = await robotArmClient.getStatus();
                initialAngles = [];
                for (let j = 0; j < numJoints; j++) {
                    if (status[j] && typeof status[j].angleDegrees === 'number') {
                        initialAngles.push(status[j].angleDegrees);
                    } else {
                        initialAngles.push(0);
                    }
                }
            } catch (err) {
                console.warn('RAPID: Failed to get status for MoveLXYZ starting guess, using zeros:', err);
                initialAngles = null;
            }

            // First solve for position (and orientation), then refine.
            let baseAngles = null;
            let jointAngles = null;

            if (!robotKinematics || !robotKinematics.isConfigured()) {
                console.warn('RAPID: Kinematics not configured. Load joint configurations first.');
                break;
            }
            baseAngles = robotKinematics.inverseKinematics(
                { x: wp.x, y: wp.y, z: wp.z, orientation: currentToolOrientation },
                initialAngles
            );
            if (baseAngles) {
                const refined = robotKinematics.refineOrientationWithAccuracy(
                    { x: wp.x, y: wp.y, z: wp.z },
                    baseAngles,
                    currentToolOrientation,
                    initialAngles
                );
                jointAngles = refined && Array.isArray(refined.angles) ? refined.angles : null;
            }

            if (!jointAngles) {
                console.warn('RAPID: MoveLXYZ IK failed for waypoint', wp);
                break;
            }

            // `jointAngles` now contains the final IK solution - dispatch at the
            // requested tool-tip speed (mm/s) with all joints arriving together.
            const segStart = w === 0 ? startPose : waypointsRapid[w - 1];
            const segMm = Math.hypot(wp.x - segStart.x, wp.y - segStart.y, wp.z - segStart.z);
            const segMmPerSec = wp.approach ? Math.min(rapidTipMmPerSec, APPROACH_SPEED_MM_PER_S) : rapidTipMmPerSec;
            if (wp.approach) await new Promise(resolve => setTimeout(resolve, APPROACH_SETTLE_MS));
            const rapidSpeeds = computeTipSpeeds(initialAngles || null, jointAngles, segMm, segMmPerSec);
            const rapidPromises = [];
            for (let j = 0; j < numJoints; j++) {
                const targetAngle = jointAngles[j];
                if (typeof targetAngle === 'number' && !isNaN(targetAngle)) {
                    rapidPromises.push(robotArmClient.moveJoint(j + 1, targetAngle, rapidSpeeds[j]));
                }
            }
            await Promise.allSettled(rapidPromises);
            await robotArmClient.waitForMotionComplete(30000);
            initialAngles = jointAngles.slice();
        }
    } else if (/^MoveLOffs\b/i.test(line)) {
        // Cartesian offset move: offsets applied in XYZ space in mm
        if (!robotKinematics.isConfigured()) {
            console.warn('RAPID: Kinematics not configured, cannot run MoveLOffs.');
            return;
        }

        const offsets = await parseRapidXYZ(line, 'MoveLOffs');
        if (!offsets) {
            console.warn('RAPID: Could not parse MoveLOffs on line', lineNumber, ':', line);
            return;
        }

        // Get current XYZ from the UI
        const _cp2 = getCurrentDisplayXYZ();
        const startPoseRapid = {
            x: isFinite(_cp2.x) ? _cp2.x : 0,
            y: isFinite(_cp2.y) ? _cp2.y : 0,
            z: isFinite(_cp2.z) ? _cp2.z : 0,
        };
        const targetPose = {
            x: currentX + offsets[0],
            y: currentY + offsets[1],
            z: currentZ + offsets[2]
        };

        const rapidOffsTipMmPerSec = parseRapidSpeedMmPerSec(line);
        console.log('RAPID: MoveLOffs on line', lineNumber, 'offsets:', offsets, 'target XYZ:', targetPose, 'at', rapidOffsTipMmPerSec, 'mm/s');

        const waypointsRapidOffs = insertApproachWaypoints(planSafePathAroundDeadZones(startPoseRapid, targetPose, deadZones, safeZHeight), startPoseRapid);
        if (!waypointsRapidOffs) {
            console.warn('RAPID: MoveLOffs target lies inside a dead zone. Move cancelled.');
            return;
        }

        for (let w = 0; w < waypointsRapidOffs.length; w++) {
            const wp = waypointsRapidOffs[w];

            // Starting guess from current joint angles
            let initialAngles2 = null;
            try {
                const status2 = await robotArmClient.getStatus();
                initialAngles2 = [];
                for (let j = 0; j < numJoints; j++) {
                    if (status2[j] && typeof status2[j].angleDegrees === 'number') {
                        initialAngles2.push(status2[j].angleDegrees);
                    } else {
                        initialAngles2.push(0);
                    }
                }
            } catch (err2) {
                console.warn('RAPID: Failed to get status for MoveLOffs starting guess, using zeros:', err2);
                initialAngles2 = null;
            }

            // First solve for position (and orientation), then refine.
            let baseAngles2 = null;
            let jointAngles2 = null;

            if (!robotKinematics || !robotKinematics.isConfigured()) {
                console.warn('RAPID: Kinematics not configured. Load joint configurations first.');
                break;
            }
            baseAngles2 = robotKinematics.inverseKinematics(
                { x: wp.x, y: wp.y, z: wp.z, orientation: currentToolOrientation },
                initialAngles2
            );
            if (baseAngles2) {
                const refined2 = robotKinematics.refineOrientationWithAccuracy(
                    { x: wp.x, y: wp.y, z: wp.z },
                    baseAngles2,
                    currentToolOrientation,
                    initialAngles2
                );
                jointAngles2 = refined2 && Array.isArray(refined2.angles) ? refined2.angles : null;
            }

            if (!jointAngles2) {
                console.warn('RAPID: MoveLOffs IK failed for waypoint', wp);
                break;
            }

            // `jointAngles2` now contains the final IK solution - dispatch at the
            // requested tool-tip speed (mm/s) with all joints arriving together.
            const segStart2 = w === 0 ? startPoseRapid : waypointsRapidOffs[w - 1];
            const segMm2 = Math.hypot(wp.x - segStart2.x, wp.y - segStart2.y, wp.z - segStart2.z);
            const segMmPerSec2 = wp.approach ? Math.min(rapidOffsTipMmPerSec, APPROACH_SPEED_MM_PER_S) : rapidOffsTipMmPerSec;
            if (wp.approach) await new Promise(resolve => setTimeout(resolve, APPROACH_SETTLE_MS));
            const rapidOffsSpeeds = computeTipSpeeds(initialAngles2 || null, jointAngles2, segMm2, segMmPerSec2);
            const rapidOffsPromises = [];
            for (let j = 0; j < numJoints; j++) {
                const targetAngle = jointAngles2[j];
                if (typeof targetAngle === 'number' && !isNaN(targetAngle)) {
                    rapidOffsPromises.push(robotArmClient.moveJoint(j + 1, targetAngle, rapidOffsSpeeds[j]));
                }
            }
            await Promise.allSettled(rapidOffsPromises);
            await robotArmClient.waitForMotionComplete(30000);
            initialAngles2 = jointAngles2.slice();
        }
    } else if (/^SetToolOri\b/i.test(line)) {
        // SetToolOri [[ux,uy,uz]];              → set orientation vector
        // SetToolOri [[ux,uy,uz],rot];           → set orientation + spin rotation (degrees)
        // SetToolOri [[ux,uy,uz]];  SetToolOri [[ux,uy,uz],rot];  SetToolOri [[ux,uy,uz],rot], v90;
        // Vector and rotation may be expressions. Sets the orientation for
        // later MoveLXYZ/MoveLOffs moves AND turns the tool in place now (v in
        // deg/s, default 90), matching the Blockly block and G-code "G1 I J K".
        const m = line.match(/^SetToolOri\s*\[\s*\[([^\]]+)\]\s*(?:,\s*(.+?))?\s*\](?:\s*,\s*v\s*(\d+(?:\.\d+)?))?\s*$/i);
        if (!m) {
            throw new Error(`Line ${lineNumber}: SetToolOri needs "SetToolOri [[ux,uy,uz]]" or "SetToolOri [[ux,uy,uz],rot][, v<deg/s>]"`);
        }
        const xyz = await rapidProcessor.evaluateList(m[1]);
        if (xyz.length < 3) throw new Error(`Line ${lineNumber}: SetToolOri needs three vector components`);
        const rot = m[2] !== undefined ? await rapidProcessor.evaluate(m[2]) : undefined;
        const oriSpeed = m[3] !== undefined ? parseFloat(m[3]) : 90;
        setToolOrientationVector(xyz[0], xyz[1], xyz[2], rot);
        console.log('RAPID: SetToolOri on line', lineNumber, 'orientation:', xyz, 'rotation:', rot, 'at', oriSpeed, 'deg/s');
        await applyToolOrientationInPlace(degreesPerSecondToStepsPerSecond(oriSpeed), (msg) => rapidProcessor.log(msg));
    } else if (/^WaitTime\b/i.test(line)) {
        // WaitTime t; where t is seconds (may be an expression)
        const match = line.match(/^WaitTime\s+(.+)$/i);
        if (match) {
            const seconds = await rapidProcessor.evaluate(match[1]);
            const ms = isNaN(seconds) ? 0 : Math.max(0, seconds * 1000);
            console.log('RAPID: WaitTime', seconds, 'seconds');
            // Sleep in short chunks so Stop takes effect promptly
            const deadline = Date.now() + ms;
            while (rapidProcessor.isRunning && Date.now() < deadline) {
                await new Promise(function (resolve) { setTimeout(resolve, Math.min(100, deadline - Date.now())); });
            }
        } else {
            console.warn('RAPID: Could not parse WaitTime value on line', lineNumber, ':', line);
        }
    } else if (/^SetDO\b/i.test(line)) {
        // SetDO n, v; where n is channel, v is 0 or 1
        const match = line.match(/^SetDO\s+(.+?)\s*,\s*(.+)$/i);
        if (match) {
            const channel = Math.round(await rapidProcessor.evaluate(match[1]));
            const value = (await rapidProcessor.evaluate(match[2])) ? 1 : 0;
            console.log('RAPID: SetDO channel', channel, 'to', value);
            if (typeof robotArmClient.setOutput === 'function') {
                try {
                    robotArmClient.setOutput(channel, value);
                } catch (err) {
                    console.warn('RAPID: setOutput failed:', err);
                }
            }
        } else {
            console.warn('RAPID: Could not parse SetDO on line', lineNumber, ':', line);
        }
    } else if (/^Home\b/i.test(line)) {
        // Home; is a MoveAbsJ to all zeros - dead-zone aware like every other move
        console.log('RAPID: Home on line', lineNumber);
        await moveJointsToAnglesWithDeadZones(new Array(numJoints).fill(0), speedDegreesPerSecond);
    } else if (/^GripperOpen\b/i.test(line)) {
        console.log('RAPID: GripperOpen on line', lineNumber);
        if (robotArmClient && robotArmClient.isConnected) {
            await robotArmClient.sendRequest('toolSetServoEnabledAndAngle', { angle: GRIPPER_OPEN_ANGLE });
            await new Promise(function (resolve) { setTimeout(resolve, 500); });
        }
    } else if (/^GripperClose\b/i.test(line)) {
        console.log('RAPID: GripperClose on line', lineNumber);
        if (robotArmClient && robotArmClient.isConnected) {
            await robotArmClient.sendRequest('toolSetServoEnabledAndAngle', { angle: GRIPPER_CLOSED_ANGLE });
            await new Promise(function (resolve) { setTimeout(resolve, 500); });
        }
    } else if (/^PumpOn\b/i.test(line)) {
        console.log('RAPID: PumpOn on line', lineNumber);
        setVacuum(true);
    } else if (/^PumpOff\b/i.test(line)) {
        console.log('RAPID: PumpOff on line', lineNumber);
        setVacuum(false);
    } else if (/^SolenoidOn\b/i.test(line)) {
        console.log('RAPID: SolenoidOn on line', lineNumber);
        setEndToolSolenoidEnabled(true);
    } else if (/^SolenoidOff\b/i.test(line)) {
        console.log('RAPID: SolenoidOff on line', lineNumber);
        setEndToolSolenoidEnabled(false);
    } else if (/^GetBlockCount\b/i.test(line)) {
        console.log('RAPID: GetBlockCount on line', lineNumber);
        try {
            const count = await getDetectedBlockCount();
            rapidProcessor.log(`${count} block(s) detected`);
        } catch (e) {
            rapidProcessor.log('GetBlockCount failed - ' + e.message);
        }
    } else if (/^SaveBlockToPos\b/i.test(line)) {
        // SaveBlockToPos <index>, <slot>[, <zmm>];  (arguments may be expressions)
        const m = line.match(/^SaveBlockToPos\s+(.+)$/i);
        const args = m ? await rapidProcessor.evaluateList(m[1]) : [];
        if (args.length >= 2) {
            const idx = Math.round(args[0]);
            const slot = Math.round(args[1]);
            const z = args.length > 2 ? args[2] : undefined;
            console.log('RAPID: SaveBlockToPos', idx, slot, z, 'on line', lineNumber);
            try {
                const result = await saveDetectedBlockToPositionSlot(idx, slot, z);
                rapidProcessor.log(`block ${idx} (${result.block.color}) saved to position ${slot}`);
            } catch (e) {
                throw new Error(`Line ${lineNumber}: SaveBlockToPos failed - ${e.message}`);
            }
        } else {
            throw new Error(`Line ${lineNumber}: SaveBlockToPos needs "SaveBlockToPos <index>, <slot>[, <z mm>]"`);
        }
    } else if (/^ServoTo\b/i.test(line)) {
        // ServoTo <angle>;  e.g. ServoTo 90;  (may be an expression)
        const m = line.match(/^ServoTo\s+(.+)$/i);
        if (m) {
            const angle = Math.max(0, Math.min(180, Math.round(await rapidProcessor.evaluate(m[1]))));
            console.log('RAPID: ServoTo', angle, 'on line', lineNumber);
            if (robotArmClient && robotArmClient.isConnected) {
                await robotArmClient.sendRequest('toolSetServoEnabledAndAngle', { angle });
                await new Promise(function (resolve) { setTimeout(resolve, 500); });
            }
        } else {
            console.warn('RAPID: ServoTo missing angle on line', lineNumber);
        }
    } else if (/^MoveToPos\b/i.test(line)) {
        // MoveToPos <slot>[, v<deg/s>]; - move to a Stored Position (0-99)
        const m = line.match(/^MoveToPos\s+(.+?)(?:\s*,\s*v\s*\d+(?:\.\d+)?)?\s*$/i);
        const slot = m ? Math.round(await rapidProcessor.evaluate(m[1])) : NaN;
        const speedMatch = line.match(/,\s*v\s*(\d+(?:\.\d+)?)\s*$/i);
        const posSpeed = speedMatch ? parseFloat(speedMatch[1]) : RAPID_DEFAULT_JOINT_DEG_PER_SEC;
        const position = (isFinite(slot) && typeof getPosition === 'function') ? getPosition(slot) : null;
        if (!position) {
            throw new Error(`Line ${lineNumber}: MoveToPos - stored position ${isFinite(slot) ? slot : '?'} not found`);
        }
        const targetAngles = resolvePositionToAngles(position);
        if (!targetAngles) {
            throw new Error(`Line ${lineNumber}: MoveToPos - stored position ${slot} could not be resolved to joint angles`);
        }
        console.log('RAPID: MoveToPos', slot, 'on line', lineNumber, 'at', posSpeed, 'deg/s');
        let currentAnglesForApproach = null;
        try {
            const st = await robotArmClient.getStatus();
            currentAnglesForApproach = targetAngles.map((_, i) => (st[i] && typeof st[i].angleDegrees === 'number') ? st[i].angleDegrees : 0);
        } catch (e) { currentAnglesForApproach = null; }
        await moveToStoredAnglesWithApproach(currentAnglesForApproach, targetAngles, posSpeed, function (m) { rapidProcessor.log(m); });
    } else if (/^MoveJoint\b/i.test(line)) {
        // MoveJoint <joint>, <angle>[, v<deg/s>]; - move one joint, leave the rest
        const m = line.match(/^MoveJoint\s+(.+?)\s*,\s*(.+?)(?:\s*,\s*v\s*\d+(?:\.\d+)?)?\s*$/i);
        if (!m) throw new Error(`Line ${lineNumber}: MoveJoint needs "MoveJoint <joint>, <angle>[, v<deg/s>]"`);
        const joint = Math.round(await rapidProcessor.evaluate(m[1]));
        const angle = await rapidProcessor.evaluate(m[2]);
        if (joint < 1 || joint > numJoints) throw new Error(`Line ${lineNumber}: MoveJoint - joint ${joint} is out of range`);
        const speedMatch = line.match(/,\s*v\s*(\d+(?:\.\d+)?)\s*$/i);
        const jointSpeed = speedMatch ? parseFloat(speedMatch[1]) : RAPID_DEFAULT_JOINT_DEG_PER_SEC;
        console.log('RAPID: MoveJoint', joint, 'to', angle, 'at', jointSpeed, 'deg/s on line', lineNumber);
        const status = await robotArmClient.getStatus();
        const targetAngles = [];
        for (let j = 0; j < numJoints; j++) {
            targetAngles.push((status[j] && typeof status[j].angleDegrees === 'number') ? status[j].angleDegrees : 0);
        }
        targetAngles[joint - 1] = angle;
        await moveJointsToAnglesWithDeadZones(targetAngles, jointSpeed);
    } else if (/^SetAcc\b/i.test(line)) {
        // SetAcc <joint>, <acceleration 0-254>;
        const m = line.match(/^SetAcc\s+(.+?)\s*,\s*(.+)$/i);
        if (!m) throw new Error(`Line ${lineNumber}: SetAcc needs "SetAcc <joint>, <0-254>"`);
        const joint = Math.round(await rapidProcessor.evaluate(m[1]));
        const accel = Math.max(0, Math.min(254, Math.round(await rapidProcessor.evaluate(m[2]))));
        if (joint < 1 || joint > numJoints) throw new Error(`Line ${lineNumber}: SetAcc - joint ${joint} is out of range`);
        console.log('RAPID: SetAcc joint', joint, 'to', accel, 'on line', lineNumber);
        robotArmClient.setAcceleration(joint, accel);
    } else {
        throw new Error(`Line ${lineNumber}: unsupported command "${stmt.keyword}" - see the RAPID cheat sheet`);
    }
}

// ===== Settings =====

/**
 * Returns true when the app is likely running on a Raspberry Pi.
 * We keep this simple: Raspberry Pi usually reports linux + arm/arm64.
 * If we cannot read arch, we fall back to linux only.
 */
function isLikelyRaspberryPi() {
    try {
        const platform = (window.electronAPI && window.electronAPI.platform) ? window.electronAPI.platform : null;
        const isLinux = platform === 'linux';
        let arch = null;
        if (typeof process !== 'undefined' && process && typeof process.arch === 'string') {
            arch = process.arch;
        }
        const isArm = arch === 'arm' || arch === 'arm64';
        if (arch === null) {
            return isLinux;
        }
        return isLinux && isArm;
    } catch (e) {
        return false;
    }
}

/**
 * Checks whether the local ST3215 WebSocket server is reachable on 127.0.0.1.
 * The ST3215 server is WebSocket-only (no HTTP), so we try opening a WS connection.
 *
 * @param {number} port
 * @returns {Promise<{ ok: boolean, message: string }>}
 */
function probeLocalSt3215Server(port) {
    return new Promise(function (resolve) {
        const portNumber = (typeof port === 'number' && isFinite(port)) ? port : 8080;
        const url = `ws://127.0.0.1:${portNumber}`;

        let finished = false;
        const finish = function (ok, message, info) {
            if (finished) return;
            finished = true;
            resolve({ ok: ok, message: message, info: info || null });
        };

        let ws = null;
        const timeoutMs = 900;
        const timer = setTimeout(function () {
            try {
                if (ws && ws.readyState === WebSocket.OPEN) {
                    ws.close();
                }
            } catch (e) {
                // ignore
            }
            finish(false, `No response from local server at ${url}`);
        }, timeoutMs);

        try {
            ws = new WebSocket(url);
        } catch (e) {
            clearTimeout(timer);
            finish(false, `Could not create WebSocket to ${url}: ${e.message || e}`);
            return;
        }

        ws.onopen = function () {
            // Once connected, ask the server for network information.
            try {
                ws.send(JSON.stringify({ command: 'getPiNetworkInfo' }));
            } catch (e) {
                // If we cannot send the command, we still know the server is up.
            }
        };

        ws.onmessage = function (event) {
            try {
                const data = JSON.parse(event.data);
                if (data && data.type === 'networkInfo') {
                    clearTimeout(timer);
                    try { ws.close(); } catch (e) { /* ignore */ }
                    finish(true, `Local ST3215 server detected at ${url}`, {
                        hostname: data.hostname || null,
                        interfaces: Array.isArray(data.interfaces) ? data.interfaces : [],
                        gateway: data.gateway || null
                    });
                    return;
                }
                if (data && data.type === 'connected') {
                    // Welcome message; we know the server is up even if networkInfo is not implemented.
                    clearTimeout(timer);
                    try { ws.close(); } catch (e) { /* ignore */ }
                    finish(true, `Local ST3215 server detected at ${url}`, null);
                }
            } catch (e) {
                // If we got any message at all, the server is up.
                clearTimeout(timer);
                try { ws.close(); } catch (e2) { /* ignore */ }
                finish(true, `Local ST3215 server responded at ${url}`, null);
            }
        };

        ws.onerror = function () {
            clearTimeout(timer);
            finish(false, `Could not connect to local server at ${url}`);
        };
    });
}

/**
 * Updates the Settings tab "Local Raspberry Pi" panel visibility and status text.
 * - Hidden on non-Pi systems.
 * - Shown on Pi systems, with a status line indicating whether the local server is reachable.
 */
async function checkLocalPiServer() {
    const panel = document.getElementById('localPiSettingsPanel');
    const statusText = document.getElementById('localPiServerStatusText');
    if (!panel || !statusText) {
        return;
    }

    if (!isLikelyRaspberryPi()) {
        panel.style.display = 'none';
        return;
    }

    panel.style.display = 'block';
    statusText.textContent = 'Checking...';

    const result = await probeLocalSt3215Server(PI_SERVER_PORT);
    statusText.textContent = result.message;
    statusText.style.color = result.ok ? '#27ae60' : '#e67e22';

    // If the server returned network information, populate the extra fields.
    try {
        const hostnameSpan = document.getElementById('localPiHostname');
        const ipSpan = document.getElementById('localPiIp');
        const macSpan = document.getElementById('localPiMac');
        const gwSpan = document.getElementById('localPiGateway');

        if (hostnameSpan) {
            hostnameSpan.textContent = (result.info && result.info.hostname) ? result.info.hostname : '-';
        }

        if (ipSpan || macSpan) {
            let ipText = '-';
            let macText = '-';
            if (result.info && Array.isArray(result.info.interfaces) && result.info.interfaces.length > 0) {
                // Prefer eth0, then wlan0, then first interface.
                let chosen = null;
                for (let i = 0; i < result.info.interfaces.length; i++) {
                    const iface = result.info.interfaces[i];
                    if (iface && iface.name === 'eth0') {
                        chosen = iface;
                        break;
                    }
                }
                if (!chosen) {
                    for (let i = 0; i < result.info.interfaces.length; i++) {
                        const iface = result.info.interfaces[i];
                        if (iface && iface.name === 'wlan0') {
                            chosen = iface;
                            break;
                        }
                    }
                }
                if (!chosen) {
                    chosen = result.info.interfaces[0];
                }

                if (chosen && chosen.address) {
                    ipText = chosen.address;
                }
                if (chosen && chosen.mac) {
                    macText = chosen.mac;
                }
            }
            if (ipSpan) ipSpan.textContent = ipText;
            if (macSpan) macSpan.textContent = macText;
        }

        if (gwSpan) {
            gwSpan.textContent = (result.info && result.info.gateway) ? result.info.gateway : '-';
        }
    } catch (e) {
        console.warn('checkLocalPiServer: failed to update network info fields:', e);
    }

    // Also refresh ethernet settings when this panel is visible and server is reachable.
    if (result.ok) {
        try {
            await refreshLocalPiEthernetSettings();
        } catch (e) {
            console.warn('checkLocalPiServer: failed to refresh ethernet settings:', e);
        }
    }
}

/**
 * Convenience button for when the app is running on the Pi:
 * Set the connection address to localhost (127.0.0.1) and connect.
 */
function useLocalPiConnectionSettings() {
    const addrInput = document.getElementById('piAddress');
    if (addrInput) {
        addrInput.value = '127.0.0.1';
    }
    const connectButton = document.getElementById('connectButton');
    if (connectButton) {
        connectButton.click();
    }
}

/**
 * Enables/disables static-IP input fields based on selected mode.
 */
function toggleLocalPiEthernetModeFields() {
    const modeSelect = document.getElementById('localPiEthernetMode');
    const ipInput = document.getElementById('localPiEthernetIp');
    const maskInput = document.getElementById('localPiEthernetMask');
    const gatewayInput = document.getElementById('localPiEthernetGateway');
    const dnsInput = document.getElementById('localPiEthernetDns');

    if (!modeSelect || !ipInput || !maskInput || !gatewayInput || !dnsInput) {
        return;
    }

    const isStatic = modeSelect.value === 'static';
    ipInput.disabled = !isStatic;
    maskInput.disabled = !isStatic;
    gatewayInput.disabled = !isStatic;
    dnsInput.disabled = !isStatic;
}

/**
 * Reads ethernet settings from the Pi server and updates the local Pi panel.
 */
async function refreshLocalPiEthernetSettings() {
    const statusSpan = document.getElementById('localPiEthernetStatus');
    const modeSelect = document.getElementById('localPiEthernetMode');
    const connectionSpan = document.getElementById('localPiEthernetConnection');
    const ipInput = document.getElementById('localPiEthernetIp');
    const maskInput = document.getElementById('localPiEthernetMask');
    const gatewayInput = document.getElementById('localPiEthernetGateway');
    const dnsInput = document.getElementById('localPiEthernetDns');

    if (!statusSpan || !modeSelect || !connectionSpan || !ipInput || !maskInput || !gatewayInput || !dnsInput) {
        return;
    }

    if (!robotArmClient || !robotArmClient.isConnected || typeof robotArmClient.getPiEthernetSettings !== 'function') {
        statusSpan.textContent = 'Connect to the local Pi server to read ethernet settings.';
        statusSpan.style.color = '#e67e22';
        return;
    }

    statusSpan.textContent = 'Reading ethernet settings...';
    statusSpan.style.color = '#e67e22';

    try {
        const ethernet = await robotArmClient.getPiEthernetSettings();
        const method = (ethernet && ethernet.method) ? String(ethernet.method).toLowerCase() : 'auto';
        modeSelect.value = method === 'manual' ? 'static' : 'dhcp';
        connectionSpan.textContent = ethernet && ethernet.connectionName ? ethernet.connectionName : '-';
        ipInput.value = ethernet && ethernet.ipAddress ? ethernet.ipAddress : '';
        maskInput.value = ethernet && ethernet.subnetMask ? ethernet.subnetMask : '';
        gatewayInput.value = ethernet && ethernet.gateway ? ethernet.gateway : '';
        dnsInput.value = ethernet && ethernet.dns ? ethernet.dns : '';
        toggleLocalPiEthernetModeFields();
        statusSpan.textContent = 'Ethernet settings loaded.';
        statusSpan.style.color = '#27ae60';
    } catch (error) {
        statusSpan.textContent = 'Failed to read ethernet settings: ' + (error.message || error);
        statusSpan.style.color = '#e74c3c';
    }
}

/**
 * Sends ethernet settings to the Pi server (DHCP or static mode).
 */
async function applyLocalPiEthernetSettings() {
    const statusSpan = document.getElementById('localPiEthernetStatus');
    const modeSelect = document.getElementById('localPiEthernetMode');
    const ipInput = document.getElementById('localPiEthernetIp');
    const maskInput = document.getElementById('localPiEthernetMask');
    const gatewayInput = document.getElementById('localPiEthernetGateway');
    const dnsInput = document.getElementById('localPiEthernetDns');

    if (!statusSpan || !modeSelect || !ipInput || !maskInput || !gatewayInput || !dnsInput) {
        return;
    }

    if (!robotArmClient || !robotArmClient.isConnected || typeof robotArmClient.setPiEthernetSettings !== 'function') {
        statusSpan.textContent = 'Connect to the local Pi server to apply ethernet settings.';
        statusSpan.style.color = '#e67e22';
        return;
    }

    const mode = modeSelect.value === 'static' ? 'static' : 'dhcp';
    const payload = {
        mode: mode,
        ipAddress: (ipInput.value || '').trim(),
        subnetMask: (maskInput.value || '').trim(),
        gateway: (gatewayInput.value || '').trim(),
        dns: (dnsInput.value || '').trim()
    };

    if (mode === 'static') {
        if (!payload.ipAddress || !payload.subnetMask || !payload.gateway) {
            statusSpan.textContent = 'For static mode, IP address, subnet mask and gateway are required.';
            statusSpan.style.color = '#e74c3c';
            return;
        }
    }

    statusSpan.textContent = 'Applying ethernet settings...';
    statusSpan.style.color = '#e67e22';

    try {
        await robotArmClient.setPiEthernetSettings(payload);
        statusSpan.textContent = 'Ethernet settings applied. Connection may briefly reset.';
        statusSpan.style.color = '#27ae60';
        await refreshLocalPiEthernetSettings();
    } catch (error) {
        statusSpan.textContent = 'Failed to apply ethernet settings: ' + (error.message || error);
        statusSpan.style.color = '#e74c3c';
    }
}

/**
 * Settings tab helper: update the Electron app's own git repo on the Pi.
 * Calls into the main process which runs "git pull --ff-only" in the electron-app folder.
 */
async function updateElectronAppFromGit() {
    const statusSpan = document.getElementById('localPiUpdateStatus');
    if (statusSpan) {
        statusSpan.textContent = 'Updating app software...';
        statusSpan.style.color = '#e67e22';
    }

    if (!window.electronAPI || typeof window.electronAPI.updateFromGit !== 'function') {
        if (statusSpan) {
            statusSpan.textContent = 'Electron update API is not available in this build.';
            statusSpan.style.color = '#e74c3c';
        }
        return;
    }

    const result = await window.electronAPI.updateFromGit('electron');
    if (statusSpan) {
        statusSpan.textContent = result.message || (result.ok ? 'Update finished.' : 'Update failed.');
        statusSpan.style.color = result.ok ? '#27ae60' : '#e74c3c';
    }
}

/**
 * Settings tab helper: ask the ST3215 Pi server to update itself from git.
 * Sends a WebSocket command "updatePiServerFromGit" and displays the result.
 */
async function updateSt3215FromGit() {
    const statusSpan = document.getElementById('localPiUpdateStatus');
    if (statusSpan) {
        statusSpan.textContent = 'Updating controller software...';
        statusSpan.style.color = '#e67e22';
    }

    try {
        if (!robotArmClient || typeof robotArmClient.sendRawCommand !== 'function') {
            if (statusSpan) {
                statusSpan.textContent = 'Controller software update is not available in this version.';
                statusSpan.style.color = '#e74c3c';
            }
            return;
        }

        // Wrap the raw command/send in a small promise so we can await it here.
        const message = await new Promise((resolve) => {
            try {
                robotArmClient.sendRawCommand(
                    { command: 'updatePiServerFromGit' },
                    function onMessage(data) {
                        // Expect an "updateResult" response
                        if (data && data.type === 'updateResult') {
                            resolve(
                                (data.ok ? 'ST3215 update OK: ' : 'ST3215 update failed: ') +
                                (data.message || '')
                            );
                            return true; // tell client this message was handled
                        }
                        return false;
                    },
                    15000 // 15s timeout
                );
            } catch (e) {
                resolve('Failed to send update command to ST3215 server: ' + (e.message || e));
            }
        });

        if (statusSpan) {
            const ok = message && message.indexOf('failed') === -1;
            statusSpan.textContent = message;
            statusSpan.style.color = ok ? '#27ae60' : '#e74c3c';
        }
    } catch (e) {
        if (statusSpan) {
            statusSpan.textContent = 'Error updating ST3215 server: ' + (e.message || e);
            statusSpan.style.color = '#e74c3c';
        }
    }
}

/**
 * Saves settings to localStorage
 */
function saveSettings() {
    const settings = {
        numJoints: parseInt(document.getElementById('numJoints').value),
        updateInterval: Math.min(
            STATUS_FALLBACK_POLL_MAX_MS,
            Math.max(100, parseInt(document.getElementById('updateInterval').value, 10) || 200)
        ),
        defaultStepSize: parseFloat(document.getElementById('defaultStepSize').value),
        piAddress: document.getElementById('piAddress').value
    };
    
    localStorage.setItem('robotArmSettings', JSON.stringify(settings));
    
    // Update step size if changed
    document.getElementById('stepSize').value = settings.defaultStepSize;
    
    // Update joint UI if number of joints changed
    updateJointUI();
    
    // Restart status updates with new interval
    if (robotArmClient.isConnected) {
        stopStatusUpdates();
        startStatusUpdates();
    }
    
    showAppMessage('Settings saved!');
}

/**
 * Loads settings from localStorage
 */
function loadSettings() {
    const saved = localStorage.getItem('robotArmSettings');
    
    if (saved) {
        try {
            const settings = JSON.parse(saved);
            
            if (settings.numJoints) {
                document.getElementById('numJoints').value = settings.numJoints;
            }
            if (settings.updateInterval) {
                let savedInterval = parseInt(settings.updateInterval, 10);
                if (isNaN(savedInterval) || savedInterval < 100) {
                    savedInterval = 200;
                } else if (savedInterval > STATUS_FALLBACK_POLL_MAX_MS) {
                    savedInterval = STATUS_FALLBACK_POLL_MAX_MS;
                }
                document.getElementById('updateInterval').value = savedInterval;
            }
            if (settings.defaultStepSize) {
                document.getElementById('defaultStepSize').value = settings.defaultStepSize;
                document.getElementById('stepSize').value = settings.defaultStepSize;
            }
            if (settings.piAddress) {
                document.getElementById('piAddress').value = settings.piAddress;
            }
        } catch (error) {
            console.error('Error loading settings:', error);
        }
    }
}

// ===== Kinematics Functions =====

/**
 * Called when joint configurations are loaded from the robot
 * @param {Array} configs - Array of joint configurations
 */
function onJointConfigsLoaded(configs) {
    console.log('Joint configurations loaded:', configs);
    
    // Check if this is ST3215 version (array of joint info objects) or I2C version (kinematics data)
    if (configs.length > 0 && configs[0].jointNumber !== undefined) {
        // ST3215 version - just basic servo info
        const servoCount = configs.length;
        console.log(`ST3215: ${servoCount} servos discovered`);
        
        // Update the number of joints setting based on discovered servos
        const numJointsInput = document.getElementById('numJoints');
        // Only rebuild the joint UI when the count actually changes - joint
        // configs are re-broadcast for other reasons too (e.g. a trainee zero
        // trim changing), and a rebuild on every one of those is disruptive
        if (numJointsInput && servoCount > 0 && parseInt(numJointsInput.value, 10) !== servoCount) {
            numJointsInput.value = servoCount;
            // Trigger change event to update UI
            numJointsInput.dispatchEvent(new Event('change'));
        }
        if (typeof renderTraineeZeroTrims === 'function') renderTraineeZeroTrims();
        
        // Update kinematics status
        document.getElementById('kinematicsStatus').textContent = `✓ ${servoCount} servos discovered`;
        document.getElementById('kinematicsStatus').style.color = '#27ae60';
    } else {
        // I2C version with kinematics data
    // Update the display
    displayJointConfigs(configs);
    
    // Apply to kinematics module if all joints are configured
    if (configs.every(c => c !== null)) {
        robotKinematics.setJointConfigurations(configs);
        document.getElementById('kinematicsStatus').textContent = '✓ Kinematics configured';
        document.getElementById('kinematicsStatus').style.color = '#27ae60';
        
        // Update 3D visualization with new configurations
        if (robotArm3D) {
            const currentAngles = robotArm3D.jointAngles || [];
            robotArm3D.update(configs, currentAngles);
            }
        }
    }
}

/**
 * Loads joint configurations from the robot
 */
function loadJointConfigs() {
    if (!robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }
    
    document.getElementById('kinematicsStatus').textContent = 'Loading...';
    robotArmClient.requestJointConfigs();
}

/**
 * Fallback URDF when kinematics.urdf cannot be read (must stay in sync with that file).
 */
const DEFAULT_URDF = `<?xml version="1.0"?>
<robot name="matrix_arm_v3">

  <!-- ================= LINKS ================= -->
  <link name="base_link"/>
  <link name="link1"/>
  <link name="link2"/>
  <link name="link3"/>
  <link name="link4"/>
  <link name="link5"/>
  <link name="link6"/>
  <link name="tool_link"/>

  <!-- ================= JOINT 1 ================= -->
  <!-- Base Yaw -->
  <joint name="joint1_base_yaw" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0 0 0.036" rpy="0 0 0"/>
    <axis xyz="0 0 -1"/>
    <limit lower="-3.14159" upper="3.14159" effort="10" velocity="2"/>
  </joint>

  <!-- ================= JOINT 2 ================= -->
  <!-- Shoulder Pitch -->
  <joint name="joint2_shoulder_pitch" type="revolute">
    <parent link="link1"/>
    <child link="link2"/>
    <origin xyz="0 0 0.086" rpy="0 0 0"/>
    <axis xyz="0 -1 0"/>
    <limit lower="-1.5708" upper="0.698132" effort="10" velocity="2"/>
  </joint>

  <!-- ================= JOINT 3 ================= -->
  <!-- Elbow Pitch -->
  <joint name="joint3_elbow_pitch" type="revolute">
    <parent link="link2"/>
    <child link="link3"/>
    <origin xyz="0 0 0.113" rpy="0 0 0"/>
    <axis xyz="0 -1 0"/>
    <limit lower="-1.5708" upper="1.5708" effort="10" velocity="2"/>
  </joint>

  <!-- ================= JOINT 4 ================= -->
  <!-- Wrist Roll 1 -->
  <joint name="joint4_wrist_roll" type="revolute">
    <parent link="link3"/>
    <child link="link4"/>
    <origin xyz="0.02498 0 0.055" rpy="0 0 0"/>
    <axis xyz="-1 0 0"/>
    <limit lower="-1.5708" upper="1.5708" effort="5" velocity="3"/>
  </joint>

  <!-- ================= JOINT 5 ================= -->
  <!-- Wrist Pitch -->
  <joint name="joint5_wrist_pitch" type="revolute">
    <parent link="link4"/>
    <child link="link5"/>
    <origin xyz="0.08148 0 0" rpy="0 0 0"/>
    <axis xyz="0 -1 0"/>
    <limit lower="-0.0872665" upper="1.5708" effort="5" velocity="3"/>
  </joint>

  <!-- ================= JOINT 6 ================= -->
  <!-- Wrist Roll 2 -->
  <joint name="joint6_wrist_roll_2" type="revolute">
    <parent link="link5"/>
    <child link="link6"/>
    <origin xyz="0.055 0 -0.02498" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.5708" upper="1.5708" effort="5" velocity="3"/>
  </joint>

  <!-- ================= TOOL (Fixed) ================= -->
  <joint name="tool_mount" type="fixed">
    <parent link="link6"/>
    <child link="tool_link"/>
    <origin xyz="0 0 -0.05" rpy="0 0 0"/>
  </joint>

  <!-- ================= END TOOLS =================
       One fixed joint per end tool, from tool_link (the mount face) to that
       tool's own TCP frame. The id on <end_tool> is the value the ESP32 end
       tool reports in register 3 (servo ID 64) - the Pi reads that register
       and applies the matching joint below, so the reported tool tip and the
       IK target are the real working point of whatever is fitted.

       Offsets are measured from the mount face along -Z, the direction the
       tool points (same sense as tool_mount above). Add rpy if a tool is
       mounted at an angle, and x/y if its tip is off the mount axis.

       provisional="true" marks a length nobody has measured yet. The app
       shows a warning while such a tool is fitted, so a guessed number is
       never mistaken for a real one.

       "controls" lists the powered outputs the tool actually has. The app
       shows only those cards on the Joint Control and Pendant tabs. Known
       values: servo, pump, solenoid (comma separated; empty for a passive
       tool). A tool with no controls attribute shows every card, because we
       cannot tell what it has.

       Lengths are measured from the mount face to the working tip, in
       metres. Anything still marked provisional needs measuring.
  -->
  <link name="tcp_unassigned"/>
  <link name="tcp_vacuum"/>
  <link name="tcp_servo"/>
  <link name="tcp_pen"/>

  <!-- 0 - nothing fitted: the TCP is the mount face itself -->
  <joint name="tool_unassigned" type="fixed">
    <parent link="tool_link"/>
    <child link="tcp_unassigned"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <end_tool id="0" label="Unassigned" controls=""/>
  </joint>

  <!-- 1 - pneumatic vacuum and valve: TCP is the face of the suction cup.
       140.62 mm, measured. -->
  <joint name="tool_vacuum" type="fixed">
    <parent link="tool_link"/>
    <child link="tcp_vacuum"/>
    <origin xyz="0.00202 0 -0.119" rpy="0 0 0"/>
    <end_tool id="1" label="Pneumatic vacuum and valve" controls="pump,solenoid"/>
  </joint>

  <!-- 2 - servo gripper: TCP is the midpoint between the closed fingers.
       152.19 mm, measured. -->
  <joint name="tool_servo" type="fixed">
    <parent link="tool_link"/>
    <child link="tcp_servo"/>
    <origin xyz="0 0 -0.130" rpy="0 0 0"/>
    <end_tool id="2" label="Servo motor" controls="servo"/>
  </joint>

  <!-- 3 - pen: TCP is the writing tip, with the pen retracted.
       NOT MEASURED. 155 mm is a deliberate overestimate: a tool set longer
       than it really is stops short of the work, while one set too short
       drives the tip into it. provisional="true" makes the app say so.
       Replace with the measured value and drop the provisional flag.
       If your pen holder lifts with the hobby servo, use controls="servo". -->
  <joint name="tool_pen" type="fixed">
    <parent link="tool_link"/>
    <child link="tcp_pen"/>
    <origin xyz="0 0 -0.155" rpy="0 0 0"/>
    <end_tool id="3" label="Pen" controls="" provisional="true"/>
  </joint>

</robot>`;

/**
 * Applies loaded URDF text to kinematics and updates the UI (used by loadDemoConfig).
 * @param {string} urdfText - Full URDF XML string
 * @param {string} source - Description for logging (e.g. 'file' or 'DEFAULT_URDF')
 */
async function applyLoadedUrdf(urdfText, source) {
    if (!urdfText || !urdfText.trim()) {
        return;
    }
    const zeroOffsetMatch = urdfText.match(/zero_offset_degrees="(-?\d+)/);
    const zeroOffsetValue = zeroOffsetMatch ? zeroOffsetMatch[1] : 'none';
    if (source !== 'DEFAULT_URDF') {
        console.log('Loaded URDF from', source, '(zero_offset in file:', zeroOffsetValue, ')');
    }
    // Cache raw text so it can be sent to the server when we connect.
    cachedUrdfText = urdfText;
    // Load locally first so the UI has joint limits immediately.
    robotKinematics.loadURDF(urdfText);

    const numJointsInput = document.getElementById('numJoints');
    if (numJointsInput && robotKinematics.getJointCount() > 0) {
        numJointsInput.value = robotKinematics.getJointCount();
    }

    let allJoints = [];
    let revoluteJoints = [];

    if (robotKinematics.urdfData && robotKinematics.urdfData.joints) {
        allJoints = robotKinematics.filterChainJoints(robotKinematics.urdfData.joints);
        revoluteJoints = robotKinematics.getJointConfigs();
    }

    // Load on the Pi server in the background.
    // We do NOT await this, so the UI is updated immediately using local kinematics.
    if (robotArmClient && robotArmClient.isConnected && typeof robotArmClient.loadKinematicsURDF === 'function') {
        robotArmClient.loadKinematicsURDF(urdfText)
            .then(function (loaded) {
                if (!loaded) return;
                const serverAllJoints = (loaded.urdfData && loaded.urdfData.joints && loaded.urdfData.joints.length > 0)
                    ? robotKinematics.filterChainJoints(loaded.urdfData.joints)
                    : null;
                const serverRevoluteJoints = (Array.isArray(loaded.joints) && loaded.joints.length > 0)
                    ? loaded.joints
                    : null;

                if (!serverAllJoints || !serverRevoluteJoints) return;

                allJoints = serverAllJoints;
                revoluteJoints = serverRevoluteJoints;

                robotArmClient.jointConfigs = revoluteJoints.map(joint => ({
                    name: joint.name,
                    type: joint.type,
                    origin: joint.origin,
                    axis: joint.axis
                }));

                displayJointConfigs(allJoints);
                document.getElementById('kinematicsStatus').textContent = '✓ URDF demo configuration loaded (server)';
                document.getElementById('kinematicsStatus').style.color = '#27ae60';

                if (typeof updateJointUI === 'function') {
                    updateJointUI();
                }

                // Update 3D visualization with the new server-parsed joint list.
                if (robotArm3D) {
                    const numRevoluteJoints = robotKinematics.getJointCount();
                    const currentAngles = Array(numRevoluteJoints).fill(0);
                    try {
                        robotArm3D.update(allJoints, currentAngles);
                        const pose = robotKinematics.forwardKinematics(currentAngles);
                        const pos = pose.position;
                        document.getElementById('endEffectorPos').textContent =
                            'X: ' + pos.x.toFixed(1) + 'mm, Y: ' + pos.y.toFixed(1) + 'mm, Z: ' + pos.z.toFixed(1) + 'mm';
                    } catch (error) {
                        // If local FK fails for some reason, just skip end-effector text update.
                    }
                }
            })
            .catch(function (e) {
                console.warn('Pi kinematics load failed, using local kinematics for UI:', e);
            });
    }

    if (!allJoints || allJoints.length === 0) {
        throw new Error('URDF data not properly loaded');
    }
    robotArmClient.jointConfigs = revoluteJoints.map(joint => ({
        name: joint.name,
        type: joint.type,
        origin: joint.origin,
        axis: joint.axis
    }));
    displayJointConfigs(allJoints);
    document.getElementById('kinematicsStatus').textContent = '✓ URDF demo configuration loaded';
    document.getElementById('kinematicsStatus').style.color = '#27ae60';

    // Now that kinematics are configured, regenerate joint UI so the
    // per-joint angle inputs use the real URDF limits (lowerDegrees / upperDegrees)
    // instead of the default -90..90 range.
    if (typeof updateJointUI === 'function') {
        updateJointUI();
    }

    generateSimulatedAngleControls();
    if (robotArm3D) {
        const numRevoluteJoints = robotKinematics.getJointCount();
        const currentAngles = Array(numRevoluteJoints).fill(0);
        try {
            robotArm3D.update(allJoints, currentAngles);
            console.log('Updated 3D visualization with URDF config');
        } catch (error) {
            console.error('Error updating 3D visualization with URDF config:', error);
        }
        simulatedAngles = [...currentAngles];
        for (let i = 1; i <= getNumJoints(); i++) {
            const simInput = document.getElementById('simJoint' + i);
            if (simInput) {
                simInput.value = currentAngles[i - 1] || 0;
            }
        }
        try {
            const pose = robotKinematics.forwardKinematics(currentAngles);
            const pos = pose.position;
            document.getElementById('endEffectorPos').textContent =
                'X: ' + pos.x.toFixed(1) + 'mm, Y: ' + pos.y.toFixed(1) + 'mm, Z: ' + pos.z.toFixed(1) + 'mm';
        } catch (error) {
            document.getElementById('endEffectorPos').textContent = 'Error calculating position';
            console.error('Error calculating end effector position:', error);
        }
    } else {
        console.warn('robotArm3D not initialized yet. Visualization will update when initialized.');
    }

    // initializeKinematicsTab() runs at startup before this (async) load
    // finishes, so its one-shot updateKinematicsMatrices() call shows
    // "Kinematics not configured" and nothing refreshes it afterward -
    // refresh it now that kinematics is actually configured.
    if (typeof updateKinematicsMatrices === 'function') {
        updateKinematicsMatrices(Array(robotKinematics.getJointCount()).fill(0));
    }

    console.log('URDF demo configuration loaded:', allJoints);
}

/**
 * Loads a demo URDF configuration for testing.
 * Tries: 1) electronAPI.readTextFile (preload), 2) fetch (same folder as page), 3) DEFAULT_URDF.
 */
function loadDemoConfig() {
    const urdfFilename = 'kinematics.urdf';
    let urdfText = null;

    // 1) Try preload file read (Electron)
    if (window.electronAPI && typeof window.electronAPI.readTextFile === 'function') {
        urdfText = window.electronAPI.readTextFile(urdfFilename);
    }

    if (urdfText && urdfText.trim()) {
        try {
            applyLoadedUrdf(urdfText, urdfFilename).catch(function (error) {
                console.error('Error applying URDF from preload:', error);
            });
            return;
        } catch (error) {
            console.error('Error applying URDF from preload:', error);
        }
    }

    // 2) Try fetch (relative to the loaded page; works when page is file:// from app folder)
    fetch(urdfFilename)
        .then(function (response) {
            if (!response.ok) {
                throw new Error('HTTP ' + response.status);
            }
            return response.text();
        })
        .then(function (text) {
            if (text && text.trim()) {
                console.log('Loaded URDF via fetch from', urdfFilename);
                applyLoadedUrdf(text, urdfFilename).catch(function (error) {
                    console.error('Error applying URDF from fetch:', error);
                });
            } else {
                useDefaultUrdf();
            }
        })
        .catch(function (err) {
            console.warn('Could not load kinematics.urdf (fetch failed: ' + (err.message || err) + '), falling back to built-in DEFAULT_URDF.');
            useDefaultUrdf();
        });
    return;

    function useDefaultUrdf() {
        try {
            applyLoadedUrdf(DEFAULT_URDF, 'DEFAULT_URDF').catch(function (error) {
                console.error('Error loading URDF:', error);
                document.getElementById('kinematicsStatus').textContent = '✗ Error loading URDF: ' + error.message;
                document.getElementById('kinematicsStatus').style.color = '#e74c3c';
            });
        } catch (error) {
            console.error('Error loading URDF:', error);
            document.getElementById('kinematicsStatus').textContent = '✗ Error loading URDF: ' + error.message;
            document.getElementById('kinematicsStatus').style.color = '#e74c3c';
        }
    }
}

/**
 * Displays joint configurations in the UI
 * Supports both URDF joint structures and legacy DH parameters
 * @param {Array} configs - Array of joint configurations (URDF joints or DH parameters)
 */
function displayJointConfigs(configs) {
    const displayDiv = document.getElementById('kinematicsConfigDisplay');
    
    if (!configs || configs.length === 0) {
        displayDiv.innerHTML = '<p class="info-text">No configurations loaded.</p>';
        return;
    }
    
    let html = '<div class="kinematics-grid">';
    
    for (let i = 0; i < configs.length; i++) {
        const config = configs[i];
        
        if (config === null) {
            html += `
                <div class="joint-kinematics-card">
                    <h4>Joint ${i + 1}</h4>
                    <p class="error-text">Not available</p>
                </div>
            `;
        } else {
            // Check if this is a URDF joint (has origin and axis) or legacy DH (has d, a, theta, alpha)
            const isURDF = config.origin !== undefined && config.axis !== undefined;
            
            if (isURDF) {
                // Display URDF joint information
                const origin = config.origin || { x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 };
                const axis = config.axis || { x: 0, y: 0, z: 1 };
                const jointName = config.name || `Joint ${i + 1}`;
                const jointType = config.type || 'revolute';
                
                html += `
                    <div class="joint-kinematics-card">
                        <h4>${jointName}</h4>
                        <div class="kinematics-params">
                            <div class="param-row">
                                <label>Type:</label>
                                <span>${jointType}</span>
                            </div>
                            <div class="param-row">
                                <label>Origin X:</label>
                                <span>${(origin.x * 1000).toFixed(2)} mm</span>
                            </div>
                            <div class="param-row">
                                <label>Origin Y:</label>
                                <span>${(origin.y * 1000).toFixed(2)} mm</span>
                            </div>
                            <div class="param-row">
                                <label>Origin Z:</label>
                                <span>${(origin.z * 1000).toFixed(2)} mm</span>
                            </div>
                            <div class="param-row">
                                <label>Axis:</label>
                                <span>(${axis.x.toFixed(2)}, ${axis.y.toFixed(2)}, ${axis.z.toFixed(2)})</span>
                            </div>
                        </div>
                    </div>
                `;
            } else {
                // Display legacy DH parameters
            html += `
                <div class="joint-kinematics-card">
                    <h4>Joint ${i + 1}</h4>
                    <div class="kinematics-params">
                        <div class="param-row">
                            <label>d (offset):</label>
                                <input type="number" id="joint${i}_d" value="${(config.d || 0).toFixed(2)}" step="0.01">
                            <span>mm</span>
                        </div>
                        <div class="param-row">
                            <label>a (length):</label>
                                <input type="number" id="joint${i}_a" value="${(config.a || 0).toFixed(2)}" step="0.01">
                            <span>mm</span>
                        </div>
                        <div class="param-row">
                            <label>θ (angle):</label>
                                <input type="number" id="joint${i}_theta" value="${(config.theta || 0).toFixed(2)}" step="0.01">
                            <span>°</span>
                        </div>
                        <div class="param-row">
                            <label>α (twist):</label>
                                <input type="number" id="joint${i}_alpha" value="${(config.alpha || 0).toFixed(2)}" step="0.01">
                            <span>°</span>
                        </div>
                        <button class="btn btn-small" onclick="saveJointKinematics(${i + 1})">Save to Robot</button>
                    </div>
                </div>
            `;
            }
        }
    }
    
    html += '</div>';
    displayDiv.innerHTML = html;
}

/**
 * Applies loaded configurations to the kinematics module
 */
function applyKinematicsConfig() {
    const configs = robotArmClient.getJointConfigs();
    
    if (!configs || configs.length === 0) {
        showAppMessage('No joint configurations loaded. Click "Load from Robot" or "Load Demo Configuration" first.');
        return;
    }
    
    // Filter out null configurations
    const validConfigs = configs.filter(c => c !== null);
    
    if (validConfigs.length === 0) {
        showAppMessage('No valid joint configurations found.');
        return;
    }
    
    robotKinematics.setJointConfigurations(validConfigs);
    document.getElementById('kinematicsStatus').textContent = `✓ ${validConfigs.length} joints configured`;
    document.getElementById('kinematicsStatus').style.color = '#27ae60';
    
    // Regenerate simulated angle controls to match the number of joints
    generateSimulatedAngleControls();
    
    // Update 3D visualization if available
    if (robotArm3D) {
        const currentAngles = robotArm3D.jointAngles || [];
        robotArm3D.update(validConfigs, currentAngles);
        
        // Calculate and display end effector position if we have angles
        if (currentAngles.length > 0) {
            try {
                const pose = robotKinematics.forwardKinematics(currentAngles);
                const pos = pose.position;
                document.getElementById('endEffectorPos').textContent = 
                    `X: ${pos.x.toFixed(1)}mm, Y: ${pos.y.toFixed(1)}mm, Z: ${pos.z.toFixed(1)}mm`;
            } catch (error) {
                // Ignore errors if angles don't match config count
            }
        }
    }
}

/**
 * Saves kinematics parameters for a joint to the robot
 * @param {number} jointNumber - Joint number (1-based)
 */
async function saveJointKinematics(jointNumber) {
    if (!robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }
    
    const jointIndex = jointNumber - 1;
    
    // Read values from input fields
    const d = parseFloat(document.getElementById(`joint${jointIndex}_d`).value);
    const a = parseFloat(document.getElementById(`joint${jointIndex}_a`).value);
    const theta = parseFloat(document.getElementById(`joint${jointIndex}_theta`).value);
    const alpha = parseFloat(document.getElementById(`joint${jointIndex}_alpha`).value);
    
    try {
        // Save each parameter
        await robotArmClient.setKinematics(jointNumber, 'd', d, 'mm');
        await new Promise(resolve => setTimeout(resolve, 100));
        await robotArmClient.setKinematics(jointNumber, 'a', a, 'mm');
        await new Promise(resolve => setTimeout(resolve, 100));
        await robotArmClient.setKinematics(jointNumber, 'theta', theta, 'degrees');
        await new Promise(resolve => setTimeout(resolve, 100));
        await robotArmClient.setKinematics(jointNumber, 'alpha', alpha, 'degrees');
        
        showAppMessage(`Joint ${jointNumber} kinematics saved successfully!`);
    } catch (error) {
        showAppMessage(`Error saving kinematics: ${error.message}`);
    }
}

/**
 * Tests forward kinematics
 */
function testForwardKinematics() {
    if (!robotKinematics.isConfigured()) {
        showAppMessage('Kinematics not configured. Load joint configurations first.');
        return;
    }
    
    // Get joint angles from input
    const anglesText = document.getElementById('fkAngles').value;
    const angles = anglesText.split(',').map(a => parseFloat(a.trim()));
    
    if (angles.length !== robotKinematics.getJointCount()) {
        showAppMessage(`Please enter ${robotKinematics.getJointCount()} angles (comma-separated)`);
        return;
    }
    
    try {
        const result = robotKinematics.forwardKinematics(angles);
        const pos = result.position;
        
        document.getElementById('fkResult').innerHTML = `
            <strong>End Effector Position:</strong><br>
            X: ${pos.x.toFixed(2)} mm<br>
            Y: ${pos.y.toFixed(2)} mm<br>
            Z: ${pos.z.toFixed(2)} mm
        `;
    } catch (error) {
        document.getElementById('fkResult').innerHTML = `<span class="error-text">Error: ${error.message}</span>`;
    }
}

/**
 * Tests inverse kinematics
 */
async function testInverseKinematics() {
    if (!robotKinematics.isConfigured()) {
        showAppMessage('Kinematics not configured. Load joint configurations first.');
        return;
    }
    
    // Get target position from inputs
    const x = parseFloat(document.getElementById('ikX').value);
    const y = parseFloat(document.getElementById('ikY').value);
    const z = parseFloat(document.getElementById('ikZ').value);
    
    if (isNaN(x) || isNaN(y) || isNaN(z)) {
        showAppMessage('Please enter valid X, Y, Z coordinates');
        return;
    }
    
    try {
        if (!robotKinematics || !robotKinematics.isConfigured()) {
            document.getElementById('ikResult').innerHTML = '<span class="error-text">Kinematics not configured. Load joint configurations first.</span>';
            return;
        }

        const ikTestInitialAngles = (Array.isArray(lastGoodJointStatus) && lastGoodJointStatus.length > 0)
            ? lastGoodJointStatus.map(j => (j && typeof j.angleDegrees === 'number' && !isNaN(j.angleDegrees)) ? j.angleDegrees : 0)
            : null;

        const baseAngles = robotKinematics.inverseKinematics({
            x: x,
            y: y,
            z: z,
            orientation: currentToolOrientation
        }, ikTestInitialAngles);

        const refined = baseAngles
            ? robotKinematics.refineOrientationWithAccuracy({ x: x, y: y, z: z }, baseAngles, currentToolOrientation, ikTestInitialAngles)
            : null;
        const angles = refined ? refined.angles : null;

        if (angles === null) {
            document.getElementById('ikResult').innerHTML = `<span class="error-text">Target position is unreachable</span>`;
        } else {
            const anglesText = angles.map((a, i) => `Joint ${i + 1}: ${a.toFixed(2)}°`).join('<br>');
            const accLine = refined && refined.achievedPosition
                ? `<br><strong>Achieved position:</strong> X: ${refined.achievedPosition.x.toFixed(2)} mm, Y: ${refined.achievedPosition.y.toFixed(2)} mm, Z: ${refined.achievedPosition.z.toFixed(2)} mm<br><strong>Accuracy:</strong> position ${formatFiniteNumber(refined.positionErrorMm, 2)} mm, orientation ${formatFiniteNumber(refined.orientationErrorDeg, 1)}°`
                : '';
            document.getElementById('ikResult').innerHTML = `
                <strong>Joint Angles:</strong><br>
                ${anglesText}
                ${accLine}
            `;
        }
    } catch (error) {
        document.getElementById('ikResult').innerHTML = `<span class="error-text">Error: ${error.message}</span>`;
    }
}

// ===== 3D Visualization Functions =====

/**
 * Initializes the 3D visualization
 */
function initialize3DVisualization() {
    // Wait a bit for Three.js to load and container to be visible
    setTimeout(() => {
        const container = document.getElementById('robotArm3DContainer');
        if (!container) {
            console.error('3D container element not found');
            showAppMessage('3D visualisation error: container not found.');
            return;
        }

        if (typeof THREE === 'undefined') {
            console.error('Three.js library not loaded');
            showAppMessage('3D visualisation error: Three.js not loaded.');
            return;
        }

        try {
            robotArm3D = new RobotArm3D('robotArm3DContainer');
            robotArm3D.onAnimationStep = recordSimulatedTraceSample;
            console.log('3D visualization initialized');
            
            // Try to update with demo config if available
            const configs = getVisualizationJointConfigs();
            if (configs.length > 0) {
                const numJoints = getNumJoints();
                const angles = simulatedAngles.length === numJoints ? simulatedAngles : Array(numJoints).fill(0);
                robotArm3D.update(configs, angles);
                console.log('Updated visualization with existing configs');
            }

            // Apply current dead zones and stored positions if available
            if (typeof robotArm3D.updateDeadZones === 'function') {
                robotArm3D.updateDeadZones(deadZones);
            }
            if (typeof update3DStoredPositionsIfAvailable === 'function') {
                update3DStoredPositionsIfAvailable();
            }

            // Hook up visibility checkboxes
            const dzCheckbox = document.getElementById('showDeadZonesCheckbox');
            if (dzCheckbox && typeof robotArm3D.setDeadZonesVisible === 'function') {
                robotArm3D.setDeadZonesVisible(dzCheckbox.checked);
                dzCheckbox.addEventListener('change', function () {
                    robotArm3D.setDeadZonesVisible(this.checked);
                });
            }
            const posCheckbox = document.getElementById('showStoredPositionsCheckbox');
            if (posCheckbox && typeof robotArm3D.setStoredPositionsVisible === 'function') {
                robotArm3D.setStoredPositionsVisible(posCheckbox.checked);
                posCheckbox.addEventListener('change', function () {
                    robotArm3D.setStoredPositionsVisible(this.checked);
                });
            }
            const envCheckbox = document.getElementById('showEnvelopeCheckbox');
            if (envCheckbox && typeof robotArm3D.setEnvelopeVisible === 'function') {
                robotArm3D.setEnvelopeVisible(envCheckbox.checked);
                envCheckbox.addEventListener('change', function () {
                    robotArm3D.setEnvelopeVisible(this.checked);
                });
            }

            // End effector movement trace visibility
            const eeTraceCheckbox = document.getElementById('showEndEffectorTraceCheckbox');
            if (eeTraceCheckbox && typeof robotArm3D.setEndEffectorTraceVisible === 'function') {
                robotArm3D.setEndEffectorTraceVisible(eeTraceCheckbox.checked);
                endEffectorTraceEnabled = eeTraceCheckbox.checked;
                eeTraceCheckbox.addEventListener('change', function () {
                    endEffectorTraceEnabled = this.checked;
                    robotArm3D.setEndEffectorTraceVisible(this.checked);
                    if (!this.checked && typeof robotArm3D.clearMovementTraces === 'function') {
                        // Clear end effector trace when disabling (joint traces may also be cleared)
                        robotArm3D.clearMovementTraces();
                        endEffectorTracePoints = [];
                    }
                });
            }

            // Joint movement traces visibility
            const jointTracesCheckbox = document.getElementById('showJointTracesCheckbox');
            if (jointTracesCheckbox && typeof robotArm3D.setJointTracesVisible === 'function') {
                robotArm3D.setJointTracesVisible(jointTracesCheckbox.checked);
                jointTracesEnabled = jointTracesCheckbox.checked;
                jointTracesCheckbox.addEventListener('change', function () {
                    jointTracesEnabled = this.checked;
                    robotArm3D.setJointTracesVisible(this.checked);
                    if (!this.checked && typeof robotArm3D.clearMovementTraces === 'function') {
                        // Clear joint traces when disabling (end effector trace may also be cleared)
                        robotArm3D.clearMovementTraces();
                        jointTracesPoints = [];
                    }
                });
            }
        } catch (error) {
            console.error('Failed to initialize 3D visualization:', error);
            if (/WebGL/i.test(error.message || '')) {
                recoverFromLostWebGL(error.message);
            } else {
                showAppMessage('3D visualisation error: ' + error.message);
            }
        }
    }, 1000); // Increased delay to ensure container is visible
}

/**
 * WebGL stopped working after the page had been running - on the Pi this
 * happens when Chromium's GPU process crashes: Chromium then refuses new
 * WebGL contexts for the page until it is reloaded, and the kiosk shows the
 * "WebGL is not available" error for ever. A reload fixes it, so the kiosk
 * reloads itself (at most once every 10 minutes, so a machine with no GPU
 * at all does not loop); other browsers are told what to do.
 * @param {string} detail - The error message
 */
function recoverFromLostWebGL(detail) {
    const isKiosk = document.body.classList.contains('kiosk-mode') || window.location.search.indexOf('kiosk=1') >= 0;
    const KEY = 'robotArmWebglReloadAt';
    let lastReload = 0;
    try { lastReload = parseInt(sessionStorage.getItem(KEY) || '0', 10) || 0; } catch (e) { /* storage blocked */ }
    const recently = Date.now() - lastReload < 10 * 60 * 1000;

    if (isKiosk && !recently) {
        try { sessionStorage.setItem(KEY, String(Date.now())); } catch (e) { /* storage blocked */ }
        showAppMessage('3D view lost its graphics context - reloading the display in 5 seconds...', 5000);
        console.warn('WebGL unavailable in kiosk; reloading page to recover:', detail);
        setTimeout(function () { window.location.reload(); }, 5000);
        return;
    }
    showAppMessage('3D visualisation error: ' + detail + ' The browser has lost its graphics context - close and restart the browser (or this app) to get 3D back.', 10000);
}

/**
 * Joint list used by the 3D visualisation: the URDF chain (including the fixed
 * tool joint) when loaded, otherwise the revolute-only configs.
 * @returns {Array}
 */
function getVisualizationJointConfigs() {
    if (robotKinematics && robotKinematics.urdfData && Array.isArray(robotKinematics.urdfData.joints)) {
        return robotKinematics.filterChainJoints(robotKinematics.urdfData.joints);
    }
    return (robotKinematics && robotKinematics.getJointConfigs()) || [];
}

/**
 * Records movement-trace points from the eased (animated) simulated angles so the
 * traces follow the curved sweep rather than a straight line to the target.
 * Called by RobotArm3D on every animation frame while easing.
 * @param {Array} angles - Displayed joint angles in degrees
 */
function recordSimulatedTraceSample(angles) {
    if (!useSimulatedAngles || !robotKinematics.isConfigured()) {
        return;
    }
    if (!endEffectorTraceEnabled && !jointTracesEnabled) {
        return;
    }
    try {
        const anglesForFk = getJointAnglesForKinematics(angles);
        if (endEffectorTraceEnabled) {
            const pos = robotKinematics.forwardKinematics(anglesForFk).position;
            endEffectorTracePoints.push({ x: pos.x, y: pos.y, z: pos.z });
            if (endEffectorTracePoints.length > MOVEMENT_TRACE_MAX_POINTS) {
                endEffectorTracePoints.shift();
            }
            robotArm3D.updateEndEffectorTrace(endEffectorTracePoints);
        }
        if (jointTracesEnabled) {
            const steps = robotKinematics.getForwardKinematicsSteps(anglesForFk).steps || [];
            while (jointTracesPoints.length < steps.length) {
                jointTracesPoints.push([]);
            }
            for (let i = 0; i < steps.length; i++) {
                const T = steps[i].transform || [];
                jointTracesPoints[i].push({
                    x: ((T[0] && T[0][3]) || 0) * 1000,
                    y: ((T[1] && T[1][3]) || 0) * 1000,
                    z: ((T[2] && T[2][3]) || 0) * 1000
                });
                if (jointTracesPoints[i].length > MOVEMENT_TRACE_MAX_POINTS) {
                    jointTracesPoints[i].shift();
                }
            }
            robotArm3D.updateJointTraces(jointTracesPoints);
        }
    } catch (e) {
        console.warn('Error recording simulated trace sample:', e);
    }
}

/**
 * Updates the 3D visualization with current joint angles
 * @param {Array} jointAngles - Array of joint angles in degrees
 */
function update3DVisualizationWithAngles(jointAngles) {
    if (!robotArm3D) {
        return;
    }

    const configs = getVisualizationJointConfigs();
    
    if (!configs || configs.length === 0) {
        return; // No configurations loaded yet
    }

    try {
        // Ensure we have the correct number of angles (pad with zeros if needed)
        const expectedJointCount = robotKinematics.isConfigured() ? robotKinematics.getJointCount() : configs.length;
        // When simulation mode is on, use simulated angles so 3D and End Effector Position match the sliders
        const showingSimulated = useSimulatedAngles && simulatedAngles.length >= expectedJointCount;
        const anglesToUse = showingSimulated
            ? [...simulatedAngles]
            : [...jointAngles];
        const adjustedAngles = anglesToUse;
        while (adjustedAngles.length < expectedJointCount) {
            adjustedAngles.push(0);
        }
        // Trim if too many
        while (adjustedAngles.length > expectedJointCount) {
            adjustedAngles.pop();
        }
        
        robotArm3D.update(configs, adjustedAngles, showingSimulated); // Snap for real robot updates; ease simulated ones
        
        // Calculate and display end effector position
        // Only calculate if we have the correct number of angles
        if (robotKinematics.isConfigured() && adjustedAngles.length === robotKinematics.getJointCount()) {
            try {
                const pose = robotKinematics.forwardKinematics(adjustedAngles);
                const pos = pose.position;
                const endEffectorElement = document.getElementById('endEffectorPos');
                if (endEffectorElement) {
                    endEffectorElement.textContent = 
                        `X: ${pos.x.toFixed(1)}mm, Y: ${pos.y.toFixed(1)}mm, Z: ${pos.z.toFixed(1)}mm`;
                }
            } catch (error) {
                const endEffectorElement = document.getElementById('endEffectorPos');
                if (endEffectorElement) {
                    endEffectorElement.textContent = 'Error calculating position';
                }
                console.error('Error calculating end effector position:', error);
            }
        } else {
            const endEffectorElement = document.getElementById('endEffectorPos');
            if (endEffectorElement) {
                endEffectorElement.textContent = 'No configuration or angles';
            }
        }

        // Also update the kinematics matrices display (if the user has that panel open)
        if (typeof updateKinematicsMatrices === 'function') {
            updateKinematicsMatrices(adjustedAngles);
        }
    } catch (error) {
        console.error('Error updating 3D visualization:', error);
    }
}

/**
 * Updates the 3D visualization manually
 */
function update3DVisualization() {
    if (!robotArm3D) {
        showAppMessage('3D visualization not initialized. Please refresh the page.');
        return;
    }

    // Get joint configurations from URDF
    const configs = robotKinematics.getJointConfigs() || [];
    
    if (configs.length === 0) {
        showAppMessage('No joint configurations loaded. Please load configurations from the Settings tab first.');
        return;
    }

    // If simulation mode is enabled, use simulated angles
    if (useSimulatedAngles) {
        updateSimulatedVisualization();
        return;
    }

    // Get current joint angles from status displays
    // Use URDF joint count if available, otherwise fall back to getNumJoints()
    let numJoints = robotKinematics.isConfigured() ? robotKinematics.getJointCount() : getNumJoints();
    const jointAngles = [];
    
    for (let i = 1; i <= numJoints; i++) {
        const angleElement = document.getElementById(`joint${i}Angle`);
        if (angleElement) {
            const angle = parseFloat(angleElement.textContent) || 0;
            jointAngles.push(angle);
        } else {
            jointAngles.push(0);
        }
    }

    // Update visualization
    robotArm3D.update(configs, jointAngles);
    
    // Calculate and display end effector position
    // Only calculate if we have the correct number of angles
    if (robotKinematics.isConfigured() && jointAngles.length === robotKinematics.getJointCount()) {
        try {
            const pose = robotKinematics.forwardKinematics(jointAngles);
            const pos = pose.position;
            document.getElementById('endEffectorPos').textContent = 
                `X: ${pos.x.toFixed(1)}mm, Y: ${pos.y.toFixed(1)}mm, Z: ${pos.z.toFixed(1)}mm`;
        } catch (error) {
            document.getElementById('endEffectorPos').textContent = 'Error calculating position';
            console.error('Error calculating end effector position:', error);
        }
    } else {
        document.getElementById('endEffectorPos').textContent = 'No configuration loaded';
    }
}

/**
 * Resets the 3D camera to default position
 */
function reset3DCamera() {
    if (robotArm3D) {
        robotArm3D.resetCamera();
    }
}

/**
 * Sets the 3D camera to a specific view
 * @param {string} view - 'front', 'side', 'top', or 'iso'
 */
function set3DView(view) {
    if (!robotArm3D) {
        return;
    }

    switch (view) {
        case 'front':
            // Front view: look along -Z, centered roughly halfway up the arm
            robotArm3D.setCameraPosition(0, 250, 700, 250);
            break;
        case 'side':
            // Side view: look along +X, centered roughly halfway up the arm
            robotArm3D.setCameraPosition(700, 250, 0, 250);
            break;
        case 'top':
            // Top view: look straight down
            robotArm3D.setCameraPosition(0, 700, 0, 0);
            break;
        case 'iso':
            // Isometric view: default angled view
            robotArm3D.setCameraPosition(400, 350, 400, 150);
            break;
        default:
            robotArm3D.resetCamera();
    }
}

/**
 * Toggles the 3D view between perspective and orthographic projection,
 * keeping the current camera angle/position.
 */
function toggleCameraProjection() {
    if (!robotArm3D) {
        return;
    }
    const mode = robotArm3D.toggleCameraProjection();
    const button = document.getElementById('cameraProjectionToggle');
    if (button) {
        // Label is always the mode a click would switch TO.
        button.textContent = mode === 'perspective' ? 'Orthographic' : 'Perspective';
    }
}

/**
 * Debug function to check 3D visualization status
 */
function debug3DVisualization() {
    const info = {
        robotArm3D: robotArm3D !== null,
        scene: robotArm3D ? robotArm3D.scene !== null : false,
        camera: robotArm3D ? robotArm3D.camera !== null : false,
        renderer: robotArm3D ? robotArm3D.renderer !== null : false,
        robotArm: robotArm3D ? robotArm3D.robotArm !== null : false,
        container: document.getElementById('robotArm3DContainer') !== null,
        containerSize: {
            width: document.getElementById('robotArm3DContainer')?.clientWidth || 0,
            height: document.getElementById('robotArm3DContainer')?.clientHeight || 0
        },
        jointConfigs: getVisualizationJointConfigs().length,
        threeJSLoaded: typeof THREE !== 'undefined',
        jointAngles: robotArm3D ? robotArm3D.jointAngles : [],
        useSimulated: useSimulatedAngles
    };
    
    console.log('3D Visualization Debug Info:', info);
    
    let message = 'Debug Info:\n';
    message += `robotArm3D initialized: ${info.robotArm3D}\n`;
    message += `Scene: ${info.scene}\n`;
    message += `Camera: ${info.camera}\n`;
    message += `Renderer: ${info.renderer}\n`;
    message += `Robot Arm Group: ${info.robotArm}\n`;
    message += `Container exists: ${info.container}\n`;
    message += `Container size: ${info.containerSize.width}x${info.containerSize.height}\n`;
    message += `Joint configs loaded: ${info.jointConfigs}\n`;
    message += `Three.js loaded: ${info.threeJSLoaded}\n`;
    message += `Joint angles: ${info.jointAngles.join(', ')}\n`;
    message += `Using simulated: ${info.useSimulated}`;
    
    showAppMessage(message, 6000);
    
    // Try to force update if everything looks good
    if (info.robotArm3D && info.jointConfigs > 0) {
        console.log('Attempting to force update...');
        const configs = getVisualizationJointConfigs();
        const numJoints = getNumJoints();
        const angles = useSimulatedAngles && simulatedAngles.length === numJoints 
            ? simulatedAngles 
            : Array(numJoints).fill(0);
        if (robotArm3D) {
            robotArm3D.update(configs, angles);
        }
    }
}

// ===== Simulation Mode Functions =====

/**
 * Toggles between real robot angles and simulated angles. One shared mode
 * drives both the 3D view and the Kinematics tab; either tab's checkbox can
 * change it and the other follows.
 * @param {string} [source] - 'kinematics' when its checkbox was clicked (default: the 3D tab's)
 */
function toggleSimulationMode(source) {
    const checkbox3d = document.getElementById('useSimulatedAngles');
    const checkboxKin = document.getElementById('kinematicsUseSimulated');
    const changed = source === 'kinematics' ? checkboxKin : checkbox3d;
    useSimulatedAngles = !!(changed && changed.checked);
    if (checkbox3d) checkbox3d.checked = useSimulatedAngles;
    if (checkboxKin) checkboxKin.checked = useSimulatedAngles;

    const panel = document.getElementById('simulatedAnglesPanel');
    const modeText = document.getElementById('simulationModeText');
    const modeDisplay = document.getElementById('visualizationMode');

    if (useSimulatedAngles) {
        // Show simulation controls
        if (panel) panel.style.display = 'block';
        if (modeText) modeText.textContent = 'Simulation mode enabled. Visualization uses your manual angle settings.';
        if (modeDisplay) {
            modeDisplay.textContent = 'Simulated';
        }

        // Update visualization with simulated angles
        updateSimulatedVisualization();
    } else {
        // Hide simulation controls
        if (panel) panel.style.display = 'none';
        if (modeText) modeText.textContent = 'Currently showing real robot joint angles. Enable simulation to manually set angles.';
        if (modeDisplay) {
            modeDisplay.textContent = 'Real Robot';
        }

        // Update visualization with real angles
        const realAngles = [];
        const numJoints = getNumJoints();
        for (let i = 1; i <= numJoints; i++) {
            const angleElement = document.getElementById(`joint${i}Angle`);
            if (angleElement) {
                const angle = parseFloat(angleElement.textContent) || 0;
                realAngles.push(angle);
            } else {
                realAngles.push(0);
            }
        }
        update3DVisualizationWithAngles(realAngles);
    }

    if (typeof refreshKinematicsSourceUi === 'function') refreshKinematicsSourceUi();
}

/**
 * Updates the visualization with simulated angles
 */
function updateSimulatedVisualization() {
    if (!robotArm3D) {
        return;
    }

    const configs = getVisualizationJointConfigs();
    
    if (configs.length === 0) {
        showAppMessage('No joint configurations loaded. Please load configurations from the Settings tab first.');
        return;
    }

    // Get simulated angles from input fields (6 revolute joints; tool mount is fixed in URDF)
    simulatedAngles = [];
    
    // Determine how many joint angle controls exist
    let numJointControls = 0;
    for (let i = 1; i <= 10; i++) { // Check up to 10 joints
        const inputElement = document.getElementById(`simJoint${i}`);
        if (inputElement) {
            numJointControls = i;
        } else {
            break;
        }
    }
    
    // Collect angles from all available input fields
    for (let i = 1; i <= numJointControls; i++) {
        const inputElement = document.getElementById(`simJoint${i}`);
        if (inputElement) {
            const angle = parseFloat(inputElement.value) || 0;
            simulatedAngles.push(angle);
        } else {
            simulatedAngles.push(0);
        }
    }
    
    const revoluteCount = getRevoluteJointCount();
    while (simulatedAngles.length < revoluteCount) {
        simulatedAngles.push(0);
    }
    while (simulatedAngles.length > revoluteCount) {
        simulatedAngles.pop();
    }

    // Debug: log collected angles
    console.log(`Collected ${simulatedAngles.length} angles for ${configs.length} configs:`, simulatedAngles);

    // Update visualization with animation enabled for smooth transitions
    try {
        robotArm3D.update(configs, simulatedAngles, true);
        
        // Calculate and display end effector position
        // Forward kinematics should work with all angles (tool angle is 0, so it's just an offset)
        if (robotKinematics.isConfigured() && simulatedAngles.length > 0) {
            try {
                const pose = robotKinematics.forwardKinematics(simulatedAngles);
                const pos = pose.position;
                document.getElementById('endEffectorPos').textContent = 
                    `X: ${pos.x.toFixed(1)}mm, Y: ${pos.y.toFixed(1)}mm, Z: ${pos.z.toFixed(1)}mm`;
            } catch (error) {
                document.getElementById('endEffectorPos').textContent = 'Error calculating position';
                console.error('Error calculating end effector position:', error);
            }
        }
        
    } catch (error) {
        console.error('Error updating simulated visualization:', error);
    }
}

/**
 * Resets all simulated angles to 0
 */
function resetSimulatedAngles() {
    const numJoints = getNumJoints();
    for (let i = 1; i <= numJoints; i++) {
        const inputElement = document.getElementById(`simJoint${i}`);
        if (inputElement) {
            inputElement.value = 0;
        }
    }
    simulatedAngles = Array(numJoints).fill(0);
    updateSimulatedVisualization();
}

/**
 * Copies real robot angles to simulated angles
 */
function copyRealAnglesToSim() {
    const numJoints = getNumJoints();
    for (let i = 1; i <= numJoints; i++) {
        const realAngleElement = document.getElementById(`joint${i}Angle`);
        const simAngleElement = document.getElementById(`simJoint${i}`);
        
        if (realAngleElement && simAngleElement) {
            const realAngle = parseFloat(realAngleElement.textContent) || 0;
            simAngleElement.value = realAngle.toFixed(1);
        }
    }
    
    // Update simulated angles array
    simulatedAngles = [];
    for (let i = 1; i <= numJoints; i++) {
        const simAngleElement = document.getElementById(`simJoint${i}`);
        if (simAngleElement) {
            simulatedAngles.push(parseFloat(simAngleElement.value) || 0);
        } else {
            simulatedAngles.push(0);
        }
    }
    
    updateSimulatedVisualization();
}

// ===== AS5600 Calibration Functions =====

let calibrationInProgress = false;
let calibrationStopRequested = false;

/**
 * Stops the calibration process
 */
function stopCalibration() {
    calibrationStopRequested = true;
    if (robotArmClient.isConnected) {
        const jointNumber = parseInt(document.getElementById('calibrationJoint').value);
        robotArmClient.stopJoint(jointNumber);
    }
    document.getElementById('calibrationStatus').textContent = 'Calibration stopped by user';
    document.getElementById('startCalibrationButton').disabled = false;
    document.getElementById('stopCalibrationButton').style.display = 'none';
    calibrationInProgress = false;
}

/**
 * Starts the AS5600 sensor calibration routine for a joint
 */
async function startCalibration() {
    if (!robotArmClient.isConnected) {
        showAppMessage('Not connected to robot arm controller');
        return;
    }
    
    if (calibrationInProgress) {
        showAppMessage('Calibration already in progress');
        return;
    }
    
    const jointNumber = parseInt(document.getElementById('calibrationJoint').value);
    if (isNaN(jointNumber) || jointNumber < 1) {
        showAppMessage('Please enter a valid joint number');
        return;
    }
    
    calibrationInProgress = true;
    calibrationStopRequested = false;
    
    // Update UI
    document.getElementById('startCalibrationButton').disabled = true;
    document.getElementById('stopCalibrationButton').style.display = 'inline-block';
    document.getElementById('calibrationStatus').textContent = 'Starting calibration...';
    document.getElementById('calibrationProgress').textContent = '';
    
    try {
        // Step 1: Move forward until hitting end stop
        document.getElementById('calibrationStatus').textContent = 'Step 1: Moving forward to find end stop...';
        const forwardEndStopAngle = await findEndStop(jointNumber, 1); // 1 = forward direction
        
        if (calibrationStopRequested) {
            return;
        }
        
        // Step 2: Move backward until hitting other end stop
        document.getElementById('calibrationStatus').textContent = 'Step 2: Moving backward to find end stop...';
        const backwardEndStopAngle = await findEndStop(jointNumber, -1); // -1 = backward direction
        
        if (calibrationStopRequested) {
            return;
        }
        
        // Step 3: Calculate middle position
        const middleAngle = (forwardEndStopAngle + backwardEndStopAngle) / 2;
        document.getElementById('calibrationStatus').textContent = 
            `Step 3: Moving to middle position (${middleAngle.toFixed(2)}°)...`;
        document.getElementById('calibrationProgress').textContent = 
            `Forward end: ${forwardEndStopAngle.toFixed(2)}°, Backward end: ${backwardEndStopAngle.toFixed(2)}°, Middle: ${middleAngle.toFixed(2)}°`;
        
        // Move to middle position
        robotArmClient.moveJoint(jointNumber, middleAngle);
        
        // Wait for movement to complete (check status until not moving)
        await waitForJointToStop(jointNumber);
        
        if (calibrationStopRequested) {
            return;
        }
        
        // Step 4: Get current AS5600 angle and set offset to make it 0
        const statuses = await getCurrentJointStatus(jointNumber);
        if (!statuses || statuses.length === 0) {
            throw new Error('Failed to get joint status');
        }
        
        const currentAngle = statuses[0].angleDegrees;
        const offsetNeeded = -currentAngle; // Negative to make current angle become 0
        
        document.getElementById('calibrationStatus').textContent = 
            `Step 4: Setting sensor offset to ${offsetNeeded.toFixed(2)}°...`;
        
        // Set the sensor offset (this calls I2C command 0x05)
        robotArmClient.setSensorOffset(jointNumber, offsetNeeded);
        
        // Wait a bit for the command to complete
        await new Promise(resolve => setTimeout(resolve, 500));
        
        // Verify by reading status again
        const newStatuses = await getCurrentJointStatus(jointNumber);
        if (newStatuses && newStatuses.length > 0) {
            const newAngle = newStatuses[0].angleDegrees;
            document.getElementById('calibrationStatus').textContent = 
                `Calibration complete! Sensor angle is now ${newAngle.toFixed(2)}° (should be close to 0°)`;
            document.getElementById('calibrationProgress').textContent = 
                `Offset set to ${offsetNeeded.toFixed(2)}°. Forward end: ${forwardEndStopAngle.toFixed(2)}°, Backward end: ${backwardEndStopAngle.toFixed(2)}°`;
        } else {
            document.getElementById('calibrationStatus').textContent = 'Calibration complete (unable to verify)';
        }
        
    } catch (error) {
        console.error('Calibration error:', error);
        document.getElementById('calibrationStatus').textContent = `Error: ${error.message}`;
        showAppMessage(`Calibration failed: ${error.message}`);
    } finally {
        calibrationInProgress = false;
        document.getElementById('startCalibrationButton').disabled = false;
        document.getElementById('stopCalibrationButton').style.display = 'none';
    }
}

/**
 * Finds an end stop by moving in a direction until the AS5600 angle stops changing
 * @param {number} jointNumber - Joint number (1-based)
 * @param {number} direction - 1 for forward, -1 for backward
 * @returns {Promise<number>} The AS5600 angle when end stop is reached
 */
async function findEndStop(jointNumber, direction) {
    const STABLE_READINGS_REQUIRED = 5; // Number of consecutive stable readings needed
    const STABLE_THRESHOLD = 0.5; // Degrees - angle must change less than this to be considered stable
    const MOVE_STEP = direction > 0 ? 5 : -5; // Degrees to move each step
    const MAX_MOVEMENT = 270; // Maximum degrees to move before giving up
    
    let stableCount = 0;
    let lastAngle = null;
    let totalMovement = 0;
    let previousAngle = null;
    
    // Get initial angle
    const initialStatus = await getCurrentJointStatus(jointNumber);
    if (!initialStatus || initialStatus.length === 0) {
        throw new Error('Failed to get initial joint status');
    }
    previousAngle = initialStatus[0].angleDegrees;
    lastAngle = previousAngle;
    
    while (stableCount < STABLE_READINGS_REQUIRED && totalMovement < MAX_MOVEMENT && !calibrationStopRequested) {
        // Move the joint
        const currentStatus = await getCurrentJointStatus(jointNumber);
        if (!currentStatus || currentStatus.length === 0) {
            throw new Error('Failed to get joint status during calibration');
        }
        
        const currentAngle = currentStatus[0].angleDegrees;
        const targetAngle = currentAngle + MOVE_STEP;
        
        robotArmClient.moveJoint(jointNumber, targetAngle);
        
        // Wait a bit for movement to start
        await new Promise(resolve => setTimeout(resolve, 200));
        
        // Monitor angle changes
        let readingsWithoutChange = 0;
        const maxReadings = 20; // Maximum readings to check
        
        for (let i = 0; i < maxReadings && !calibrationStopRequested; i++) {
            await new Promise(resolve => setTimeout(resolve, 300)); // Wait 300ms between readings
            
            const status = await getCurrentJointStatus(jointNumber);
            if (!status || status.length === 0) {
                continue;
            }
            
            const newAngle = status[0].angleDegrees;
            const angleChange = Math.abs(newAngle - lastAngle);
            
            if (angleChange < STABLE_THRESHOLD) {
                readingsWithoutChange++;
                if (readingsWithoutChange >= STABLE_READINGS_REQUIRED) {
                    // Angle has been stable - we've hit the end stop
                    stableCount = STABLE_READINGS_REQUIRED;
                    lastAngle = newAngle;
                    break;
                }
            } else {
                // Angle is still changing, reset counter
                readingsWithoutChange = 0;
                lastAngle = newAngle;
            }
        }
        
        totalMovement += Math.abs(MOVE_STEP);
        
        // Update progress
        document.getElementById('calibrationProgress').textContent = 
            `Current angle: ${lastAngle.toFixed(2)}°, Stable readings: ${readingsWithoutChange}/${STABLE_READINGS_REQUIRED}`;
    }
    
    if (calibrationStopRequested) {
        throw new Error('Calibration stopped by user');
    }
    
    if (totalMovement >= MAX_MOVEMENT) {
        throw new Error('Reached maximum movement without finding end stop');
    }
    
    return lastAngle;
}

/**
 * Waits for a joint to stop moving
 * @param {number} jointNumber - Joint number (1-based)
 */
async function waitForJointToStop(jointNumber) {
    const maxWaitTime = 30000; // 30 seconds max
    const checkInterval = 500; // Check every 500ms
    const startTime = Date.now();
    
    while (Date.now() - startTime < maxWaitTime && !calibrationStopRequested) {
        const status = await getCurrentJointStatus(jointNumber);
        if (status && status.length > 0 && !status[0].isMoving) {
            return; // Joint has stopped
        }
        await new Promise(resolve => setTimeout(resolve, checkInterval));
    }
    
    if (calibrationStopRequested) {
        throw new Error('Calibration stopped by user');
    }
}

/**
 * Gets the current status of a specific joint
 * @param {number} jointNumber - Joint number (1-based)
 * @returns {Promise<Array>} Array with single joint status object
 */
async function getCurrentJointStatus(jointNumber) {
    return new Promise((resolve, reject) => {
        // Request status
        robotArmClient.requestStatus();
        
        // Wait for status update
        const originalCallback = robotArmClient.onStatusUpdate;
        let timeoutId = null;
        
        robotArmClient.onStatusUpdate = function(joints) {
            // Restore original callback
            robotArmClient.onStatusUpdate = originalCallback;
            
            if (timeoutId) {
                clearTimeout(timeoutId);
            }
            
            // Find the requested joint
            const joint = joints.find(j => j.joint === jointNumber);
            if (joint) {
                resolve([joint]);
            } else {
                reject(new Error(`Joint ${jointNumber} not found in status update`));
            }
        };
        
        // Timeout after 5 seconds
        timeoutId = setTimeout(() => {
            robotArmClient.onStatusUpdate = originalCallback;
            reject(new Error('Timeout waiting for joint status'));
        }, 5000);
    });
}

// ===== Auto-Detection Functions =====

/**
 * Automatically detects the Raspberry Pi on the network
 * Tries multiple methods: mDNS hostname, common IP ranges
 * @returns {Promise<string|null>} IP address if found, null otherwise
 */
async function autoDetectRaspberryPi() {
    const port = PI_SERVER_PORT;
    const timeout = 2000; // 2 seconds timeout per attempt
    
    // Method 1: Try mDNS hostname (raspberrypi.local)
    const mDNSHostnames = [
        'raspberrypi.local',
        'robot-arm.local',
        'robotarm.local'
    ];
    
    for (const hostname of mDNSHostnames) {
        try {
            if (await testConnection(hostname, port, timeout)) {
                return hostname;
            }
        } catch (error) {
            // Continue to next method
        }
    }
    
    // Method 2: Try common IP ranges
    const commonRanges = [
        { base: '192.168.1', start: 1, end: 254 },
        { base: '192.168.0', start: 1, end: 254 },
        { base: '192.168.2', start: 1, end: 254 },
        { base: '10.0.0', start: 1, end: 254 }
    ];
    
    // Update status
    const statusDiv = document.getElementById('autoDetectStatus');
    
    for (const range of commonRanges) {
        statusDiv.textContent = `Scanning ${range.base}.x...`;
        
        // Test a few common addresses first (faster)
        const commonIPs = [100, 101, 102, 103, 104, 105];
        for (const lastOctet of commonIPs) {
            const ip = `${range.base}.${lastOctet}`;
            try {
                if (await testConnection(ip, port, timeout)) {
                    return ip;
                }
            } catch (error) {
                // Continue
            }
        }
        
        // If common IPs didn't work, scan the range (but limit to avoid taking too long)
        const scanLimit = 20; // Only scan first 20 addresses to keep it fast
        for (let i = range.start; i <= Math.min(range.end, range.start + scanLimit); i++) {
            // Skip already tested common IPs
            if (commonIPs.includes(i)) continue;
            
            const ip = `${range.base}.${i}`;
            try {
                if (await testConnection(ip, port, timeout)) {
                    return ip;
                }
            } catch (error) {
                // Continue
            }
        }
    }
    
    return null;
}

/**
 * Tests if a connection can be made to the given address and port
 * @param {string} address - IP address or hostname
 * @param {number} port - Port number
 * @param {number} timeout - Timeout in milliseconds
 * @returns {Promise<boolean>} True if connection successful
 */
// ===== End Tool Servo Controls =====

function updateEndToolServoButtonsState() {
    const canControl = robotArmClient.isConnected && robotArmClient.hasArmControl;
    document.querySelectorAll('#endToolServoPanel .pendant2-servo-btn').forEach(btn => {
        btn.disabled = !canControl;
    });
}

function updateEndToolServoLabel(value) {
    const label = document.getElementById('endToolServoAngleLabel');
    if (label) label.textContent = value + '°';
}

function moveEndToolServoTo(angle) {
    const slider = document.getElementById('endToolServoSlider');
    if (slider) { slider.value = angle; updateEndToolServoLabel(angle); }
    moveEndToolServo(angle);
}

function moveEndToolServo(angle) {
    if (!robotArmClient.isConnected) { showAppMessage('Not connected'); return; }
    if (!robotArmClient.hasArmControl) { showAppMessage('Read-only - use Take control on the Connection tab first'); return; }
    const a = Math.round(Number(angle));
    // The end tool powers the servo itself when it moves and switches it off after ~2 s still
    // (firmware minor 5); older firmware needs the enable byte this command also sends.
    robotArmClient.sendRequest('toolSetServoEnabledAndAngle', { angle: a })
        .then(() => {
            const stateEl = document.getElementById('endToolServoStateText');
            if (stateEl) stateEl.textContent = a + '°';
        })
        .catch(err => showAppMessage('End tool servo: ' + err.message));
}

function setToolPump(on) {
    if (!robotArmClient || !robotArmClient.isConnected) {
        showAppMessage('Connect to the robot arm controller first');
        return;
    }
    const duty = on ? 80 : 0;
    robotArmClient.sendRequest('toolSetPwm', { pwm1Duty: duty, enable1: on })
        .catch(err => console.warn('setToolPump failed:', err));
}

function readEndToolServoState() {
    if (!robotArmClient.isConnected) { showAppMessage('Not connected'); return; }
    robotArmClient.sendRequest('toolGetServoState', {})
        .then(resp => {
            const stateEl = document.getElementById('endToolServoStateText');
            if (stateEl) stateEl.textContent = (resp.enabled ? 'Powered' : 'Off') + ' - ' + (resp.currentAngle || 0) + '°';
            const slider = document.getElementById('endToolServoSlider');
            if (slider && resp.currentAngle !== undefined) {
                slider.value = resp.currentAngle;
                updateEndToolServoLabel(resp.currentAngle);
            }
        })
        .catch(err => showAppMessage('Could not read servo state: ' + err.message));
}

function setEndToolBtnActive(activeAction, inactiveAction) {
    document.querySelectorAll(`[data-end-tool-action="${activeAction}"]`).forEach(el => el.classList.add('active'));
    document.querySelectorAll(`[data-end-tool-action="${inactiveAction}"]`).forEach(el => el.classList.remove('active'));
}

// ===== End Tool Pneumatic Controls =====

const endToolPwmState = { pwm1Duty: 0, enable1: false, pwm2Duty: 0, enable2: false };

function sendEndToolPwm() {
    robotArmClient.sendCommand('toolSetPwm', { ...endToolPwmState });
}

function updateEndToolPneumaticButtonsState() {
    const canControl = robotArmClient.isConnected && robotArmClient.hasArmControl;
    ['endToolPumpEnableBtn', 'endToolPumpDisableBtn',
     'endToolSolenoidEnableBtn', 'endToolSolenoidDisableBtn'].forEach(id => {
        const el = document.getElementById(id);
        if (el) el.disabled = !canControl;
    });
}

function setEndToolPumpEnabled(enabled) {
    if (!robotArmClient.isConnected) { showAppMessage('Not connected'); return; }
    if (!robotArmClient.hasArmControl) { showAppMessage('Read-only - use Take control on the Connection tab first'); return; }
    endToolPwmState.pwm1Duty = enabled ? 80 : 0;
    endToolPwmState.enable1 = enabled;
    sendEndToolPwm();
    const stateEl = document.getElementById('endToolPumpStateText');
    if (stateEl) stateEl.textContent = enabled ? 'On' : 'Off';
    setEndToolBtnActive(
        enabled ? 'pump-enable' : 'pump-disable',
        enabled ? 'pump-disable' : 'pump-enable'
    );
}

function setEndToolSolenoidEnabled(enabled) {
    if (!robotArmClient.isConnected) { showAppMessage('Not connected'); return; }
    if (!robotArmClient.hasArmControl) { showAppMessage('Read-only - use Take control on the Connection tab first'); return; }
    endToolPwmState.pwm2Duty = enabled ? 255 : 0;
    endToolPwmState.enable2 = enabled;
    sendEndToolPwm();
    setEndToolBtnActive(
        enabled ? 'solenoid-enable' : 'solenoid-disable',
        enabled ? 'solenoid-disable' : 'solenoid-enable'
    );
    const stateEl = document.getElementById('endToolSolenoidStateText');
    if (stateEl) stateEl.textContent = enabled ? 'Open' : 'Closed';
}

function setVacuum(on) {
    setEndToolPumpEnabled(on);
    setEndToolSolenoidEnabled(on);
}

// ===== End Tool Current Polling =====

let endToolCurrentPollInterval = null;
let endToolCurrentPollFailures = 0;
const END_TOOL_POLL_MAX_FAILURES = 3;  // stop polling after this many consecutive failures
const END_TOOL_POLL_RETRY_MS = 10000; // retry interval after backing off

function startEndToolCurrentPolling() {
    if (endToolCurrentPollInterval) return;
    endToolCurrentPollFailures = 0;
    pollEndToolCurrents();
    endToolCurrentPollInterval = setInterval(pollEndToolCurrents, 1000);
}

function stopEndToolCurrentPolling() {
    if (endToolCurrentPollInterval) {
        clearInterval(endToolCurrentPollInterval);
        endToolCurrentPollInterval = null;
    }
    endToolCurrentPollFailures = 0;
    ['endToolServoCurrentText', 'endToolPumpCurrentText', 'endToolSolenoidCurrentText']
        .forEach(id => { const el = document.getElementById(id); if (el) el.textContent = '--'; });
}

function pollEndToolCurrents() {
    if (!robotArmClient.isConnected) return;
    robotArmClient.sendRequest('toolReadCurrents', {})
        .then(resp => {
            endToolCurrentPollFailures = 0;
            const servo   = document.getElementById('endToolServoCurrentText');
            const pump    = document.getElementById('endToolPumpCurrentText');
            const solenoid = document.getElementById('endToolSolenoidCurrentText');
            if (servo)    servo.textContent    = resp.servoCurrentRaw  != null ? resp.servoCurrentRaw  + ' mA' : '--';
            if (pump)     pump.textContent     = resp.pwm1CurrentRaw   != null ? resp.pwm1CurrentRaw   + ' mA' : '--';
            if (solenoid) solenoid.textContent = resp.pwm2CurrentRaw   != null ? resp.pwm2CurrentRaw   + ' mA' : '--';
        })
        .catch(() => {
            endToolCurrentPollFailures++;
            if (endToolCurrentPollFailures >= END_TOOL_POLL_MAX_FAILURES) {
                // End tool not responding - stop the 1 Hz poll to avoid flooding the bus queue.
                // Retry after a longer delay.
                clearInterval(endToolCurrentPollInterval);
                endToolCurrentPollInterval = null;
                setTimeout(() => {
                    if (robotArmClient.isConnected) {
                        endToolCurrentPollFailures = 0;
                        startEndToolCurrentPolling();
                    }
                }, END_TOOL_POLL_RETRY_MS);
            }
        });
}

function testConnection(address, port, timeout) {
    return new Promise((resolve) => {
        const ws = new WebSocket(`ws://${address}:${port}`);
        let resolved = false;
        
        const timer = setTimeout(() => {
            if (!resolved) {
                resolved = true;
                try {
                    ws.close();
                } catch (e) {
                    // Ignore
                }
                resolve(false);
            }
        }, timeout);
        
        ws.onopen = () => {
            if (!resolved) {
                resolved = true;
                clearTimeout(timer);
                ws.close();
                resolve(true);
            }
        };
        
        ws.onerror = () => {
            if (!resolved) {
                resolved = true;
                clearTimeout(timer);
                resolve(false);
            }
        };
    });
}


// ===== G-Code Builder =====
// Pendant-style command buttons for the G-Code tab. Modelled on the Robot
// Arm 2 Flowcode pendant (PendantControl.fcsx): its OnButtonClick macro
// asked for each parameter in turn (GetUserParams) and then AddToLine wrote
// the finished command into the selected line of the program. Here the
// "selected line" is the line the editor caret is on, the parameters are
// asked for on one form, and the command set is the one gcodeProcessor.js
// actually understands.

/**
 * Splits the editor text into lines and finds the line the caret is on.
 * @returns {{textarea: HTMLTextAreaElement, lines: string[], index: number}|null}
 */
function gcodeBuilderGetCaretLine() {
    const textarea = document.getElementById('gcodeContent');
    if (!textarea) return null;
    const lines = textarea.value.split('\n');
    const caret = typeof textarea.selectionStart === 'number' ? textarea.selectionStart : textarea.value.length;
    const index = textarea.value.slice(0, caret).split('\n').length - 1;
    return { textarea: textarea, lines: lines, index: Math.min(index, lines.length - 1) };
}

/**
 * Selects a whole line, scrolls it into view and refreshes the "Line n:"
 * readout under the Line Edit buttons.
 * @param {number} index - Zero-based line index
 */
function gcodeBuilderSelectLine(index) {
    const info = gcodeBuilderGetCaretLine();
    if (!info) return;
    const textarea = info.textarea;
    const lines = info.lines;
    const target = Math.max(0, Math.min(index, lines.length - 1));
    let pos = 0;
    for (let i = 0; i < target; i++) {
        pos += lines[i].length + 1;
    }
    textarea.focus({ preventScroll: true });
    textarea.setSelectionRange(pos, pos + lines[target].length);

    // Scroll so the line sits roughly in the middle of the editor
    const lineHeight = parseFloat(getComputedStyle(textarea).lineHeight) || 16;
    textarea.scrollTop = Math.max(0, target * lineHeight - textarea.clientHeight / 2);

    updateGCodeBuilderCurrentLine();
}

/**
 * Updates the "Line n: ..." readout in the builder panel.
 */
function updateGCodeBuilderCurrentLine() {
    const noEl = document.getElementById('gcodeBuilderLineNo');
    const textEl = document.getElementById('gcodeBuilderLineText');
    if (!noEl || !textEl) return;
    const info = gcodeBuilderGetCaretLine();
    if (!info) return;
    const text = info.lines[info.index] || '';
    noEl.textContent = String(info.index + 1);
    textEl.textContent = text.trim() ? text : '(empty)';
}

/**
 * Writes the lines back to the editor and re-syncs the processor.
 * @param {string[]} lines
 * @param {number} selectIndex - Line to leave selected
 */
function gcodeBuilderCommit(lines, selectIndex) {
    const textarea = document.getElementById('gcodeContent');
    if (!textarea) return;
    textarea.value = lines.join('\n');
    if (!gcodeProcessor.isRunning) {
        applyGCodeChanges();
    }
    gcodeBuilderSelectLine(selectIndex);
}

/**
 * Cursor Up / Down / Top / Bottom (the pendant's Cursor buttons).
 * @param {'up'|'down'|'top'|'bottom'} where
 */
function gcodeBuilderCursor(where) {
    const info = gcodeBuilderGetCaretLine();
    if (!info) return;
    const last = info.lines.length - 1;
    let target;
    if (where === 'top') target = 0;
    else if (where === 'bottom') target = last;
    else if (where === 'up') target = info.index - 1;
    else target = info.index + 1;
    gcodeBuilderSelectLine(target);
}

/**
 * Insert Before / Insert After: adds an empty line and selects it, ready
 * for a command button to fill it in.
 * @param {'before'|'after'} where
 */
function gcodeBuilderInsertLine(where) {
    const info = gcodeBuilderGetCaretLine();
    if (!info) return;
    const at = where === 'before' ? info.index : info.index + 1;
    const lines = info.lines.slice();
    lines.splice(at, 0, '');
    gcodeBuilderCommit(lines, at);
}

/**
 * Deletes the selected line. The editor always keeps at least one line.
 */
function gcodeBuilderDeleteLine() {
    const info = gcodeBuilderGetCaretLine();
    if (!info) return;
    const lines = info.lines.slice();
    if (lines.length <= 1) {
        gcodeBuilderCommit([''], 0);
        return;
    }
    lines.splice(info.index, 1);
    gcodeBuilderCommit(lines, Math.min(info.index, lines.length - 1));
}

/**
 * The pendant's AddToLine: puts a command on the selected line. An empty
 * line is filled in; a line that already holds something gets the new
 * command inserted after it so nothing is silently overwritten.
 * @param {string} text - Finished G-code line
 */
function gcodeBuilderAddToLine(text) {
    const info = gcodeBuilderGetCaretLine();
    if (!info) return;
    const lines = info.lines.slice();
    let at = info.index;
    if (lines[at].trim() === '') {
        lines[at] = text;
    } else {
        at = info.index + 1;
        lines.splice(at, 0, text);
    }
    gcodeBuilderCommit(lines, at);
}

/**
 * Current joint angles from the last good status poll, or null if none.
 * @returns {number[]|null}
 */
function gcodeBuilderCurrentAngles() {
    const n = getNumJoints();
    const angles = [];
    for (let i = 0; i < n; i++) {
        const j = lastGoodJointStatus[i];
        if (!j || typeof j.angleDegrees !== 'number' || isNaN(j.angleDegrees)) {
            return null;
        }
        angles.push(j.angleDegrees);
    }
    return angles;
}

/**
 * Current TCP position via local FK, or null if kinematics is not ready.
 * @returns {{x:number,y:number,z:number}|null}
 */
function gcodeBuilderCurrentXYZ() {
    const angles = gcodeBuilderCurrentAngles();
    if (!angles || typeof robotKinematics === 'undefined') return null;
    try {
        if (robotKinematics.isConfigured && !robotKinematics.isConfigured()) return null;
        const pose = robotKinematics.forwardKinematics(angles);
        return pose && pose.position ? pose.position : null;
    } catch (e) {
        return null;
    }
}

/**
 * Formats a number for a G-code line (no trailing zeros).
 * @param {number} v
 * @returns {string}
 */
function gcodeBuilderNum(v) {
    return String(Math.round(v * 100) / 100);
}

/**
 * Appends " <letter><value>" when the field has a value. GetUserParams
 * skipped a parameter when its prompt was cancelled; here a blank field
 * does the same.
 * @param {Object} values - Field values keyed by field id
 * @param {string} key - Field id
 * @param {string} letter - G-code address, e.g. 'X' or 'J1='
 * @returns {string}
 */
function gcodeBuilderParam(values, key, letter) {
    const v = (values[key] || '').trim();
    return v === '' ? '' : ' ' + letter + v;
}

/**
 * Lists stored positions as select options for the G1 P form.
 * @returns {Array<{value:string,label:string}>}
 */
function gcodeBuilderPositionOptions() {
    const options = [];
    if (typeof getAllPositions !== 'function') return options;
    const positions = getAllPositions() || {};
    Object.keys(positions)
        .map(function (k) { return parseInt(k, 10); })
        .filter(function (k) { return !isNaN(k); })
        .sort(function (a, b) { return a - b; })
        .forEach(function (num) {
            const p = positions[num] || {};
            const name = p.name ? String(p.name) : '';
            options.push({ value: String(num), label: 'P' + num + (name ? ' - ' + name : '') });
        });
    return options;
}

/**
 * Command definitions. Each has a title, optional help, optional fields
 * (shown on the form) and build(values) returning the finished line.
 * Commands with no fields are added straight away, as G28/G90 were on the
 * pendant.
 */
const GCODE_BUILDER_COMMANDS = {
    G28: {
        title: 'G28 - Home All Joints',
        help: 'Moves every joint to 0°. Speed is optional.',
        fields: [{ id: 'f', label: 'Speed F (deg/s)', type: 'number', placeholder: 'e.g. 45', hint: 'Blank = default' }],
        build: function (v) { return 'G28' + gcodeBuilderParam(v, 'f', 'F'); }
    },
    G0: {
        title: 'G0 - Rapid Move to XYZ',
        help: 'Cartesian move of the tool tip. Fields start at the arm’s current position. Leave a field blank to leave that axis unchanged.',
        fields: 'xyz',
        build: function (v) {
            return 'G0' + gcodeBuilderParam(v, 'x', 'X') + gcodeBuilderParam(v, 'y', 'Y') + gcodeBuilderParam(v, 'z', 'Z') + gcodeBuilderParam(v, 'f', 'F');
        }
    },
    G1: {
        title: 'G1 - Move to XYZ',
        help: 'Cartesian move of the tool tip. Fields start at the arm’s current position. F is a feed rate in mm/min (F2400 = 40 mm/s).',
        fields: 'xyz',
        build: function (v) {
            return 'G1' + gcodeBuilderParam(v, 'x', 'X') + gcodeBuilderParam(v, 'y', 'Y') + gcodeBuilderParam(v, 'z', 'Z') + gcodeBuilderParam(v, 'f', 'F');
        }
    },
    G1J: {
        title: 'G1 - Joint Move',
        help: 'Move individual joints to angles in degrees. Fields start at the current angles. Leave a joint blank to leave it where it is.',
        fields: 'joints',
        build: function (v) {
            let line = 'G1';
            for (let i = 1; i <= getNumJoints(); i++) {
                line += gcodeBuilderParam(v, 'j' + i, 'J' + i + '=');
            }
            return line + gcodeBuilderParam(v, 'f', 'F');
        }
    },
    G1P: {
        title: 'G1 - Move to Stored Position',
        help: 'Moves to a position saved on the Stored Positions tab.',
        fields: 'position',
        build: function (v) {
            const p = (v.p || '').trim();
            if (p === '') return '';
            const pText = /^\d+$/.test(p) ? p : '"' + p.replace(/"/g, '') + '"';
            return 'G1 P' + pText + gcodeBuilderParam(v, 'f', 'F');
        }
    },
    G1O: {
        title: 'G1 - Tool Orientation',
        help: 'Points the tool’s Z axis along the vector (I, J, K) with spin R, turning in place at F deg/s. Later XYZ moves keep this orientation.',
        fields: [
            { id: 'i', label: 'I (X component)', type: 'number', value: '0' },
            { id: 'j', label: 'J (Y component)', type: 'number', value: '0' },
            { id: 'k', label: 'K (Z component)', type: 'number', value: '-1' },
            { id: 'r', label: 'R spin (deg)', type: 'number', value: '0' },
            { id: 'f', label: 'Speed F (deg/s)', type: 'number', placeholder: '90' }
        ],
        build: function (v) {
            return 'G1' + gcodeBuilderParam(v, 'i', 'I') + gcodeBuilderParam(v, 'j', 'J') + gcodeBuilderParam(v, 'k', 'K') + gcodeBuilderParam(v, 'r', 'R') + gcodeBuilderParam(v, 'f', 'F');
        }
    },
    M0: {
        title: 'M0 - Pause',
        help: 'Pauses the program for a time in milliseconds.',
        fields: [{ id: 'p', label: 'Delay P (ms)', type: 'number', value: '2000', min: 0, hint: 'Blank = 2000 ms' }],
        build: function (v) { return 'M0' + gcodeBuilderParam(v, 'p', 'P'); }
    },
    M10: { title: 'M10 - Gripper Open', build: function () { return 'M10'; } },
    M11: { title: 'M11 - Gripper Close', build: function () { return 'M11'; } },
    M12: {
        title: 'M12 - Gripper / End Tool Servo Angle',
        help: 'Sets the end tool servo to an angle.',
        fields: [{ id: 'p', label: 'Angle P (0-180°)', type: 'number', value: '90', min: 0, max: 180, required: true }],
        build: function (v) { return 'M12' + gcodeBuilderParam(v, 'p', 'P'); }
    },
    M62: { title: 'M62 - Vacuum On', build: function () { return 'M62'; } },
    M63: { title: 'M63 - Vacuum Off', build: function () { return 'M63'; } },
    M204: {
        title: 'M204 - Servo Acceleration',
        help: 'Acceleration 0-254 in units of 100 step/s². Leave Joint blank to set all joints.',
        fields: [
            { id: 'a', label: 'Acceleration A', type: 'number', value: '80', min: 0, max: 254, required: true },
            { id: 'j', label: 'Joint J (blank = all)', type: 'number', placeholder: '1-6', min: 1 }
        ],
        build: function (v) { return 'M204' + gcodeBuilderParam(v, 'j', 'J') + gcodeBuilderParam(v, 'a', 'A'); }
    },
    N: {
        title: 'N - Line Label',
        help: 'Labels this line so GOTO / IF can jump to it.',
        fields: [{ id: 'n', label: 'Label number', type: 'number', value: '100', min: 1, required: true }],
        build: function (v) { return 'N' + (v.n || '').trim(); }
    },
    GOTO: {
        title: 'GOTO - Jump to Label',
        help: 'Jumps to the line labelled N<number>. A GOTO back to an earlier label loops forever - use Stop to end it.',
        fields: [{ id: 'n', label: 'Label number', type: 'number', value: '100', min: 1, required: true }],
        build: function (v) { return 'GOTO ' + (v.n || '').trim(); }
    },
    IF: {
        title: 'IF - Conditional Jump',
        help: 'Jumps to the label only if the comparison is true, e.g. IF [#1 LT 3] GOTO 100.',
        fields: [
            { id: 'var', label: 'Variable #', type: 'number', value: '1', min: 1, required: true },
            { id: 'op', label: 'Compare', type: 'select', value: 'LT', options: [
                { value: 'EQ', label: 'EQ  (=)' }, { value: 'NE', label: 'NE  (≠)' },
                { value: 'GT', label: 'GT  (>)' }, { value: 'GE', label: 'GE  (≥)' },
                { value: 'LT', label: 'LT  (<)' }, { value: 'LE', label: 'LE  (≤)' }
            ] },
            { id: 'val', label: 'Value', type: 'text', value: '3', required: true, hint: 'Number or #variable', keyboard: 'numeric' },
            { id: 'n', label: 'GOTO label', type: 'number', value: '100', min: 1, required: true }
        ],
        build: function (v) {
            return 'IF [#' + (v.var || '').trim() + ' ' + v.op + ' ' + (v.val || '').trim() + '] GOTO ' + (v.n || '').trim();
        }
    },
    SET: {
        title: '# - Set Variable',
        help: 'Sets a numeric variable. The expression may use + - * / and other variables, e.g. #1 + 1.',
        fields: [
            { id: 'var', label: 'Variable #', type: 'number', value: '1', min: 1, required: true },
            { id: 'expr', label: 'Expression', type: 'text', value: '0', required: true, hint: 'e.g. 0, #1 + 1, [#2 * 2] / 3', wide: true }
        ],
        build: function (v) { return '#' + (v.var || '').trim() + ' = ' + (v.expr || '').trim(); }
    },
    M780: {
        title: 'M780 - Count Coloured Blocks',
        help: 'Logs how many blocks the camera sees. Optionally stores the count in a variable.',
        fields: [{ id: 'v', label: 'Store in variable # (optional)', type: 'number', placeholder: 'e.g. 1', min: 1 }],
        build: function (v) { return 'M780' + gcodeBuilderParam(v, 'v', 'V'); }
    },
    M781: {
        title: 'M781 - Block Position to Stored Slot',
        help: 'Saves a detected block’s position into a Stored Position slot so a later G1 P can move to it.',
        fields: [
            { id: 'p', label: 'Block index P', type: 'number', value: '0', min: 0, required: true },
            { id: 'l', label: 'Store in slot L (0-99)', type: 'number', value: '10', min: 0, max: 99, required: true },
            { id: 'z', label: 'Height Z (mm, optional)', type: 'number', placeholder: '0' }
        ],
        build: function (v) { return 'M781' + gcodeBuilderParam(v, 'p', 'P') + gcodeBuilderParam(v, 'l', 'L') + gcodeBuilderParam(v, 'z', 'Z'); }
    },
    COMMENT: {
        title: '; - Comment',
        help: 'A note for the reader. Comments are ignored when the program runs.',
        fields: [{ id: 'text', label: 'Comment', type: 'text', placeholder: 'e.g. Pick up block', required: true, wide: true, keyboard: 'full' }],
        build: function (v) { return '; ' + (v.text || '').trim(); }
    },
    M30: { title: 'M30 - Program End', build: function () { return 'M30'; } },
    M2: { title: 'M2 - Program End', build: function () { return 'M2'; } }
};

/**
 * Expands the shorthand field sets ('xyz', 'joints', 'position') into
 * concrete fields with live defaults from the arm.
 * @param {Object} def - Command definition
 * @returns {Array<Object>}
 */
function gcodeBuilderResolveFields(def) {
    if (!def.fields) return [];
    if (Array.isArray(def.fields)) return def.fields;

    if (def.fields === 'xyz') {
        const pos = gcodeBuilderCurrentXYZ();
        const val = function (axis) { return pos ? gcodeBuilderNum(pos[axis]) : ''; };
        return [
            { id: 'x', label: 'X (mm)', type: 'number', value: val('x') },
            { id: 'y', label: 'Y (mm)', type: 'number', value: val('y') },
            { id: 'z', label: 'Z (mm)', type: 'number', value: val('z') },
            { id: 'f', label: 'Feed F (mm/min)', type: 'number', value: '2400', hint: 'F2400 = 40 mm/s' }
        ];
    }

    if (def.fields === 'joints') {
        const angles = gcodeBuilderCurrentAngles();
        const fields = [];
        for (let i = 1; i <= getNumJoints(); i++) {
            fields.push({
                id: 'j' + i,
                label: 'J' + i + ' (deg)',
                type: 'number',
                value: angles ? gcodeBuilderNum(angles[i - 1]) : ''
            });
        }
        fields.push({ id: 'f', label: 'Speed F (deg/s)', type: 'number', value: '60' });
        return fields;
    }

    if (def.fields === 'position') {
        const options = gcodeBuilderPositionOptions();
        const pField = options.length
            ? { id: 'p', label: 'Stored position', type: 'select', value: options[0].value, options: options, wide: true }
            : { id: 'p', label: 'Position number (0-99) or "Name"', type: 'text', placeholder: 'No positions stored yet', required: true, wide: true, keyboard: 'full' };
        return [pField, { id: 'f', label: 'Speed F (deg/s)', type: 'number', value: '60' }];
    }

    return [];
}

let gcodeBuilderDialogResolve = null;

/**
 * Shows the parameter form for a command and resolves with the finished
 * line, or null if cancelled.
 * @param {Object} def - Command definition
 * @returns {Promise<string|null>}
 */
function showGCodeBuilderDialog(def) {
    const backdrop = document.getElementById('gcodeBuilderDialogBackdrop');
    const titleEl = document.getElementById('gcodeBuilderDialogTitle');
    const helpEl = document.getElementById('gcodeBuilderDialogHelp');
    const fieldsEl = document.getElementById('gcodeBuilderDialogFields');
    const previewEl = document.getElementById('gcodeBuilderDialogPreview');
    const okBtn = document.getElementById('gcodeBuilderDialogConfirm');
    const cancelBtn = document.getElementById('gcodeBuilderDialogCancel');
    if (!backdrop || !titleEl || !fieldsEl || !okBtn || !cancelBtn) {
        return Promise.resolve(null);
    }

    if (gcodeBuilderDialogResolve) {
        closeGCodeBuilderDialog(null);
    }

    const fields = gcodeBuilderResolveFields(def);
    titleEl.textContent = def.title;
    if (helpEl) {
        helpEl.textContent = def.help || '';
        helpEl.hidden = !def.help;
    }
    fieldsEl.innerHTML = '';

    const inputs = {};

    function currentValues() {
        const values = {};
        Object.keys(inputs).forEach(function (id) { values[id] = inputs[id].value; });
        return values;
    }

    function validate(values) {
        for (const field of fields) {
            const raw = (values[field.id] || '').trim();
            if (field.required && raw === '') {
                return field.label + ' is required';
            }
            if (raw === '' || field.type !== 'number') continue;
            const num = parseFloat(raw);
            if (isNaN(num)) return field.label + ' must be a number';
            if (typeof field.min === 'number' && num < field.min) return field.label + ' must be at least ' + field.min;
            if (typeof field.max === 'number' && num > field.max) return field.label + ' must be at most ' + field.max;
        }
        return null;
    }

    function refreshPreview() {
        const values = currentValues();
        const error = validate(values);
        const line = error ? '' : def.build(values);
        if (previewEl) {
            previewEl.textContent = error ? error : (line || '(nothing to add)');
            previewEl.style.color = error ? '#c0392b' : '';
        }
        okBtn.disabled = !!error || !line;
    }

    fields.forEach(function (field) {
        const wrap = document.createElement('div');
        wrap.className = 'gcode-builder-field' + (field.wide ? ' gcode-builder-field-wide' : '');

        const label = document.createElement('label');
        label.textContent = field.label;
        label.htmlFor = 'gcodeBuilderField_' + field.id;
        wrap.appendChild(label);

        let input;
        if (field.type === 'select') {
            input = document.createElement('select');
            (field.options || []).forEach(function (opt) {
                const o = document.createElement('option');
                o.value = opt.value;
                o.textContent = opt.label;
                input.appendChild(o);
            });
            input.value = field.value || '';
        } else {
            // Always a text input: a number input blanks partial values like
            // "-" and cannot hold "#1". data-kbd picks the kiosk keypad.
            input = document.createElement('input');
            input.type = 'text';
            input.dataset.kbd = field.keyboard || (field.type === 'number' ? 'numeric' : 'full');
            input.autocomplete = 'off';
            input.value = field.value !== undefined ? String(field.value) : '';
            if (field.placeholder) input.placeholder = field.placeholder;
        }
        input.id = 'gcodeBuilderField_' + field.id;
        input.addEventListener('input', refreshPreview);
        input.addEventListener('change', refreshPreview);
        input.addEventListener('keydown', function (e) {
            if (e.key === 'Enter' && input.tagName !== 'SELECT') {
                e.preventDefault();
                okBtn.click();
            }
        });
        inputs[field.id] = input;
        wrap.appendChild(input);

        if (field.hint) {
            const hint = document.createElement('div');
            hint.className = 'gcode-builder-field-hint';
            hint.textContent = field.hint;
            wrap.appendChild(hint);
        }
        fieldsEl.appendChild(wrap);
    });

    okBtn.onclick = function () {
        const values = currentValues();
        if (validate(values)) return;
        closeGCodeBuilderDialog(def.build(values));
    };
    cancelBtn.onclick = function () { closeGCodeBuilderDialog(null); };
    backdrop.onclick = function (e) {
        if (e.target === backdrop) closeGCodeBuilderDialog(null);
    };

    refreshPreview();
    backdrop.hidden = false;

    setTimeout(function () {
        const first = fields.length ? inputs[fields[0].id] : okBtn;
        if (first) {
            first.focus();
            if (first.select) first.select();
        }
    }, 30);

    return new Promise(function (resolve) { gcodeBuilderDialogResolve = resolve; });
}

/**
 * Hides the builder form and settles its promise.
 * @param {string|null} result
 */
function closeGCodeBuilderDialog(result) {
    const backdrop = document.getElementById('gcodeBuilderDialogBackdrop');
    if (backdrop) backdrop.hidden = true;
    const resolve = gcodeBuilderDialogResolve;
    gcodeBuilderDialogResolve = null;
    if (resolve) resolve(result);
}

/**
 * Command button handler (the pendant's OnButtonClick for the G CODE
 * panel): ask for parameters if the command has any, then AddToLine.
 * @param {string} key - Key into GCODE_BUILDER_COMMANDS
 */
async function gcodeBuilderCommand(key) {
    const def = GCODE_BUILDER_COMMANDS[key];
    if (!def) return;

    if (gcodeProcessor.isRunning) {
        showAppMessage('Stop the program before editing it');
        return;
    }

    let line;
    if (def.fields) {
        line = await showGCodeBuilderDialog(def);
        if (line === null || line === '') return;
    } else {
        line = def.build({});
    }
    gcodeBuilderAddToLine(line);
}

document.addEventListener('keydown', function (e) {
    if (e.key === 'Escape' && gcodeBuilderDialogResolve) {
        closeGCodeBuilderDialog(null);
    }
});

// ===== Section info popovers =====
// Most cards open with a heading followed by an italic paragraph explaining
// what the section does. That text is useful once and then takes up room,
// so at startup each such paragraph is lifted out of the page into an (i)
// button on its heading. Hovering the button shows the text; tapping it
// pins the text open until the next tap, Escape or a click elsewhere.
// Only paragraphs that sit directly after an h2/h3/h4 and carry no ids are
// moved; hints under inputs and dynamic status lines stay where they are.

let infoPopoverEl = null;
let infoPopoverPinnedBtn = null;
let infoPopoverHideTimer = null;

/**
 * Positions the shared popover under (or above) a button.
 * @param {HTMLElement} btn
 */
function positionInfoPopover(btn) {
    const pop = infoPopoverEl;
    const margin = 12;
    const vw = window.innerWidth;
    const vh = window.innerHeight;
    const rect = btn.getBoundingClientRect();

    pop.style.maxWidth = Math.min(520, vw - margin * 2) + 'px';
    pop.style.left = '0px';
    pop.style.top = '0px';
    const popRect = pop.getBoundingClientRect();

    let left = rect.left;
    left = Math.max(margin, Math.min(left, vw - margin - popRect.width));

    let top = rect.bottom + 8;
    let above = false;
    if (top + popRect.height > vh - margin && rect.top - 8 - popRect.height >= margin) {
        top = rect.top - 8 - popRect.height;
        above = true;
    }
    top = Math.max(margin, Math.min(top, vh - margin - popRect.height));

    pop.style.left = Math.round(left) + 'px';
    pop.style.top = Math.round(top) + 'px';
    pop.classList.toggle('info-popover-above', above);
}

/**
 * Shows the popover for a button.
 * @param {HTMLElement} btn
 * @param {boolean} pin - True when opened by a tap/click
 */
function showInfoPopover(btn, pin) {
    if (!infoPopoverEl) return;
    clearTimeout(infoPopoverHideTimer);

    if (infoPopoverPinnedBtn && infoPopoverPinnedBtn !== btn) {
        infoPopoverPinnedBtn.classList.remove('info-btn-active');
        infoPopoverPinnedBtn.setAttribute('aria-expanded', 'false');
    }

    infoPopoverEl.innerHTML = btn.dataset.infoHtml || '';
    infoPopoverEl.hidden = false;
    positionInfoPopover(btn);

    document.querySelectorAll('.info-btn.info-btn-active').forEach(function (b) {
        if (b !== btn) {
            b.classList.remove('info-btn-active');
            b.setAttribute('aria-expanded', 'false');
        }
    });
    btn.classList.add('info-btn-active');
    btn.setAttribute('aria-expanded', 'true');
    infoPopoverPinnedBtn = pin ? btn : null;
    infoPopoverEl.classList.toggle('info-popover-pinned', !!pin);
}

/**
 * Hides the popover and clears any pinned state.
 */
function hideInfoPopover() {
    clearTimeout(infoPopoverHideTimer);
    if (!infoPopoverEl || infoPopoverEl.hidden) {
        infoPopoverPinnedBtn = null;
        return;
    }
    infoPopoverEl.hidden = true;
    infoPopoverEl.classList.remove('info-popover-pinned');
    document.querySelectorAll('.info-btn.info-btn-active').forEach(function (b) {
        b.classList.remove('info-btn-active');
        b.setAttribute('aria-expanded', 'false');
    });
    infoPopoverPinnedBtn = null;
}

/**
 * Hides a hover-opened popover after a short grace period so the pointer
 * can travel from the button into the popover text.
 */
function scheduleInfoPopoverHide() {
    if (infoPopoverPinnedBtn) return;
    clearTimeout(infoPopoverHideTimer);
    infoPopoverHideTimer = setTimeout(hideInfoPopover, 180);
}

/**
 * Gives every heading-plus-explanation pair under `root` an (i) button.
 * Safe to call again after new content is rendered (e.g. the Kinematics
 * step cards): titles that already have a button are skipped.
 * @param {ParentNode} [root] - Defaults to the whole document
 */
function decorateInfoTitles(root) {
    const scope = root || document;
    const canHover = window.matchMedia && window.matchMedia('(hover: hover)').matches;

    // A paragraph with its own id is dynamic status text and stays put;
    // ids on children (e.g. a link) are fine.
    const isInfoParagraph = function (el) {
        return el && el.tagName === 'P' && el.classList.contains('info-text') && !el.id;
    };

    // Collect first, then modify: removing a paragraph changes which element
    // the next one sits after. A title can also carry its text in a
    // data-info attribute, for cards that never had a paragraph.
    const groups = [];
    scope.querySelectorAll('h2, h3, h4, .pendant2-card-title, .pendant2-jog-label').forEach(function (heading) {
        if (heading.querySelector('.info-btn')) return;
        const paragraphs = [];
        let next = heading.nextElementSibling;
        while (isInfoParagraph(next)) {
            paragraphs.push(next);
            next = next.nextElementSibling;
        }
        const extra = (heading.dataset.info || '').trim();
        const hasText = paragraphs.some(function (p) { return p.textContent.trim(); });
        if (hasText || extra) {
            groups.push({ heading: heading, paragraphs: paragraphs, extra: extra });
        }
    });

    groups.forEach(function (group) {
        const heading = group.heading;
        // Titles that also hold controls (e.g. the tool card's status and
        // Re-check button) keep their name in a leading span.
        const first = heading.firstElementChild;
        const label = ((first && first.tagName === 'SPAN') ? first.textContent : heading.textContent).trim();

        const btn = document.createElement('button');
        btn.type = 'button';
        btn.className = 'info-btn';
        btn.textContent = 'i';
        btn.title = 'About this section';
        btn.setAttribute('aria-label', 'About ' + label);
        btn.setAttribute('aria-haspopup', 'true');
        btn.setAttribute('aria-expanded', 'false');
        const parts = group.paragraphs
            .filter(function (p) { return p.textContent.trim(); })
            .map(function (p) { return '<p>' + p.innerHTML + '</p>'; });
        if (group.extra) {
            parts.push('<p>' + group.extra + '</p>');
        }
        btn.dataset.infoHtml = parts.join('');

        heading.appendChild(btn);
        group.paragraphs.forEach(function (p) { p.remove(); });

        btn.addEventListener('click', function (e) {
            e.preventDefault();
            e.stopPropagation();
            if (infoPopoverPinnedBtn === btn) {
                hideInfoPopover();
            } else {
                showInfoPopover(btn, true);
            }
        });
        if (canHover) {
            btn.addEventListener('mouseenter', function () {
                if (!infoPopoverPinnedBtn) showInfoPopover(btn, false);
            });
            btn.addEventListener('mouseleave', scheduleInfoPopoverHide);
        }
    });
}

/**
 * Creates the shared popover, wires its global listeners and decorates the
 * static page. Called once at startup.
 */
function initializeInfoPopovers() {
    if (infoPopoverEl) return;

    infoPopoverEl = document.createElement('div');
    infoPopoverEl.className = 'info-popover';
    infoPopoverEl.setAttribute('role', 'tooltip');
    infoPopoverEl.hidden = true;
    document.body.appendChild(infoPopoverEl);

    decorateInfoTitles(document);

    infoPopoverEl.addEventListener('mouseenter', function () {
        clearTimeout(infoPopoverHideTimer);
    });
    infoPopoverEl.addEventListener('mouseleave', scheduleInfoPopoverHide);
    infoPopoverEl.addEventListener('click', function (e) {
        e.stopPropagation();
    });

    document.addEventListener('click', function () {
        if (infoPopoverPinnedBtn) hideInfoPopover();
    });
    document.addEventListener('keydown', function (e) {
        if (e.key === 'Escape') hideInfoPopover();
    });
    // Anything that moves the button out from under the popover closes it
    window.addEventListener('scroll', hideInfoPopover, true);
    window.addEventListener('resize', hideInfoPopover);
    document.querySelectorAll('.tab-button').forEach(function (tab) {
        tab.addEventListener('click', hideInfoPopover);
    });
}

// ===== Tab icons =====
// Puts the icon from tabIcons.js in front of each sidebar tab's label and
// tags the button with its colour group. On narrow screens the stylesheet
// hides the label and shows the icon alone, so the title attribute keeps
// the name available as a tooltip.

/**
 * Adds icon and group colour to every .tab-button that has a data-tab.
 */
function decorateTabButtons() {
    if (typeof TAB_ICONS === 'undefined' || typeof tabIconSvg !== 'function') return;
    document.querySelectorAll('.tab-button[data-tab]').forEach(function (btn) {
        const id = btn.getAttribute('data-tab');
        const icon = TAB_ICONS[id];
        if (!icon || btn.querySelector('.tab-icon')) return;

        const label = btn.textContent.trim();
        btn.textContent = '';

        const iconEl = document.createElement('span');
        iconEl.className = 'tab-icon';
        iconEl.setAttribute('aria-hidden', 'true');
        iconEl.innerHTML = tabIconSvg(id, { size: 20 });

        const labelEl = document.createElement('span');
        labelEl.className = 'tab-label';
        labelEl.textContent = label;

        btn.appendChild(iconEl);
        btn.appendChild(labelEl);
        btn.dataset.group = icon.group;
        btn.title = label;
        const group = TAB_GROUPS[icon.group];
        if (group) {
            btn.style.setProperty('--tab-colour', group.colour);
        }
    });
}

// ===== User type and visibility =====
// The Connection tab lets a teacher say who is using the app. Picking a user
// type ticks a sensible set of app tabs and curriculum modules; any box can
// then be changed by hand (the type becomes "Custom"). Hidden tabs disappear
// from the sidebar and hidden modules disappear from the curriculum index
// (Curriculum/worksheet.js reads the same localStorage key and listens for
// changes). Everything is shown by default.

const VISIBILITY_STORAGE_KEY = 'robotArmVisibility';

// Curriculum modules, in index order. Keys match the page file names.
const CURRICULUM_MODULES = [
    { id: 'module-01', title: 'Introduction & Safety', group: 'Foundation' },
    { id: 'module-02', title: 'Mechanical Fundamentals', group: 'Foundation' },
    { id: 'module-03', title: 'Electrical & Electronic Systems', group: 'Foundation' },
    { id: 'module-04', title: 'Software & HMI', group: 'Foundation' },
    { id: 'module-05', title: 'Statics, Forces & Load Analysis', group: 'Intermediate' },
    { id: 'module-06', title: 'Industrial Context & Basic Automation', group: 'Intermediate' },
    { id: 'module-07', title: 'Forward Kinematics & Coordinate Systems', group: 'Intermediate' },
    { id: 'module-08', title: 'Advanced Control & Communication', group: 'Intermediate' },
    { id: 'module-09', title: 'Software Architecture & Advanced Programming', group: 'Intermediate' },
    { id: 'module-10', title: 'Machine Vision & Vision-Guided Picking', group: 'Intermediate' },
    { id: 'module-11', title: 'Data Logging & Diagnostics', group: 'Intermediate' },
    { id: 'module-12', title: 'Mechatronic System Integration', group: 'Advanced' },
    { id: 'module-13', title: 'Automation Cell Design', group: 'Advanced' },
    { id: 'module-14', title: 'Safety Standards & Design for Safety', group: 'Advanced' },
    { id: 'module-15', title: 'Maintenance & Calibration', group: 'Advanced' },
    { id: 'module-16', title: 'Project Planning & Management', group: 'Project' },
    { id: 'module-17', title: 'Technical Documentation', group: 'Project' },
    { id: 'module-18', title: 'Evaluation, Reflection & Communication', group: 'Project' }
];

// Sidebar tabs in display order. 'connection' can never be hidden; 'settings'
// is already hidden by the app and is not offered.
const VISIBILITY_TABS = ['connection', 'pendant', 'pendant-ui', 'gamepad', 'gcode', 'rapid', 'blockly',
    'visualization', 'kinematics', 'positions', 'calibration', 'deadzones', 'camera', 'curriculum'];

// User types: which tabs and modules are shown. Anything not listed is hidden.
const USER_TYPE_PRESETS = {
    all: {
        label: 'Everything (default)',
        description: 'All tabs and all 18 modules.',
        tabs: VISIBILITY_TABS,
        modules: CURRICULUM_MODULES.map(m => m.id)
    },
    ks3: {
        label: 'Key Stage 3 (ages 11-14)',
        description: 'Drive the arm by hand, program it with blocks, see it in 3D. Foundation modules only.',
        tabs: ['connection', 'pendant', 'pendant-ui', 'gamepad', 'blockly', 'visualization', 'positions', 'camera', 'curriculum'],
        modules: ['module-01', 'module-02', 'module-04', 'module-06']
    },
    level2: {
        label: 'GCSE / BTEC Level 2 (ages 14-16)',
        description: 'Adds G-code and dead zones. Foundation and core intermediate modules, without kinematics.',
        tabs: ['connection', 'pendant', 'pendant-ui', 'gamepad', 'gcode', 'blockly', 'visualization',
            'positions', 'deadzones', 'camera', 'curriculum'],
        modules: ['module-01', 'module-02', 'module-03', 'module-04', 'module-05', 'module-06', 'module-10']
    },
    level3: {
        label: 'BTEC Level 3 National (ages 16-18)',
        description: 'All programming tabs. Level 3 modules; the Level 4/5 systems modules and servo calibration are hidden.',
        tabs: ['connection', 'pendant', 'pendant-ui', 'gamepad', 'gcode', 'rapid', 'blockly', 'visualization', 'kinematics',
            'positions', 'deadzones', 'camera', 'curriculum'],
        modules: ['module-01', 'module-02', 'module-03', 'module-04', 'module-05', 'module-06', 'module-07',
            'module-10', 'module-15', 'module-16', 'module-17', 'module-18']
    },
    level45: {
        label: 'BTEC Level 4/5 Higher National',
        description: 'Everything, including servo calibration and the systems-level modules.',
        tabs: VISIBILITY_TABS,
        modules: CURRICULUM_MODULES.map(m => m.id)
    },
    technician: {
        label: 'Technician / maintenance',
        description: 'Manual control, calibration, diagnostics and the maintenance documentation.',
        tabs: ['connection', 'pendant', 'pendant-ui', 'gamepad', 'visualization', 'kinematics', 'positions',
            'calibration', 'deadzones', 'camera', 'curriculum'],
        modules: ['module-01', 'module-11', 'module-15', 'module-17']
    }
};

// The Pi touchscreen kiosk starts as Key Stage 3. Applied once per kiosk
// profile (flag below), so it also replaces a type saved before this
// default existed, but a teacher's later choice is kept.
const KIOSK_DEFAULT_USER_TYPE = 'ks3';
const KIOSK_DEFAULT_APPLIED_KEY = 'robotArmVisibilityKioskDefault';

/**
 * Settings object for a user-type preset.
 * @param {string} key - Key of USER_TYPE_PRESETS
 * @returns {{userType: string, hiddenTabs: string[], hiddenModules: string[]}|null}
 */
function visibilitySettingsForPreset(key) {
    const preset = USER_TYPE_PRESETS[key];
    if (!preset) return null;
    return {
        userType: key,
        hiddenTabs: VISIBILITY_TABS.filter(id => preset.tabs.indexOf(id) < 0),
        hiddenModules: CURRICULUM_MODULES.map(m => m.id).filter(id => preset.modules.indexOf(id) < 0)
    };
}

/**
 * On the kiosk (?kiosk=1), saves the Key Stage 3 preset the first time
 * this profile runs a version with the default.
 */
function applyKioskDefaultUserType() {
    if (window.location.search.indexOf('kiosk=1') < 0) return;
    try {
        if (localStorage.getItem(KIOSK_DEFAULT_APPLIED_KEY) === KIOSK_DEFAULT_USER_TYPE) return;
        const s = visibilitySettingsForPreset(KIOSK_DEFAULT_USER_TYPE);
        if (!s) return;
        localStorage.setItem(VISIBILITY_STORAGE_KEY, JSON.stringify(s));
        localStorage.setItem(KIOSK_DEFAULT_APPLIED_KEY, KIOSK_DEFAULT_USER_TYPE);
    } catch (e) {
        // Storage blocked - the panel falls back to showing everything
    }
}

/**
 * Reads the saved visibility settings, or the show-everything default.
 * @returns {{userType: string, hiddenTabs: string[], hiddenModules: string[]}}
 */
function loadVisibilitySettings() {
    try {
        const saved = JSON.parse(localStorage.getItem(VISIBILITY_STORAGE_KEY) || 'null');
        if (saved && Array.isArray(saved.hiddenTabs) && Array.isArray(saved.hiddenModules)) {
            return { userType: saved.userType || 'custom', hiddenTabs: saved.hiddenTabs, hiddenModules: saved.hiddenModules };
        }
    } catch (e) {
        // Fall through to the default
    }
    return { userType: 'all', hiddenTabs: [], hiddenModules: [] };
}

/**
 * Saves the settings and applies them to the sidebar. The curriculum iframe
 * picks the change up through the storage event.
 * @param {{userType: string, hiddenTabs: string[], hiddenModules: string[]}} settings
 */
function saveVisibilitySettings(settings) {
    try {
        localStorage.setItem(VISIBILITY_STORAGE_KEY, JSON.stringify(settings));
    } catch (e) {
        console.warn('Could not save visibility settings:', e);
    }
    applyTabVisibility(settings);
    // Same-document iframes do not always get the storage event in Electron -
    // nudge the curriculum index directly as well.
    try {
        const frame = document.getElementById('curriculum-iframe');
        if (frame && frame.contentWindow && typeof frame.contentWindow.applyCurriculumVisibility === 'function') {
            frame.contentWindow.applyCurriculumVisibility();
        }
    } catch (e) {
        // Cross-origin or not loaded
    }
}

/**
 * Shows or hides sidebar tabs. If the active tab is hidden, Connection opens.
 * @param {{hiddenTabs: string[]}} settings
 */
function applyTabVisibility(settings) {
    const hidden = new Set(settings.hiddenTabs || []);
    hidden.delete('connection');
    let activeHidden = false;
    document.querySelectorAll('.tab-button[data-tab]').forEach(function (btn) {
        const id = btn.getAttribute('data-tab');
        if (id === 'settings') return; // managed separately
        const hide = hidden.has(id);
        btn.classList.toggle('tab-hidden-by-user', hide);
        if (hide && btn.classList.contains('active')) activeHidden = true;
    });
    if (activeHidden) {
        const connection = document.querySelector('.tab-button[data-tab="connection"]');
        if (connection) connection.click();
    }
}

/**
 * Builds the user-type selector and the two checkbox lists on the
 * Connection tab, then applies the saved settings.
 */
function initializeVisibilityPanel() {
    const typeSelect = document.getElementById('userTypeSelect');
    const tabsList = document.getElementById('visibilityTabsList');
    const modulesList = document.getElementById('visibilityModulesList');
    const descEl = document.getElementById('userTypeDescription');
    if (!typeSelect || !tabsList || !modulesList) return;

    applyKioskDefaultUserType();
    const settings = loadVisibilitySettings();

    // User types
    typeSelect.innerHTML = '';
    Object.keys(USER_TYPE_PRESETS).forEach(function (key) {
        const opt = document.createElement('option');
        opt.value = key;
        opt.textContent = USER_TYPE_PRESETS[key].label;
        typeSelect.appendChild(opt);
    });
    const customOpt = document.createElement('option');
    customOpt.value = 'custom';
    customOpt.textContent = 'Custom (boxes changed by hand)';
    typeSelect.appendChild(customOpt);

    // Tab checkboxes, with the sidebar icons
    tabsList.innerHTML = '';
    VISIBILITY_TABS.forEach(function (id) {
        const icon = (typeof TAB_ICONS !== 'undefined') ? TAB_ICONS[id] : null;
        const label = icon ? icon.label : id;
        const group = (icon && typeof TAB_GROUPS !== 'undefined') ? TAB_GROUPS[icon.group] : null;
        const row = document.createElement('label');
        row.className = 'visibility-row';
        if (group) row.style.setProperty('--tab-colour', group.colour);
        row.innerHTML =
            '<input type="checkbox" data-visibility-tab="' + id + '"' + (id === 'connection' ? ' checked disabled' : '') + '>' +
            '<span class="tab-icon" aria-hidden="true">' + (typeof tabIconSvg === 'function' ? tabIconSvg(id, { size: 18 }) : '') + '</span>' +
            '<span class="visibility-label">' + label + (id === 'connection' ? ' <small>(always shown)</small>' : '') + '</span>';
        tabsList.appendChild(row);
    });

    // Module checkboxes, grouped like the curriculum index
    modulesList.innerHTML = '';
    let lastGroup = null;
    CURRICULUM_MODULES.forEach(function (m, i) {
        if (m.group !== lastGroup) {
            const h = document.createElement('div');
            h.className = 'visibility-group';
            h.textContent = m.group + ' modules';
            modulesList.appendChild(h);
            lastGroup = m.group;
        }
        const row = document.createElement('label');
        row.className = 'visibility-row';
        row.innerHTML =
            '<input type="checkbox" data-visibility-module="' + m.id + '">' +
            '<span class="visibility-num">' + String(i + 1).padStart(2, '0') + '</span>' +
            '<span class="visibility-label">' + m.title.replace(/&/g, '&amp;') + '</span>';
        modulesList.appendChild(row);
    });

    function readBoxes() {
        const hiddenTabs = [];
        tabsList.querySelectorAll('input[data-visibility-tab]').forEach(function (cb) {
            if (!cb.checked && !cb.disabled) hiddenTabs.push(cb.dataset.visibilityTab);
        });
        const hiddenModules = [];
        modulesList.querySelectorAll('input[data-visibility-module]').forEach(function (cb) {
            if (!cb.checked) hiddenModules.push(cb.dataset.visibilityModule);
        });
        return { hiddenTabs: hiddenTabs, hiddenModules: hiddenModules };
    }

    function writeBoxes(s) {
        const hiddenTabs = new Set(s.hiddenTabs);
        const hiddenModules = new Set(s.hiddenModules);
        tabsList.querySelectorAll('input[data-visibility-tab]').forEach(function (cb) {
            if (!cb.disabled) cb.checked = !hiddenTabs.has(cb.dataset.visibilityTab);
        });
        modulesList.querySelectorAll('input[data-visibility-module]').forEach(function (cb) {
            cb.checked = !hiddenModules.has(cb.dataset.visibilityModule);
        });
        typeSelect.value = s.userType;
        if (descEl) {
            const preset = USER_TYPE_PRESETS[s.userType];
            descEl.textContent = preset ? preset.description : 'Tick boxes chosen by hand.';
        }
    }

    typeSelect.addEventListener('change', function () {
        const s = visibilitySettingsForPreset(typeSelect.value);
        if (!s) return;
        writeBoxes(s);
        saveVisibilitySettings(s);
    });

    function onBoxChange() {
        const boxes = readBoxes();
        // Keep the preset name if the boxes still match it exactly
        let matched = 'custom';
        Object.keys(USER_TYPE_PRESETS).forEach(function (key) {
            const p = USER_TYPE_PRESETS[key];
            const tabsMatch = VISIBILITY_TABS.every(id => (p.tabs.indexOf(id) >= 0) === (boxes.hiddenTabs.indexOf(id) < 0));
            const modsMatch = CURRICULUM_MODULES.every(m => (p.modules.indexOf(m.id) >= 0) === (boxes.hiddenModules.indexOf(m.id) < 0));
            if (tabsMatch && modsMatch && matched === 'custom') matched = key;
        });
        const s = { userType: matched, hiddenTabs: boxes.hiddenTabs, hiddenModules: boxes.hiddenModules };
        writeBoxes(s);
        saveVisibilitySettings(s);
    }
    tabsList.addEventListener('change', onBoxChange);
    modulesList.addEventListener('change', onBoxChange);

    const showAllBtn = document.getElementById('visibilityShowAllButton');
    if (showAllBtn) {
        showAllBtn.addEventListener('click', function () {
            typeSelect.value = 'all';
            typeSelect.dispatchEvent(new Event('change'));
        });
    }

    writeBoxes(settings);
    applyTabVisibility(settings);
}
