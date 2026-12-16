/**
 * Robot Arm ST3215 Servo Communication Module
 * 
 * This module provides a simple interface to communicate with ST3215 serial bus
 * servo motors. Each servo is identified by a unique ID (1-6).
 * 
 * The ST3215 servos communicate over serial (UART) at 1Mbps by default.
 * This module acts as the master controller on a Raspberry Pi.
 * 
 * Usage:
 *   const RobotArm = require('./robotArmST3215');
 *   const servo1 = new RobotArm.ServoController(1, '/dev/ttyUSB0', 1);
 *   await servo1.open();
 *   await servo1.moveToAngle(90.0);
 */

const { SerialPort } = require('serialport');

// Debug flag - set to true to enable verbose debug messages
const DEBUG = false;

// ST3215 Protocol Constants (from Python library)
const PKT_HEADER_0 = 0;
const PKT_HEADER_1 = 1;
const PKT_ID = 2;
const PKT_LENGTH = 3;
const PKT_INSTRUCTION = 4;
const PKT_ERROR = 4;
const PKT_PARAMETER0 = 5;

// Protocol Instructions
const INST_PING = 1;
const INST_READ = 2;
const INST_WRITE = 3;
const INST_SYNC_READ = 0x82;

// Broadcast address (no servo responds; each ID in SYNC_READ list replies in turn)
const BROADCAST_ID = 0xFE;

// Communication Results
const COMM_SUCCESS = 0;
const COMM_RX_TIMEOUT = -6;
const COMM_RX_CORRUPT = -7;

// Register Addresses (from values.py)
const STS_TORQUE_ENABLE = 40;
const STS_ACC = 41;
const STS_GOAL_POSITION_L = 42;
const STS_GOAL_POSITION_H = 43;
const STS_GOAL_SPEED_L = 46;
const STS_GOAL_SPEED_H = 47;
const STS_PRESENT_POSITION_L = 56;
const STS_PRESENT_POSITION_H = 57;
const STS_PRESENT_SPEED_L = 58;
const STS_PRESENT_SPEED_H = 59;
const STS_PRESENT_LOAD_L = 60;
const STS_PRESENT_VOLTAGE = 62;
const STS_PRESENT_TEMPERATURE = 63;
const STS_MOVING = 66;

// EEPROM register addresses (STS3215, addr 0x00–0x27).
// Writing requires unlocking at STS_EEPROM_LOCK first.
const STS_EEPROM_LOCK       = 0x37;  // 0 = unlocked, 1 = locked (default locked)
const STS_P_COEF            = 0x15;  // Position proportional gain  (byte, default 32)
const STS_D_COEF            = 0x16;  // Position derivative gain    (byte, default 32)
const STS_I_COEF            = 0x17;  // Position integral gain      (byte, default  0)
const STS_MIN_STARTUP_FORCE = 0x18;  // Minimum startup force       (byte, default 16)
const STS_PROT_TORQUE       = 0x22;  // Torque applied after an overload trip (%, byte, default 20)
const STS_PROT_TIME         = 0x23;  // Time overload must persist before tripping (ms, byte, default 200)
const STS_OVERLOAD_TORQUE   = 0x24;  // Load% threshold that counts as a stall/overload (byte, default 80)
const STS_MIN_ANGLE_LIMIT   = 0x09;  // Min position limit, raw steps (word, default 0)
const STS_MAX_ANGLE_LIMIT   = 0x0B;  // Max position limit, raw steps (word, default 4095)
const STS_TORQUE_LIMIT_L    = 0x30;  // Torque limit in RAM, 0-1000 = 0-100% (word). Set from Max torque at power-up
const STS_MAX_TORQUE_LIMIT  = 0x10;  // Max torque output, 0-1000 = 0-100% (word, default 1000)

// Position limits
const MIN_POSITION = 0;
const MAX_POSITION = 4095;
const MAX_SPEED = 3400;

// Default baud rate for ST3215
const DEFAULT_BAUDRATE = 1000000;

// Angle to steps conversion constants
// Mapping: 0° = 2048 steps (center), -90° = 1024 steps, +90° = 3072 steps
const CENTER_POSITION = 2048;  // Center position in steps (0 degrees)
const STEPS_PER_DEGREE = 2048 / 180;  // Steps per degree (11.377...)
const MIN_ANGLE = -180;  // Minimum angle in degrees
const MAX_ANGLE = 180;   // Maximum angle in degrees

// ESP32 end-tool constants (ST3215-compatible node on same bus)
const END_TOOL_ID = 64;
// End tool writes need more retries with longer delays because Joint 1 bus noise
// can corrupt the ACK response. The servo does NOT need to be re-enabled between
// retries; the ESP32 sends its ACK before applying the servo, so retrying is safe.
const BUS_WRITE_MAX_ATTEMPTS_END_TOOL = 5;
const BUS_WRITE_RETRY_DELAY_END_TOOL_MS = 150;

// At 1 Mbps the full UART round-trip for a 27-byte read is ~400 µs.
// Response wire time is <1 ms; 50 ms gives ample jitter margin while keeping
// a failing poll under 105 ms (50 + 5 gap + 50 retry), so 6 bad reads can't
// block the watchdog heartbeat past the ~1 s servo self-disable threshold.
const BUS_READ_TIMEOUT_MS = 50;
const BUS_READ_TIMEOUT_END_TOOL_MS = 150;
const BUS_WRITE_RETRY_DELAY_MS = 30;
// Four attempts (worst case ~410 ms) so a lost ACK on an arm servo does not
// fail the move and abort a running program. Move/speed writes are
// idempotent, so re-sending after a missed ACK is safe. Keep the total well
// under the ~1 s servo torque watchdog: an immediate command sends one
// heartbeat then holds the bus for its whole duration (servoWorker.js).
// Longer outages are covered by the client-side retry in
// robotArmClient.moveJoint(), which pauses with the bus released.
const BUS_WRITE_MAX_ATTEMPTS = 4;

// serialport's write() callback normally fires in well under 1 ms at 1 Mbps
// for our packet sizes. If the underlying driver ever stalls and that
// callback never fires, sendPacket() has no other timeout guarding it — the
// read/write response timeouts below only start counting once sendPacket()
// has already resolved. This bounds that specific failure mode so a stuck
// serial write can't hang the caller (and, transitively, the whole bus tick
// loop) forever.
const SERIAL_WRITE_CALLBACK_TIMEOUT_MS = 300;
// Write acks arrive in 1–15 ms normally; when lost they never arrive.
// 80 ms is ample margin for Pi scheduling jitter while keeping two failed
// write attempts under 200 ms so a slow joint (4 or 5) cannot hold the bus
// long enough to trigger the ~1 s watchdog on all other joints during homing.
const BUS_WRITE_TIMEOUT_MS = 80;

// ST3215 status bits in the response packet error byte (register 0x41 style flags)
const SERVO_ERR_VOLTAGE = 1;
const SERVO_ERR_SENSOR = 2;
const SERVO_ERR_TEMPERATURE = 4;
const SERVO_ERR_CURRENT = 8;
const SERVO_ERR_OVERLOAD = 32;

/**
 * Bus / servo fault with extra fields for the server and UI.
 */
class BusCommunicationError extends Error {
    constructor(message, details) {
        super(message);
        this.name = 'BusCommunicationError';
        this.commResult = details.commResult !== undefined ? details.commResult : null;
        this.servoErrorByte = details.servoErrorByte !== undefined ? details.servoErrorByte : null;
        this.isOverload = !!details.isOverload;
        this.isRetryable = !!details.isRetryable;
    }
}

/**
 * Describe ST3215 error byte from a response packet.
 * @param {number} errorByte
 * @returns {string}
 */
function describeServoErrorByte(errorByte) {
    const parts = [];

    if (errorByte & SERVO_ERR_VOLTAGE) {
        parts.push('voltage');
    }
    if (errorByte & SERVO_ERR_SENSOR) {
        parts.push('sensor');
    }
    if (errorByte & SERVO_ERR_TEMPERATURE) {
        parts.push('temperature');
    }
    if (errorByte & SERVO_ERR_CURRENT) {
        parts.push('current');
    }
    if (errorByte & SERVO_ERR_OVERLOAD) {
        parts.push('overload');
    }

    if (parts.length === 0) {
        return 'servo status 0x' + errorByte.toString(16);
    }

    return parts.join(', ');
}

/**
 * Build a clear Error from a parsed bus response or a plain message.
 * @param {Object|string} source
 * @returns {BusCommunicationError|Error}
 */
function busErrorFromResponse(source) {
    if (typeof source === 'string') {
        return new BusCommunicationError(source, {
            commResult: null,
            servoErrorByte: null,
            isOverload: false,
            isRetryable: source.indexOf('timeout') >= 0
        });
    }

    const commResult = source.commResult;
    const servoErrorByte = source.error;

    if (commResult === COMM_RX_TIMEOUT) {
        return new BusCommunicationError('No reply from device (timeout)', {
            commResult: commResult,
            servoErrorByte: null,
            isOverload: false,
            isRetryable: true
        });
    }

    if (servoErrorByte && servoErrorByte !== 0) {
        const detail = describeServoErrorByte(servoErrorByte);
        const isOverload = (servoErrorByte & SERVO_ERR_OVERLOAD) !== 0;
        const isCurrent = (servoErrorByte & SERVO_ERR_CURRENT) !== 0;

        return new BusCommunicationError('Servo fault: ' + detail, {
            commResult: commResult,
            servoErrorByte: servoErrorByte,
            isOverload: isOverload,
            isRetryable: isOverload || isCurrent
        });
    }

    if (commResult === COMM_RX_CORRUPT) {
        return new BusCommunicationError('Invalid or corrupted reply from device', {
            commResult: commResult,
            servoErrorByte: servoErrorByte,
            isOverload: false,
            isRetryable: true
        });
    }

    return new BusCommunicationError('Communication error: ' + commResult, {
        commResult: commResult,
        servoErrorByte: servoErrorByte,
        isOverload: false,
        isRetryable: true
    });
}

/**
 * @param {Error} error
 * @returns {boolean}
 */
function isRetryableBusError(error) {
    if (!error) {
        return false;
    }

    if (error.isRetryable) {
        return true;
    }

    const message = error.message || '';

    return message.indexOf('timeout') >= 0
        || message.indexOf('corrupt') >= 0
        || message.indexOf('Communication error') >= 0;
}

/**
 * Index of the first packet header (FF FF followed by an ID that is not FF) in
 * buf, or of a trailing FF FF still waiting for its ID byte; -1 if none.
 * @param {Buffer} buf
 * @returns {number}
 */
function findPacketHeader(buf) {
    for (let i = 0; i < buf.length - 1; i++) {
        if (buf[i] !== 0xFF || buf[i + 1] !== 0xFF) continue;
        if (i + 2 >= buf.length) return i;          // need the ID byte
        if (buf[i + 2] !== 0xFF) return i;          // FF FF FF: the header starts one later
    }
    return -1;
}

/**
 * Decode a sign-magnitude register value (the ST3215 puts the direction in a
 * high bit rather than using two's complement).
 * @param {number} raw - 16-bit register value
 * @param {number} signBit - bit number of the direction flag (15 for position/speed, 10 for load)
 * @returns {number}
 */
function decodeSignMagnitude(raw, signBit) {
    const mask = 1 << signBit;
    return (raw & mask) ? -(raw & (mask - 1)) : (raw & (mask - 1));
}

/**
 * Reject on the next event-loop turn so await is already waiting (avoids unhandledRejection).
 * @param {Function} reject
 * @param {Error} error
 */
function deferPromiseReject(reject, error) {
    queueMicrotask(function () {
        reject(error);
    });
}

// Identity and status registers
const TOOL_PROTOCOL_VERSION = 0x00;
const TOOL_FIRMWARE_MAJOR = 0x01;
const TOOL_FIRMWARE_MINOR = 0x02;
const TOOL_TYPE_ID = 0x03;
const TOOL_STATUS_FLAGS = 0x04;
const TOOL_CONFIG_FLAGS = 0x05;
const WATCHDOG_TIMEOUT_L = 0x06;

// PWM and current registers (byte addresses — see End Tool API ESP32/REGISTER_MAP.md)
const PWM1_DUTY = 5;
const PWM2_DUTY = 6;
const PWM_CONTROL = 7;
const PWM1_CURRENT_MA_L = 11;
const PWM2_CURRENT_MA_L = 13;
const SERVO_CURRENT_MA_L = 15;

// ADC telemetry registers
const ADC0_RAW_L = 17;
const ADC1_RAW_L = 19;
const ADC0_MV_L = 21;
const ADC1_MV_L = 23;

// Hobby servo registers
const SERVO_ENABLE = 0x30;
const SERVO_POSITION_8BIT = 0x31;
const SERVO_ANGLE_DEG = 0x32;
// Slew rate for the hobby servo output: 8-bit position steps per ~10 ms
// firmware tick, 0 = jump straight to the target. Firmware minor >= 3.
const SERVO_SLEW_RATE = 0x39;
// Servo current limit in mA (16-bit LE, 0 = none): a slewed move stops and
// holds as soon as the servo supply current reaches it. Firmware minor >= 3.
const SERVO_CURRENT_LIMIT_L = 0x3A;
// Slew status: 0 = at target/idle, 1 = slewing, 2 = stopped by current limit.
const SERVO_SLEW_STATUS = 0x3C;
const SERVO_CURRENT_POSITION_8BIT = 0x37;
const SERVO_CURRENT_ANGLE = 0x38;

// Control and diagnostics registers
const DEVICE_RESET_CMD = 0x40;
const FAULT_CLEAR_CMD = 0x41;
const UPTIME_SEC_L = 0x42;
const LAST_ERROR_CODE = 0x44;

// Tool write command magic values
const RESET_MAGIC_VALUE = 0xA5;
const CLEAR_FAULTS_MAGIC_VALUE = 0x5A;

/**
 * ServoController class - controls one ST3215 servo motor
 * 
 * Each servo has a unique ID. This class handles all communication
 * with that servo over the serial bus.
 */
class ServoController {
    /**
     * Creates a new servo controller
     * 
     * @param {number} servoId - The servo ID (1-6) - just for logging
     * @param {string|SerialPort} serialPortPathOrInstance - Serial port path or shared SerialPort instance
     * @param {number} servoIdNumber - ST3215 servo ID number (1-6, or 0-252)
     * @param {number} baudRate - Serial baud rate (default: 1000000)
     */
    constructor(servoId, serialPortPathOrInstance, servoIdNumber, baudRate = DEFAULT_BAUDRATE) {
        this.servoId = servoId;  // For logging (1-6)
        this.servoIdNumber = servoIdNumber;  // Actual ST3215 ID (1-6)
        this.baudRate = baudRate;
        
        // Check if we received a SerialPort instance or a path string
        if (serialPortPathOrInstance && typeof serialPortPathOrInstance.write === 'function') {
            // It's a SerialPort instance - use it directly
            this.serialPort = serialPortPathOrInstance;
            this.serialPortPath = null;
            this.isOpen = true;  // Assume it's already open
            this.ownsPort = false;  // We don't own this port
        } else {
            // It's a path string - we'll create our own port
            this.serialPortPath = serialPortPathOrInstance;
            this.serialPort = null;
            this.isOpen = false;
            this.ownsPort = true;  // We own this port
        }
        
        this.pendingResponse = null;
        this.responseResolve = null;
        this.responseReject = null;
        this.responseTimeout = null;
        this.currentSpeed = 1500; // Default speed, will be updated when setSpeed is called
        this.rxDrainUntilMs = 0;   // discard all RX bytes until this timestamp (post-timeout drain)
        // Trainee zero trim (raw steps): a software-only shift of this joint's
        // 0°, set from the Calibration page's student zero-calibration panel.
        // Never written to the servo, so resetting it to 0 always restores the
        // real (EEPROM) calibration. See servoWorker.js "Trainee zero trims".
        this.zeroTrimSteps = 0;
        // +1 normally. -1 for a servo mounted facing the other way, such as
        // the second motor on a two-motor joint: the same joint angle then
        // means turning the opposite way from the centre.
        this.direction = 1;
    }

    /**
     * Sets which way this servo turns for a positive joint angle.
     * @param {number} direction - 1 (normal) or -1 (mirrored mounting)
     */
    setDirection(direction) {
        this.direction = direction < 0 ? -1 : 1;
    }

    /**
     * Sets the trainee zero trim - the raw step offset this joint treats as 0°,
     * relative to the factory centre (2048). Applied in angleToSteps() and
     * stepsToAngle() only; servo EEPROM is untouched.
     * @param {number} trimSteps - Offset in raw steps (0 = no trim)
     */
    setZeroTrimSteps(trimSteps) {
        this.zeroTrimSteps = Math.round(trimSteps) || 0;
    }

    /**
     * Cancel any in-flight read/write wait (timeouts, buffers, callbacks).
     * @private
     */
    clearPendingBusTransaction(drainMs = 0) {
        if (this.responseTimeout) {
            clearTimeout(this.responseTimeout);
            this.responseTimeout = null;
        }
        this.responseResolve = null;
        this.responseReject = null;
        this.pendingResponse = null;
        if (drainMs > 0) {
            this.rxDrainUntilMs = Date.now() + drainMs;
        }
    }

    /**
     * Opens the serial port connection
     * Call this before using any other functions
     * If a shared SerialPort instance was provided, this does nothing
     */
    async open() {
        // If we're using a shared port, it's already open
        // Don't set up data handler here - it's handled by server.js
        if (!this.ownsPort && this.serialPort) {
            return;
        }
        
        // We own the port, so open it
        try {
            // Create serial port with ST3215 default settings
            this.serialPort = new SerialPort({
                path: this.serialPortPath,
                baudRate: this.baudRate,
                dataBits: 8,
                parity: 'none',
                stopBits: 1,
                autoOpen: false
            });

            // Handle incoming data
            this.serialPort.on('data', (data) => {
                this.handleIncomingData(data);
            });

            // Handle errors
            this.serialPort.on('error', (error) => {
                console.error(`Servo ${this.servoId}: Serial port error:`, error.message);
            });

            // Open the port
            return new Promise((resolve, reject) => {
                this.serialPort.open((error) => {
                    if (error) {
                        console.error(`Servo ${this.servoId}: Failed to open serial port:`, error.message);
                        reject(error);
                    } else {
                        this.isOpen = true;
                        console.log(`Servo ${this.servoId}: Serial port opened successfully (ST3215 ID: ${this.servoIdNumber})`);
                        resolve();
                    }
                });
            });
        } catch (error) {
            console.error(`Servo ${this.servoId}: Failed to open serial port:`, error.message);
            throw error;
        }
    }

    /**
     * Closes the serial port connection
     * Call this when you're done using the controller
     * If using a shared port, this does nothing (don't close shared ports)
     */
    async close() {
        // Don't close shared ports - only close ports we own
        if (!this.ownsPort) {
            return;
        }
        
        if (this.serialPort && this.isOpen) {
            return new Promise((resolve, reject) => {
                this.serialPort.close((error) => {
                    if (error) {
                        reject(error);
                    } else {
                        this.isOpen = false;
                        console.log(`Servo ${this.servoId}: Serial port closed`);
                        resolve();
                    }
                });
            });
        }
    }

    /**
     * Advances pendingResponse past a just-parsed packet, copying the
     * leftover tail into a fresh small Buffer rather than slicing it.
     *
     * Buffer.concat() below allocates its result from Node's shared 8KB
     * buffer pool whenever the combined size is small (every packet here
     * is, well under MAX_BUFFER_SIZE) — Buffer.prototype.slice() does NOT
     * copy, it returns a view into that SAME pool slab. With 6 joints
     * polling at high frequency, holding onto even a few leftover bytes
     * via slice() after every parsed packet pins the entire 8KB slab per
     * reference, which measurably leaked tens of MB/hour in practice.
     * Buffer.from(buffer) copies, dropping the pool reference immediately.
     * @private
     */
    consumeParsedPacket(packetLen) {
        const remaining = this.pendingResponse.length - packetLen;
        this.pendingResponse = remaining > 0
            ? Buffer.from(this.pendingResponse.subarray(packetLen))
            : null;
    }

    /**
     * Handle incoming serial data
     * @private
     */
    handleIncomingData(data) {
        // Fix 3: discard all bytes for a short window after a timeout to flush stale bus data
        if (Date.now() < this.rxDrainUntilMs) {
            return;
        }

        const hasPendingResponse = !!this.responseResolve;

        if (!hasPendingResponse) {
            return;
        }
        
        // Accumulate data if we have pending response
        // Limit buffer size to prevent memory buildup (max 256 bytes should be enough for any packet)
        const MAX_BUFFER_SIZE = 256;
        if (this.pendingResponse) {
            const newSize = this.pendingResponse.length + data.length;
            if (newSize > MAX_BUFFER_SIZE) {
                // Buffer too large - likely corrupted or wrong packet, clear it
                console.warn(`Servo ${this.servoId}: Buffer too large (${newSize} bytes), clearing`);
                this.pendingResponse = null;
                if (this.responseReject) {
                    this.responseReject(new Error('Response buffer overflow'));
                } else {
                    this.clearPendingBusTransaction();
                }
                return;
            }
            this.pendingResponse = Buffer.concat([this.pendingResponse, data]);
        } else {
            this.pendingResponse = data;
        }
        
        // Parse one or more complete packets (shared bus may deliver other IDs first)
        while (this.pendingResponse && this.pendingResponse.length >= 6) {
            // Resync on the header. A stray byte before a reply (a glitch on the
            // half-duplex line turnaround, or the tail of a packet whose start
            // was dropped) used to stall the parser for the rest of the
            // transaction, so a perfectly good reply behind it timed out and the
            // joint's status went stale. Drop everything before the first
            // FF FF <id != FF> and parse from there.
            const headerAt = findPacketHeader(this.pendingResponse);
            if (headerAt < 0) {
                // No header yet; keep a trailing 0xFF in case it is the first header byte
                const last = this.pendingResponse[this.pendingResponse.length - 1];
                this.pendingResponse = last === 0xFF ? Buffer.from([0xFF]) : null;
                break;
            }
            if (headerAt > 0) {
                this.consumeParsedPacket(headerAt);
                continue;
            }

            const result = this.parseResponsePacket(this.pendingResponse);

            if (!result.complete) {
                if (result.error === 'Checksum mismatch' || result.error === 'Bad length') {
                    // A false header (FF FF inside other data) or a corrupted
                    // packet: skip one byte and look for the next header.
                    if (DEBUG) console.log(`[DEBUG Servo ${this.servoId}] Packet parse error: ${result.error}, resyncing`);
                    this.consumeParsedPacket(1);
                    continue;
                }
                break;
            }

            const packetLen = result.packetByteLength || (result.responseLength + 4);
            if (this.pendingResponse.length < packetLen) {
                break;
            }

            if (result.id === this.servoIdNumber) {
                if (this.responseResolve) {
                    if (this.responseTimeout) {
                        clearTimeout(this.responseTimeout);
                        this.responseTimeout = null;
                    }

                    const deliver = this.responseResolve;
                    this.consumeParsedPacket(packetLen);
                    deliver(result);
                } else if (DEBUG) {
                    console.log(`[DEBUG Servo ${this.servoId}] Late reply ignored (no pending command)`);
                    this.consumeParsedPacket(packetLen);
                }
                return;
            }

            // Another device on the bus — remove its packet and keep waiting for ours
            this.consumeParsedPacket(packetLen);
        }
    }

    /**
     * Parse response packet from servo
     * @private
     */
    parseResponsePacket(buffer) {
        // Minimum packet size: Header(2) + ID(1) + Length(1) + Error(1) + Checksum(1) = 6 bytes
        if (buffer.length < 6) {
            return { complete: false };
        }

        // Check header bytes (0xFF 0xFF)
        if (buffer[0] !== 0xFF || buffer[1] !== 0xFF) {
            // Try to find header in the buffer (packet might start later)
            const headerIndex = buffer.indexOf(0xFF);
            if (headerIndex >= 0 && headerIndex < buffer.length - 1 && buffer[headerIndex + 1] === 0xFF) {
                // Found header at different position - this shouldn't happen but handle it
                return { complete: false, error: 'Header at wrong position' };
            }
            return { complete: false, error: 'Invalid header' };
        }

        const id = buffer[PKT_ID];
        const length = buffer[PKT_LENGTH];
        // Every reply carries at least the error byte and the checksum
        if (length < 2) {
            return { complete: false, error: 'Bad length' };
        }
        // According to ST3215 protocol (from Python code):
        // wait_length = rxpacket[PKT_LENGTH] + PKT_LENGTH + 1
        // PKT_LENGTH = 3 (the index of the length field)
        // So: expectedLength = length + 3 + 1 = length + 4
        // This means: Header(2) + ID(1) + Length(1) + [Data of 'length' bytes] + Checksum(1)
        // Where Data = Error(1) + Parameters
        const expectedLength = length + 4; // Header(2) + ID(1) + Length(1) + Data(length) + Checksum(1)

        // Check if we have enough data
        if (buffer.length < expectedLength) {
            return { complete: false };
        }

        // Verify checksum
        // Checksum is calculated from ID to the byte before checksum
        let checksum = 0;
        for (let i = PKT_ID; i < expectedLength - 1; i++) {
            checksum += buffer[i];
        }
        checksum = (~checksum) & 0xFF;

        if (checksum !== buffer[expectedLength - 1]) {
            if (DEBUG) {
                console.log(`[DEBUG Servo ${this.servoId}] Checksum mismatch: calculated=0x${checksum.toString(16)}, received=0x${buffer[expectedLength - 1].toString(16)}`);
                // For debugging, let's see what we calculated
            const calcBytes = [];
            for (let i = PKT_ID; i < expectedLength - 1; i++) {
                calcBytes.push('0x' + buffer[i].toString(16));
            }
                console.log(`[DEBUG Servo ${this.servoId}] Checksum bytes: ${calcBytes.join(' ')}`);
            }
            return { complete: false, error: 'Checksum mismatch' };
        }

        // Extract data
        // Error byte is at PKT_ERROR (which is same as PKT_INSTRUCTION = 4)
        // The length field in response packets includes: Error(1) + Parameters + Checksum(1)
        // So Parameters = length - 2 (excluding Error and Checksum)
        // Parameters start at PKT_PARAMETER0 (5) and are (length - 2) bytes long
        const error = buffer[PKT_ERROR];
        // Calculate how many parameter bytes we have
        // length includes Error(1) + Parameters + Checksum(1), so Parameters = length - 2
        const parameterLength = length - 2;
        // Extract parameters (data bytes) - these come after the Error byte
        // For write responses, parameterLength = 0 (no data returned, just Error + Checksum)
        // For read responses, parameterLength = number of bytes requested
        let parameters;
        if (parameterLength > 0) {
            // We have data bytes to extract
            const endIndex = PKT_PARAMETER0 + parameterLength;
            if (endIndex <= buffer.length) {
                // Buffer.from() copies rather than viewing buffer's backing
                // store — this result is returned all the way up through
                // every servo read (readQuickStatus() runs on every poll,
                // for every joint) and ends up held in jointStatusCache, so
                // a pool-pinning slice() here was a much bigger contributor
                // to the Buffer pool leak than the pendingResponse slices.
                parameters = Buffer.from(buffer.subarray(PKT_PARAMETER0, endIndex));
            } else {
                // Not enough data in buffer - this shouldn't happen if packet is complete
                if (DEBUG) console.log(`[DEBUG Servo ${this.servoId}] Buffer too short: need ${endIndex} bytes but have ${buffer.length}, length=${length}, parameterLength=${parameterLength}`);
                parameters = Buffer.alloc(0);
            }
        } else {
            // No data bytes (write response with just Error + Checksum)
            parameters = Buffer.alloc(0);
        }

        return {
            complete: true,
            id: id,
            error: error,
            parameters: parameters,
            commResult: error === 0 ? COMM_SUCCESS : COMM_RX_CORRUPT,
            responseLength: length,  // Length field from packet (distinguishes write vs read)
            packetByteLength: expectedLength  // Total bytes consumed from the RX buffer
        };
    }

    /**
     * Send a packet to the servo
     * @private
     */
    async sendPacket(instruction, parameters = []) {
        if (!this.isOpen) {
            throw new Error(`Servo ${this.servoId}: Serial port is not open. Call open() first.`);
        }

        // Build packet: Header(2) + ID(1) + Length(1) + Instruction(1) + Parameters + Checksum(1)
        const length = 2 + parameters.length; // Instruction + Parameters + Checksum
        const packet = Buffer.alloc(4 + length);
        
        packet[PKT_HEADER_0] = 0xFF;
        packet[PKT_HEADER_1] = 0xFF;
        packet[PKT_ID] = this.servoIdNumber;
        packet[PKT_LENGTH] = length;
        packet[PKT_INSTRUCTION] = instruction;
        
        // Add parameters
        for (let i = 0; i < parameters.length; i++) {
            packet[PKT_PARAMETER0 + i] = parameters[i];
        }
        
        // Calculate checksum
        let checksum = 0;
        for (let i = PKT_ID; i < PKT_PARAMETER0 + parameters.length; i++) {
            checksum += packet[i];
        }
        checksum = (~checksum) & 0xFF;
        packet[PKT_PARAMETER0 + parameters.length] = checksum;

        // Debug: log full packet for write commands
        if (instruction === INST_WRITE) {
            const packetHex = Array.from(packet).map(b => '0x' + b.toString(16).padStart(2,'0')).join(' ');
            if (DEBUG) {
                console.log(`[DEBUG Servo ${this.servoId}] Full write packet (${packet.length} bytes): ${packetHex}`);
                console.log(`[DEBUG Servo ${this.servoId}] Packet structure: Header=[${packet[0]},${packet[1]}], ID=${packet[2]}, Length=${packet[3]}, Inst=${packet[4]}, Params=[${Array.from(packet.slice(5, 5+parameters.length)).map(b => '0x' + b.toString(16).padStart(2,'0')).join(', ')}], Checksum=0x${packet[packet.length-1].toString(16).padStart(2,'0')}`);
            }
        }

        // Write packet to serial port
        // If using shared port, we need to check if there's a write queue
        const writeFn = () => {
            return new Promise((resolve, reject) => {
                let settled = false;
                const timer = setTimeout(() => {
                    if (settled) return;
                    settled = true;
                    reject(new Error(`Serial write callback did not fire within ${SERIAL_WRITE_CALLBACK_TIMEOUT_MS}ms`));
                }, SERIAL_WRITE_CALLBACK_TIMEOUT_MS);

                this.serialPort.write(packet, (error) => {
                    if (settled) return;
                    settled = true;
                    clearTimeout(timer);
                    if (error) {
                        if (DEBUG) console.error(`[DEBUG Servo ${this.servoId}] Write error:`, error);
                        reject(error);
                    } else {
                        // Short wait to ensure the packet has been handed off to the driver.
                        // 1 ms at 1 Mbps is plenty for our packet sizes.
                        setTimeout(resolve, 1);
                    }
                });
            });
        };
        
        // Check if we're using a shared port (has writeQueue function)
        // For now, we'll always queue writes to ensure serialization
        // This will be set up by the server.js when using shared ports
        if (this.serialPort._writeQueue) {
            return this.serialPort._writeQueue(writeFn);
        } else {
            // Not using shared port, write directly
            return writeFn();
        }
    }

    /**
     * Read data from servo (send read instruction and wait for response)
     * @private
     */
    async readData(address, length) {
        // Prepare read parameters: address (1 byte) + length (1 byte)
        // This matches the ST3215 Python library:
        //   txpacket[PKT_PARAMETER0 + 0] = address
        //   txpacket[PKT_PARAMETER0 + 1] = length
        const parameters = [
            address & 0xFF,          // Address (single byte)
            length & 0xFF            // Number of bytes to read
        ];

        this.clearPendingBusTransaction();
        // Clear any post-timeout drain — this is a fresh request and we must
        // accept the response, including one that arrives quickly on a retry.
        this.rxDrainUntilMs = 0;

        let settled = false;

        const readPromise = new Promise((resolve, reject) => {
            const finishReject = (error) => {
                if (settled) {
                    return;
                }
                settled = true;
                this.clearPendingBusTransaction();
                deferPromiseReject(reject, error);
            };

            const finishResolve = (data) => {
                if (settled) {
                    return;
                }
                settled = true;
                this.clearPendingBusTransaction();
                resolve(data);
            };

            this.responseReject = finishReject;
            this.responseResolve = (result) => {
                if (settled) {
                    return;
                }

                // Only a reply of the length we asked for answers this read. Anything
                // else from this ID is a late reply to an earlier request (a write
                // ack, or a read that timed out under Pi scheduling jitter); taking
                // it here mixed old or differently-addressed data into the status.
                // The end tool is exempt: its firmware is a separate code base.
                if (this.servoIdNumber !== END_TOOL_ID) {
                    const got = result.parameters ? result.parameters.length : 0;
                    if (got !== length) {
                        if (DEBUG) console.log(`[DEBUG Servo ${this.servoId}] Ignoring ${got}-byte reply while waiting for a ${length}-byte read`);
                        return;
                    }
                }

                if (result.commResult !== COMM_SUCCESS || result.error !== 0) {
                    finishReject(busErrorFromResponse(result));
                } else if (!result.parameters) {
                    if (DEBUG) console.error(`[DEBUG Servo ${this.servoId}] No parameters in read response, result:`, result);
                    finishReject(new Error('No data in read response'));
                } else {
                    const data = Buffer.isBuffer(result.parameters) ? result.parameters : Buffer.from(result.parameters);
                    if (data.length === 0) {
                        if (result.responseLength === 2) {
                            // Write ack for another transaction — keep waiting for the read reply
                            return;
                        }
                        if (DEBUG) console.error(`[DEBUG Servo ${this.servoId}] Read response has no data, responseLength=${result.responseLength}`);
                        finishReject(new Error('Empty read response data'));
                        return;
                    }
                    finishResolve(data);
                }
            };

            const readTimeoutMs = this.servoIdNumber === END_TOOL_ID
                ? BUS_READ_TIMEOUT_END_TOOL_MS
                : BUS_READ_TIMEOUT_MS;

            this.responseTimeout = setTimeout(() => {
                this.rxDrainUntilMs = Date.now() + 10;
                finishReject(new Error('Read timeout'));
            }, readTimeoutMs);
        });

        try {
            await this.sendPacket(INST_READ, parameters);
            return await readPromise;
        } catch (error) {
            this.clearPendingBusTransaction();
            throw error;
        }
    }

    /**
     * Write data to servo
     * @private
     */
    async writeData(address, data, allowRetry = true) {
        // Prepare write parameters: address (1 byte) + data bytes
        // Python: txpacket[PKT_PARAMETER0] = address (single byte)
        //         txpacket[PKT_PARAMETER0 + 1: PKT_PARAMETER0 + 1 + length] = data
        const parameters = [
            address & 0xFF,           // Address (single byte)
            ...data                    // Data bytes follow immediately after address
        ];
        
        // Debug: log the full packet structure
        if (DEBUG) console.log(`[DEBUG Servo ${this.servoId}] writeData: address=0x${(address & 0xFF).toString(16).padStart(2,'0')}, data=[${data.map(b => '0x' + b.toString(16).padStart(2,'0')).join(', ')}], parameters=[${parameters.map(b => '0x' + b.toString(16).padStart(2,'0')).join(', ')}]`);

        let settled = false;
        let attempt = 0;
        const isEndTool = this.servoIdNumber === END_TOOL_ID;
        const maxAttempts = isEndTool ? BUS_WRITE_MAX_ATTEMPTS_END_TOOL : BUS_WRITE_MAX_ATTEMPTS;
        const retryDelayMs = isEndTool ? BUS_WRITE_RETRY_DELAY_END_TOOL_MS : BUS_WRITE_RETRY_DELAY_MS;

        while (attempt < maxAttempts) {
            attempt = attempt + 1;
            settled = false;
            this.clearPendingBusTransaction();

            const writePromise = new Promise((resolve, reject) => {
                const finishReject = (error) => {
                    if (settled) {
                        return;
                    }
                    settled = true;
                    this.clearPendingBusTransaction();
                    deferPromiseReject(reject, error);
                };

                const finishResolve = (result) => {
                    if (settled) {
                        return;
                    }
                    settled = true;
                    this.clearPendingBusTransaction();
                    resolve(result);
                };

                this.responseReject = finishReject;
                this.responseResolve = (result) => {
                    if (settled) {
                        return;
                    }

                    // A write is acknowledged by a reply with no data. A late read
                    // reply from this servo is not an ack: accepting it could report
                    // a write as delivered when the servo never got it.
                    if (!isEndTool && result.parameters && result.parameters.length > 0) {
                        if (DEBUG) console.log(`[DEBUG Servo ${this.servoId}] Ignoring a ${result.parameters.length}-byte read reply while waiting for a write ack`);
                        return;
                    }

                    if (result.commResult !== COMM_SUCCESS || result.error !== 0) {
                        finishReject(busErrorFromResponse(result));
                    } else {
                        finishResolve(result);
                    }
                };

                const writeTimeoutMs = isEndTool ? 1000 : BUS_WRITE_TIMEOUT_MS;
                this.responseTimeout = setTimeout(() => {
                    this.rxDrainUntilMs = Date.now() + 10;
                    if (DEBUG) {
                        console.log(`[DEBUG Servo ${this.servoId}] Write timeout - no response received`);
                    }
                    finishReject(busErrorFromResponse('Write timeout'));
                }, writeTimeoutMs);
            });

            try {
                await this.sendPacket(INST_WRITE, parameters);

                if (isEndTool) {
                    await new Promise(resolve => setTimeout(resolve, 20));
                }

                await writePromise;
                return true;
            } catch (writeError) {
                this.clearPendingBusTransaction();

                const canRetry = allowRetry
                    && attempt < maxAttempts
                    && isRetryableBusError(writeError);

                if (canRetry) {
                    console.warn(
                        `Servo ${this.servoId}: Bus write failed (${writeError.message}), retrying (${attempt}/${maxAttempts})...`
                    );
                    await new Promise(resolve => setTimeout(resolve, retryDelayMs));
                    continue;
                }

                throw writeError;
            }
        }

        return false;
    }

    /**
     * Helper: Convert 16-bit value to low/high bytes (little-endian)
     * @private
     */
    stsLobyte(value) {
        return value & 0xFF;
    }

    stsHibyte(value) {
        return (value >> 8) & 0xFF;
    }

    /**
     * Helper: Convert two bytes to 16-bit value (little-endian)
     * @private
     */
    makeWord(low, high) {
        return (low & 0xFF) | ((high & 0xFF) << 8);
    }

    /**
     * Ping the servo to check if it's responding
     * @returns {boolean} True if servo responds
     */
    async ping() {
        try {
            // Clear any pending response
            this.pendingResponse = null;
            if (this.responseTimeout) {
                clearTimeout(this.responseTimeout);
                this.responseTimeout = null;
            }
            this.responseResolve = null;
            this.responseReject = null;

            // Set up response handler BEFORE sending packet to avoid race condition
            const pingPromise = new Promise((resolve) => {
                // handleIncomingData() calls responseReject on an RX buffer
                // overflow (junk on the bus, e.g. a device booting). Without it
                // the overflow path cancelled our timeout and this promise
                // never settled, hanging servo init (and the server) forever.
                this.responseReject = () => {
                    this.clearPendingBusTransaction(10);
                    resolve(false);
                };
                this.responseResolve = (result) => {
                    this.responseReject = null;
                    if (this.responseTimeout) {
                        clearTimeout(this.responseTimeout);
                        this.responseTimeout = null;
                    }
                    
                    // For ping, we just need to check if we got a response with the correct ID
                    // The error byte should be 0, and the ID should match
                    const success = result.id === this.servoIdNumber && result.error === 0;
                    this.responseResolve = null;
                    this.pendingResponse = null;
                    resolve(success);
                };
                
                this.responseTimeout = setTimeout(() => {
                    if (DEBUG) console.log(`[DEBUG Servo ${this.servoId}] Ping timeout - no response received`);
                    this.rxDrainUntilMs = Date.now() + 10;
                    this.responseResolve = null;
                    this.responseReject = null;
                    this.pendingResponse = null;
                    resolve(false);
                }, 200);
            });
            
            // Now send ping packet
            await this.sendPacket(INST_PING, []);
            
            // Wait for response
            return await pingPromise;
        } catch (error) {
            console.error(`Servo ${this.servoId}: Ping failed:`, error.message);
            this.responseResolve = null;
            this.pendingResponse = null;
            if (this.responseTimeout) {
                clearTimeout(this.responseTimeout);
                this.responseTimeout = null;
            }
            return false;
        }
    }

    /**
     * Check if this device is currently responsive on the bus.
     * Simple wrapper around ping() for readability in higher-level logic.
     * @returns {boolean} True if responsive
     */
    async isResponsive() {
        return await this.ping();
    }

    /**
     * Try to reinitialize this device after a communication issue.
     * For ST3215 servos this means: ping, then enable torque.
     * For other compatible nodes, subclasses can override as needed.
     * @returns {boolean} True if successfully reinitialized
     */
    async reinitialize() {
        const alive = await this.ping();
        if (!alive) {
            return false;
        }
        try {
            await this.startServo();
            return true;
        } catch (error) {
            return false;
        }
    }

    /**
     * Enable torque (start servo)
     * @returns {boolean} True if successful
     */
    async startServo() {
        try {
            await this.writeData(STS_TORQUE_ENABLE, [1]);
            if (DEBUG) console.log(`Servo ${this.servoId}: Torque enabled`);
            return true;
        } catch (error) {
            console.error(`Servo ${this.servoId}: Failed to enable torque:`, error.message);
            return false;
        }
    }

    /**
     * Send TORQUE_ENABLE=1 without waiting for the servo's ack.
     * The ST3215 bus watchdog only resets on write packets (not reads), so status
     * polls alone do not prevent self-disable after ~1 s of write inactivity.
     * Calling this periodically keeps the watchdog satisfied.  The servo's ack
     * arrives and is silently discarded by handleIncomingData (responseResolve=null).
     */
    async sendTorqueEnableFireAndForget() {
        await this.sendPacket(INST_WRITE, [STS_TORQUE_ENABLE & 0xFF, 1]);
    }

    /**
     * Disable torque (stop servo)
     * @returns {boolean} True if successful
     */
    async stopServo() {
        try {
            await this.writeData(STS_TORQUE_ENABLE, [0]);
            if (DEBUG) console.log(`Servo ${this.servoId}: Torque disabled`);
            return true;
        } catch (error) {
            this.logServoCommandError('disable torque', error);
            return false;
        }
    }

    /**
     * Set servo acceleration
     * @param {number} acc - Acceleration value (0-254, unit: 100 step/s²)
     */
    async setAcceleration(acc) {
        if (acc < 0) acc = 0;
        if (acc > 254) acc = 254;
        
        try {
            await this.writeData(STS_ACC, [acc]);
            if (DEBUG) console.log(`Servo ${this.servoId}: Acceleration set to ${acc} (${acc * 100} step/s²)`);
        } catch (error) {
            console.error(`Servo ${this.servoId}: Failed to set acceleration:`, error.message);
            throw error;
        }
    }

    /**
     * Set servo speed
     * @param {number} speed - Speed value (0-3400 step/s)
     */
    async setSpeed(speed) {
        if (speed < 0) speed = 0;
        if (speed > MAX_SPEED) speed = MAX_SPEED;
        
        try {
            // ST3215 expects bytes in [low_byte, high_byte] order (little-endian, matching Python library)
            const data = [
                this.stsLobyte(speed),  // Low byte first (matches Python)
                this.stsHibyte(speed)   // High byte second (matches Python)
            ];
            // Update before writing: if the ack is lost the servo almost certainly
            // received the command, so tracking should reflect the intended speed.
            this.currentSpeed = speed;
            await this.writeData(STS_GOAL_SPEED_L, data);
            if (DEBUG) console.log(`Servo ${this.servoId}: Speed set to ${speed} step/s`);
        } catch (error) {
            this.logServoCommandError('set speed', error);
            throw error;
        }
    }

    /**
     * Log a failed servo command without dumping a full stack trace for expected bus faults.
     * @param {string} action
     * @param {Error} error
     */
    logServoCommandError(action, error) {
        let line = `Servo ${this.servoId}: Failed to ${action}: ${error.message}`;

        if (error.isOverload) {
            line = line + ' (joint may be stalled or over-torqued — reduce load or move away from limit)';
        }

        console.warn(line);
    }

    /**
     * Convert angle in degrees to step position
     * 
     * Mapping:
     *   - 0 degrees = 2048 steps (center)
     *   - -90 degrees = 1024 steps
     *   - +90 degrees = 3072 steps
     * 
     * @param {number} angleDegrees - Angle in degrees (-90 to +90)
     * @returns {number} Step position (1024 to 3072)
     */
    angleToSteps(angleDegrees) {
        // Clamp angle to valid range
        if (angleDegrees < MIN_ANGLE) angleDegrees = MIN_ANGLE;
        if (angleDegrees > MAX_ANGLE) angleDegrees = MAX_ANGLE;
        
        // Convert: steps = center + trim + direction * (angle * steps_per_degree)
        const steps = Math.round(CENTER_POSITION + this.zeroTrimSteps + this.direction * angleDegrees * STEPS_PER_DEGREE);
        
        // Clamp to valid step range (should be 1024-3072, but add safety check)
        if (steps < MIN_POSITION) return MIN_POSITION;
        if (steps > MAX_POSITION) return MAX_POSITION;
        
        return steps;
    }

    /**
     * Convert step position to angle in degrees
     * 
     * Inverse of angleToSteps:
     *   - 2048 steps = 0 degrees (center)
     *   - 1024 steps = -90 degrees
     *   - 3072 steps = +90 degrees
     * 
     * @param {number} steps - Step position (1024 to 3072)
     * @returns {number} Angle in degrees (-90 to +90)
     */
    stepsToAngle(steps) {
        // Clamp steps to valid range
        if (steps < MIN_POSITION) steps = MIN_POSITION;
        if (steps > MAX_POSITION) steps = MAX_POSITION;
        
        // Convert: angle = direction * (steps - center - trim) / steps_per_degree
        const angle = this.direction * (steps - CENTER_POSITION - this.zeroTrimSteps) / STEPS_PER_DEGREE;
        
        // Clamp to valid angle range
        if (angle < MIN_ANGLE) return MIN_ANGLE;
        if (angle > MAX_ANGLE) return MAX_ANGLE;
        
        return angle;
    }

    /**
     * Move servo to a specific angle in degrees
     * 
     * Uses the angle-to-steps conversion:
     *   - 0° = 2048 steps (center)
     *   - -90° = 1024 steps
     *   - +90° = 3072 steps
     * 
     * @param {number} angleDegrees - Target angle in degrees (-90 to +90)
     * @param {number} speed - Optional speed in step/s (if not provided, uses last set speed or default 1500)
     */
    async moveToAngle(angleDegrees, speed = null) {
        // Convert angle to steps using the conversion function
        const position = this.angleToSteps(angleDegrees);
        
        try {
            // Use provided speed, or the current stored speed
            // Check explicitly for null/undefined, but allow 0 as a valid speed value
            let speedToUse = (speed !== null && speed !== undefined) ? speed : this.currentSpeed;
            if (!(speedToUse >= 0)) speedToUse = 0;
            if (speedToUse > MAX_SPEED) speedToUse = MAX_SPEED;
            speedToUse = Math.round(speedToUse);

            // Goal position (42-43), goal time (44-45) and goal speed (46-47) are
            // contiguous, so write them in ONE packet, as Feetech's own WritePosEx
            // does. This used to be a speed write, a 15 ms pause and then a position
            // write, with any speed-write failure swallowed. A lost speed write left
            // the joint running the new goal at the PREVIOUS move's speed, which is
            // how one joint (often J5 or J3) arrived seconds after the others. Now
            // position and speed land together or the write fails as a whole and is
            // retried, and a move costs one bus transaction per joint instead of two
            // plus a pause. Goal time 0 means "use the speed"; acceleration
            // (register 41) is left as configured.
            const data = [
                this.stsLobyte(position), this.stsHibyte(position),     // 42-43 goal position
                0, 0,                                                    // 44-45 goal time (0 = use speed)
                this.stsLobyte(speedToUse), this.stsHibyte(speedToUse)  // 46-47 goal speed
            ];
            if (DEBUG) console.log(`Servo ${this.servoId}: Moving to angle ${angleDegrees}° (position ${position}) at speed ${speedToUse} step/s`);
            await this.writeData(STS_GOAL_POSITION_L, data);
            // Only record the speed once the servo has acknowledged it
            this.currentSpeed = speedToUse;
        } catch (error) {
            this.logServoCommandError('move to angle', error);
            throw error;
        }
    }

    /**
     * Move servo to a specific position (0-4095)
     * 
     * @param {number} position - Target position (0-4095)
     */
    async moveToPosition(position) {
        // Clamp to valid range
        if (position < MIN_POSITION) position = MIN_POSITION;
        if (position > MAX_POSITION) position = MAX_POSITION;
        
        try {
            // ST3215 expects bytes in [low_byte, high_byte] order (little-endian, matching Python library)
            const data = [
                this.stsLobyte(position),  // Low byte first (matches Python)
                this.stsHibyte(position)   // High byte second (matches Python)
            ];
            await this.writeData(STS_GOAL_POSITION_L, data);
            if (DEBUG) console.log(`Servo ${this.servoId}: Moving to position ${position}`);
        } catch (error) {
            console.error(`Servo ${this.servoId}: Failed to move to position:`, error.message);
            throw error;
        }
    }

    /**
     * Read current position and convert to angle
     * Uses the steps-to-angle conversion function
     * 
     * @returns {number} Current angle in degrees (-90 to +90), or -1 if error
     */
    async getAngle() {
        try {
            const data = await this.readData(STS_PRESENT_POSITION_L, 2);
            const position = this.makeWord(data[0], data[1]);
            const angle = this.stepsToAngle(position);
            return angle;
        } catch (error) {
            console.error(`Servo ${this.servoId}: Failed to read angle:`, error.message);
            return -1;
        }
    }

    /**
     * Read current position (0-4095)
     * @returns {number} Current position, or -1 if error
     */
    async getPosition() {
        try {
            const data = await this.readData(STS_PRESENT_POSITION_L, 2);
            const position = this.makeWord(data[0], data[1]);
            return position;
        } catch (error) {
            console.error(`Servo ${this.servoId}: Failed to read position:`, error.message);
            return -1;
        }
    }

    /**
     * Check if servo is moving
     * @returns {boolean} True if moving, false if not, null if error
     */
    async isMoving() {
        try {
            const data = await this.readData(STS_MOVING, 1);
            return data[0] !== 0;
        } catch (error) {
            console.error(`Servo ${this.servoId}: Failed to read moving status:`, error.message);
            return null;
        }
    }

    /**
     * Read all servo statistics in a single bulk bus transaction.
     * Reads registers STS_TORQUE_ENABLE (40) through STS_MOVING (66) inclusive — 27 bytes.
     * @returns {Object} Status object with all information
     */
    async readStatus() {
        try {
            const startAddr = STS_TORQUE_ENABLE; // 40
            const blockLen  = (STS_MOVING - STS_TORQUE_ENABLE) + 1; // 27
            const data = await this.readData(startAddr, blockLen);
            if (!data || data.length < blockLen) {
                throw new Error(`Invalid bulk status data (len=${data ? data.length : 0}, expected ${blockLen})`);
            }

            return this.quickStatusFromBuffer(data);
        } catch (error) {
            console.error(`Servo ${this.servoId}: Failed to read status:`, error.message);
            throw error;
        }
    }

    /**
     * Arm this controller to receive the next response without sending a packet.
     * Used by syncReadAll: arm all controllers first, then send one broadcast.
     * @private
     */
    armForResponse(length, timeoutMs) {
        this.clearPendingBusTransaction();
        let settled = false;

        return new Promise((resolve, reject) => {
            const finishReject = (error) => {
                if (settled) return;
                settled = true;
                this.clearPendingBusTransaction(10);
                deferPromiseReject(reject, error);
            };

            const finishResolve = (data) => {
                if (settled) return;
                settled = true;
                this.clearPendingBusTransaction();
                resolve(data);
            };

            this.responseReject = finishReject;
            this.responseResolve = (result) => {
                if (settled) return;
                if (result.commResult !== COMM_SUCCESS || result.error !== 0) {
                    finishReject(busErrorFromResponse(result));
                } else if (!result.parameters) {
                    finishReject(new Error('No data in sync read response'));
                } else {
                    const data = Buffer.isBuffer(result.parameters) ? result.parameters : Buffer.from(result.parameters);
                    if (data.length === 0) {
                        if (result.responseLength === 2) return; // write ack, keep waiting
                        finishReject(new Error('Empty sync read response'));
                        return;
                    }
                    if (data.length < length) {
                        finishReject(new Error(`Short sync read response (got ${data.length}, expected ${length})`));
                        return;
                    }
                    finishResolve(data);
                }
            };

            this.responseTimeout = setTimeout(() => {
                this.rxDrainUntilMs = Date.now() + 10;
                finishReject(new Error('Read timeout'));
            }, timeoutMs);
        });
    }

    /**
     * Parse a raw quick-status buffer (from syncReadAll) into the same shape
     * that readQuickStatus() returns.  Buffer must start at STS_TORQUE_ENABLE.
     */
    quickStatusFromBuffer(data) {
        const startAddr   = STS_TORQUE_ENABLE;
        const word = (addr) => this.makeWord(data[addr - startAddr], data[addr - startAddr + 1]);
        const torqueEnabled = data[0] !== 0;
        // Position, speed and load are sign-magnitude: direction in bit 15 for
        // position and speed, bit 10 for load. Load is a 0-1000 word (0.1 %);
        // it used to be read from its low byte only, so anything over 25.5 %
        // wrapped round to a small number, and speed in the negative direction
        // read as 32768 plus the real value.
        const position    = Math.max(0, decodeSignMagnitude(word(STS_PRESENT_POSITION_L), 15));
        const angleDegrees = this.stepsToAngle(position);
        const isMoving    = data[STS_MOVING - startAddr] !== 0;
        // Signed in the joint's own direction (see setDirection), so a reversed
        // joint reports + for movement/effort towards + angles like the others.
        const speedSigned = this.direction * decodeSignMagnitude(word(STS_PRESENT_SPEED_L), 15);   // steps/s
        const loadSigned  = this.direction * decodeSignMagnitude(word(STS_PRESENT_LOAD_L), 10) * 0.1; // %
        const speed       = Math.abs(speedSigned);
        const load        = Math.round(Math.abs(loadSigned) * 10) / 10;
        const voltage     = data[STS_PRESENT_VOLTAGE - startAddr] * 0.1;
        const temperature = data[STS_PRESENT_TEMPERATURE - startAddr];
        return { angleDegrees, position, isMoving, torqueEnabled, speed, speedSigned, load, loadSigned: Math.round(loadSigned * 10) / 10, voltage, temperature };
    }

    /**
     * Read a minimal status set (fast path for frequent polling).
     * Uses ONE bulk read starting at STS_TORQUE_ENABLE so we only hit the bus once.
     * Extracts:
     *  - torqueEnabled (STS_TORQUE_ENABLE)
     *  - position -> angleDegrees (STS_PRESENT_POSITION_L/H)
     *  - speed, load, voltage, temperature (STS_PRESENT_SPEED_L/H, STS_PRESENT_LOAD_L, STS_PRESENT_VOLTAGE, STS_PRESENT_TEMPERATURE)
     *  - isMoving (STS_MOVING)
     *
     * @returns {Object} { angleDegrees, position, isMoving, torqueEnabled, speed, load, voltage, temperature }
     */
    async readQuickStatus() {
        try {
            // Read from STS_TORQUE_ENABLE up to (and including) STS_MOVING in one block.
            const startAddr = STS_TORQUE_ENABLE;
            const length = (STS_MOVING - STS_TORQUE_ENABLE) + 1; // inclusive range
            const data = await this.readData(startAddr, length);
            if (!data || data.length < length) {
                throw new Error(`Invalid quick status data received (len=${data ? data.length : 0}, expected>=${length})`);
            }

            return this.quickStatusFromBuffer(data);
        } catch (error) {
            if (DEBUG) console.error(`Servo ${this.servoId}: Failed to read quick status:`, error.message);
            throw error;
        }
    }

    /**
     * Read current PID coefficients and minimum startup force from EEPROM.
     * @returns {{ p, d, i, minStartupForce }} — all bytes 0–254
     */
    async readPIDValues() {
        const data = await this.readData(STS_P_COEF, 4);
        return {
            p:               data[0],
            d:               data[1],
            i:               data[2],
            minStartupForce: data[3],
        };
    }

    /**
     * Write PID coefficients and minimum startup force to EEPROM.
     * Unlocks EEPROM first; takes effect immediately without power-cycle.
     * @param {number} p  - Proportional gain  (0–254, default 32)
     * @param {number} d  - Derivative gain     (0–254, default 32)
     * @param {number} i  - Integral gain       (0–254, default  0)
     * @param {number} minStartupForce          (0–254, default 16)
     */
    async writePIDValues(p, d, i = 0, minStartupForce = 16) {
        await this.writeData(STS_EEPROM_LOCK, [0]);                   // unlock EEPROM
        await new Promise(r => setTimeout(r, 25));
        await this.writeData(STS_P_COEF, [p, d, i, minStartupForce]); // write 4 bytes in one packet
        await new Promise(r => setTimeout(r, 40));
    }

    /**
     * Read the overload-protection registers from EEPROM.
     * @returns {{ protTorque, protTimeMs, overloadTorque }} — all 0-100(%) except protTimeMs
     */
    async readOverloadProtection() {
        const data = await this.readData(STS_PROT_TORQUE, 3);
        return {
            protTorque:     data[0],
            protTimeMs:     data[1],
            overloadTorque: data[2],
        };
    }

    /**
     * Write the overload-protection thresholds to EEPROM.
     * Unlocks EEPROM first; takes effect immediately without power-cycle.
     * @param {number} overloadTorque - Load% that counts as a stall and starts the trip countdown (0-100, default 80)
     * @param {number} protTorque     - Torque% the servo falls back to once tripped (0-100, default 20)
     * @param {number} protTimeMs     - How long the overload must persist before tripping (ms, default 200)
     */
    async writeOverloadProtection(overloadTorque, protTorque = 20, protTimeMs = 200) {
        await this.writeData(STS_EEPROM_LOCK, [0]);                                        // unlock EEPROM
        await new Promise(r => setTimeout(r, 25));
        await this.writeData(STS_PROT_TORQUE, [protTorque, protTimeMs, overloadTorque]);   // write 3 bytes in one packet
        await new Promise(r => setTimeout(r, 40));
    }

    /**
     * Read the servo's hard travel limits from EEPROM, in degrees from the factory
     * centre. Deliberately ignores any trainee zero trim: the limits live in the
     * servo's EEPROM, so they must not shift (or be re-written shifted) when a
     * student's temporary trim is active.
     * @returns {{ minAngleDeg, maxAngleDeg }}
     */
    async readAngleLimits() {
        const data = await this.readData(STS_MIN_ANGLE_LIMIT, 4);
        const minSteps = this.makeWord(data[0], data[1]);
        const maxSteps = this.makeWord(data[2], data[3]);
        // Raw limits are in the servo's own direction; on a reversed joint the
        // raw minimum is the joint's maximum angle.
        const a = this.direction * (minSteps - CENTER_POSITION) / STEPS_PER_DEGREE;
        const b = this.direction * (maxSteps - CENTER_POSITION) / STEPS_PER_DEGREE;
        return { minAngleDeg: Math.min(a, b), maxAngleDeg: Math.max(a, b) };
    }

    /**
     * Write the servo's hard travel limits to EEPROM. The servo refuses to move
     * (or clamps) outside this raw step range regardless of what any client requests.
     * Unlocks EEPROM first; takes effect immediately without power-cycle.
     * @param {number} minAngleDeg
     * @param {number} maxAngleDeg
     */
    async writeAngleLimits(minAngleDeg, maxAngleDeg) {
        // Factory-centre conversion, not angleToSteps(): a trainee zero trim must
        // never end up baked into the servo's EEPROM limits (see readAngleLimits)
        // On a reversed joint (setDirection(-1)) the joint's maximum angle is
        // the servo's raw minimum, so the two ends swap.
        const ends = [minAngleDeg, maxAngleDeg].map(deg =>
            Math.max(MIN_POSITION, Math.min(MAX_POSITION, Math.round(CENTER_POSITION + this.direction * deg * STEPS_PER_DEGREE))));
        const minSteps = Math.min(ends[0], ends[1]);
        const maxSteps = Math.max(ends[0], ends[1]);
        await this.writeData(STS_EEPROM_LOCK, [0]); // unlock EEPROM
        await new Promise(r => setTimeout(r, 25));
        await this.writeData(STS_MIN_ANGLE_LIMIT, [
            this.stsLobyte(minSteps), this.stsHibyte(minSteps),
            this.stsLobyte(maxSteps), this.stsHibyte(maxSteps),
        ]); // write 4 bytes in one packet
        await new Promise(r => setTimeout(r, 40));
    }

    /**
     * Set the live torque limit (RAM, not EEPROM). 0 makes the servo limp even
     * with torque enabled - the bus heartbeat re-enables torque on every ID,
     * so this is the only reliable way to keep one servo from driving. It is
     * reset to the EEPROM Max torque value at power-up.
     * @param {number} pct - 0-100 (%)
     */
    async setTorqueLimit(pct) {
        const raw = Math.max(0, Math.min(1000, Math.round(pct * 10)));
        await this.writeData(STS_TORQUE_LIMIT_L, [this.stsLobyte(raw), this.stsHibyte(raw)]);
    }

    /**
     * Read the servo's overall torque output ceiling from EEPROM.
     * @returns {number} 0-100 (%)
     */
    async readMaxTorque() {
        const data = await this.readData(STS_MAX_TORQUE_LIMIT, 2);
        return this.makeWord(data[0], data[1]) / 10;
    }

    /**
     * Write the servo's overall torque output ceiling to EEPROM.
     * Unlocks EEPROM first; takes effect immediately without power-cycle.
     * @param {number} maxTorquePct - 0-100 (%)
     */
    async writeMaxTorque(maxTorquePct) {
        const raw = Math.max(0, Math.min(1000, Math.round(maxTorquePct * 10)));
        await this.writeData(STS_EEPROM_LOCK, [0]); // unlock EEPROM
        await new Promise(r => setTimeout(r, 25));
        await this.writeData(STS_MAX_TORQUE_LIMIT, [this.stsLobyte(raw), this.stsHibyte(raw)]);
        await new Promise(r => setTimeout(r, 40));
    }

    /**
     * Read the full commissioning-relevant EEPROM profile for this servo in one call:
     * PID gains, overload protection, angle limits, and max torque.
     */
    async readEepromProfile() {
        const [pid, overload, angleLimits, maxTorque] = await Promise.all([
            this.readPIDValues(),
            this.readOverloadProtection(),
            this.readAngleLimits(),
            this.readMaxTorque(),
        ]);
        return { ...pid, ...overload, ...angleLimits, maxTorque };
    }
}

/**
 * EndToolController class - controls the ESP32 end-tool node (ID 64)
 *
 * This class reuses the same packet transport as ServoController so it can
 * share the ST3215 bus safely. It only talks to ID 64.
 */
class EndToolController extends ServoController {
    /**
     * Creates a new end-tool controller for tool node ID 64
     *
     * @param {string|SerialPort} serialPortPathOrInstance - Serial port path or shared SerialPort instance
     * @param {number} baudRate - Serial baud rate (default: 1000000)
     */
    constructor(serialPortPathOrInstance, baudRate = DEFAULT_BAUDRATE) {
        super('TOOL', serialPortPathOrInstance, END_TOOL_ID, baudRate);
    }

    /**
     * Ping the tool node
     * @returns {boolean} True if tool responds
     */
    async pingTool() {
        return await this.ping();
    }

    /**
     * Read identity information from tool node
     * @returns {Object} { id, protocolVersion, firmwareMajor, firmwareMinor, toolTypeId }
     */
    async getToolIdentity() {
        const data = await this.readData(TOOL_PROTOCOL_VERSION, 4);
        if (!data || data.length < 4) {
            throw new Error('Invalid tool identity data');
        }

        return {
            id: END_TOOL_ID,
            protocolVersion: data[0],
            firmwareMajor: data[1],
            firmwareMinor: data[2],
            toolTypeId: data[3]
        };
    }

    /**
     * Read current tool type ID byte
     * @returns {number} Tool type ID (0-255)
     */
    async getToolTypeId() {
        const data = await this.readData(TOOL_TYPE_ID, 1);
        if (!data || data.length < 1) {
            throw new Error('Invalid tool type ID data');
        }
        return data[0];
    }

    /**
     * Set tool type ID byte
     * @param {number} toolTypeId - Tool type ID (0-255)
     */
    async setToolTypeId(toolTypeId) {
        let value = toolTypeId;
        if (value < 0) value = 0;
        if (value > 255) value = 255;
        await this.writeData(TOOL_TYPE_ID, [value & 0xFF]);
    }

    /**
     * Set both PWM channels and enable bits in one simple call
     * @param {number} pwm1Duty - PWM1 duty (0-255)
     * @param {number} pwm2Duty - PWM2 duty (0-255)
     * @param {boolean} enable1 - Enable PWM1 output
     * @param {boolean} enable2 - Enable PWM2 output
     */
    async setPwmOutputs(pwm1Duty, pwm2Duty, enable1 = true, enable2 = true) {
        let duty1 = pwm1Duty;
        let duty2 = pwm2Duty;
        if (duty1 < 0) duty1 = 0;
        if (duty1 > 255) duty1 = 255;
        if (duty2 < 0) duty2 = 0;
        if (duty2 > 255) duty2 = 255;

        let control = 0;
        if (enable1) control |= 0x01;
        if (enable2) control |= 0x02;

        await this.writeData(PWM1_DUTY, [duty1 & 0xFF]);
        await this.writeData(PWM2_DUTY, [duty2 & 0xFF]);
        await this.writeData(PWM_CONTROL, [control & 0xFF]);
    }

    /**
     * Read current PWM duty values and control register
     * @returns {Object} { pwm1Duty, pwm2Duty, pwmControl }
     */
    async getPwmState() {
        const data = await this.readData(PWM1_DUTY, 3);
        if (!data || data.length < 3) {
            throw new Error('Invalid PWM state data');
        }
        return {
            pwm1Duty: data[0],
            pwm2Duty: data[1],
            pwmControl: data[2]
        };
    }

    /**
     * Read all current-sense channels (16-bit little-endian mA each)
     * @returns {Object} { pwm1CurrentRaw, pwm2CurrentRaw, servoCurrentRaw }
     */
    async readPwmCurrents() {
        const data = await this.readData(PWM1_CURRENT_MA_L, 6);
        if (!data || data.length < 6) {
            throw new Error('Invalid current measurement data');
        }

        return {
            pwm1CurrentRaw: this.makeWord(data[0], data[1]),
            pwm2CurrentRaw: this.makeWord(data[2], data[3]),
            servoCurrentRaw: this.makeWord(data[4], data[5])
        };
    }

    /**
     * Read ADC0 and ADC1 raw values and millivolts (16-bit little-endian each)
     * @returns {Object} { adc0Raw, adc1Raw, adc0mV, adc1mV }
     */
    async readAdcData() {
        const data = await this.readData(ADC0_RAW_L, 8);
        if (!data || data.length < 8) {
            throw new Error('Invalid ADC data');
        }

        return {
            adc0Raw: this.makeWord(data[0], data[1]),
            adc1Raw: this.makeWord(data[2], data[3]),
            adc0mV: this.makeWord(data[4], data[5]),
            adc1mV: this.makeWord(data[6], data[7])
        };
    }

    /**
     * Enable or disable hobby servo output
     * @param {boolean} enabled - True to enable, false to disable
     */
    async setHobbyServoEnabled(enabled) {
        await this.writeData(SERVO_ENABLE, [enabled ? 1 : 0]);
    }

    /**
     * Enable the hobby servo and move to angle in a single bus write.
     * Writes SERVO_ENABLE=1, SERVO_POSITION_8BIT=0, SERVO_ANGLE_DEG=angle to
     * registers 0x30–0x32 in one packet, halving bus traffic compared to two
     * separate writes. The firmware applies the angle from register 0x32 because
     * the last write address is 0x30 (the "enable" branch maps stored angle).
     * @param {number} angle - Angle 0–180 degrees
     */
    async setHobbyServoEnabledAndAngle(angle) {
        let degrees = angle;
        if (degrees < 0) degrees = 0;
        if (degrees > 180) degrees = 180;
        // Write [enable=1, position=0, angle] starting at SERVO_ENABLE (0x30).
        // FCV_LASTADDRESS=0x30 triggers the "else" path in FCM_ApplyPendingHobbyServo
        // which reads FCV_REGSERVOANGLEDEG (register 0x32 = degrees we just wrote).
        await this.writeData(SERVO_ENABLE, [1, 0, degrees & 0xFF]);
    }

    /**
     * Set hobby servo by raw 8-bit position
     * @param {number} position - 0 to 255
     */
    async setHobbyServoPosition(position) {
        let pos = position;
        if (pos < 0) pos = 0;
        if (pos > 255) pos = 255;
        await this.writeData(SERVO_POSITION_8BIT, [pos & 0xFF]);
    }

    /**
     * Set hobby servo by angle in degrees
     * @param {number} angle - 0 to 180
     */
    async setHobbyServoAngle(angle) {
        let degrees = angle;
        if (degrees < 0) degrees = 0;
        if (degrees > 180) degrees = 180;
        await this.writeData(SERVO_ANGLE_DEG, [degrees & 0xFF]);
    }

    /**
     * Set how fast the hobby servo output moves to a new position/angle.
     * @param {number} rate - 8-bit position steps per ~10 ms tick (0-255).
     *   0 = jump immediately (default). 1 = full travel in ~2.5 s, 25 = ~0.1 s.
     *   A move made while the output is disabled always jumps.
     */
    async setHobbyServoSlewRate(rate) {
        let value = rate;
        if (value < 0) value = 0;
        if (value > 255) value = 255;
        await this.writeData(SERVO_SLEW_RATE, [value & 0xFF]);
    }

    /**
     * Set the servo current limit that stops a slewed move early (grip
     * strength control). Only acts while a slew is in progress - with slew
     * rate 0 moves jump and are never monitored.
     * @param {number} limitMa - 0-2000 mA, 0 = no limit
     */
    async setHobbyServoCurrentLimit(limitMa) {
        let value = limitMa;
        if (value < 0) value = 0;
        if (value > 2000) value = 2000;
        await this.writeData(SERVO_CURRENT_LIMIT_L, [this.stsLobyte(value), this.stsHibyte(value)]);
    }

    /**
     * Read where a slewed move has got to: the position/angle actually
     * applied so far, and whether it is still moving, done, or was stopped
     * by the current limit.
     * @returns {Object} { currentPosition8bit, currentAngle, slewRate, currentLimitMa, slewStatus, stoppedByCurrentLimit, slewing }
     */
    async getHobbyServoSlewStatus() {
        const data = await this.readData(0x37, 6); // 55..60
        if (!data || data.length < 6) {
            throw new Error('Invalid hobby servo slew status data');
        }
        const slewStatus = data[5];
        return {
            currentPosition8bit: data[0],
            currentAngle: data[1],
            slewRate: data[2],
            currentLimitMa: this.makeWord(data[3], data[4]),
            slewStatus,
            slewing: slewStatus === 1,
            stoppedByCurrentLimit: slewStatus === 2
        };
    }

    /**
     * Read hobby servo enable flag, commanded position, and angle.
     * Uses registers 0x30-0x32 (R/W). Older docs used 0x37-0x38 which many
     * firmware builds do not implement yet.
     * @returns {Object} { enabled, currentPosition8bit, currentAngle }
     */
    async getHobbyServoState() {
        const data = await this.readData(SERVO_ENABLE, 3);
        if (!data || data.length < 3) {
            throw new Error('Invalid hobby servo state data');
        }
        return {
            enabled: data[0] === 1,
            currentPosition8bit: data[1],
            currentAngle: data[2]
        };
    }

    /**
     * Set watchdog timeout in milliseconds (0 disables)
     * @param {number} timeoutMs - 0 to 65535 ms
     */
    async setWatchdogTimeout(timeoutMs) {
        let timeout = timeoutMs;
        if (timeout < 0) timeout = 0;
        if (timeout > 65535) timeout = 65535;
        const data = [this.stsLobyte(timeout), this.stsHibyte(timeout)];
        await this.writeData(WATCHDOG_TIMEOUT_L, data);
    }

    /**
     * Read status, last error code, and uptime
     * @returns {Object} { statusFlags, lastErrorCode, uptimeSecLow16 }
     */
    async getToolStatus() {
        const statusData = await this.readData(TOOL_STATUS_FLAGS, 1);
        const errorData = await this.readData(LAST_ERROR_CODE, 1);
        const uptimeData = await this.readData(UPTIME_SEC_L, 2);

        if (!statusData || statusData.length < 1 ||
            !errorData || errorData.length < 1 ||
            !uptimeData || uptimeData.length < 2) {
            throw new Error('Invalid tool status data');
        }

        return {
            statusFlags: statusData[0],
            lastErrorCode: errorData[0],
            uptimeSecLow16: this.makeWord(uptimeData[0], uptimeData[1])
        };
    }

    /**
     * Clear latched tool faults using documented magic value
     */
    async clearToolFaults() {
        await this.writeData(FAULT_CLEAR_CMD, [CLEAR_FAULTS_MAGIC_VALUE]);
    }

    /**
     * Request a tool soft reset using documented magic value
     */
    async resetTool() {
        await this.writeData(DEVICE_RESET_CMD, [RESET_MAGIC_VALUE]);
    }
}

/**
 * Read the same register range from multiple servos in a single bus transaction.
 *
 * Sends one SYNC_READ broadcast (0xFF 0xFF 0xFE ...) and collects one
 * standard read-response from each listed controller. Each controller's
 * handleIncomingData already knows how to skip packets addressed to other IDs,
 * so arming them all before the broadcast is safe.
 *
 * @param {SerialPort} sharedPort   - The shared SerialPort instance (must have ._writeQueue)
 * @param {ServoController[]} controllers - Controllers to poll (in bus order by ID)
 * @param {number} startAddress     - First register to read
 * @param {number} length           - Number of bytes to read from each servo
 * @returns {Promise<Array<PromiseSettledResult>>} One entry per controller
 */
async function syncReadAll(sharedPort, controllers, startAddress, length) {
    if (!controllers || controllers.length === 0) return [];

    // Timeout: base read window + 5 ms per extra servo in the response sequence
    const timeoutMs = BUS_READ_TIMEOUT_MS + (controllers.length - 1) * 5;

    // Arm every controller BEFORE the broadcast so no response is missed
    const promises = controllers.map(ctrl => ctrl.armForResponse(length, timeoutMs));

    // Build broadcast SYNC_READ packet:
    //   FF FF FE <len> 82 <startAddr> <dataLen> <id1> <id2> … <idN> <checksum>
    const ids    = controllers.map(c => c.servoIdNumber);
    const params = [startAddress & 0xFF, length & 0xFF, ...ids];
    const pktLen = 2 + params.length; // instruction(1) + params + checksum(1)
    const packet = Buffer.alloc(4 + pktLen);
    packet[0] = 0xFF;
    packet[1] = 0xFF;
    packet[2] = BROADCAST_ID;
    packet[3] = pktLen;
    packet[4] = INST_SYNC_READ;
    for (let i = 0; i < params.length; i++) packet[5 + i] = params[i];
    let checksum = 0;
    for (let i = 2; i < packet.length - 1; i++) checksum += packet[i];
    packet[packet.length - 1] = (~checksum) & 0xFF;

    await sharedPort._writeQueue(() => new Promise((resolve, reject) => {
        sharedPort.write(packet, err => err ? reject(err) : setTimeout(resolve, 1));
    }));

    return Promise.allSettled(promises);
}

// Export the module
module.exports = {
    ServoController: ServoController,
    EndToolController: EndToolController,
    BusCommunicationError: BusCommunicationError,
    END_TOOL_ID: END_TOOL_ID,
    syncReadAll: syncReadAll,
    // Export conversion constants and functions for external use
    CENTER_POSITION: CENTER_POSITION,
    STEPS_PER_DEGREE: STEPS_PER_DEGREE,
    MIN_ANGLE: MIN_ANGLE,
    MAX_ANGLE: MAX_ANGLE
};

